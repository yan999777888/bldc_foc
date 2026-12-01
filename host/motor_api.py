#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
电机驱动库（跨平台：Windows / Ubuntu 20.04）

只依赖 pyserial，可以被 GUI、命令行、以及后面的导航节点直接 import：

    from motor_api import MotorController, MODE_POS

    m = MotorController("/dev/ttyUSB0")      # Windows 用 "COM5"
    m.open()
    m.zero()                                  # 位置清零
    m.move_revs(2.0)                          # 正转 2 圈（电机轴）
    st = m.read_state()
    print(st.pos, st.rpm, st.revs)
    m.stop()
    m.close()

也可以当上下文管理器用：

    with MotorController("COM5") as m:
        m.set_speed(300)
        for st in m.stream(seconds=5):
            print(st.rpm)

协议（固件 bsp_proto.c 实现，文本行，'\\n' 结尾）：
    下发  P<count> R<圈> V<rpm> Q<mA> M<0..4> S Z F<hz> A<kp*1000> B<ki*1e6> ?
    上行  $T,ms,mode,pos,rpm10,ia,ib,ic,ibus,vbus,temp10,duty,flags
          $E,code,msg
"""

from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Iterator, Optional

try:
    import serial
except ImportError:                     # 允许在没有 pyserial 的环境里 import 本模块做离线测试
    serial = None                       # type: ignore[assignment]


def _require_pyserial():
    if serial is None:
        raise RuntimeError("缺少 pyserial：pip3 install pyserial")


# ---------------------------------------------------------------- 常量

MODE_STOP = 0
MODE_OPEN = 1
MODE_SPEED = 2
MODE_POS = 3
MODE_TORQUE = 4

MODE_NAMES = {
    MODE_STOP: "STOP",
    MODE_OPEN: "OPEN",
    MODE_SPEED: "SPEED",
    MODE_POS: "POS",
    MODE_TORQUE: "TORQUE",
}

# 电机轴：1 圈 = 6 x 极对数 = 24 个霍尔计数（实测极对数 4）
COUNTS_PER_REV = 24

FLAG_NAMES = {
    0x0001: "驱动FAULT",
    0x0002: "欠压",
    0x0004: "过压",
    0x0008: "过流",
    0x0010: "过温",
    0x0020: "堵转",
    0x0040: "霍尔异常",
}


def decode_flags(v: int) -> str:
    """把故障位翻译成人话，没有故障返回 '正常'。"""
    if not v:
        return "正常"
    return " ".join(name for bit, name in FLAG_NAMES.items() if v & bit) or f"0x{v:04X}"


# ---------------------------------------------------------------- 状态

@dataclass
class MotorState:
    ms: int          # 固件上电毫秒
    mode: int
    pos: int         # 霍尔计数
    rpm: float       # 转速（电机轴）
    ia: float        # A，瞬时
    ib: float
    ic: float
    ibus: float      # A，母线
    vbus: float      # V
    temp: float      # ℃
    duty: float      # 0~1
    flags: int

    @property
    def mode_name(self) -> str:
        return MODE_NAMES.get(self.mode, str(self.mode))

    @property
    def revs(self) -> float:
        """位置折算成电机轴圈数。"""
        return self.pos / COUNTS_PER_REV

    @property
    def ipeak(self) -> float:
        """三相电流绝对值最大者，做力矩环时看这个。"""
        return max(abs(self.ia), abs(self.ib), abs(self.ic))

    @property
    def fault_text(self) -> str:
        return decode_flags(self.flags)

    def __str__(self) -> str:
        return (f"{self.mode_name:<6s} pos={self.pos:>7d}({self.revs:+.2f}圈) "
                f"rpm={self.rpm:>7.1f} I={self.ia:+6.2f}/{self.ib:+6.2f}/{self.ic:+6.2f} "
                f"IBUS={self.ibus:5.2f} VBUS={self.vbus:5.2f} T={self.temp:5.1f} "
                f"duty={self.duty * 100:5.1f}% [{self.fault_text}]")


# ---------------------------------------------------------------- 驱动

class MotorController:
    """一条串口对应一台电机（多电机就是多个实例，各占一个串口）。"""

    def __init__(self, port: str, baud: int = 115200,
                 timeout: float = 0.2, reset_input: bool = True):
        self.port = port
        self.baud = baud
        self.timeout = timeout
        self.reset_input = reset_input
        self._ser: Optional[serial.Serial] = None
        self._buf = b""

    # -------------------------------------------------- 连接
    def open(self) -> "MotorController":
        if self._ser and self._ser.is_open:
            return self
        _require_pyserial()
        self._ser = serial.Serial(self.port, self.baud, timeout=self.timeout)
        time.sleep(0.25)                    # 等 USB-TTL 稳定
        if self.reset_input:
            self._ser.reset_input_buffer()
        return self

    def close(self) -> None:
        if self._ser and self._ser.is_open:
            try:
                self.send("S")              # 退出前停机，避免电机继续转
                time.sleep(0.05)
            except Exception:               # noqa: BLE001
                pass
            self._ser.close()
        self._ser = None

    def __enter__(self) -> "MotorController":
        return self.open()

    def __exit__(self, *exc) -> None:
        self.close()

    # -------------------------------------------------- 收发
    def send(self, text: str) -> None:
        if not self._ser or not self._ser.is_open:
            raise RuntimeError("串口未打开")
        self._ser.write((text.strip() + "\n").encode("ascii"))

    def _read_lines(self) -> list[str]:
        if not self._ser or not self._ser.is_open:
            raise RuntimeError("串口未打开")
        chunk = self._ser.read(4096)
        if chunk:
            self._buf += chunk
        lines = []
        while b"\n" in self._buf:
            line, self._buf = self._buf.split(b"\n", 1)
            lines.append(line.decode("ascii", errors="replace").strip())
        return lines

    # -------------------------------------------------- 指令
    def set_mode(self, mode: int) -> None:
        self.send(f"M{int(mode)}")

    def set_speed(self, rpm: float) -> None:
        """速度模式，目标转速（电机轴 rpm）。"""
        self.send(f"V{int(round(rpm))}")

    def set_position(self, count: int) -> None:
        """位置模式，走到绝对计数（可为负）。"""
        self.send(f"P{int(count)}")

    def move_revs(self, revs: float) -> None:
        """相对移动 N 圈（电机轴）。"""
        self.send(f"R{int(round(revs))}")

    def set_torque(self, amps: float) -> None:
        """力矩模式，目标是相电流绝对值（A），负数表示反转。"""
        self.send(f"Q{int(round(amps * 1000))}")

    def stop(self) -> None:
        self.send("S")

    def zero(self) -> None:
        self.send("Z")

    def set_rate(self, hz: int) -> None:
        self.send(f"F{int(hz)}")

    def query(self) -> None:
        self.send("?")

    def set_current_gains(self, kp: float, ki: float) -> None:
        """电流环在线整定。kp 单位 占空比/A，ki 单位 占空比/(A·拍)，1 拍 = 50us。"""
        self.send(f"A{int(round(kp * 1000))}")
        self.send(f"B{int(round(ki * 1e6))}")

    def diag(self) -> None:
        self.send("D")

    # -------------------------------------------------- 读状态
    def read_state(self, timeout: float = 0.5) -> Optional[MotorState]:
        """等一帧遥测，超时返回 None。"""
        t_end = time.time() + timeout
        while time.time() < t_end:
            for text in self._read_lines():
                st = self._parse(text)
                if st:
                    return st
        return None

    def stream(self, seconds: float = 0.0, count: int = 0) -> Iterator[MotorState]:
        """持续产出遥测帧。seconds=0 且 count=0 时一直跑到 Ctrl-C。"""
        t_end = time.time() + seconds if seconds > 0 else None
        n = 0
        while True:
            if t_end and time.time() >= t_end:
                return
            if count and n >= count:
                return
            st = self.read_state(timeout=0.2)
            if st:
                n += 1
                yield st

    @staticmethod
    def _parse(text: str) -> Optional[MotorState]:
        if not text.startswith("$T,"):
            return None
        p = text[3:].split(",")
        if len(p) != 12:
            return None
        try:
            ms, mode, pos, rpm10, ia, ib, ic, ibus, vbus, temp10, duty, flags = (int(x) for x in p)
        except ValueError:
            return None
        return MotorState(
            ms=ms, mode=mode, pos=pos, rpm=rpm10 / 10.0,
            ia=ia / 1000.0, ib=ib / 1000.0, ic=ic / 1000.0,
            ibus=ibus / 1000.0, vbus=vbus / 100.0, temp=temp10 / 10.0,
            duty=duty / 1000.0, flags=flags,
        )
