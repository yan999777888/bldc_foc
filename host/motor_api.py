#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
电机驱动库（跨平台：Windows / Ubuntu 20.04）

只依赖 pyserial，可以被 GUI、命令行、调试向导、以及后面的导航节点直接 import：

    from motor_api import MotorController

    with MotorController("/dev/ttyUSB0") as m:      # Windows 用 "COM5"
        m.zero()
        m.move_revs(1)                              # 电机轴转 1 圈
        st = m.read_state()
        print(st.pos, st.rpm, st.hall_str, st.fault_text)

协议（固件 bsp_proto.c 实现，文本行，'\\n' 结尾）：
    下发  P<count> R<圈> V<rpm> Q<mA> M<0..4> S Z F<hz> A<kp*1000> B<ki*1e6> D I ?
    上行  $T,ms,mode,pos,rpm10,ia,ib,ic,ibus,vbus,temp10,duty,flags,hall
          $I,ver,vdda_mV,pole_pairs,date,time
          $E,code,msg
"""

from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Iterator, List, Optional, Tuple

try:
    import serial
except ImportError:                     # 允许没有 pyserial 的环境做离线解析测试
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

# 电机轴：1 圈 = 6 x 极对数 = 24 个霍尔计数（Z5BLD500 实测极对数 4）
COUNTS_PER_REV = 24

# 合法的霍尔状态（000 和 111 说明没接/没供电/线序错）
HALL_VALID = (1, 2, 3, 4, 5, 6)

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


# ---------------------------------------------------------------- 数据结构

@dataclass
class MotorState:
    ms: int          # 固件上电毫秒
    mode: int
    pos: int         # 霍尔计数（有符号）
    rpm: float       # 转速（电机轴）
    ia: float        # A，PWM 周期末瞬时值
    ib: float
    ic: float
    ibus: float      # A，母线
    vbus: float      # V
    temp: float      # ℃
    duty: float      # 0~1
    flags: int
    hall: int        # 霍尔原始 3bit，(HA<<2)|(HB<<1)|HC；-1 表示固件没送

    @property
    def mode_name(self) -> str:
        return MODE_NAMES.get(self.mode, str(self.mode))

    @property
    def revs(self) -> float:
        return self.pos / COUNTS_PER_REV

    @property
    def ipeak(self) -> float:
        """三相电流绝对值最大者，做力矩环时看这个。"""
        return max(abs(self.ia), abs(self.ib), abs(self.ic))

    @property
    def i_min_phase(self) -> float:
        """三相里绝对值最小的那个：六步换相下悬空相应接近 0。"""
        return min(abs(self.ia), abs(self.ib), abs(self.ic))

    @property
    def hall_str(self) -> str:
        if self.hall < 0:
            return "---"
        return f"{(self.hall >> 2) & 1}{(self.hall >> 1) & 1}{self.hall & 1}"

    @property
    def hall_valid(self) -> bool:
        return self.hall in HALL_VALID

    @property
    def fault_text(self) -> str:
        return decode_flags(self.flags)

    def __str__(self) -> str:
        return (f"{self.mode_name:<6s} pos={self.pos:>7d}({self.revs:+.2f}圈) "
                f"rpm={self.rpm:>7.1f} I={self.ia:+6.2f}/{self.ib:+6.2f}/{self.ic:+6.2f} "
                f"IBUS={self.ibus:5.2f} VBUS={self.vbus:5.2f} T={self.temp:5.1f} "
                f"H={self.hall_str} duty={self.duty * 100:5.1f}% [{self.fault_text}]")


@dataclass
class FirmwareInfo:
    ver: str
    vdda_mv: int
    pole_pairs: int
    date: str
    time: str

    @property
    def vdda(self) -> float:
        return self.vdda_mv / 1000.0

    def __str__(self) -> str:
        return (f"固件 {self.ver}  编译于 {self.date} {self.time}  "
                f"VDDA={self.vdda:.3f}V  极对数={self.pole_pairs}")


# ---------------------------------------------------------------- 解析

def parse_state(text: str) -> Optional[MotorState]:
    """解析一行 $T 帧。兼容 12 字段（旧固件，无 hall）和 13 字段。"""
    if not text.startswith("$T,"):
        return None
    p = text[3:].split(",")
    if len(p) not in (12, 13):
        return None
    try:
        vals = [int(x) for x in p]
    except ValueError:
        return None
    hall = vals[12] if len(vals) == 13 else -1
    ms, mode, pos, rpm10, ia, ib, ic, ibus, vbus, temp10, duty, flags = vals[:12]
    return MotorState(
        ms=ms, mode=mode, pos=pos, rpm=rpm10 / 10.0,
        ia=ia / 1000.0, ib=ib / 1000.0, ic=ic / 1000.0,
        ibus=ibus / 1000.0, vbus=vbus / 100.0, temp=temp10 / 10.0,
        duty=duty / 1000.0, flags=flags, hall=hall,
    )


def parse_info(text: str) -> Optional[FirmwareInfo]:
    if not text.startswith("$I,"):
        return None
    p = text[3:].split(",")
    if len(p) < 5:
        return None
    try:
        return FirmwareInfo(
            ver=p[0].strip(),
            vdda_mv=int(p[1]),
            pole_pairs=int(p[2]),
            date=p[3].strip(),
            time=p[4].strip(),
        )
    except ValueError:
        return None


# ---------------------------------------------------------------- 驱动

class MotorController:
    """一条串口对应一台电机（多电机就是多个实例，各占一个串口）。"""

    def __init__(self, port: str, baud: int = 115200, timeout: float = 0.05):
        self.port = port
        self.baud = baud
        self.timeout = timeout
        self._ser = None
        self._buf = b""
        self._lines: List[str] = []

    # -------------------------------------------------- 连接
    def open(self) -> "MotorController":
        if self._ser and self._ser.is_open:
            return self
        _require_pyserial()
        self._ser = serial.Serial(self.port, self.baud, timeout=self.timeout)
        time.sleep(0.25)                    # 等 USB-TTL 稳定
        self._ser.reset_input_buffer()
        self._buf = b""
        self._lines.clear()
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

    @property
    def is_open(self) -> bool:
        return bool(self._ser and self._ser.is_open)

    def __enter__(self) -> "MotorController":
        return self.open()

    def __exit__(self, *exc) -> None:
        self.close()

    # -------------------------------------------------- 收发
    def send(self, text: str) -> None:
        if not self.is_open:
            raise RuntimeError("串口未打开")
        self._ser.write((text.strip() + "\n").encode("ascii"))

    def _fill(self, wait: float = 0.03) -> None:
        if not self.is_open:
            raise RuntimeError("串口未打开")
        old = self._ser.timeout
        self._ser.timeout = wait
        try:
            chunk = self._ser.read(4096)
        finally:
            self._ser.timeout = old
        if chunk:
            self._buf += chunk
        while b"\n" in self._buf:
            line, self._buf = self._buf.split(b"\n", 1)
            # 固件里的中文 printf 是 GB2312 编码。协议帧本身全是 ascii，
            # 用 gb18030 解码对 ascii 部分完全等价，同时能正确显示中文日志。
            text = line.decode("gb18030", errors="replace").strip()
            if text:
                self._lines.append(text)

    def poll_lines(self, timeout: float = 0.2, max_lines: int = 4000) -> List[str]:
        """在 timeout 窗口内收一次数据，返回所有完整行（$T / $I / $E / 中文日志都算）。"""
        t_end = time.time() + timeout
        while time.time() < t_end and not self._lines:
            self._fill(0.03)
        out = self._lines[:max_lines]
        del self._lines[:len(out)]
        return out

    def read_state(self, timeout: float = 0.5) -> Optional[MotorState]:
        """等一帧遥测，超时返回 None（其它行会被丢弃，需要保留请用 poll_lines）。"""
        t_end = time.time() + timeout
        while time.time() < t_end:
            for text in self.poll_lines(0.05):
                st = parse_state(text)
                if st:
                    return st
        return None

    def read_info(self, timeout: float = 0.8) -> Optional[FirmwareInfo]:
        """发 I 命令取固件信息。老固件不支持时返回 None。"""
        self.send("I")
        t_end = time.time() + timeout
        while time.time() < t_end:
            for text in self.poll_lines(0.05):
                info = parse_info(text)
                if info:
                    return info
        return None

    # -------------------------------------------------- 指令
    def set_mode(self, mode: int) -> None:
        self.send(f"M{int(mode)}")

    def set_speed(self, rpm: float) -> None:
        """速度模式，目标转速（电机轴 rpm）。负数 = 反转；0 = 停机。"""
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
        """停机，并把这次停机产生的 $E 事件读掉。

        重要：如果不清掉，这个事件会残留到下一项自动测试的采集窗口里，
        让下一项误判成"触发保护停机"。这个坑是在模拟器上跑出来的。"""
        self.send("S")
        time.sleep(0.06)
        self.flush_input()

    def flush_input(self, quiet: float = 0.12, max_time: float = 0.6) -> None:
        """把串口里残留的数据读掉丢弃，直到安静 quiet 秒。"""
        t_end = time.time() + max_time
        last = time.time()
        while time.time() < t_end:
            if self.poll_lines(0.03):
                last = time.time()
            elif time.time() - last >= quiet:
                break

    def zero(self) -> None:
        self.send("Z")

    def set_rate(self, hz: int) -> None:
        self.send(f"F{int(max(1, min(50, hz)))}")

    def query(self) -> None:
        self.send("?")

    def set_current_gains(self, kp: float, ki: float) -> None:
        """电流环在线整定。kp: 占空比/A；ki: 占空比/(A·拍)，1 拍 = 50us。"""
        self.send(f"A{int(round(kp * 1000))}")
        self.send(f"B{int(round(ki * 1e6))}")

    def diag(self) -> None:
        self.send("D")

    def enable_diag(self) -> None:
        """只使能驱动芯片、不开栅极，让固件连打 20 组原始码（约 1 秒）。

        EN=0 时 DRV8353 在睡眠，电流放大器输出被拉到 0V，原始码本来就接近 0，
        所以停机态的 D 诊断不能用来判断零点。这个命令专门补"使能后"那块数据，
        且栅极保持全关，电机不会有任何电流，安全。
        """
        self.send("E")

    # -------------------------------------------------- 高级
    def collect(self, seconds: float, rate_hz: Optional[int] = None
                ) -> Tuple[List[MotorState], List[str]]:
        """采集一段时间的遥测，返回 (状态列表, 非遥测行列表)。

        非遥测行里包含 `$E,...` 事件和固件的中文 printf，排查问题时很有用。

        开头必须 flush：调用方通常刚做完别的动作（比如等电机软起动），
        这期间串口里已经堆了几百帧旧遥测。不清掉的话，2 秒的采集窗口里
        会混进大量"上一阶段"的帧 -- 实测 50Hz 采 2 秒本该 100 帧，
        却收到 1495 帧，且全是 mode=0 的停机帧（ia/ib/ic 都是 0），
        导致"三相电流形态"判据误判失败。
        """
        if rate_hz:
            self.set_rate(rate_hz)
            time.sleep(0.05)
        self.flush_input()

        states: List[MotorState] = []
        others: List[str] = []
        t_end = time.time() + seconds
        while time.time() < t_end:
            for text in self.poll_lines(0.05):
                st = parse_state(text)
                if st:
                    states.append(st)
                else:
                    others.append(text)
        return states, others

    def wait_settle(self, timeout: float = 10.0, quiet: float = 0.5,
                    rpm_eps: float = 8.0,
                    others: Optional[List[str]] = None,
                    frames: Optional[List[MotorState]] = None) -> Optional[MotorState]:
        """等到转速连续 quiet 秒小于 rpm_eps，返回最后一帧；超时返回 None。

        others 不为 None 时，把等待期间收到的非遥测行（$E 事件、固件中文日志）
        追加进去，用来判断"是不是被保护停了"。
        frames 不为 None 时，把等待期间收到的每一帧遥测都追加进去：
        调用方只拿到最后一帧，失败时要回到整段过程才能看出是怎么坏的。

        超时必须返回 None：上一版返回最后一帧，调用方写的"没停稳"分支成了死代码，
        电机一直没停稳时测试会拿一帧过期状态当结果（6.1 就是这样）。
        """
        t_end = time.time() + timeout
        calm_since = None
        last = None
        last_frame_t = None
        while time.time() < t_end:
            for text in self.poll_lines(0.05):
                st = parse_state(text)
                if st is None:
                    if others is not None:
                        others.append(text)
                    continue
                now_t = time.time()
                if last_frame_t is not None and now_t - last_frame_t > 0.25:
                    # 遥测断了一段：固件在 motor_start 里阻塞做标定，约 1.2s。
                    # 断档前后的「停稳」不能连着算 —— 否则标定前那几帧旧数据
                    # 会先把 calm_since 点着，标定完第一帧回来就直接返回，
                    # 拿到的位置还是发指令之前的。6.2 的 [0, 1, 0, 0, ...] 就是这么来的。
                    calm_since = None
                last_frame_t = now_t
                last = st
                if frames is not None:
                    frames.append(st)
                if abs(st.rpm) < rpm_eps:
                    calm_since = calm_since or time.time()
                    if time.time() - calm_since >= quiet:
                        return last
                else:
                    calm_since = None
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
