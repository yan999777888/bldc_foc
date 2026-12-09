#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
串口模拟器：不需要硬件，冒充固件跑一遍全部自动测试。

    python3 fake_motor.py            # 跑全部可自动化的步骤
    python3 fake_motor.py 5.2        # 只跑某一步

用途：上位机的自动判据写错（属性名写错、除零、死循环）在真机上是"点了没反应"，
很难定位；在这里跑一遍就能立刻暴露。

模拟器不是物理模型，只保证数值自洽到足以让判据通过：
电流一阶跟随、转速积分、位置按转速累加。
"""

import random
import sys
import time
import types

import motor_api
from debug_plan import AUTO_TESTS, HALL_FLO, PLAN

# 这两步天然需要人手（转轴 / 堵轴），模拟器里没有意义
SKIP_IN_SIM = {"t_hall_turn", "t_pos_runaway"}


class FakeSerial:
    """最小可用的 serial.Serial 替身。"""

    def __init__(self, port, baud, timeout=0.05):
        self.port = port
        self.baud = baud
        self.timeout = timeout
        self.is_open = True

        self.t = 0.0                    # 虚拟时间（秒）
        self._last_wall = time.time()
        self._buf = b""
        self._cmd = ""
        self._next_frame = 0.0

        self.mode = 0
        self.pos = 0
        self.pos_f = 0.0
        self.rpm = 0.0
        self.duty = 0.0
        self.ipeak = 0.0
        self.vbus = 24.1
        self.temp = 23.5
        self.ibus = 0.02
        self.rate = 20

        self.v_target = 0.0
        self.v_dir = 1
        self._pending_dir = 1
        self.q_target = 0.0
        self.q_dir = 1
        self.p_target = 0
        self.p_best = 1 << 30
        self.p_ok_t = 0.0

        self.kp = 0.04
        self.ki = 0.0006
        self.hall_i = 0
        self.stop_events = 0

        # 固定种子：噪声要可复现，否则同一份固件两次跑结果不一样没法定位
        self._rng = random.Random(20261204)

    # ---------------------------------------------------------- 串口接口
    def read(self, n):
        time.sleep(min(self.timeout, 0.02))
        # 用墙钟推进：测试里的 time.sleep() 也要让模型走起来，
        # 否则"等 4 秒再看稳态"在模型里根本没过去时间
        now = time.time()
        dt = now - self._last_wall
        self._last_wall = now
        self._advance(min(dt, 0.5))
        out = self._buf[:n]
        self._buf = self._buf[len(out):]
        return out

    def write(self, data):
        self._cmd += data.decode("ascii", errors="replace")
        while "\n" in self._cmd:
            line, self._cmd = self._cmd.split("\n", 1)
            self._exec(line.strip())
        return len(data)

    def reset_input_buffer(self):
        self._buf = b""

    def close(self):
        self.is_open = False

    # ---------------------------------------------------------- 模拟
    def _advance(self, dt):
        self.t += dt

        if self.mode == 2:                      # 速度环
            # 换向：固件要求先把转速压到 60rpm 以下才切方向，模拟器照做
            if self._pending_dir != self.v_dir:
                if abs(self.rpm) > 60.0:
                    self.rpm *= max(0.0, 1.0 - dt * 6.0)      # 短路制动
                    self.duty = 0.0
                    self.ipeak *= 0.9
                else:
                    self.v_dir = self._pending_dir
            else:
                self.rpm += (self.v_dir * self.v_target - self.rpm) * min(1.0, dt * 4.0)
                self.duty = min(0.45, 0.02 + abs(self.rpm) * 0.00055)
                self.ipeak = self.duty * 12.0
        elif self.mode == 4:                    # 力矩环
            self.ipeak += (self.q_target - self.ipeak) * min(1.0, dt * 12.0)
            self.rpm += self.q_dir * self.ipeak * 6.0 * dt
            if self.rpm > 900:
                self.rpm = 900
            self.duty = min(0.45, 0.02 + self.ipeak * 0.05)
        elif self.mode == 3:                    # 位置环
            perr = self.p_target - self.pos
            if abs(perr) <= 2:
                self.rpm = 0.0
                self.duty = 0.0
            else:
                self.rpm = 120.0 if perr > 0 else -120.0
                self.duty = 0.12
        elif self.mode == 1:                    # 开环
            self.rpm += (90.0 - self.rpm) * min(1.0, dt * 2.0)
            self.duty = 0.08
            self.ipeak = self.duty * 12.0
        else:                                   # 停机
            self.rpm *= 0.85
            if abs(self.rpm) < 0.5:
                self.rpm = 0.0

        # 位置必须用浮点累加再取整，否则低速时每步不足 1 个 count，
        # 四舍五入后永远是 0，位置根本不走（模拟器第一版就栽在这）
        self.pos_f += self.rpm / 60.0 * 24.0 * dt
        self.pos = int(round(self.pos_f))
        if self.mode != 4:
            self.ipeak *= 0.9
        self.ibus = abs(self.ipeak * self.duty * 0.9) + 0.02
        self.vbus = 24.1
        self.temp = 23.5
        # 霍尔跟着位置走：转子不动，霍尔就不该变
        self.hall_i = self.pos % 6

        if self.mode == 3:
            if abs(perr) < self.p_best:
                self.p_best = abs(perr)
                self.p_ok_t = self.t
            elif self.t - self.p_ok_t > 3.0:
                self._stop("位置无进展")

        if self.t >= self._next_frame:
            self._next_frame = self.t + 1.0 / max(1, self.rate)
            self._emit_frame()

    def _emit_frame(self):
        hall = [4, 6, 2, 3, 1, 5][self.hall_i % 6]     # 100,110,010,011,001,101
        cur = self.ipeak

        # 悬空相必须和固件 STEP_TBL/HALL2STEP 一致（debug_plan.HALL_FLO）。
        # 以前这里写死了一张 pat 表，和固件换相表对不上（6 个状态里 5 个
        # 悬空相是错的），于是离线自检的 3.2 永远过不了、真机却可能是好的，
        # 两边都失去意义。现在直接从 HALL_FLO 推。
        flo = HALL_FLO[hall]
        sign = 1.0 if (self.hall_i % 2 == 0) else -1.0
        vals = {}
        cond = [p for p in "ABC" if p != flo]
        vals[cond[0]] = sign * cur
        vals[cond[1]] = -sign * cur
        vals[flo] = 0.0
        ia, ib, ic = vals["A"], vals["B"], vals["C"]

        # 固件现在发的是 8 点滑动平均后的相电流，噪声 sigma 已被压到 1/sqrt(8)。
        # 实测本板 5V/V 档原始 sigma≈5.0A -> 滤波后≈1.77A；20V/V 档按 1/4 估 -> 1.25A -> 0.44A。
        # 模拟器必须带这个噪声：判据是"按噪声定阈值"，理想值下永远测不出问题，
        # 一上真板就被噪声打脸。
        sig = 1.25 / (8.0 ** 0.5)      # 20V/V 档按 5V/V 实测 5.0A 的 1/4 估，待实测校准
        ia += self._rng.gauss(0.0, sig)
        ib += self._rng.gauss(0.0, sig)
        ic += self._rng.gauss(0.0, sig)
        # rpm 发的是大小不带符号，和固件的 Hall_GetSpeedRpm() 一致；
        # 方向只能从位置计数的增减看出来。
        self._buf += (f"$T,{int(self.t * 1000)},{self.mode},{self.pos},"
                      f"{int(abs(self.rpm) * 10)},{int(ia * 1000)},{int(ib * 1000)},"
                      f"{int(ic * 1000)},{int(self.ibus * 1000)},{int(self.vbus * 100)},"
                      f"{int(self.temp * 10)},{int(self.duty * 1000)},0,{hall}\n"
                      ).encode("ascii")

    def _stop(self, why):
        self.mode = 0
        self.duty = 0.0
        self.stop_events += 1
        self._buf += f"$E,9,stop\n".encode("ascii")
        self._buf += f"[停机] 原因: {why}\n".encode("gb2312", errors="replace")

    def _exec(self, line):
        if not line:
            return
        c = line[0].upper()
        arg = line[1:]
        try:
            v = int(float(arg)) if arg else 0
        except ValueError:
            v = 0

        if c == "S":
            self._stop("串口停机")
        elif c == "Z":
            self.mode = 0
            self.pos = 0
            self.pos_f = 0.0
            self.p_target = 0
            self.rpm = 0.0
            self._buf += b"$E,0,zeroed\n"
        elif c == "Q":
            self.q_target = abs(v) / 1000.0
            self.q_dir = 1 if v >= 0 else -1
            self.mode = 4
        elif c == "V":
            if v == 0:                          # V0 = 停机（固件行为）
                self._stop("速度目标 0")
            else:
                self.v_target = float(abs(v))
                self._pending_dir = 1 if v > 0 else -1
                self.mode = 2
        elif c == "P":
            self.p_target = v
            self.p_best = 1 << 30
            self.p_ok_t = self.t
            self.mode = 3
        elif c == "R":
            self.p_target = self.pos + v * 24
            self.p_best = 1 << 30
            self.p_ok_t = self.t
            self.mode = 3
        elif c == "M":
            self.mode = max(0, min(4, v))
        elif c == "F":
            self.rate = max(1, min(50, v))
        elif c == "A":
            self.kp = v / 1000.0
        elif c == "B":
            self.ki = v / 1000000.0
        elif c == "D":
            # 固件行为：read_currents_now() 在 EN=0 时直接返回 0，
            # 所以"电流有效"其实就是 DRV_IsEnabled()，停机态必然是 0。
            en = 1 if self.mode != 0 else 0
            self._buf += (f"[诊断] 电流有效={en}  I={int(self.ipeak * 1000 * en)}/0/0 mA  "
                          f"峰值={int(self.ipeak * 1000 * en)}mA\n"
                          f"[诊断] 原始码 IA=2048 IB=2048 IC=2048 VREF=1512 | "
                          f"CBUS=0 VBUS=1043 NTC=1871 | step=0\n").encode("gb2312",
                                                                         errors="replace")
        elif c == "E":
            # 只使能不开栅极：连打 20 组原始码。栅极全关，电机不会有电流。
            # 噪声水平照抄 2026-12-04 实测：零点 1.631/1.650/1.639V，
            # 单相 σ≈50 计数、峰峰值≈150 计数（5V/V 档约 4A σ，20V/V 档约 1A σ）。
            # 模拟器必须带噪声 —— 否则判据"按噪声定阈值"在离线环境里永远测不出来。
            self.mode = 0
            self.duty = 0.0
            self._buf += "[使能诊断] 开始：EN 拉高，栅极保持全关，电机不会有任何电流\n".encode(
                "gb2312", errors="replace")
            self._buf += "[使能诊断] 使能前 nFAULT=高(正常)\n".encode(
                "gb2312", errors="replace")
            base = {"IA": 2052, "IB": 2076, "IC": 2063}
            for k in range(20):
                row = {n: int(round(base[n] + self._rng.gauss(0, 50))) for n in base}
                self._buf += (
                    f"[使能诊断] t={(k + 1) * 50:4d}ms nFAULT=高 EN=1 | "
                    f"IA={row['IA']:4d} IB={row['IB']:4d} IC={row['IC']:4d} "
                    f"VREF={int(round(1516 + self._rng.gauss(0, 3)))} | "
                    f"CBUS={max(0, int(round(self._rng.gauss(5, 12)))):4d} "
                    f"VBUS={int(round(1112 + self._rng.gauss(0, 37)))} "
                    f"NTC={int(round(2238 + self._rng.gauss(0, 52)))}\n"
                ).encode("gb2312", errors="replace")
            self._buf += "[使能诊断] 结束，EN 已拉低。判读：\n".encode(
                "gb2312", errors="replace")
        elif c == "I":
            self._buf += b"$I,1.5,3267,4,Dec  1 2026,23:30:00\n"
        elif c == "?":
            self._emit_frame()


class FakeSerialModule(types.SimpleNamespace):
    def __init__(self):
        super().__init__()
        self.Serial = FakeSerial


def install():
    motor_api.serial = FakeSerialModule()


def main(argv):
    install()
    only = argv[1] if len(argv) > 1 else None

    steps = [s for s in PLAN if s.auto and s.auto not in SKIP_IN_SIM]
    if only:
        steps = [s for s in steps if s.sid == only]
        if not steps:
            print(f"没有可自动化的步骤 {only}")
            return 1

    print("=== 模拟器跑自动测试 ===")
    print(f"共 {len(steps)} 步（跳过需要人手的 {sorted(SKIP_IN_SIM)}）\n")

    m = motor_api.MotorController("FAKE")
    m.open()

    bad = 0
    for s in steps:
        t0 = time.time()
        try:
            ok, detail = AUTO_TESTS[s.auto](m)
        except Exception as exc:            # noqa: BLE001
            ok, detail = None, f"异常：{type(exc).__name__}: {exc}"
        dt = time.time() - t0
        flag = "✔" if ok is True else ("✘" if ok is False else "⚠")
        if ok is not True:
            bad += 1
        print(f"{flag} {s.sid} {s.title}  ({dt:.1f}s)")
        print(f"    {detail}")

    m.close()
    print()
    print(f"结果：{len(steps) - bad}/{len(steps)} 通过")
    return 0 if bad == 0 else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
