#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""霍尔插值器离线验证。

复现 bsp_hall.c 里 Hall_GetEst() 的算法，喂给一个"已知真实扇区宽度"的
理想电机模型，看电角度误差能压到多少度。

三个场景：
  1) 稳态正转 —— 等宽插值 vs 扇区标定
  2) 稳态反转 —— 验证 elec_deg 的反转分支（起点用 start[st+1]）
  3) 标定收敛过程 —— 需要几个电周期

用法：
    python hall_est_sim.py
"""

from __future__ import annotations

import math
from typing import List, Tuple

# 本机实测：450 rpm 稳态六段间隔（us），来自 4.2b 的 dt 字段
DT_MEAS_US = [4500, 6800, 4950, 5000, 6600, 5250]
POLE_PAIRS = 4
SAMPLE_US = 500.0          # 2 kHz 采样，比固件 1kHz 更密，暴露细节


def normalize(dt_us: List[int]) -> List[float]:
    s = float(sum(dt_us))
    return [6.0 * d / s for d in dt_us]


W_TRUE = normalize(DT_MEAS_US)
START_TRUE = []
_acc = 0.0
for _w in W_TRUE:
    START_TRUE.append(_acc)
    _acc += 60.0 * _w


class Estimator:
    """照抄固件 Hall_GetEst 的状态机（单位：us / 度）。"""

    def __init__(self) -> None:
        self.dt_ring: List[float] = []
        self.dt_sum = 0.0
        self.dt_sum_prev = 0.0
        self.dt_fill = 0
        self.w = [1.0] * 6
        self.start = [60.0 * k for k in range(6)]
        self.cal = False
        self.sec_avg = [0.0] * 6
        self.sec_last = [0.0] * 6
        self.sec_n = [0] * 6
        self.last_edge = 0.0
        self.step = 0
        self.dir = 1
        self.cal_edges = -1

    def on_edge(self, t: float, new_step: int, direction: int) -> None:
        dt = t - self.last_edge
        if dt <= 0:
            dt = 1.0
        old = self.step
        self.step = new_step
        self.dir = direction
        self.last_edge = t

        # 扇区标定：同一步前后比判稳态（与固件 sector_cal_push 一致）
        if self.sec_last[old] > 0:
            r = dt / self.sec_last[old]
            if 0.85 <= r <= 1.18:
                if self.sec_n[old] == 0:
                    self.sec_avg[old] = dt
                    self.sec_n[old] = 1
                else:
                    self.sec_n[old] += 1
                    self.sec_avg[old] += (dt - self.sec_avg[old]) / 8.0
        self.sec_last[old] = dt

        # 6 边沿窗口
        sum_before = self.dt_sum
        fill_before = self.dt_fill
        if self.dt_fill < 6:
            self.dt_ring.append(dt)
            self.dt_sum += dt
            self.dt_fill += 1
        else:
            self.dt_sum += dt - self.dt_ring[0]
            self.dt_ring.pop(0)
            self.dt_ring.append(dt)
        if fill_before >= 6:
            self.dt_sum_prev = sum_before

        if all(n >= 6 for n in self.sec_n):
            s = sum(self.sec_avg)
            acc = 0.0
            for k in range(6):
                self.w[k] = 6.0 * self.sec_avg[k] / s
                self.start[k] = acc
                acc += 60.0 * self.w[k]
            if not self.cal:
                self.cal = True
                self.cal_edges = sum(self.sec_n)

    def estimate(self, t: float, use_accel: bool = False) -> Tuple[float, bool]:
        since = t - self.last_edge
        st = self.step

        if self.dt_fill < 6 or self.dt_sum <= 0:
            return self.start[st], False

        pred = self.dt_sum / 6.0 * self.w[st]
        if pred < 1.0:
            return self.start[st], False

        a = 0.0
        if use_accel and self.dt_sum_prev > 0:
            a = (self.dt_sum - self.dt_sum_prev) / (self.dt_sum ** 2)
            a = max(-2e-5, min(2e-5, a))
        pred_eff = max(1.0, pred * (1.0 + a * since))

        if since > pred_eff * 1.6:
            return self.start[st], False

        frac = min(1.0, since / pred_eff)
        if self.dir > 0:
            elec = self.start[st] + frac * 60.0 * self.w[st]
        else:
            elec = self.start[(st + 1) % 6] - frac * 60.0 * self.w[st]
        return elec % 360.0, True


def gen_edges(rpm: float, n_cycles: int, direction: int
              ) -> Tuple[List[float], List[int]]:
    """生成 n_cycles 个电周期的边沿时刻与 step（匀速）。"""
    omega = rpm / 60.0 * POLE_PAIRS * 360.0 / 1e6      # 度/us
    step = 0 if direction > 0 else 5
    t = 0.0
    edges = [0.0]
    steps = [step]
    for _ in range(n_cycles * 6):
        k = step
        dur = 60.0 * W_TRUE[k] / omega
        t += dur
        step = (step + direction) % 6
        edges.append(t)
        steps.append(step)
    return edges, steps


def true_elec(t: float, edges: List[float], steps: List[int],
              omega: float, direction: int) -> float:
    """模型真实电角度。"""
    k = 0
    for i, e in enumerate(edges):
        if e <= t:
            k = i
        else:
            break
    step = steps[k]
    dt = t - edges[k]
    if direction > 0:
        # 进入 step 时在 START_TRUE[step]，角度递增
        return (START_TRUE[step] + dt * omega) % 360.0
    else:
        # 反转：进入 step 时在 START_TRUE[(step+1)%6]，角度递减
        return (START_TRUE[(step + 1) % 6] - dt * omega) % 360.0


def run(rpm: float, n_cycles: int, direction: int, flat: bool = False
        ) -> Tuple[List[float], List[float], int]:
    """返回 (标定后的误差列表, 标定前的误差列表, 标定所需边沿数)。"""
    omega = rpm / 60.0 * POLE_PAIRS * 360.0 / 1e6
    edges, steps = gen_edges(rpm, n_cycles, direction)
    est = Estimator()

    err_after: List[float] = []
    err_before: List[float] = []
    ei = 1
    t = 0.0

    while t <= edges[-1]:
        while ei < len(edges) and edges[ei] <= t:
            est.on_edge(edges[ei], steps[ei], direction)
            ei += 1
        if flat:
            est.w = [1.0] * 6
            est.start = [60.0 * k for k in range(6)]
        ang, ok = est.estimate(t)
        if ok:
            tr = true_elec(t, edges, steps, omega, direction)
            d = (ang - tr + 180.0) % 360.0 - 180.0
            (err_after if est.cal else err_before).append(d)
        t += SAMPLE_US

    return err_after, err_before, est.cal_edges


def stat(e: List[float]) -> Tuple[float, float]:
    if not e:
        return 0.0, 0.0
    a = [abs(x) for x in e]
    return max(a), math.sqrt(sum(x * x for x in a) / len(a))


def main() -> None:
    print("真实扇区宽度（由 450 rpm 实测 dt 归一化）:")
    for k in range(6):
        print(f"  step {k}: w={W_TRUE[k]:.3f}  实际 {60 * W_TRUE[k]:5.1f} 度  "
              f"起点 {START_TRUE[k]:5.1f} 度")
    print(f"  max/min = {max(W_TRUE) / min(W_TRUE):.3f}")
    print()

    print("=" * 66)
    print("场景 1：稳态正转 300 rpm，10 个电周期（500 ms）")
    print("=" * 66)

    e_flat, _, _ = run(300.0, 10, +1, flat=True)
    mx, rms = stat(e_flat)
    print(f"  等宽 60 度（改造前） : 最大 {mx:5.1f} 度   RMS {rms:5.1f} 度")

    e_ok, e_pre, cal_n = run(300.0, 10, +1)
    mx, rms = stat(e_ok)
    print(f"  扇区标定（改造后）   : 最大 {mx:5.1f} 度   RMS {rms:5.1f} 度")
    mx, rms = stat(e_pre)
    print(f"  （标定完成前的帧）   : 最大 {mx:5.1f} 度   RMS {rms:5.1f} 度")
    print(f"  标定所需：{cal_n} 个边沿 = {cal_n / 6.0:.1f} 个电周期")
    print()

    print("=" * 66)
    print("场景 2：稳态反转 300 rpm（验证 elec_deg 的反转分支）")
    print("=" * 66)
    e_rev, _, _ = run(300.0, 10, -1)
    mx, rms = stat(e_rev)
    print(f"  反转，扇区标定       : 最大 {mx:5.1f} 度   RMS {rms:5.1f} 度")
    print(f"  有效帧 {len(e_rev)} 个（应为正转同量级；若方向分支写错会是几十度）")
    print()

    print("=" * 66)
    print("场景 3：不同转速下的标定后精度")
    print("=" * 66)
    print(f"  {'rpm':>6} {'最大误差':>10} {'RMS':>8}")
    for rpm in (100, 200, 300, 600, 1000, 2000):
        e, _, _ = run(float(rpm), 10, +1)
        mx, rms = stat(e)
        print(f"  {rpm:>6} {mx:>9.2f}度 {rms:>7.2f}度")
    print()

    print("=" * 66)
    print("结论：等宽插值的误差完全来自扇区起点角的累积偏差")
    print("      err(step=k) = k*60 - START_TRUE[k]，最大 "
          f"{max(abs(60 * k - START_TRUE[k]) for k in range(6)):.1f} 度")
    print("      标定后起点角用实测累积值，误差降到 0（理想匀速模型下）")
    print("=" * 66)


if __name__ == "__main__":
    main()
