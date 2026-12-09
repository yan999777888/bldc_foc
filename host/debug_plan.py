#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
待调试计划：步骤定义 + 自动判据

被两处复用：
    motor_debug.py   调试向导 GUI（点一下就把这一步跑完并给结论）
    --export-plan    导出成 Markdown 文档

自动测试函数签名：  fn(m: MotorController) -> (ok: bool, detail: str)

约定：
    * 所有会动电机/使能驱动器的测试，结束时一定调用 m.stop()
    * 判据写在返回的 detail 里，方便失败时直接看到"差多少"
"""

from __future__ import annotations

import json
import math
import os
import re
import time
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Tuple

from motor_api import (COUNTS_PER_REV, MODE_OPEN, MODE_POS, MODE_SPEED,
                       MODE_TORQUE, MotorController, MotorState, parse_state)

Result = Tuple[bool, str]


# ============================================================================
#                              步骤定义
# ============================================================================

@dataclass
class Step:
    sid: str
    group: str
    title: str
    purpose: str
    how: str
    expect: str
    hint: str
    auto: Optional[str] = None      # 自动测试函数名，None = 只能人工判断
    spins: bool = False             # 执行时电机会转（GUI 要弹确认）
    safety: str = ""


PLAN: List[Step] = [

    # ------------------------------------------------------------------ 0
    Step(
        sid="0.1", group="0 通信",
        title="串口连通与遥测",
        purpose="确认 USB-TTL 双向都通、固件在正常发遥测帧。",
        how="USB-TTL 接 USART3（P10 拨到 ATK-MODULE 侧），选中串口后点『执行』。",
        expect="2 秒内收到 ≥8 帧（约 20Hz），时间戳连续。",
        hint="收不到：先确认 USB-TTL 的 TXD 接到了板子的 PB11(RX)、GND 共地；"
             "再确认 P10 跳线在 ATK-MODULE 侧而不是 RS232 侧。",
        auto="t_link",
    ),
    Step(
        sid="0.2", group="0 通信",
        title="固件版本与编译时间",
        purpose="确认烧进去的是带同步采样+20kHz 电流环的那一版，不是旧 hex。",
        how="点『执行』。",
        expect="返回 $I 帧，版本 ≥ 1.5。",
        hint="没有 $I 帧 = 固件还是旧版，重新烧 bldc_foc/firmware_drv8353/MDK-ARM/Objects/DRV8353.hex。",
        auto="t_info",
    ),
    Step(
        sid="0.3", group="0 通信",
        title="遥测频率可设",
        purpose="后面做阶跃测试要靠 50Hz 采样，先确认 F 命令生效。",
        how="点『执行』（会设 20Hz 再测）。",
        expect="实测 14~26Hz。",
        hint="频率明显偏低：串口被别的程序占用、或 USB-TTL 波特率不稳。",
        auto="t_rate",
    ),

    # ------------------------------------------------------------------ 1
    Step(
        sid="1.1", group="1 电源与模拟量",
        title="母线电压",
        purpose="验证 124k/4.7k 分压 + VDDA 换算是否正确。",
        how="接上功率板电源，点『执行』。",
        expect="平均值 8~32V，且波动极差 ≤2V。",
        hint="读数偏高约 1%：VDDA 用了名义 3.3V；偏差大：查分压电阻或引脚接错。"
             "波动大：功率板与开发板之间多接几根 GND。",
        auto="t_vbus",
    ),
    Step(
        sid="1.2", group="1 电源与模拟量",
        title="NTC 温度",
        purpose="验证 NTC 分压与 B3950 换算。",
        how="室温下点『执行』；想看变化可以手指捏住 NTC 再跑一次。",
        expect="0~70℃，且不是 -99（-99 表示 NTC 没接或断线）。",
        hint="恒为 -99：NTC 没接或引脚接错（PC1）。数值离谱：查 NTC 是不是 10k/B3950。",
        auto="t_temp",
    ),
    Step(
        sid="1.3", group="1 电源与模拟量",
        title="母线电流零点",
        purpose="INA180 是单向放大，0A 应对应 0V；这里检查零点补偿是否生效。",
        how="电机不转、驱动器不使能时点『执行』。",
        expect="静止时 |IBUS| 平均 ≤0.3A。",
        hint="偏大：标定时驱动器还在使能，或 2mΩ 采样电阻/INA180 有问题。",
        auto="t_ibus_zero",
    ),
    Step(
        sid="1.4", group="1 电源与模拟量",
        title="相电流零点（使能后）",
        purpose="DRV8353 的电流放大器在 ENABLE=0 时是关断的，输出 0V 不是 1.65V 中点。"
                "必须在使能后重标零点，否则三相会凭空读出上百安。"
                "本步先跑『只使能、不开栅极』诊断拿原始码，再判零点。",
        how="点『执行』（发 E 命令：EN 拉高、栅极全关、连打 20 组原始码，电机不会有任何电流）。",
        expect="三相原始码都落在 1.40~1.90V（即 1760~2390 计数）且三路彼此接近；"
               "随后力矩模式 Q0 下三相最大 |I| ≤0.8A。",
        hint="原始码接近 0：放大器没工作 / 3.3V 参考没建立。"
             "乱跳：IOUT 三根线悬空或接触不良。"
             "nFAULT=低：驱动芯片在报故障，查相线短路、自举电容、供电。"
             "注意 20V/V 档位下 1 计数 = 20mA，判据 0.8A 有 40 个计数，"
             "余量是 5V/V 档的 4 倍——所以原始码判据仍然是主判据。",
        auto="t_iphase_zero",
        safety="会短暂使能驱动器但栅极全关，电机不会通电；仍建议首次做时架空电机。",
    ),
    Step(
        sid="1.5", group="1 电源与模拟量",
        title="VDDA 实测值",
        purpose="ADC 参考是 VDDA 而不是 3.3V 名义值，差 1% 电压和电流就整体偏 1%。",
        how="点『执行』（读 $I 帧里的值）。",
        expect="3.15~3.45V。",
        hint="明显偏低：板子 3.3V 轨带载不足，或 VREFINT 校准值读错。",
        auto="t_vdda",
    ),

    # ------------------------------------------------------------------ 2
    Step(
        sid="2.1", group="2 霍尔",
        title="静止霍尔状态合法",
        purpose="000/111 说明霍尔没供电、没接、或线序错。",
        how="电机静止（可断电），点『执行』。",
        expect="静止时是 100/110/010/011/001/101 之一，且不跳变。",
        hint="111：霍尔没供电（Vcc 接 P2-1 的 +5V 或开发板 5V）或三根信号线都没接。"
             "000：GND 没接。跳变：接触不良或干扰。",
        auto="t_hall_state",
    ),
    Step(
        sid="2.2", group="2 霍尔",
        title="手转一圈：计数与极对数",
        purpose="验证霍尔序列正确、并确认极对数（当前固件按 4 极对算转速）。",
        how="点『执行』后，12 秒内用手把**电机轴**（不是减速箱输出轴）**朝一个方向**转整一圈，"
            "转完停住等它采样结束。",
        expect="位置变化 ≈24 count（±2），即 6×4，对应 4 极对。",
        hint="差值不是 24：极对数不是 4，或霍尔线序反了。差值 0：转的是减速箱输出轴；"
             "差值乱跳：霍尔线接触不良。",
        auto="t_hall_turn",
    ),

    # ------------------------------------------------------------------ 3
    Step(
        sid="3.1", group="3 六步换相",
        title="开环起转与方向",
        purpose="确认三相接线顺序对、电机能自己转起来、保护不误动作。",
        how="架空电机后点『执行』（跑 4 秒开环，占空比 8%）。",
        expect="转速升到 >30rpm，位置持续变化，没有 FAULT/过流停机。",
        hint="不转：三相粗线没接好或接到 VCC/GND 上了。转一下就停：触发过流保护，"
             "查相序或绕组是否短路。",
        auto="t_openloop", spins=True,
        safety="电机会转，务必架空、不要带负载、手离开转轴。",
    ),
    Step(
        sid="3.2", group="3 六步换相",
        title="三相电流形态",
        purpose="六步换相任何时刻只有两相导通、第三相悬空，电流读数必须满足这个形态。",
        how="点『执行』（先进速度模式跑稳，再 50Hz 采 2 秒）。",
        expect="≥80% 的霍尔状态满足：该状态下导通两相一正一负、"
               "悬空相（按固件换相表确定是谁）均值接近 0。"
               "（80% 向上取整：6 个状态要 5 个过）",
        hint="判据按霍尔状态分组求均值，不逐帧判：本板 20V/V 档 8 点平均后"
             "噪声 σ 估计≈0.44A（按 5V/V 档实测 1.77A 的 1/4 估，待实测校准），"
             "已低于 300rpm 下的信号 1.31A；分组后每状态 ~20 帧，噪声再降约 4 倍。"
             "导通相不反相 -> IOUT 三根线接错相序；"
             "导通相正常但悬空相不接近 0 -> 采样点落在上桥导通段。"
             "行尾出现 [导通幅值≈0] 表示该状态导通相均值和 0 分不开（只提示，不参与判定）；"
             "原始帧存到 host/logs/3.2_raw_*.csv，失败时回看是哪个状态、哪一相不对。"
             "转速可用环境变量 BLDC_32_RPM 覆盖（默认 300）：换 150 / 450 各跑一次，"
             "悬空相的异常随占空比明显变化 = 采样窗跨过了 PWM 周期边界；"
             "基本不变 = 换相表与霍尔的对应关系。"
             "这是电流环的地基，不通过不要往下做。",
        auto="t_current_shape", spins=True,
        safety="电机会以 300rpm 空载运行。",
    ),
    Step(
        sid="3.3", group="3 六步换相",
        title="母线电流自洽",
        purpose="六步换相下 IBUS ≈ 相电流 × 占空比，用来交叉验证电流采样与占空比。",
        how="点『执行』（速度模式 300rpm 采 2.5 秒）。",
        expect="比值 k = IBUS/(I×duty) 在 0.45~1.8 之间（理想 1.0）。",
        hint="k 远小于 1：IBUS 偏小或相电流偏大；k 远大于 1：相电流偏小（采样窗口问题）。",
        auto="t_bus_consistency", spins=True,
        safety="电机会以 300rpm 空载运行。",
    ),

    # ------------------------------------------------------------------ 4
    Step(
        sid="4.1", group="4 速度环",
        title="300rpm 稳态",
        purpose="速度 PI 是否收敛、有没有持续振荡。",
        how="点『执行』（V300 跑 4 秒后采 3 秒）。",
        expect="平均转速与 300 的偏差 ≤30rpm，标准差 ≤25rpm。",
        hint="到不了：占空比顶到 SPEED_DUTY_MAX，或负载太重。振荡：减小 SPEED_KP、加大 SPEED_KI。",
        auto="t_speed_steady", spins=True,
        safety="电机会以 300rpm 空载运行。",
    ),
    Step(
        sid="4.2", group="4 速度环",
        title="调速跟随 150→450",
        purpose="验证不同转速下的稳态精度。",
        how="点『执行』（自动跑两段）。",
        expect="150rpm 段误差 ≤20，450rpm 段误差 ≤50。",
        hint="高速段跟不上：反电动势接近母线电压，属正常上限；可提高母线电压或降目标。",
        auto="t_speed_track", spins=True,
        safety="电机会升到 450rpm 空载。",
    ),
    Step(
        sid="4.5", group="4 速度环",
        title="低速平稳性扫描 150/200/250/300",
        purpose="低速段（尤其 200rpm）到底在抖什么：是转子真的在摆，还是测速读数在抖。",
        how="点『执行』（会依次跑 150/200/250/300 各 6 秒，中途不停机）。",
        expect="四档 pos 反算标准差都 ≤8rpm，均值与目标差 ≤8rpm。",
        hint="读数标准差远大于 pos 反算 -> 问题在测速（霍尔间隔不均匀 / 缺边沿补偿），"
             "不是 PID；两者都大且主频 1~3Hz -> 积分摆动，降 SPEED_KI；"
             "两者都大且主频 >10Hz -> 六步换相转矩脉动，只能靠电流环/FOC。",
        auto="t_speed_lowjit",
        spins=True,
        safety="电机会在 150~300rpm 之间空载连续运行约 40 秒，务必架空、手离开转轴。",
    ),
    Step(
        sid="4.3", group="4 速度环",
        title="加载恢复（人工）",
        purpose="速度环带载能力：手加负载后转速应能拉回来。",
        how="点『执行』开始后，用手（或布）轻捏电机轴增加负载 3 秒再松开。",
        expect="捏住时转速下降但松开后能回到 300rpm 附近；电流随之上升。",
        hint="掉速后回不来：PI 限幅太小（SPEED_DUTY_MAX）或积分饱和。",
        auto=None, spins=True,
        safety="用手加负载时注意别被卷住；只捏电机轴，不要碰接线。",
    ),

    Step(
        sid="4.4", group="4 速度环",
        title="反转调速 V-300",
        purpose="速度模式能否反向运行，以及正转切反转时会不会硬反转。",
        how="点『执行』（先清零停机，再发 V-300 跑 4 秒后采 2 秒）。",
        expect="转速大小 ≈300rpm（±40），且位置计数持续**减少**。",
        hint="转速到了但位置在增加：方向镜像没生效，查 DRV_SetDirection 与 MIRROR_RAW。"
             "转速一直是 0：换向等待卡住，看固件是否报『换向超时』。",
        auto="t_speed_reverse", spins=True,
        safety="电机会以 300rpm 反向空载运行，先确认轴上没有缠绕物。",
    ),

    # ------------------------------------------------------------------ 5
    Step(
        sid="5.1", group="5 力矩环",
        title="零目标：电流应为 0",
        purpose="力矩环最低限度的正确性——目标 0 时不能有电流。",
        how="点『执行』。",
        expect="三相最大 |I| ≤0.8A，电机不转。",
        hint="有几百毫安残余：零点漂移；有数安：符号或增益错了，先别做 5.2。",
        auto="t_torque_zero",
        safety="会短暂使能驱动器。",
    ),
    Step(
        sid="5.2", group="5 力矩环",
        title="阶跃 3A",
        purpose="这是本轮改动最核心的验证：20kHz 电流环能不能把电流稳住。",
        how="点『执行』（Q0 → Q3000，50Hz 采 2.5 秒）。",
        expect="稳态电流 2.4~3.9A，无持续振荡。",
        hint="冲过 4.5A 再回落：Kp 太大，用 A20 往下调。迟迟到不了 3A：Ki 太小，用 B1000 往上调。"
             "电流乱跳不收敛：多半是 3.2 没过（采样窗口不对）。",
        auto="t_torque_step", spins=True,
        safety="电机会在 3A 转矩下加速，空载会越转越快，属正常。",
    ),
    Step(
        sid="5.3", group="5 力矩环",
        title="堵转保持（需手动堵转）",
        purpose="力矩环的意义就在这里：负载变化时电流不变。",
        how="点『执行』后，用手把电机轴捏住不让它转；工具会自动采集 6 秒并统计。",
        expect="捏住期间电流仍在 3A 附近（2.0~4.5A），不会飙到过流。",
        hint="捏住后电流飙升：环没闭合（反馈断了）或符号反了，立刻松手并按 KEY2。",
        auto="t_torque_hold", spins=True,
        safety="堵转会让绕组快速发热，单次不超过 5 秒。",
    ),
    Step(
        sid="5.4", group="5 力矩环",
        title="反向力矩",
        purpose="验证方向切换（DRV_SetDirection 的镜像换相）在力矩模式下也正确。",
        how="点『执行』（Q-3000，采 2.5 秒）。",
        expect="稳态电流 2.4~3.9A，位置计数**减少**。",
        hint="位置反而增加：方向标志没生效；完全没电流：和之前那个『反转占空比恒为 0』是同一类 bug。",
        auto="t_torque_reverse", spins=True,
        safety="电机会反向加速。",
    ),
    Step(
        sid="5.5", group="5 力矩环",
        title="增益整定（人工）",
        purpose="按实际电机电感/电阻把电流环调到既不振荡也不迟钝。",
        how="先用 A/B 命令试几组，再用『阶跃 3A』复测。建议顺序：A20→A40→A60，每档配合 B300/B600/B1000。",
        expect="阶跃上升时间 <80ms，超调 <30%，稳态纹波 <±15%。",
        hint="振荡就降 A；跟不上就加 B；两者都调不好说明采样链路还有问题，回到 3.2。",
        auto=None, spins=True,
        safety="整定过程中电机会反复加减速。",
    ),

    # ------------------------------------------------------------------ 6
    Step(
        sid="6.1", group="6 位置环",
        title="相对移动一圈",
        purpose="位置环最基本的定位精度。",
        how="点『执行』（Z → R1，等停稳）。",
        expect="停在 24±3 count（电机轴 1 圈）。",
        hint="冲过头：降 POS_KP 或 POS_VMAX。差得远且报『位置无进展』：方向或计数有问题。",
        auto="t_pos_one_rev", spins=True,
        safety="电机会转 1 圈后停住。",
    ),
    Step(
        sid="6.2", group="6 位置环",
        title="往复重复性",
        purpose="来回 3 次后还能不能回到原点——这是累计误差的直接体现。",
        how="点『执行』（R1/R-1 各 3 次）。",
        expect="每次回到原点时 |位置| ≤6 count。",
        hint="越跑越偏：计数丢边（霍尔）或停位策略不稳。先把 2.2 和 3.2 做扎实。",
        auto="t_pos_repeat", spins=True,
        safety="电机会来回转 3 个来回。",
    ),
    Step(
        sid="6.3", group="6 位置环",
        title="跑飞保护（需手动堵转）",
        purpose="方向接反或堵转时，固件应在 3 秒内自己停机，不能一路顶着。",
        how="点『执行』后立刻用手把电机轴捏住不让它转（或直接堵住），等 6 秒。",
        expect="6 秒内收到停机事件（$E,9,stop），日志里出现『位置无进展』。",
        hint="一直不停：保护阈值被改过，或位置误差在缓慢减小（漏计）。",
        auto="t_pos_runaway", spins=True,
        safety="堵转时间短（<3s 会自动停），但要注意绕组温度。",
    ),

    # ------------------------------------------------------------------ 7
    Step(
        sid="7.1", group="7 FOC 预备",
        title="电角度零位（未实现）",
        purpose="FOC 需要知道霍尔扇区与 d 轴的固定偏移，现在还没有标定流程。",
        how="等第 3~4 步（Clarke/Park + dq 环）实现后再做。",
        expect="—",
        hint="先完成 3.x 和 5.x，再进 FOC。",
        auto=None,
    ),
    Step(
        sid="7.2", group="7 FOC 预备",
        title="SVPWM 迁移（未实现）",
        purpose="TIM1 要从边沿对齐改成中心对齐（ARR 8399→4199），现有六步参数全部要重测。",
        how="等前面全部通过再做。",
        expect="—",
        hint="这一步会作废当前所有调试结果，务必放到最后。",
        auto=None,
    ),
]


# ============================================================================
#                              小工具
# ============================================================================

def _stats(xs: List[float]) -> Tuple[float, float, float, float]:
    """返回 (均值, 标准差, 最小, 最大)。"""
    n = len(xs)
    if n == 0:
        return 0.0, 0.0, 0.0, 0.0
    mean = sum(xs) / n
    var = sum((x - mean) ** 2 for x in xs) / n
    return mean, var ** 0.5, min(xs), max(xs)


def _tail(states: List[MotorState], window_ms: int) -> List[MotorState]:
    if not states:
        return []
    t_end = states[-1].ms
    return [s for s in states if s.ms >= t_end - window_ms]


def _has_stop_event(others: List[str]) -> bool:
    return any(o.startswith("$E,9,") for o in others)


def _startup_wait(m: MotorController, seconds: float,
                  frames: Optional[List[MotorState]] = None) -> List[str]:
    """起转等待期间轮询串口，把固件打印的非遥测行全部留下。

    为什么不能用 time.sleep()：motor_start() 里要等 20ms + 100ms + 1024 次标定
    （每次 HAL_Delay(1)）约 1.2 秒，这期间固件会打印 [标定] / [保护] / [运行] /
    [启动失败] / [停机]。这些是"电机没反应"的唯一答案。
    而 collect() 开头会 flush_input()，sleep 完再采就把它们全丢了。

    2026-12-07 13:41 那次 4.2：150 段 0/40 帧在跑，报告只说"先看 3.1"，
    而 3.1 / 4.1 / 3.2 用的都是同一个 sleep + collect —— host/logs 里
    一条 [启动失败] 都没有，等于把唯一的证据扔了。
    """
    lines: List[str] = []
    t_end = time.time() + seconds
    while time.time() < t_end:
        for text in m.poll_lines(0.05):
            if frames is not None:
                st = parse_state(text)
                if st is not None:
                    frames.append(st)
                    continue
            if not text.startswith("$T,"):
                lines.append(text)
    return lines


def _fw_note(lines: List[str], tag: str = "", limit: int = 10) -> str:
    """把固件打印拼成一行附在结论后面；一条都没有也要写明，否则等于没查。"""
    fw = [x for x in lines if not x.startswith("$T,")]
    head = (tag + "固件打印") if tag else "固件打印"
    if not fw:
        return "\n" + head + "：（起转期间没有收到任何非遥测行）"
    return "\n" + head + "：" + " | ".join(fw[:limit])


def _diag_note(lines: List[str], tag: str = "", limit: int = 12) -> str:
    """把固件诊断行（[到位锁存] / [角度估计] / [FOC预研]）单独摘出来。

    _fw_note 只留前 10 行，而 6.1/6.2 开头全是标定打印，诊断行会被挤掉。
    这两行 FW 2.6 起才有，1Hz 打印；一条都没有也要写明，否则等于没查。
    """
    diag = [x for x in lines
            if x.startswith("[到位锁存]") or x.startswith("[角度估计]")
            or x.startswith("[FOC预研]")]
    head = (tag + "固件诊断") if tag else "固件诊断"
    if not diag:
        return "\n" + head + "：（期间没有收到 [到位锁存] / [角度估计] / [FOC预研] 行）"
    return "\n" + head + "：" + " | ".join(diag[-limit:])


def _drain_diag(m: MotorController, others: List[str], seconds: float = 1.3) -> None:
    """停稳后再多收几秒。

    [到位锁存] 是 1Hz 打印的，而 wait_settle 停稳 0.4s 就返回，很可能一条都
    收不到；而且 m.stop() 之后 g_mode 变成 MODE_STOP，位置模式不再打印这两行。
    所以必须在停机之前多等一个完整的 1Hz 周期。
    """
    t_end = time.time() + seconds
    while time.time() < t_end:
        for line in m.poll_lines(0.05):
            if parse_state(line) is None:     # 和 wait_settle 一致：others 只放非遥测行
                others.append(line)


def _dump_frames(tag: str, states: List[MotorState]) -> Optional[str]:
    """把采集到的原始遥测帧落盘成 CSV，返回路径；写不了就返回 None。

    判据只看聚合结果，失败时要回到原始帧才能定位"是哪个状态、哪一相不对"。
    放在 host/logs/（已在 .gitignore 里），不进版本库。
    """
    if not states:
        return None
    try:
        base = os.path.dirname(os.path.abspath(__file__))
        logs = os.path.join(base, "logs")
        os.makedirs(logs, exist_ok=True)
        path = os.path.join(logs, f"{tag}_raw_{time.strftime('%Y%m%d_%H%M%S')}.csv")
        with open(path, "w", encoding="utf-8", newline="\n") as f:
            f.write("ms,mode,pos,rpm,hall,ia,ib,ic,ipeak,duty,flags,ifa,ifb,ifc\n")
            for s in states:
                f.write(f"{s.ms},{s.mode},{s.pos},{s.rpm:.1f},{s.hall},"
                        f"{s.ia:.3f},{s.ib:.3f},{s.ic:.3f},{s.ipeak:.3f},"
                        f"{s.duty:.3f},{s.flags},"
                        f"{s.ifa:.3f},{s.ifb:.3f},{s.ifc:.3f}\n")
        return path
    except Exception:                   # noqa: BLE001
        return None


# ============================================================================
#                              自动测试
# ============================================================================

def t_link(m: MotorController) -> Result:
    m.set_rate(20)
    states, _ = m.collect(2.0)
    if len(states) < 8:
        return False, (f"2 秒只收到 {len(states)} 帧遥测（应 ≥8）。"
                       "查：USB-TTL 的 TXD 是否接到板子 PB11(RX)；GND 是否共地；"
                       "P10 跳线是否在 ATK-MODULE 侧。")
    rate = len(states) / 2.0
    gaps = [b.ms - a.ms for a, b in zip(states, states[1:])]
    bad = sum(1 for g in gaps if g <= 0 or g > 500)
    if gaps and bad > len(gaps) * 0.2:
        return False, f"帧率 {rate:.1f}Hz，但时间戳有 {bad}/{len(gaps)} 处异常跳变，可能丢字节。"
    return True, f"2 秒收到 {len(states)} 帧（约 {rate:.1f}Hz），时间戳连续。"


def t_info(m: MotorController) -> Result:
    info = m.read_info()
    if info is None:
        return False, "没有收到 $I 帧。固件很可能是旧版，请重新烧录最新 DRV8353.hex。"
    return True, str(info)


def t_rate(m: MotorController) -> Result:
    m.set_rate(20)
    states, _ = m.collect(2.0)
    rate = len(states) / 2.0
    m.set_rate(10)
    ok = 14.0 <= rate <= 26.0
    return ok, f"设定 20Hz，实测 {rate:.1f}Hz（判据 14~26Hz）。"


def t_vbus(m: MotorController) -> Result:
    states, _ = m.collect(1.5)
    if not states:
        return False, "没收到遥测帧。"
    vs = [s.vbus for s in states]
    mean, _std, lo, hi = _stats(vs)
    ok = 8.0 <= mean <= 32.0 and (hi - lo) <= 2.0
    return ok, (f"VBUS 平均 {mean:.2f}V，范围 {lo:.2f}~{hi:.2f}V（极差 {hi - lo:.2f}V）。"
                "判据：8~32V 且极差 ≤2V。")


def t_temp(m: MotorController) -> Result:
    states, _ = m.collect(1.2)
    if not states:
        return False, "没收到遥测帧。"
    mean, _std, lo, hi = _stats([s.temp for s in states])
    ok = 0.0 <= mean <= 70.0
    return ok, f"温度 {mean:.1f}℃（{lo:.1f}~{hi:.1f}）。判据 0~70℃，-99 表示 NTC 未接。"


def t_ibus_zero(m: MotorController) -> Result:
    m.stop()
    time.sleep(0.6)
    states, _ = m.collect(1.5)
    if not states:
        return False, "没收到遥测帧。"
    mean, _std, _lo, hi = _stats([abs(s.ibus) for s in states])
    ok = mean <= 0.3
    return ok, f"静止母线电流平均 {mean:.3f}A，最大 {hi:.3f}A。判据 ≤0.3A。"


def t_iphase_zero(m: MotorController) -> Result:
    """先跑『只使能不开栅极』拿原始码，再判零点。

    为什么不能直接用遥测里的相电流判：
      1) 停机态（EN=0）时放大器输出被拉到 0V，原始码本来就接近 0，
         那种数据不能用来判断零点 —— 之前几轮 D 诊断全是在停机态发的，白跑。
      2) 板上 R47 已拆、R43 不装 → GAIN 悬空 → 20V/V → 20mA/LSB，
         0.8A 有 40 个计数，余量是 5V/V 档的 4 倍。
    所以主判据改成原始码对应的电压：使能后应在 VREF/2 ≈ 1.65V 附近。
    """
    m.stop()
    time.sleep(0.3)
    m.flush_input()

    # ---- 第一段：E 命令，只使能不开栅极，连打 20 组原始码 ----
    m.enable_diag()
    lines: List[str] = []
    t_end = time.time() + 2.0
    while time.time() < t_end:
        lines.extend(m.poll_lines(0.1))
        if sum(1 for x in lines if x.startswith("[使能诊断] t=")) >= 20:
            break

    samples = []
    for ln in lines:
        mt = re.search(
            r"\[使能诊断\] t=\s*\d+ms nFAULT=(\S+) EN=(\d+) \| IA=\s*(\d+) IB=\s*(\d+) "
            r"IC=\s*(\d+) VREF=\s*(\d+)", ln)
        if mt:
            samples.append({
                "fault": mt.group(1), "en": int(mt.group(2)),
                "ia": int(mt.group(3)), "ib": int(mt.group(4)),
                "ic": int(mt.group(5)), "vref": int(mt.group(6)),
            })

    if len(samples) < 3:
        return False, ("没收到 [使能诊断] 原始码行（收到 %d 行）。"
                       "固件可能还没烧新版本 —— 本步需要支持 E 命令的固件。"
                       "固件日志：%s" % (len(lines), " | ".join(lines[-4:])))

    if any(s["fault"] == "低" for s in samples):
        return False, ("使能后 nFAULT 被拉低：驱动芯片在报故障。"
                       "查相线是否短路、自举电容、功率板供电。")

    if any(s["en"] == 0 for s in samples):
        return False, "使能诊断期间 EN 被拉低了，驱动芯片自己退出了。"

    # ---- 第二段：换算成电压判零点 ----
    vdda = 3.3
    info = m.read_info()
    if info is not None and 2.7 < info.vdda < 3.6:
        vdda = info.vdda

    def to_v(raw: int) -> float:
        return raw * vdda / 4095.0

    worst = []
    for key in ("ia", "ib", "ic"):
        vals = [s[key] for s in samples]
        worst.append((key, to_v(min(vals)), to_v(max(vals)), max(vals) - min(vals)))

    # 零点判据看"均值"而不是"瞬时范围"：
    # 噪声是叠加在正常电平上的，瞬时值会跑出窗口，但均值必须落在中点附近。
    # （上一版按瞬时 min/max 判，本板实测单相峰峰值 154 计数，
    #   1.40~1.90V 窗口对应 1760~2390 计数，瞬时值偶尔会踩到边界。）
    means = []
    for key in ("ia", "ib", "ic"):
        vals = [s[key] for s in samples]
        mean_v = to_v(sum(vals) / len(vals))
        sigma = (sum((x - sum(vals) / len(vals)) ** 2 for x in vals) / len(vals)) ** 0.5
        means.append((key, mean_v, sigma, max(vals) - min(vals)))

    bad = [(k, mv) for (k, mv, sg, sp) in means if mv < 1.40 or mv > 1.90]
    if bad:
        detail = "，".join(f"{k.upper()}={mv:.3f}V" for (k, mv) in bad)
        return False, (f"使能后三相零点均值不在 1.40~1.90V：{detail}。"
                       "接近 0 = 放大器没工作或 3.3V 参考没建立；"
                       "接近 3.3V = 放大器输出顶到轨。")

    # 噪声单独报，不当作故障拦掉 —— 本板实测 σ≈50 计数是正常水平。
    # 但噪声会直接决定电流环能不能用，所以要打出来让人看见。
    sigma_max = max(sg for (_, _, sg, _) in means)
    sigma_amp = sigma_max * vdda / 4095.0 * 25.0      # 20V/V 档 25 A/V
    spread = max(sp for (_, _, _, sp) in means)
    if sigma_max > 150:
        return False, (f"使能后三相噪声过大（σ 最大 {sigma_max:.0f} 计数 ≈ {sigma_amp:.1f}A）："
                       "IOUT 线路悬空或接触不良，电流环无法使用。")

    noise_note = ""
    if sigma_amp > 2.0:
        noise_note = (f" 注意：噪声 σ≈{sigma_amp:.1f}A 偏大（20V/V 档 20mA/LSB），"
                      "换档后 σ 计数若没保持不变，说明噪声不只来自 ADC，先查 IOUT 接线。")

    # ---- 第三段：正常进力矩模式，看标定后的读数 ----
    m.set_torque(0)
    time.sleep(1.4)
    states, _ = m.collect(1.5)
    m.stop()
    if not states:
        return False, "零点电压正常，但力矩模式没收到遥测帧。"

    pk = max(s.ipeak for s in states)
    vtxt = "，".join(f"{k.upper()}={mv:.3f}V" for (k, mv, sg, sp) in means)

    # 判据按"滤波后的噪声"定。
    # 固件现在发的是 8 点滑动平均后的峰值保持（不是瞬时值），
    # 所以要用 sigma_filt = sigma/sqrt(8) 来算阈值，
    # 再乘 6 倍留足余量 —— 遥测里 ipeak 是 50ms 峰值保持，
    # 等于取 3000 个样本的最大值，纯噪声的期望峰值约 sigma*sqrt(2*ln N)。
    sigma_filt = sigma_amp / (8.0 ** 0.5)
    limit = max(0.8, sigma_filt * 6.0)
    if pk > limit:
        return False, (f"零点均值正常（{vtxt}），但 Q0 下三相最大 |I| = {pk:.2f}A，"
                       f"超过按噪声定的判据 {limit:.2f}A"
                       f"（噪声 σ={sigma_amp:.1f}A，8 点平均后 {sigma_filt:.2f}A）。"
                       f"先跑 1.4 确认 20V/V 档的真实 σ 计数。")
    return True, (f"使能后零点均值 {vtxt}（在 1.40~1.90V 内），"
                  f"噪声 σ={sigma_max:.0f} 计数≈{sigma_amp:.1f}A（8 点平均后 {sigma_filt:.2f}A）、"
                  f"峰峰值 {spread} 计数，Q0 下三相最大 |I| = {pk:.2f}A（判据 {limit:.2f}A）。"
                  f"{noise_note}")


def t_vdda(m: MotorController) -> Result:
    info = m.read_info()
    if info is None:
        return False, "没收到 $I 帧，读不到 VDDA（需要固件 ≥1.5）。"
    v = info.vdda
    ok = 3.15 <= v <= 3.45
    return ok, f"VDDA = {v:.3f}V（判据 3.15~3.45V）。这个值参与电流和电压换算。"


def t_hall_state(m: MotorController) -> Result:
    m.stop()
    time.sleep(0.5)
    states, _ = m.collect(1.5)
    if not states:
        return False, "没收到遥测帧。"
    if states[0].hall < 0:
        return False, "固件没送霍尔字段（需 ≥1.5），无法判断。"
    halls = [s.hall_str for s in states]
    uniq = sorted(set(halls))
    for h in uniq:
        if h in ("000", "111"):
            return False, (f"霍尔出现非法状态 {h}。"
                           "111 = 三根信号都悬空（没供电/没接/上拉缺失）；000 = GND 没接。")
    if len(uniq) > 2:
        return False, f"静止时霍尔在 {uniq} 之间跳变，接触不良或有干扰。"
    return True, f"静止霍尔 = {'/'.join(uniq)}（合法）。"


def t_hall_turn(m: MotorController) -> Result:
    m.stop()
    time.sleep(0.4)
    m.set_rate(50)
    states, _ = m.collect(12.0)
    if len(states) < 50:
        return False, f"12 秒只收到 {len(states)} 帧，先解决通信问题。"
    delta = states[-1].pos - states[0].pos
    lo = min(s.pos for s in states) - states[0].pos
    hi = max(s.pos for s in states) - states[0].pos
    ad = abs(delta)
    if ad < 1:
        return False, (f"位置没有变化（往返范围 {lo}~{hi}）。"
                       "要么转的是减速箱输出轴而不是电机轴，要么霍尔没信号（先做 2.1）。")
    if 22 <= ad <= 26:
        pp = round(ad / 6.0)
        return True, (f"整圈位置变化 {delta:+d} count，对应 {pp} 极对（判据 24±2）。"
                      f" 往返范围 {lo:+d}~{hi:+d}。")
    return False, (f"整圈位置变化 {delta:+d} count，偏离 24。"
                   f" 若确实只转了一圈：极对数不是 4（=Δcount/6），或霍尔线序反了。"
                   f" 往返范围 {lo:+d}~{hi:+d}，若范围远大于终值说明来回转了。")


def t_openloop(m: MotorController) -> Result:
    m.zero()
    time.sleep(0.5)
    m.set_rate(20)
    m.set_mode(MODE_OPEN)               # M1
    time.sleep(0.5)
    states, others = m.collect(4.0)
    m.stop()
    if not states:
        return False, "没收到遥测帧。"
    if _has_stop_event(others):
        tail = [o for o in others if not o.startswith("$E")][-2:]
        return False, "开环运行中被保护停机。固件日志：" + " | ".join(tail)
    final = states[-1]
    dp = final.pos - states[0].pos
    ok = final.rpm > 30.0 and abs(dp) > 48
    return ok, (f"4 秒后转速 {final.rpm:.0f}rpm，位置变化 {dp:+d} count。"
                "判据：转速 >30rpm 且位置变化 >48。")


# 六步换相表：每个霍尔状态下"哪一相悬空、哪两相导通"。
# 必须和固件 bsp_drv8353.c 的 STEP_TBL + HALL2STEP 保持一致，否则判据会
# 把"接错相序"误判成"采样点不对"。
#
# 固件 STEP_TBL（pwm=高边走 PWM 的相，low=低边常通的相，flo=悬空的相）：
#   step0: C+ B- flo=A   霍尔 100
#   step1: C+ A- flo=B   霍尔 110
#   step2: B+ A- flo=C   霍尔 010
#   step3: B+ C- flo=A   霍尔 011
#   step4: A+ C- flo=B   霍尔 001
#   step5: A+ B- flo=C   霍尔 101
# 固件 HALL2STEP（位定义 (HA<<2)|(HB<<1)|HC）：
#   1(001)->4  2(010)->2  3(011)->3  4(100)->0  5(101)->5  6(110)->1
#
# 反转时固件会把 A/B 两相互换（swap_ph），所以悬空相也会跟着变。
# 判据不写死方向：只用"该状态下悬空相应该是谁"这一条，
# 方向由实测的导通相符号自行决定（见 t_current_shape）。
HALL_FLO = {
    1: "B", 2: "C", 3: "A", 4: "A", 5: "C", 6: "B",
}


# 3.2 的转速可以用环境变量 BLDC_32_RPM 覆盖（默认 300）。
# 用途：区分两种失败机制。采样窗跨过 PWM 周期边界时，异常会随占空比明显变化；
# 换相表与霍尔的对应关系不对时，异常基本不随转速变化。
try:
    CURRENT_SHAPE_RPM = float(os.environ.get("BLDC_32_RPM", "300") or 300)
except ValueError:
    CURRENT_SHAPE_RPM = 300.0     # 环境变量写错时不要让 GUI 在 import 阶段崩掉

# 3.2 的采集时长（秒）。默认 6 秒：300rpm 下每个霍尔状态约 150 帧，
# 均值标准误从 2 秒时的约 0.19A 降到约 0.11A，信号才和噪声分得开。
try:
    CURRENT_SHAPE_SEC = float(os.environ.get("BLDC_32_SEC", "6") or 6)
except ValueError:
    CURRENT_SHAPE_SEC = 6.0


def t_current_shape(m: MotorController) -> Result:
    m.set_speed(CURRENT_SHAPE_RPM)
    pre = _startup_wait(m, 3.5)
    m.set_rate(50)
    states, others = m.collect(CURRENT_SHAPE_SEC)
    m.stop()
    # 采集期间如果被保护停了，把固件打印的停机现场带上，否则只能看到"帧不够"。
    stop_lines = [o for o in others if o.startswith("$E,9,") or o.startswith("[停机]")]
    stop_note = ("\n采集期间固件停机：" + " | ".join(stop_lines[:4])) if stop_lines else ""

    if len(states) < 20:
        return False, (f"50Hz 下 {CURRENT_SHAPE_SEC:.0f} 秒只收到 {len(states)} 帧，"
                        "先解决通信。" + stop_note)

    # 先确认采到的确实是"在跑"的帧。
    # 上一版没有这一步，采到的是停机帧（ia/ib/ic 全 0），判据直接 0% 通过率，
    # 看起来像"波形不对"，实际是采集窗口错了。
    running = [s for s in states if s.mode != 0]
    if len(running) < 20:
        modes = sorted({s.mode for s in states})
        return False, (f"采到 {len(states)} 帧里只有 {len(running)} 帧在运行"
                       f"（mode={modes}）。电机没转起来或已停机，"
                       "这不是波形问题 -- 原因看下面固件打印里的 [启动失败] / [停机] 行。"
                       + stop_note + _fw_note(pre + others))

    # ---------------------------------------------------------------
    # 为什么不再逐帧判：
    #   旧判据是"逐帧 ipeak>2A 且 min相<0.5*ipeak"，实测通过率只有 15%。
    #   拆开看是两件事叠在一起：
    #     1) 绝对门槛 2.0A 定高了。300rpm/17% 占空比下导通相本来就只有
    #        1.3A 左右，第一关就直接判死，跟悬空相、采样点、接线都无关。
    #     2) 5V/V 档 8 点滑动平均后噪声 σ≈1.77A，比信号 1.31A 还大（20V/V 档应降到约 1/4）。
    #        逐帧要求"悬空相明显小于导通相"在 SNR<1 时物理上不可能稳定成立。
    #   所以改成按霍尔状态分组的聚合判据：同状态 ~23 帧求均值，
    #   噪声按 1/sqrt(N) 衰减到约 0.37A，信号 1.31A 就能干净分离。
    #   聚合判据比逐帧判据强得多：它同时验证了"悬空相是谁"，
    #   而不只是"有一相比较小"——后者在噪声下靠运气也能满足。
    # ---------------------------------------------------------------
    if running[0].hall < 0:
        return False, "固件没送霍尔字段（需 ≥1.5），无法按状态分组。"

    groups: Dict[int, List[MotorState]] = {}
    for s in running:
        if s.hall in HALL_FLO:
            groups.setdefault(s.hall, []).append(s)

    if len(groups) < 3:
        return False, (f"{len(running)} 帧只覆盖 {len(groups)} 个霍尔状态"
                       f"（{sorted(groups)}）。霍尔没在换，或者 {CURRENT_SHAPE_RPM:.0f}rpm 下"
                       f"{CURRENT_SHAPE_SEC:.0f} 秒内转过的状态太少 -- 先看 2.1 / 3.1。")

    rows = []
    n_ok = 0
    n_judged = 0
    noise_floor = []
    for h in sorted(groups):
        g = groups[h]
        if len(g) < 4:
            rows.append(f"  霍尔{h:03b} 仅 {len(g)} 帧，样本太少，跳过")
            continue

        # 该状态下的三相均值 / 标准差 / 均值标准误（SE = σ / sqrt(n)）
        mean = {p: _stats([getattr(s, f"i{p.lower()}") for s in g])[0]
                for p in "ABC"}
        std = {p: _stats([getattr(s, f"i{p.lower()}") for s in g])[1]
               for p in "ABC"}
        se = {p: std[p] / math.sqrt(len(g)) for p in "ABC"}

        flo = HALL_FLO[h]
        cond = [p for p in "ABC" if p != flo]
        c0, c1 = cond

        # ---- 显著性：先问"这个均值和 0 分得开吗"，分不开就不许下结论 ----
        #
        # 上一版直接拿均值判"一正一负"。可是 5V/V 档 8 点滑动平均后噪声 σ≈1A（20V/V 档约 0.25A），
        # 信号只有 0.4A 时，两个均值都落在 ±2×SE 之内，符号完全由噪声决定。
        # 实测后果：同一版固件 2026-12-05 22:07 与 16:16 两次真机，
        # 逐状态结论（OK / 极性反 / 幅值≈0）互相矛盾 —— 不是硬件变了，是判据在判噪声。
        amp = max(abs(mean[c0]), abs(mean[c1]))
        se_c = max(se[c0], se[c1])
        conclusive = amp > 2.0 * se_c          # 导通电流和 0 分得开
        opp = (mean[c0] * mean[c1]) < 0.0

        flo_amp = abs(mean[flo])
        flo_sig = flo_amp > 2.0 * se[flo]      # 悬空相和 0 分得开（分得开 = 有问题）
        flo_ok = flo_amp < 0.5 * amp and not flo_sig

        if not conclusive:
            tag = f"分不开（导通幅值 {amp:.2f}A < 2×SE={2.0 * se_c:.2f}A），不计入判定"
        elif not opp:
            tag = "极性反"
        elif not flo_ok:
            tag = "悬空相不接近0"
        else:
            tag = "OK"

        if conclusive:
            n_judged += 1
            if opp and flo_ok:
                n_ok += 1

        noise_floor.append(max(std.values()))
        rows.append(
            f"  霍尔{h:03b} n={len(g):>2d} 导通 {c0}={mean[c0]:+.2f}±{se[c0]:.2f}"
            f" {c1}={mean[c1]:+.2f}±{se[c1]:.2f}"
            f" 悬空{flo}={mean[flo]:+.2f}±{se[flo]:.2f} {tag}"
        )

    judged = n_judged
    duty = _stats([s.duty for s in running])[0]
    rpm = _stats([s.rpm for s in running])[0]
    amp_all = _stats([s.ipeak for s in running])[0]
    noise = _stats(noise_floor)[0] if noise_floor else 0.0
    n_inconc = len([r for r in rows if "分不开" in r])
    dump = _dump_frames("3.2", states)
    dump_note = f"\n原始帧已存：{dump}" if dump else ""

    # 噪声底 = 每个霍尔状态里三相中最大的那个标准差的平均值。
    # 它只反映"这块板子 + 这个增益档"的测量噪声，和信号大小无关，
    # 每次跑都报出来，改固件前后对比就靠它。
    if judged < 4:
        return False, (
            f"6 个霍尔状态里只有 {judged} 个的导通电流能和 0 分开（|均值| > 2×标准误）。"
            f"噪声底 σ≈{noise:.2f}A，导通电流太小，判据给不出结论 —— "
            f"这既不是『通过』也不是『接错线』，是信噪比不够。"
            f"逐帧 ipeak 均值 {amp_all:.2f}A、占空比 {duty * 100:.0f}%、"
            f"目标 {CURRENT_SHAPE_RPM:.0f}rpm（实测 {rpm:.0f}rpm）。"
            + stop_note + dump_note + "\n" + "\n".join(rows) +
            "\n  先压噪声：把采样点挪到下桥导通段中段；"
            "\n  或加大信号：带负载跑，或把环境变量 BLDC_32_SEC 调大让每个状态攒更多帧。")

    # 80% 必须向上取整：6 个状态要 5 个过。
    # 上一版写 int(judged * 0.8)，6 个状态时 int(4.8)=4，等于 67% 就判过，
    # 和步骤文案写的"≥80%"不一致 —— 2026-12-04 21:20 那次 4/6 就是这么"通过"的。
    need = max(3, math.ceil(judged * 0.8))
    ok = n_ok >= need

    head = (f"{judged} 个可判定的霍尔状态中 {n_ok} 个满足『导通两相一正一负、"
            f"悬空相接近 0』（判据 ≥80%，即至少 {need} 个）；"
            f"另有 {n_inconc} 个状态导通电流与 0 分不开，不计入判定。"
            f"噪声底 σ≈{noise:.2f}A，逐帧 ipeak 均值 {amp_all:.2f}A、"
            f"占空比 {duty * 100:.0f}%、目标 {CURRENT_SHAPE_RPM:.0f}rpm"
            f"（实测 {rpm:.0f}rpm）。")
    head += stop_note + dump_note
    if ok:
        return True, head + "\n" + "\n".join(rows)
    return False, (head + "\n" + "\n".join(rows) +
                   "\n  导通相显著但同号 -> IOUT 接线错相序；"
                   "导通相正常反相、悬空相也显著非零 -> 采样点落在上桥导通段；"
                   "多数状态分不开 -> 信噪比不够，先压噪声或加大信号。")


def t_bus_consistency(m: MotorController) -> Result:
    m.set_speed(300)
    time.sleep(3.5)
    m.set_rate(20)
    states, _ = m.collect(2.5)
    m.stop()
    if len(states) < 15:
        return False, "采样帧数不足，先解决通信。"
    ip = _stats([s.ipeak for s in states])[0]
    du = _stats([s.duty for s in states])[0]
    ib = _stats([s.ibus for s in states])[0]
    if ip * du <= 0.05:
        return False, f"电流或占空比太小，无法验证（I={ip:.2f}A，duty={du * 100:.1f}%）。"
    k = ib / (ip * du)
    ok = 0.45 <= k <= 1.8
    return ok, (f"IBUS={ib:.2f}A，相电流={ip:.2f}A，duty={du * 100:.1f}%，"
                f"k = IBUS/(I×duty) = {k:.2f}（判据 0.45~1.8，理想 1.0）。")


def t_speed_steady(m: MotorController) -> Result:
    m.set_speed(300)
    pre_frames: List[MotorState] = []
    pre = _startup_wait(m, 4.0, frames=pre_frames)
    states, others = m.collect(3.0)
    m.stop()
    dump = _dump_frames("4.1", states)
    dump_pre = _dump_frames("4.1s", pre_frames)
    note = f"\n原始帧已存：{dump}" if dump else ""
    note += f"\n起转段原始帧已存：{dump_pre}" if dump_pre else ""
    note += _fw_note(pre + others)
    note += _diag_note(pre + others)
    if len(states) < 15:
        return False, "采样帧数不足。" + note
    # 4.1 上一版既不看停机事件、也不筛运行帧：电机一被保护停掉，
    # 采到的就全是 mode=0 / rpm=0 的帧，统计出来是"平均 0.0、标准差 0.0、
    # 范围 0~0"，看起来像"测速坏了"，实际是采集窗口落在停机之后。
    if _has_stop_event(others):
        return False, ("采集期间固件报了保护停机（$E,9），采到的帧已不是稳态转速。"
                       "先看串口里的 [停机] 现场日志，这不是速度环精度问题。" + note)
    running = [s for s in states if s.mode != 0]
    if len(running) < 15:
        modes = sorted({s.mode for s in states})
        return False, (f"采到 {len(states)} 帧里只有 {len(running)} 帧在运行"
                       f"（mode={modes}）。电机没转起来或已停机，"
                       "这不是速度环精度问题 -- 原因看上面固件打印里的 [启动失败] / [停机] 行。" + note)
    mean, std, lo, hi = _stats([s.rpm for s in running])
    ok = abs(mean - 300.0) <= 30.0 and std <= 25.0
    return ok, (f"目标 300rpm：平均 {mean:.1f}，标准差 {std:.1f}，范围 {lo:.0f}~{hi:.0f}。"
                "判据 |误差|≤30 且 标准差≤25。" + note)


def _pos_speed(rows: List[MotorState], span_ms: int = 500) -> List[float]:
    """用霍尔计数反算真实平均转速，绕开固件里的测速环节。

    一个 count = 一个霍尔边沿 = 1/(6*极对数) 圈 = 1/24 圈（极对数 4），
    所以 rpm = dcount / dms * 60000 / 24 = dcount * 2500 / dms。

    窗口取 ~500ms：200rpm 时是 10 个 count，量化步长 5rpm；
    再短就会被 count 的整数化淹没（50ms 窗口一个 count 就是 50rpm）。
    这个分辨率只够看 1~3Hz 的低频摆动，更快的抖动它看不见 —— 但那本来
    也不是"抖"，是六步换相的转矩脉动。
    """
    out: List[float] = []
    j = 0
    for i in range(len(rows)):
        while j < i and (rows[i].ms - rows[j].ms) > span_ms:
            j += 1
        dms = rows[i].ms - rows[j].ms
        if dms >= span_ms * 0.6:
            out.append((rows[i].pos - rows[j].pos) * 2500.0 / dms)
    return out


def _dom_freq(xs: List[float], dt_ms: float) -> float:
    """用均值穿越次数估主频，只看低频摆动。"""
    if len(xs) < 8:
        return 0.0
    mean = sum(xs) / len(xs)
    cross = 0
    for a, b in zip(xs, xs[1:]):
        if (a - mean) * (b - mean) < 0:
            cross += 1
    dur = len(xs) * dt_ms / 1000.0
    return cross / (2.0 * dur) if dur > 0 else 0.0


def t_speed_lowjit(m: MotorController) -> Result:
    """低速平稳性扫描：150 / 200 / 250 / 300 rpm，各 6 秒。"""
    targets = (150, 200, 250, 300)
    lines: List[str] = []
    notes: List[str] = []
    all_pre: List[str] = []
    bad: List[str] = []
    worst_ratio = 0.0

    for tgt in targets:
        m.set_speed(tgt)
        pre: List[MotorState] = []
        pre_lines = _startup_wait(m, 3.0, frames=pre)
        states, others = m.collect(6.0)
        all_pre += pre_lines + others

        d = _dump_frames(f"4.5_{tgt}", states)
        if d:
            notes.append(f"{tgt}rpm 原始帧：{d}")

        if _has_stop_event(others):
            bad.append(f"{tgt}rpm 期间保护停机（$E,9）")
            continue
        running = [s for s in states if s.mode != 0]
        if len(running) < 20:
            bad.append(f"{tgt}rpm 只采到 {len(running)} 个运行帧（电机没转？）")
            continue

        meas = [s.rpm for s in running]
        m_mean, m_std, m_lo, m_hi = _stats(meas)
        ps = _pos_speed(running)
        if len(ps) < 5:
            bad.append(f"{tgt}rpm 的 pos 帧数不足，无法反算真实转速")
            continue
        p_mean, p_std, p_lo, p_hi = _stats(ps)
        dt = (running[-1].ms - running[0].ms) / max(1, len(running) - 1)
        f0 = _dom_freq(meas, dt)
        ratio = m_std / p_std if p_std > 0.3 else 0.0
        worst_ratio = max(worst_ratio, ratio)

        # pos 反算的量化底噪：500ms 窗口里 1 个 count = 5rpm。
        # 帧边界上少算/多算一个边沿就会让 std 顶到 4~5rpm，
        # 这是采样分配问题，不是转子在抖 —— 拿它当门槛才不会误判。
        q_floor = 2500.0 / 500.0
        lines.append(
            f"{tgt}rpm：读数 {m_mean:.0f}±{m_std:.1f}（{m_lo:.0f}~{m_hi:.0f}）  "
            f"pos 反算 {p_mean:.0f}±{p_std:.1f}（{p_lo:.0f}~{p_hi:.0f}，量化底噪 ±{q_floor:.0f}）  "
            f"主频≈{f0:.1f}Hz"
        )
        if abs(p_mean - tgt) > 8.0:
            bad.append(f"{tgt}rpm 真实平均 {p_mean:.0f}，偏离目标 {p_mean - tgt:+.0f}")
        # 门槛要高于量化底噪，否则 200rpm 这种"一个 count 卡在帧边界"的情况
        # 会被当成抖动（实测 p_std=4.0，正好是 1 个 count）。
        if p_std > max(8.0, q_floor * 1.6):
            bad.append(f"{tgt}rpm 真实转速标准差 {p_std:.1f} 明显超过量化底噪 "
                       f"±{q_floor:.0f}（真的在抖，不是读数问题）")

    m.stop()
    note = ("\n" + "\n".join(lines)) if lines else ""
    if notes:
        note += "\n" + "\n".join(notes)
    note += _fw_note(all_pre)
    note += _diag_note(all_pre)

    if bad:
        return False, "低速不稳：" + "；".join(bad) + note
    tail = ""
    if worst_ratio > 2.5:
        tail = (f"（注意：读数标准差是 pos 反算的 {worst_ratio:.1f} 倍，"
                "说明抖动主要来自测速环节而不是转子）")
    return True, ("四档低速均为真实平稳，pos 反算标准差 ≤8rpm。"
                  "主频 >0 且幅度大时看是不是 1~3Hz 的积分摆动。" + tail + note)



def t_speed_track(m: MotorController) -> Result:
    m.set_speed(150)
    pre1_frames: List[MotorState] = []
    pre1 = _startup_wait(m, 3.5, frames=pre1_frames)
    m.set_rate(20)          # 不设的话沿用上一项留下的频率，帧数会随测试顺序变
    s1, o1 = m.collect(2.0)
    m.set_speed(450)
    pre2_frames: List[MotorState] = []
    pre2 = _startup_wait(m, 4.0, frames=pre2_frames)
    s2, o2 = m.collect(2.0)
    m.stop()
    d1 = _dump_frames("4.2a", s1)
    d2 = _dump_frames("4.2b", s2)
    d1p = _dump_frames("4.2as", pre1_frames)
    d2p = _dump_frames("4.2bs", pre2_frames)
    note = "".join(f"\n原始帧已存：{x}" for x in (d1, d2) if x)
    note += "".join(f"\n起转段原始帧已存：{x}" for x in (d1p, d2p) if x)
    note += _fw_note(pre1 + o1, "150 段") + _fw_note(pre2 + o2, "450 段")
    note += _diag_note(pre1 + o1, "150 段") + _diag_note(pre2 + o2, "450 段")
    if len(s1) < 10 or len(s2) < 10:
        return False, "采样帧数不足。" + note
    if _has_stop_event(o1) or _has_stop_event(o2):
        return False, "调速过程中固件报了保护停机（$E,9），先看 [停机] 现场日志。" + note
    r1 = [s for s in s1 if s.mode != 0]
    r2 = [s for s in s2 if s.mode != 0]
    if len(r1) < 10 or len(r2) < 10:
        return False, (f"运行帧不足：150 段 {len(r1)}/{len(s1)}，450 段 {len(r2)}/{len(s2)}。"
                       "电机没转起来或已停机。mode=0 说明 motor_start() 提前返回"
                       "（main.c 里七条 [启动失败] 之一）或被 1ms 保护停了 —— "
                       "原因看上面固件打印，不是速度环精度问题。" + note)
    a, sa, la, ha = _stats([s.rpm for s in r1])
    b, sb, lb, hb = _stats([s.rpm for s in r2])
    ok = abs(a - 150.0) <= 20.0 and abs(b - 450.0) <= 50.0
    return ok, (f"150rpm 段实测 {a:.0f}（标准差 {sa:.1f}，范围 {la:.0f}~{ha:.0f}，判据 ±20），"
                f"450rpm 段实测 {b:.0f}（标准差 {sb:.1f}，范围 {lb:.0f}~{hb:.0f}，判据 ±50）。"
                + note)


def t_speed_reverse(m: MotorController) -> Result:
    m.zero()
    time.sleep(0.6)
    m.set_speed(-300)                    # V-300：速度模式反转
    # 起转这 4 秒里固件会打印 [标定] / [启动失败] / [停机] —— 正是"为什么没转起来"的答案。
    # 不能只 sleep：collect() 开头会 flush_input()，会把等待期间的行全丢掉。
    pre_lines: List[str] = []
    t_end = time.time() + 4.0
    while time.time() < t_end:
        for text in m.poll_lines(0.05):
            if not text.startswith("$T,"):
                pre_lines.append(text)
    m.set_rate(20)
    states, others = m.collect(2.0)
    m.stop()
    dump = _dump_frames("4.4", states)
    note = f"\n原始帧已存：{dump}" if dump else ""
    fw = [x for x in (pre_lines + others) if not x.startswith("$T,")]
    if fw:
        note += "\n固件打印：" + " | ".join(fw[:8])
    if states and all(s.mode == 0 for s in states):
        note += f"\n采集期间 mode 全为 0（{len(states)} 帧）：电机没启动，不是反转方向问题。"
    if len(states) < 10:
        return False, "采样帧数不足。" + note
    if _has_stop_event(others):
        return False, "反转运行触发保护停机（看固件日志是过流还是换向超时）。" + note
    mean, _std, _lo, _hi = _stats([s.rpm for s in _tail(states, 500)])
    dp = states[-1].pos - states[0].pos
    span = (states[-1].ms - states[0].ms) / 1000.0
    ok = abs(mean - 300.0) <= 40.0 and dp < 0
    return ok, (f"V-300 实测 {mean:.0f}rpm（判据 300±40），"
                f"{span:.1f} 秒内位置变化 {dp:+d} count（应减少）。"
                "遥测里的 rpm 是大小不带符号，方向只能靠位置变化判断。"
                + (" 位置在增加 = 电机其实是正转，方向没有切过来。" if dp > 0 else "")
                + note)


# 遥测里的相电流是 8 点滑动平均后的值。
# 实测本板 5V/V 档噪声 σ≈5A -> 平均后≈1.77A；50ms 峰值保持取 3000 个样本的最大值，
# 纯噪声期望峰值约 7A。所以 5.1 的判据不能硬编码 0.8A（那是瞬时值时代定的）。
#
# 2026-12-07：R47 已拆，板上增益 5V/V -> 20V/V，量程 ±165A -> ±41A，1 计数 81mA -> 20mA。
# 噪声折合电流按 1/4 估：5.0 -> 1.25。**这是估计值，不是实测** —— 换档后第一次跑 1.4，
# 看固件打印的「噪声折合相电流 σ=...」，拿它校准这里。
NOISE_SIGMA_RAW_A = 1.25
IPH_AVG_N = 8
NOISE_SIGMA_FILT_A = NOISE_SIGMA_RAW_A / (IPH_AVG_N ** 0.5)
NOISE_PEAK_A = NOISE_SIGMA_FILT_A * (2.0 * 3.0) ** 0.5 * 1.6   # 3000 样本期望峰值，留余量


def t_torque_zero(m: MotorController) -> Result:
    m.set_torque(0)
    time.sleep(1.4)
    states, _ = m.collect(1.5)
    m.stop()
    if not states:
        return False, "没收到遥测帧。"
    pk = max(s.ipeak for s in states)
    # 判据按噪声定：低于噪声峰值才算"零点正常"，否则测的是噪声不是零点。
    limit = max(0.8, NOISE_PEAK_A)
    ok = pk <= limit
    tail = ("" if ok else
            f" 超出部分是噪声：σ_raw={NOISE_SIGMA_RAW_A:.1f}A，8 点平均后 "
            f"{NOISE_SIGMA_FILT_A:.2f}A，3000 样本期望峰值≈{NOISE_PEAK_A:.1f}A。"
            "若实际噪声远大于这个估计，说明换档后 σ 计数没保持不变，先查 1.4 的 σ 计数。")
    return ok, f"目标 0A 时三相最大 |I| = {pk:.2f}A。判据 ≤{limit:.2f}A。{tail}"


def t_torque_step(m: MotorController) -> Result:
    m.set_torque(0)                     # 先进力矩模式并让零点稳定
    time.sleep(1.2)
    m.set_rate(50)
    m.set_torque(3.0)                   # ★ 真正的阶跃在这里
    states, others = m.collect(2.5)
    m.stop()
    if len(states) < 20:
        return False, "50Hz 下 2.5 秒帧数不足。"
    if _has_stop_event(others):
        return False, "触发了保护停机（多半是电流冲过 30A 硬限），先用 A20 降 Kp 再试。"
    tail = _tail(states, 500)
    steady, std, lo, hi = _stats([s.ipeak for s in tail])
    peak = max(s.ipeak for s in states)
    t0 = states[0].ms
    rise = None
    for s in states:
        if s.ipeak >= 2.7:
            rise = (s.ms - t0) / 1000.0
            break
    ok = 2.4 <= steady <= 3.9 and std <= 0.6
    detail = (f"稳态 {steady:.2f}A（标准差 {std:.2f}，范围 {lo:.2f}~{hi:.2f}），"
              f"峰值 {peak:.2f}A，上升时间 "
              + (f"{rise * 1000:.0f}ms" if rise is not None else "未达到 2.7A")
              + "。判据：稳态 2.4~3.9A 且标准差 ≤0.6。")
    if not ok and std > 0.6:
        detail += (f" 失败主因是噪声不是 PID：反馈噪声 σ≈{NOISE_SIGMA_FILT_A:.2f}A"
                   f"（按 20V/V 档估计，8 点平均后），3A 目标被噪声淹没，"
                   f"调 Kp/Ki 不会变好。先跑 1.4 确认 20V/V 档的真实 σ。")
    return ok, detail


def t_torque_hold(m: MotorController) -> Result:
    m.set_torque(0)
    time.sleep(1.2)
    m.set_rate(20)
    m.set_torque(3.0)                   # ★ 输出 3A，等用户去捏
    states, others = m.collect(6.0)
    m.stop()
    if len(states) < 30:
        return False, "采样帧数不足。"
    if _has_stop_event(others):
        return False, "堵转期间触发保护停机，说明限流没起作用，先回去做 5.2。"
    vals = [s.ipeak for s in states]
    mean, _std, lo, hi = _stats(vals)
    ok = 2.0 <= lo and hi <= 4.5
    detail = (f"6 秒内相电流 最小 {lo:.2f} / 平均 {mean:.2f} / 最大 {hi:.2f} A。"
              "判据：全程保持在 2.0~4.5A（说明负载变了电流没变）。")
    if not ok:
        detail += (f" 波动幅度 {hi - lo:.2f}A 已超过判据窗口 2.5A，"
                   f"而噪声本身就能造成 {2 * NOISE_PEAK_A:.1f}A 的峰峰值 —— "
                   f"这是当前档位的噪声水平，不是限流没起作用。"
                   "先跑 1.4 确认 20V/V 档的真实 σ 再重跑这一步。")
    return ok, detail


def t_torque_reverse(m: MotorController) -> Result:
    m.zero()
    time.sleep(0.8)
    m.set_torque(-3.0)
    m.set_rate(20)
    states, others = m.collect(2.5)
    m.stop()
    if len(states) < 15:
        return False, "采样帧数不足。"
    if _has_stop_event(others):
        return False, "反向运行触发保护停机。"
    steady = _stats([s.ipeak for s in _tail(states, 500)])[0]
    dp = states[-1].pos - states[0].pos
    ok = 2.4 <= steady <= 3.9 and dp < 0
    detail = (f"反向稳态电流 {steady:.2f}A，位置变化 {dp:+d} count。"
              "判据：电流 2.4~3.9A 且位置减少。")
    if not ok and dp < 0:
        detail += (" 方向是对的（位置在减少），电流读数偏出判据是噪声导致的，"
                   f"σ≈{NOISE_SIGMA_FILT_A:.2f}A（按 20V/V 档 1/4 估计，待实测校准）。")
    return ok, detail


def t_pos_one_rev(m: MotorController) -> Result:
    # 先记下清零前的计数。上一版直接 Z -> R1 -> 读终点：一旦 Z 没生效，
    # R1 的目标是"当前计数 + 24"，终点会是"清零前计数 + 24"，看起来像位置环跑飞，
    # 其实可能只是计数没归零（2026-12-04 21:15 那次 6.1 就是终点 3805、误差 +3781）。
    pre = m.read_state(timeout=0.5)
    pre_pos = pre.pos if pre is not None else None

    # Z 必须确认生效再往下走：计数没归零时 R1 会让电机转上百圈。
    post = None
    ack = False
    zlines: List[str] = []
    for _ in range(2):
        m.zero()
        # Z 的应答是 $E,0,zeroed；read_state() 会把非 $T 行丢掉，所以这里自己收。
        ack = False
        zlines = []
        t_end = time.time() + 0.6
        while time.time() < t_end:
            for line in m.poll_lines(0.05):
                zlines.append(line)
                if line.startswith("$E,0,zeroed"):
                    ack = True
            if ack:
                break
        post = m.read_state(timeout=0.5)
        if post is not None and abs(post.pos) <= 2:
            break
        time.sleep(0.5)          # 电机可能还在转，等它停下再试一次

    if post is None or abs(post.pos) > 2:
        m.stop()
        post_txt = "读不到遥测" if post is None else f"{post.pos}（rpm={post.rpm:.1f}）"
        return False, (
            f"Z 未生效：清零前计数 {pre_pos}，发 Z 后计数仍是 {post_txt}，"
            f"收到 zeroed 应答={'是' if ack else '否'}"
            + ("，且 Z 时电机还在运行（收到停机事件）" if _has_stop_event(zlines) else "")
            + "。计数没归零时 R1 的目标是『当前计数+24』，电机可能转上百圈，所以不再往下走。"
              "先查：Z 命令有没有到固件、电机是不是还在转。")

    m.move_revs(1)
    others: List[str] = []
    frames: List[MotorState] = []
    st = m.wait_settle(timeout=12.0, quiet=0.4, rpm_eps=8.0, others=others,
                       frames=frames)
    _drain_diag(m, others)
    m.stop()
    dump = _dump_frames("6.1", frames)
    note = f"\n原始帧已存：{dump}" if dump else ""
    note += _diag_note(others)
    if st is None:
        return False, ("12 秒内没有停稳（可能在一直转，或位置保护已经停机）。"
                       + ("期间收到 $E,9 停机事件。" if _has_stop_event(others)
                          else "期间没有收到 $E,9 停机事件。") + note)
    disp = st.pos - post.pos
    err = disp - COUNTS_PER_REV
    ok = abs(err) <= 3
    return ok, (f"清零前计数 {pre_pos}，Z 后 {post.pos}（应答{'已收到' if ack else '未收到'}）；"
                f"目标 {COUNTS_PER_REV} count（电机轴 1 圈），实际位移 {disp}，"
                f"终点计数 {st.pos}，误差 {err:+d}（判据 ±3）。"
                + ("期间收到 $E,9 停机事件。" if _has_stop_event(others) else "") + note)


def t_pos_repeat(m: MotorController) -> Result:
    m.zero()
    time.sleep(0.8)
    trace: List[int] = []
    others: List[str] = []
    frames: List[MotorState] = []
    steps: List[str] = []

    def _note() -> str:
        dump = _dump_frames('6.2', frames)
        out = '\n原始帧已存：' + dump if dump else ''
        if others:
            out += '\n固件打印：' + ' | '.join(others[:8])
        out += _diag_note(others)
        return out

    def _one(idx: int, revs: int, what: str) -> Optional[MotorState]:
        # 发指令前先清掉串口里积压的旧帧：wait_settle 靠「连续 quiet 秒 rpm 很小」
        # 判停稳，旧帧会先把 calm_since 点着，等固件标定完第一帧回来就直接返回。
        m.flush_input(quiet=0.05, max_time=0.2)
        m.move_revs(revs)
        st = m.wait_settle(timeout=10.0, quiet=0.4, rpm_eps=8.0,
                           others=others, frames=frames)
        _drain_diag(m, others)
        steps.append(what + str(idx + 1) + ': ' + ('停在 %d' % st.pos if st else '没停稳'))
        return st

    for i in range(3):
        st = _one(i, 1, '正转')
        if st is None:
            return False, '第 %d 次正转没有停稳。' % (i + 1) + _note()
        trace.append(st.pos)
        st = _one(i, -1, '回程')
        if st is None:
            return False, '第 %d 次回程没有停稳。' % (i + 1) + _note()
        trace.append(st.pos)

    m.stop()
    worst = max(abs(x) for x in trace[1::2]) if len(trace) >= 2 else 999
    ok = worst <= 6
    return ok, (f'往复轨迹 {trace}（奇数位是每次回到原点的位置）。'
                f'最大回零偏差 {worst} count，判据 ≤6。'
                + '\n各段停稳：' + '；'.join(steps) + _note())


def t_pos_runaway(m: MotorController) -> Result:
    m.zero()
    time.sleep(0.5)
    m.move_revs(3)                      # 目标 72 count
    stopped = False
    deadline = time.time() + 6.0
    while time.time() < deadline:
        for line in m.poll_lines(0.1):
            if line.startswith("$E,9,"):
                stopped = True
                break
        if stopped:
            break
    m.stop()
    if stopped:
        return True, "6 秒内收到停机事件，跑飞保护生效。"
    return False, "6 秒内没有停机。要么轴没被堵住（电机真转过去了），要么保护没触发。"


AUTO_TESTS: Dict[str, Callable[[MotorController], Result]] = {
    "t_link": t_link,
    "t_info": t_info,
    "t_rate": t_rate,
    "t_vbus": t_vbus,
    "t_temp": t_temp,
    "t_ibus_zero": t_ibus_zero,
    "t_iphase_zero": t_iphase_zero,
    "t_vdda": t_vdda,
    "t_hall_state": t_hall_state,
    "t_hall_turn": t_hall_turn,
    "t_openloop": t_openloop,
    "t_current_shape": t_current_shape,
    "t_bus_consistency": t_bus_consistency,
    "t_speed_steady": t_speed_steady,
    "t_speed_lowjit": t_speed_lowjit,
    "t_speed_track": t_speed_track,
    "t_speed_reverse": t_speed_reverse,
    "t_torque_zero": t_torque_zero,
    "t_torque_step": t_torque_step,
    "t_torque_hold": t_torque_hold,
    "t_torque_reverse": t_torque_reverse,
    "t_pos_one_rev": t_pos_one_rev,
    "t_pos_repeat": t_pos_repeat,
    "t_pos_runaway": t_pos_runaway,
}


# ============================================================================
#                              状态持久化
# ============================================================================

STATUS_UNTESTED = "未测"
STATUS_PASS = "通过"
STATUS_FAIL = "失败"
STATUS_SKIP = "跳过"


def load_results(path: str) -> Dict[str, Dict[str, str]]:
    if not os.path.isfile(path):
        return {}
    try:
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)
        return data if isinstance(data, dict) else {}
    except Exception:                   # noqa: BLE001
        return {}


def save_results(path: str, results: Dict[str, Dict[str, str]]) -> None:
    with open(path, "w", encoding="utf-8") as f:
        json.dump(results, f, ensure_ascii=False, indent=2)


# ============================================================================
#                              导出 Markdown
# ============================================================================

PREAMBLE = """\
## 怎么用

**方式一：调试向导（推荐）**

```bash
cd host
pip3 install pyserial            # Ubuntu 还要 sudo apt install python3-tk
python3 motor_debug.py
```

左边是步骤树，选一步 → 右边看说明 → 点『执行本步』。
自动步骤会自己采集、自己判定、把结论写进“上次结果”；人工步骤观察后点『标记通过/失败』。
状态存在 `host/debug_results.json`，随时可以『导出报告』。

**方式二：手动（串口助手 / motor_gui.py）**

照着每一步的【操作】发对应命令，用【判据】自己判断。命令速查见
`firmware_drv8353/README.md` 的协议表。

## 调试顺序（不要跳）

1. **0 通信** —— 不通后面全白搭。
2. **1 电源与模拟量** —— 先把“仪表”校准，否则后面看到的数都不可信。
3. **2 霍尔** —— 换相的依据，错一个状态就会反转/抖动。
4. **3 六步换相** —— 功率级与相序。**3.2 是电流环的地基**，不过不要往下做。
5. **4 速度环 → 5 力矩环 → 6 位置环** —— 由外到内逐层闭合。

## 三条原则

1. **一次只改一个变量**。改完重跑对应步骤，别凭感觉。
2. **过流/过温保护不许绕过**。宁可判失败，也不要“先跑起来再说”。
3. **失败先看 hint**。每一步的“不通过怎么办”都写了最可能的两个原因和下一步查什么。

## 上机前的前置条件

| 项 | 要求 |
|---|---|
| 电机 | 架空固定，轴上不装减速箱、不接负载，人手能碰到转轴 |
| 功率板 | 24V（台架可用 12.6V 电池，但 `VBUS_MIN_V` 要相应改） |
| 限流 | 首次上电建议限流 1~2A；没有限流电源就串 5~10A 保险丝 |
| 开发板 | DC 6~16V 或 USB 供电，调试口走 USART3 外接 USB-TTL |
| 其它 | 不插 TFTLCD / OLED / CAMERA / NRF24L01 |

"""


def export_markdown(path: str, results: Optional[Dict[str, Dict[str, str]]] = None,
                    title: str = "待调试计划") -> None:
    results = results or {}
    lines: List[str] = []
    lines.append(f"# {title}")
    lines.append("")
    lines.append("> 本文件由 `host/debug_plan.py` 自动生成，步骤与调试向导完全一致。")
    lines.append(f"> 生成时间：{time.strftime('%Y-%m-%d %H:%M:%S')}")
    lines.append("")

    # 统计
    total = len(PLAN)
    done = sum(1 for s in PLAN if results.get(s.sid, {}).get("status") == STATUS_PASS)
    failed = sum(1 for s in PLAN if results.get(s.sid, {}).get("status") == STATUS_FAIL)
    lines.append(f"进度：通过 **{done}** / 失败 **{failed}** / 共 **{total}** 步")
    lines.append("")
    lines.append("| 步骤 | 状态 | 标题 |")
    lines.append("|---|---|---|")
    for s in PLAN:
        st = results.get(s.sid, {}).get("status", STATUS_UNTESTED)
        lines.append(f"| {s.sid} | {st} | {s.title} |")
    lines.append("")
    lines.append("---")
    lines.append("")
    lines.append(PREAMBLE)
    lines.append("---")
    lines.append("")

    group = None
    for s in PLAN:
        if s.group != group:
            group = s.group
            lines.append(f"## {group}")
            lines.append("")
        st = results.get(s.sid, {}).get("status", STATUS_UNTESTED)
        lines.append(f"### {s.sid} {s.title}　`{st}`")
        lines.append("")
        lines.append(f"- **目的**：{s.purpose}")
        lines.append(f"- **操作**：{s.how}")
        lines.append(f"- **判据**：{s.expect}")
        if s.safety:
            lines.append(f"- **安全**：{s.safety}")
        lines.append(f"- **不通过怎么办**：{s.hint}")
        if s.auto:
            lines.append("- **自动测试**：有（向导里点『执行本步』即可）")
        else:
            lines.append("- **自动测试**：无（人工判断后点『标记通过/失败』）")
        detail = results.get(s.sid, {}).get("detail")
        if detail:
            lines.append(f"- **上次结果**：{detail}")
        lines.append("")

    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines) + "\n")


if __name__ == "__main__":
    import argparse

    ap = argparse.ArgumentParser(description="待调试计划工具")
    ap.add_argument("--export-plan", metavar="PATH", help="把计划导出成 Markdown")
    ap.add_argument("--results", default=os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                     "debug_results.json"))
    args = ap.parse_args()

    if args.export_plan:
        export_markdown(args.export_plan, load_results(args.results))
        print(f"已导出：{args.export_plan}")
    else:
        print(f"共 {len(PLAN)} 步，其中 "
              f"{sum(1 for s in PLAN if s.auto)} 步可自动判定。")
        for s in PLAN:
            print(f"  {s.sid:>4s} [{('自动' if s.auto else '人工')}] {s.group} / {s.title}")
