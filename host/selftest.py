#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
离线自检：不需要硬件，验证协议解析、计划完整性、报告导出。

    python3 selftest.py

为什么要有这个文件：
    上位机改动后没法立刻上机验证，至少要先保证"解析不崩、计划不缺、报告能导出"。
    固件改了字段顺序而这里没跟上，这里会立刻报出来。
"""

import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import debug_plan
import motor_api
from debug_plan import PLAN, STATUS_PASS, export_markdown
from motor_api import parse_info, parse_state

FAILED = 0


def check(name: str, cond: bool, detail: str = "") -> None:
    global FAILED
    if cond:
        print(f"  [ok]   {name}")
    else:
        FAILED += 1
        print(f"  [FAIL] {name}  {detail}")


def test_parse_state():
    print("1) 遥测帧解析")
    line = ("$T,123456,4,48,2995,-7200,6900,150,200,2410,235,180,0,5")
    st = parse_state(line)
    check("13 字段能解析", st is not None)
    if st:
        check("hall = 5 → 101", st.hall_str == "101", st.hall_str)
        check("rpm 299.5", abs(st.rpm - 299.5) < 1e-6, st.rpm)
        check("ia = -7.2A", abs(st.ia + 7.2) < 1e-6, st.ia)
        check("vbus = 24.10V", abs(st.vbus - 24.10) < 1e-6, st.vbus)
        check("duty = 0.180", abs(st.duty - 0.180) < 1e-6, st.duty)
        check("ipeak = 7.2", abs(st.ipeak - 7.2) < 1e-6, st.ipeak)
        check("i_min_phase = 0.15", abs(st.i_min_phase - 0.15) < 1e-6, st.i_min_phase)
        check("霍尔合法", st.hall_valid)
        check("无故障", st.fault_text == "正常", st.fault_text)

    # 旧固件只有 12 字段，必须还能解析（hall = -1）
    old = "$T,1000,2,0,1000,100,-100,0,200,2400,250,180,0"
    st2 = parse_state(old)
    check("12 字段（旧固件）兼容", st2 is not None and st2.hall == -1)

    # 非法霍尔
    st3 = parse_state("$T,1,0,0,0,0,0,0,0,2400,250,0,0,7")
    check("111 判为非法", st3 is not None and not st3.hall_valid)

    # 坏数据
    check("字段数不对返回 None", parse_state("$T,1,2,3") is None)
    check("非 $T 行返回 None", parse_state("$I,1.5,1,2,3,4") is None)
    check("非数字返回 None", parse_state("$T,a,b,c,d,e,f,g,h,i,j,k,l,m") is None)


def test_parse_info():
    print("2) 固件信息帧解析")
    info = parse_info("$I,1.5,3267,4,Dec  1 2026,23:10:00")
    check("能解析", info is not None)
    if info:
        check("版本 1.5", info.ver == "1.5", info.ver)
        check("VDDA 3.267", abs(info.vdda - 3.267) < 1e-6, info.vdda)
        check("极对数 4", info.pole_pairs == 4)
    check("坏行返回 None", parse_info("$I,1.5") is None)


def test_plan():
    print("3) 调试计划完整性")
    check("步骤数 > 20", len(PLAN) > 20, len(PLAN))
    sids = [s.sid for s in PLAN]
    check("步骤 ID 不重复", len(sids) == len(set(sids)))

    missing = [s.sid for s in PLAN if s.auto and s.auto not in debug_plan.AUTO_TESTS]
    check("自动测试函数都存在", not missing, f"缺: {missing}")

    no_doc = [s.sid for s in PLAN if not (s.purpose and s.how and s.expect and s.hint)]
    check("每步都有目的/操作/判据/提示", not no_doc, f"缺: {no_doc}")

    risky = [s.sid for s in PLAN if s.spins and not s.safety and s.auto]
    check("会转电机的步骤都写了安全提示", not risky, f"缺: {risky}")

    n_auto = sum(1 for s in PLAN if s.auto)
    print(f"       共 {len(PLAN)} 步，其中自动 {n_auto} 步 / 人工 {len(PLAN) - n_auto} 步")


def test_export():
    print("4) 报告导出")
    with tempfile.TemporaryDirectory() as td:
        path = os.path.join(td, "plan.md")
        export_markdown(path, {"0.1": {"status": STATUS_PASS, "detail": "模拟结果",
                                       "time": "12-01 23:00:00"}})
        text = open(path, encoding="utf-8").read()
        check("文件生成", os.path.isfile(path))
        check("包含标题", "# 待调试计划" in text)
        check("包含统计", "通过 **1**" in text)
        check("包含每步详情", text.count("**判据**") == len(PLAN),
              text.count("**判据**"))
        check("包含用法说明", "调试向导" in text)


def test_motor_api_offline():
    print("5) 驱动库离线行为")
    m = motor_api.MotorController("COM-NOT-EXIST")
    check("未 open 时 is_open=False", not m.is_open)
    try:
        m.send("S")
        check("未连接发送应抛异常", False)
    except RuntimeError:
        check("未连接发送会抛 RuntimeError", True)

    # 缺少 pyserial 时 open 要给出可读提示，而不是崩在 import
    try:
        m.open()
        check("open 不存在的串口应失败", False)
    except Exception as exc:                # noqa: BLE001
        check("open 失败给出可读错误", "pyserial" in str(exc) or "COM" in str(exc),
              str(exc)[:60])


def main() -> int:
    print("=== 上位机离线自检 ===\n")
    test_parse_state()
    print()
    test_parse_info()
    print()
    test_plan()
    print()
    test_export()
    print()
    test_motor_api_offline()
    print()
    if FAILED:
        print(f"结果：{FAILED} 项失败")
        return 1
    print("结果：全部通过")
    return 0


if __name__ == "__main__":
    sys.exit(main())
