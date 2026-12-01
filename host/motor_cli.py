#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
命令行版上位机（无图形界面，适合 Ubuntu server / SSH / 后续接 ROS 脚本）

用法：
    python3 motor_cli.py /dev/ttyUSB0                      # 只看遥测
    python3 motor_cli.py COM5 --send "V300"                # 发一条命令后持续打印
    python3 motor_cli.py COM5 --send "P24" --seconds 10    # 跑 10 秒
    python3 motor_cli.py COM5 --script "Z,V300,Q3000"      # 依次发多条

遥测帧格式：$T,ms,mode,pos,rpm10,ia,ib,ic,ibus,vbus,temp10,duty,flags
"""

import argparse
import sys
import time

from motor_api import MotorController


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--send", default="", help="单条命令，如 V300")
    ap.add_argument("--script", default="", help="逗号分隔的多条命令")
    ap.add_argument("--seconds", type=float, default=0, help="运行时长，0=一直跑")
    args = ap.parse_args()

    m = MotorController(args.port, args.baud)
    m.open()

    # 先让固件把遥测抬到 20Hz，命令行看数更顺
    m.set_rate(20)
    time.sleep(0.1)

    for cmd in [c for c in args.script.split(",") if c.strip()]:
        m.send(cmd.strip())
        time.sleep(0.15)
    if args.send:
        m.send(args.send)

    print(f"# 已连接 {args.port} @ {args.baud}")
    print("#    时间  模式      位置     圈数    转速    IA     IB     IC   母线A 母线V  温度  占空比 霍尔  故障")

    t_end = time.time() + args.seconds if args.seconds > 0 else None
    try:
        while True:
            if t_end and time.time() > t_end:
                break
            st = m.read_state(timeout=0.2)
            if st is None:
                continue
            print(f"{st.ms:>8d} {st.mode_name:>6s} {st.pos:>8d} {st.revs:>+8.2f} "
                  f"{st.rpm:>7.1f} {st.ia:>6.2f} {st.ib:>6.2f} {st.ic:>6.2f} "
                  f"{st.ibus:>6.2f} {st.vbus:>6.2f} {st.temp:>5.1f} "
                  f"{st.duty * 100:>5.1f}%  {st.hall_str:>3s}  {st.fault_text}")
    except KeyboardInterrupt:
        pass
    finally:
        m.close()
        print("# 已断开（已发送停机）")


if __name__ == "__main__":
    sys.exit(main())
