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

try:
    import serial
except ImportError:
    print("缺少 pyserial：pip3 install pyserial")
    sys.exit(1)

MODE = {0: "STOP", 1: "OPEN", 2: "SPEED", 3: "POS", 4: "TORQUE"}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--send", default="", help="单条命令，如 V300")
    ap.add_argument("--script", default="", help="逗号分隔的多条命令")
    ap.add_argument("--seconds", type=float, default=0, help="运行时长，0=一直跑")
    args = ap.parse_args()

    ser = serial.Serial(args.port, args.baud, timeout=0.2)
    time.sleep(0.3)

    for cmd in [c for c in args.script.split(",") if c.strip()]:
        ser.write((cmd.strip() + "\n").encode())
        time.sleep(0.15)
    if args.send:
        ser.write((args.send + "\n").encode())

    print(f"# 已连接 {args.port} @ {args.baud}")
    print("#   模式   位置    转速    IA     IB     IC     母线A  母线V  温度  占空比  故障")

    t_end = time.time() + args.seconds if args.seconds > 0 else None
    buf = b""
    try:
        while True:
            if t_end and time.time() > t_end:
                break
            buf += ser.read(256)
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                text = line.decode("ascii", errors="replace").strip()
                if text.startswith("$T,"):
                    p = text[3:].split(",")
                    if len(p) != 12:
                        continue
                    ms, mode, pos, rpm10, ia, ib, ic, ibus, vbus, temp10, duty, flags = [int(x) for x in p]
                    print(f"{ms:>8d} {MODE.get(mode, mode):>6s} {pos:>7d} "
                          f"{rpm10/10:>7.1f} {ia/1000:>6.2f} {ib/1000:>6.2f} {ic/1000:>6.2f} "
                          f"{ibus/1000:>6.2f} {vbus/100:>6.2f} {temp10/10:>5.1f} "
                          f"{duty/10:>5.1f}%  0x{flags:04X}")
                elif text.startswith("$E,"):
                    print("  事件:", text[3:])
    except KeyboardInterrupt:
        pass
    finally:
        ser.write(b"S\n")          # 退出前停机，避免电机继续转
        ser.close()
        print("# 已断开（已发送停机）")


if __name__ == "__main__":
    main()
