#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
BLDC 电机上位机（Windows / Ubuntu 20.04 通用）

依赖：
    pip3 install pyserial
    Ubuntu 还需要：sudo apt install python3-tk

运行：
    python3 motor_gui.py

协议见 firmware_drv8353/README.md：
    下发：P<count> / R<圈> / V<rpm> / Q<mA> / S / Z / F<hz> / M<0..4> / ?
    上行：$T,ms,mode,pos,rpm10,ia,ib,ic,ibus,vbus,temp10,duty,flags
          $E,code,msg
"""

import os
import csv
import time
import queue
import threading
from collections import deque
from datetime import datetime

import tkinter as tk
from tkinter import ttk, messagebox, filedialog

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # pragma: no cover
    serial = None
    list_ports = None

# 协议解析和调试工具共用同一份实现，避免两边字段顺序不一致
from motor_api import parse_state, parse_info

MODE_NAMES = {0: "停止", 1: "开环", 2: "速度", 3: "位置", 4: "力矩"}

FLAG_BITS = [
    (0x0001, "FAULT"),
    (0x0002, "欠压"),
    (0x0004, "过压"),
    (0x0008, "过流"),
    (0x0010, "过温"),
    (0x0020, "堵转"),
    (0x0040, "霍尔异常"),
]


def decode_flags(v: int) -> str:
    if v == 0:
        return "正常"
    return " ".join(name for bit, name in FLAG_BITS if v & bit) or f"0x{v:04X}"


class SerialWorker(threading.Thread):
    """串口读写线程：读到的行塞进队列，主线程只负责界面刷新。"""

    def __init__(self, port: str, baud: int, out_q: queue.Queue):
        super().__init__(daemon=True)
        self.port = port
        self.baud = baud
        self.out_q = out_q
        self._stop = threading.Event()
        self.ser = None
        self._wlock = threading.Lock()

    def run(self):
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0.2)
        except Exception as exc:                      # noqa: BLE001
            self.out_q.put(("error", f"打开串口失败: {exc}"))
            return

        self.out_q.put(("connected", self.port))
        buf = b""
        while not self._stop.is_set():
            try:
                chunk = self.ser.read(256)
            except Exception as exc:                  # noqa: BLE001
                self.out_q.put(("error", f"读串口出错: {exc}"))
                break
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                text = line.decode("gb18030", errors="replace").strip()
                if text:
                    self.out_q.put(("line", text))
        try:
            if self.ser and self.ser.is_open:
                self.ser.close()
        except Exception:                             # noqa: BLE001
            pass
        self.out_q.put(("disconnected", self.port))

    def send(self, text: str):
        if not self.ser or not self.ser.is_open:
            return False
        with self._wlock:
            try:
                self.ser.write((text + "\n").encode("ascii"))
                return True
            except Exception:                         # noqa: BLE001
                return False

    def stop(self):
        # 关窗口/断开连接前先停机：否则电机会在没人看着的情况下继续转。
        try:
            self.send("S")
        except Exception:                             # noqa: BLE001
            pass
        self._stop.set()


class MotorGUI(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("BLDC 电机上位机  ·  DRV8353 + STM32F407")
        self.geometry("1080x680")
        self.minsize(960, 600)

        self.worker = None
        self.q = queue.Queue()
        self.logfile = None
        self.csv_writer = None
        self.csv_fp = None

        # 遥测历史（用于曲线）
        self.hist_t = deque(maxlen=600)
        self.hist_rpm = deque(maxlen=600)
        self.hist_i = deque(maxlen=600)
        self.hist_ibus = deque(maxlen=600)
        self._force_ok = False
        self.t0 = None
        self.last_status = None

        self._build_ui()
        self.refresh_ports()
        self.after(50, self._poll_queue)
        self.after(200, self._redraw_plot)

    # ------------------------------------------------------------------ UI
    def _build_ui(self):
        top = ttk.Frame(self, padding=6)
        top.pack(fill="x")

        ttk.Label(top, text="串口").pack(side="left")
        self.port_var = tk.StringVar()
        self.cmb_port = ttk.Combobox(top, textvariable=self.port_var, width=18, state="readonly")
        self.cmb_port.pack(side="left", padx=4)

        ttk.Button(top, text="刷新", width=6, command=self.refresh_ports).pack(side="left")

        ttk.Label(top, text="波特率").pack(side="left", padx=(10, 2))
        self.baud_var = tk.StringVar(value="115200")
        ttk.Combobox(top, textvariable=self.baud_var, width=8, state="readonly",
                     values=["115200", "230400", "460800"]).pack(side="left")

        self.btn_conn = ttk.Button(top, text="连接", width=8, command=self.toggle_conn)
        self.btn_conn.pack(side="left", padx=8)

        self.led = tk.Canvas(top, width=14, height=14, highlightthickness=0)
        self.led_id = self.led.create_oval(2, 2, 12, 12, fill="#888", outline="")
        self.led.pack(side="left")
        self.conn_var = tk.StringVar(value="未连接")
        ttk.Label(top, textvariable=self.conn_var).pack(side="left", padx=6)

        ttk.Button(top, text="开始记录 CSV", command=self.toggle_csv).pack(side="right")
        self.csv_var = tk.StringVar(value="未记录")
        ttk.Label(top, textvariable=self.csv_var).pack(side="right", padx=6)

        body = ttk.Frame(self, padding=(6, 0))
        body.pack(fill="both", expand=True)

        left = ttk.LabelFrame(body, text="控制", padding=8)
        left.pack(side="left", fill="y")

        # 模式
        box = ttk.LabelFrame(left, text="模式", padding=6)
        box.pack(fill="x", pady=(0, 8))
        for i, (m, name) in enumerate(MODE_NAMES.items()):
            ttk.Button(box, text=name, width=10,
                       command=lambda m=m: self.send(f"M{m}")).grid(row=i // 2, column=i % 2, padx=3, pady=3)

        # 速度
        box = ttk.LabelFrame(left, text="速度 (rpm)", padding=6)
        box.pack(fill="x", pady=(0, 8))
        self.ent_speed = ttk.Entry(box, width=10)
        self.ent_speed.insert(0, "300")
        self.ent_speed.pack(side="left")
        ttk.Button(box, text="发送", width=6,
                   command=lambda: self.send(f"V{self._int(self.ent_speed)}")).pack(side="left", padx=4)

        # 位置：绝对(count) 与 相对(圈) 分开，避免把 count 当成圈数发出去
        box = ttk.LabelFrame(left, text="位置", padding=6)
        box.pack(fill="x", pady=(0, 8))

        ttk.Label(box, text="绝对 count").grid(row=0, column=0, sticky="w")
        self.ent_pos = ttk.Entry(box, width=8)
        self.ent_pos.insert(0, "24")
        self.ent_pos.grid(row=0, column=1, padx=3, pady=2)
        ttk.Button(box, text="走", width=4,
                   command=lambda: self.send(f"P{self._int(self.ent_pos)}")).grid(row=0, column=2)

        ttk.Label(box, text="相对 圈").grid(row=1, column=0, sticky="w")
        self.ent_rev = ttk.Entry(box, width=8)
        self.ent_rev.insert(0, "1")
        self.ent_rev.grid(row=1, column=1, padx=3, pady=2)
        ttk.Button(box, text="走", width=4,
                   command=lambda: self.send(f"R{self._int(self.ent_rev)}")).grid(row=1, column=2)

        # 力矩
        box = ttk.LabelFrame(left, text="力矩 / 相电流 (mA)", padding=6)
        box.pack(fill="x", pady=(0, 8))
        self.ent_trq = ttk.Entry(box, width=10)
        self.ent_trq.insert(0, "3000")
        self.ent_trq.pack(side="left")
        ttk.Button(box, text="发送", width=6,
                   command=lambda: self.send(f"Q{self._int(self.ent_trq)}")).pack(side="left", padx=4)

        # 其它
        box = ttk.LabelFrame(left, text="其它", padding=6)
        box.pack(fill="x")
        ttk.Button(box, text="清零", width=8, command=lambda: self.send("Z")).grid(row=0, column=0, padx=3, pady=3)
        ttk.Button(box, text="停机", width=8, command=lambda: self.send("S")).grid(row=0, column=1, padx=3, pady=3)

        ttk.Label(box, text="遥测 Hz").grid(row=1, column=0, sticky="e", pady=2)
        self.ent_rate = ttk.Entry(box, width=6)
        self.ent_rate.insert(0, "20")
        self.ent_rate.grid(row=1, column=1, sticky="w")
        ttk.Button(box, text="设置", width=6,
                   command=lambda: self.send(f"F{self._int(self.ent_rate)}")).grid(row=1, column=2, padx=2)

        # 整定 / 诊断
        box = ttk.LabelFrame(left, text="电流环整定 / 诊断", padding=6)
        box.pack(fill="x", pady=(8, 0))

        ttk.Label(box, text="Kp×1000").grid(row=0, column=0, sticky="w")
        self.ent_kp = ttk.Entry(box, width=6)
        self.ent_kp.insert(0, "40")
        self.ent_kp.grid(row=0, column=1, padx=3, pady=2)
        ttk.Button(box, text="下发", width=4,
                   command=lambda: self.send(f"A{self._int(self.ent_kp)}")).grid(row=0, column=2)

        ttk.Label(box, text="Ki×1e6").grid(row=1, column=0, sticky="w")
        self.ent_ki = ttk.Entry(box, width=6)
        self.ent_ki.insert(0, "600")
        self.ent_ki.grid(row=1, column=1, padx=3, pady=2)
        ttk.Button(box, text="下发", width=4,
                   command=lambda: self.send(f"B{self._int(self.ent_ki)}")).grid(row=1, column=2)

        ttk.Button(box, text="打印诊断", width=10,
                   command=lambda: self.send("D")).grid(row=2, column=0, columnspan=2,
                                                        padx=3, pady=(4, 2), sticky="w")

        # 右侧
        right = ttk.Frame(body)
        right.pack(side="left", fill="both", expand=True, padx=(8, 0))

        stat = ttk.LabelFrame(right, text="实时状态", padding=8)
        stat.pack(fill="x")

        self.vars = {}
        fields = [("模式", "mode"), ("位置", "pos"), ("转速 rpm", "rpm"),
                  ("IA A", "ia"), ("IB A", "ib"), ("IC A", "ic"),
                  ("相电流峰值 A", "ipeak"), ("力电流 A", "iforce"), ("霍尔", "hall"),
                  ("母线 A", "ibus"), ("母线 V", "vbus"), ("温度 ℃", "temp"),
                  ("占空比", "duty"), ("故障", "flags")]
        for i, (label, key) in enumerate(fields):
            r, c = divmod(i, 6)
            ttk.Label(stat, text=label + "：").grid(row=r, column=c * 2, sticky="e", padx=(6, 0), pady=3)
            var = tk.StringVar(value="--")
            self.vars[key] = var
            tk.Label(stat, textvariable=var, width=10, anchor="w",
                     font=("Consolas", 12, "bold")).grid(row=r, column=c * 2 + 1, sticky="w")

        plot = ttk.LabelFrame(right, text="转速 / 电流", padding=4)
        plot.pack(fill="both", expand=True, pady=(8, 0))
        self.canvas = tk.Canvas(plot, bg="#111", highlightthickness=0)
        self.canvas.pack(fill="both", expand=True)

        logf = ttk.LabelFrame(right, text="日志", padding=4)
        logf.pack(fill="x", pady=(8, 0))
        self.txt_log = tk.Text(logf, height=7, font=("Consolas", 9))
        self.txt_log.pack(fill="x")

        self.protocol("WM_DELETE_WINDOW", self.on_close)
        # Esc = 急停：手上正在捏轴/接线时不用去点按钮
        self.bind("<Escape>", lambda _e: self.send("S"))

    # ------------------------------------------------------------ helpers
    def _int(self, entry, default=0):
        try:
            return int(float(entry.get().strip()))
        except Exception:                             # noqa: BLE001
            return default

    def log(self, text: str):
        ts = time.strftime("%H:%M:%S")
        self.txt_log.insert("end", f"[{ts}] {text}\n")
        self.txt_log.see("end")
        if self.txt_log.index("end-1c").split(".")[0].isdigit():
            lines = int(self.txt_log.index("end-1c").split(".")[0])
            if lines > 400:
                self.txt_log.delete("1.0", "100.0")

    def send(self, text: str):
        if not self.worker:
            self.log("未连接，命令未发送")
            return
        if self.worker.send(text):
            self.log(f"> {text}")
        else:
            self.log("发送失败")

    # ------------------------------------------------------------- serial
    def refresh_ports(self):
        if list_ports is None:
            self.cmb_port["values"] = []
            return
        ports = [p.device for p in list_ports.comports()]
        self.cmb_port["values"] = ports
        if ports and not self.port_var.get():
            self.port_var.set(ports[0])

    def toggle_conn(self):
        if self.worker:
            self.worker.stop()
            self.worker = None
            self.btn_conn.config(text="连接")
            self.conn_var.set("未连接")
            self.led.itemconfig(self.led_id, fill="#888")
            return

        if serial is None:
            messagebox.showerror("缺少依赖", "未安装 pyserial：\n\npip3 install pyserial")
            return

        port = self.port_var.get().strip()
        if not port:
            messagebox.showwarning("提示", "请先选择串口")
            return

        self.worker = SerialWorker(port, int(self.baud_var.get()), self.q)
        self.worker.start()
        self.btn_conn.config(text="断开")

    # --------------------------------------------------------------- loop
    def _poll_queue(self):
        try:
            while True:
                kind, payload = self.q.get_nowait()
                if kind == "line":
                    self._handle_line(payload)
                elif kind == "connected":
                    self.conn_var.set(f"已连接 {payload}")
                    self.led.itemconfig(self.led_id, fill="#2ecc71")
                    self.log(f"已连接 {payload}")
                    self.send("F20")
                elif kind == "disconnected":
                    self.conn_var.set("未连接")
                    self.led.itemconfig(self.led_id, fill="#888")
                    self.log("连接已断开")
                elif kind == "error":
                    self.log(payload)
                    self.worker = None
                    self.btn_conn.config(text="连接")
                    self.conn_var.set("未连接")
                    self.led.itemconfig(self.led_id, fill="#888")
        except queue.Empty:
            pass
        self.after(50, self._poll_queue)

    def _handle_line(self, text: str):
        if text.startswith("$T,"):
            st = parse_state(text)
            if st is None:
                return
            self._update_status(st.ms, st.mode, st.pos, st.rpm, st.ia, st.ib, st.ic,
                                st.ibus, st.vbus, st.temp, st.duty, st.flags, st.hall,
                                st.ifa, st.ifb, st.ifc)
        elif text.startswith("$I,"):
            info = parse_info(text)
            self.log(f"固件信息: {info}" if info else text)
        elif text.startswith("$E,"):
            self.log("事件: " + text[3:])
        else:
            self.log(text)

    def _update_status(self, ms, mode, pos, rpm, ia, ib, ic, ibus, vbus, temp, duty, flags,
                       hall=-1, ifa=0.0, ifb=0.0, ifc=0.0):
        self.vars["mode"].set(MODE_NAMES.get(mode, str(mode)))
        self.vars["pos"].set(str(pos))
        self.vars["rpm"].set(f"{rpm:.1f}")
        self.vars["ia"].set(f"{ia:+.2f}")
        self.vars["ib"].set(f"{ib:+.2f}")
        self.vars["ic"].set(f"{ic:+.2f}")
        self.vars["ipeak"].set(f"{max(abs(ia), abs(ib), abs(ic)):.2f}")

        # 力估计电流 = (|ia|+|ib|+|ic|) 的 12.8ms 平均 / 2
        # 六步换相任何时刻两相导通、大小相等方向相反，所以 (a+b+c)/2 就是
        # 平均导通电流。这一份是 256 点平均，噪声只有相电流的 1/16。
        # 旧固件（$T 13 字段）没有这三个数，全为 0，此时退回相电流峰值。
        iforce = (ifa + ifb + ifc) / 2.0
        self._force_ok = iforce > 0.01
        self.vars["iforce"].set(f"{iforce:.2f}" if self._force_ok else "--")
        if hall < 0:
            self.vars["hall"].set("--")
        else:
            self.vars["hall"].set(f"{(hall >> 2) & 1}{(hall >> 1) & 1}{hall & 1}"
                                  + ("" if hall not in (0, 7) else " !"))
        self.vars["ibus"].set(f"{ibus:.2f}")
        self.vars["vbus"].set(f"{vbus:.2f}")
        self.vars["temp"].set(f"{temp:.1f}")
        self.vars["duty"].set(f"{duty * 100:.1f}%")
        self.vars["flags"].set(decode_flags(flags))

        if self.t0 is None:
            self.t0 = ms
        self.hist_t.append((ms - self.t0) / 1000.0)
        self.hist_rpm.append(rpm)
        # 两条电流曲线分开画：中间带是力电流（无 16 字段时退回相电流峰值），
        # 下面带是母线电流 —— 后者和外部电流表是同一个量，可直接对照。
        self.hist_i.append(iforce if self._force_ok else max(abs(ia), abs(ib), abs(ic)))
        self.hist_ibus.append(ibus)

        if self.csv_writer:
            try:
                self.csv_writer.writerow([ms, mode, pos, f"{rpm:.1f}", f"{ia:.3f}", f"{ib:.3f}",
                                          f"{ic:.3f}", f"{ibus:.3f}", f"{vbus:.2f}",
                                          f"{temp:.1f}", f"{duty:.3f}", flags,
                                          f"{(ifa + ifb + ifc) / 2.0:.3f}"])
            except Exception:                         # noqa: BLE001
                pass

    # --------------------------------------------------------------- plot
    def _redraw_plot(self):
        c = self.canvas
        c.delete("all")
        w = max(c.winfo_width(), 200)
        h = max(c.winfo_height(), 120)

        if len(self.hist_t) < 2:
            c.create_text(w // 2, h // 2, text="等待数据…", fill="#666")
            self.after(200, self._redraw_plot)
            return

        t_max = max(self.hist_t[-1], 1.0)
        t_min = max(0.0, t_max - 60.0)

        def x_of(t):
            return 8 + (t - t_min) / max(t_max - t_min, 0.1) * (w - 16)

        # 三条曲线分三个横带，各自独立量程（母线只有零点几安，和相电流差一个量级，
        # 共用一根轴会把母线压成一条直线）。
        rpm_max = max(max(abs(v) for v in self.hist_rpm), 100.0)
        i_max   = max(max(self.hist_i), 1.0)
        b_max   = max(max(self.hist_ibus), 0.1)

        m = 8.0
        band = (h - 2.0 * m) / 3.0
        tops = [m, m + band, m + 2.0 * band]
        bots = [m + band, m + 2.0 * band, h - m]

        for y in (bots[0], bots[1]):
            c.create_line(8, y, w - 8, y, fill="#2a2a2a")

        # 转速（带内对称缩放）
        cy = (tops[0] + bots[0]) / 2.0
        pts = []
        for t, v in zip(self.hist_t, self.hist_rpm):
            if t < t_min:
                continue
            y = cy - (v / rpm_max) * (band / 2 - 6)
            pts.extend([x_of(t), y])
        if len(pts) >= 4:
            c.create_line(*pts, fill="#4da3ff", width=2)

        def draw_band(hist, vmax, top, bot, color):
            pts = []
            for t, v in zip(self.hist_t, hist):
                if t < t_min:
                    continue
                y = bot - 4 - (v / vmax) * (bot - top - 8)
                pts.extend([x_of(t), y])
            if len(pts) >= 4:
                c.create_line(*pts, fill=color, width=1)

        draw_band([v for v in self.hist_i], i_max, tops[1], bots[1], "#ff9f43")
        draw_band([v for v in self.hist_ibus], b_max, tops[2], bots[2], "#2ecc71")

        c.create_text(12, tops[0] + 10, anchor="w", fill="#4da3ff",
                      text=f"转速 ±{rpm_max:.0f} rpm", font=("Consolas", 9))
        c.create_text(12, tops[1] + 10, anchor="w", fill="#ff9f43",
                      text=("力电流" if self._force_ok else "相电流峰值") + f" 0~{i_max:.2f} A",
                      font=("Consolas", 9))
        c.create_text(12, tops[2] + 10, anchor="w", fill="#2ecc71",
                      text=f"母线电流 0~{b_max:.2f} A", font=("Consolas", 9))
        c.create_text(w - 12, tops[0] + 10, anchor="e", fill="#666",
                      text="最近 60 s", font=("Consolas", 9))

        self.after(100, self._redraw_plot)

    # ---------------------------------------------------------------- csv
    def toggle_csv(self):
        if self.csv_fp:
            self.csv_fp.close()
            self.csv_fp = None
            self.csv_writer = None
            self.csv_var.set("未记录")
            self.log("CSV 记录已停止")
            return

        d = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")
        os.makedirs(d, exist_ok=True)
        name = os.path.join(d, datetime.now().strftime("motor_%Y%m%d_%H%M%S.csv"))
        self.csv_fp = open(name, "w", newline="", encoding="utf-8")
        self.csv_writer = csv.writer(self.csv_fp)
        self.csv_writer.writerow(["ms", "mode", "pos", "rpm", "ia", "ib", "ic",
                                  "ibus", "vbus", "temp", "duty", "flags", "iforce"])
        self.csv_var.set(os.path.basename(name))
        self.log(f"开始记录 {name}")

    def on_close(self):
        if self.worker:
            self.worker.stop()
        if self.csv_fp:
            self.csv_fp.close()
        self.destroy()


if __name__ == "__main__":
    MotorGUI().mainloop()
