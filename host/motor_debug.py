#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
调试向导（Windows / Ubuntu 20.04 通用）

把 `debug_plan.py` 里的 26 个调试步骤做成可点执行的清单：
自动步骤点一下就采集+判定，人工步骤点『标记通过/失败』，状态存到 debug_results.json，
最后可以导出成 Markdown 报告。

运行：
    python3 motor_debug.py

依赖：
    pip3 install pyserial
    Ubuntu 还需要：sudo apt install python3-tk
"""

from __future__ import annotations

import os
import queue
import subprocess
import sys
import threading
import time
import tkinter as tk
from datetime import datetime
from tkinter import filedialog, messagebox, ttk

try:
    from serial.tools import list_ports
except ImportError:                     # pragma: no cover
    list_ports = None

from debug_plan import (AUTO_TESTS, PLAN, STATUS_FAIL, STATUS_PASS, STATUS_SKIP,
                        STATUS_UNTESTED, Step, export_markdown, load_results,
                        save_results)
from motor_api import MotorController

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
RESULTS_PATH = os.path.join(HERE, "debug_results.json")
DOC_PATH = os.path.join(ROOT, "docs", "待调试计划.md")


class DebugApp(tk.Tk):

    def __init__(self):
        super().__init__()
        self.title("BLDC 调试向导 — DRV8353HR + 探索者F407")
        self.geometry("1120x720")
        self.minsize(960, 600)

        self.m: MotorController | None = None
        self.worker: threading.Thread | None = None
        self.busy = False
        self.results = load_results(RESULTS_PATH)
        self.q: queue.Queue = queue.Queue()
        self.step_by_iid: dict[str, Step] = {}
        self.current: Step | None = None

        self._build_ui()
        self._refresh_ports()
        self._refresh_tree()
        self.after(120, self._poll_queue)
        self.protocol("WM_DELETE_WINDOW", self.on_close)

    # ------------------------------------------------------------ UI
    def _build_ui(self):
        # 顶部：串口
        top = ttk.Frame(self, padding=8)
        top.pack(fill="x")

        ttk.Label(top, text="串口").pack(side="left")
        self.port_var = tk.StringVar()
        self.cmb_port = ttk.Combobox(top, textvariable=self.port_var, width=18, state="readonly")
        self.cmb_port.pack(side="left", padx=(4, 6))
        ttk.Button(top, text="刷新", width=6, command=self._refresh_ports).pack(side="left")
        self.btn_conn = ttk.Button(top, text="连接", width=8, command=self._toggle_conn)
        self.btn_conn.pack(side="left", padx=6)

        self.conn_var = tk.StringVar(value="未连接")
        tk.Label(top, textvariable=self.conn_var, fg="#888").pack(side="left", padx=8)

        self.progress_var = tk.StringVar(value="")
        tk.Label(top, textvariable=self.progress_var, font=("", 10, "bold")).pack(side="right")

        # 中部：左树 + 右详情
        body = ttk.Panedwindow(self, orient="horizontal")
        body.pack(fill="both", expand=True, padx=8, pady=(0, 8))

        left = ttk.Frame(body)
        body.add(left, weight=1)

        cols = ("status",)
        self.tree = ttk.Treeview(left, columns=cols, show="tree headings", selectmode="browse")
        self.tree.heading("#0", text="步骤")
        self.tree.heading("status", text="状态")
        self.tree.column("#0", width=250, anchor="w")
        self.tree.column("status", width=60, anchor="center", stretch=False)
        self.tree.tag_configure("pass", foreground="#1a7f37")
        self.tree.tag_configure("fail", foreground="#c0392b")
        self.tree.tag_configure("skip", foreground="#888")
        self.tree.tag_configure("group", font=("", 10, "bold"))

        vsb = ttk.Scrollbar(left, orient="vertical", command=self.tree.yview)
        self.tree.configure(yscrollcommand=vsb.set)
        self.tree.pack(side="left", fill="both", expand=True)
        vsb.pack(side="right", fill="y")
        self.tree.bind("<<TreeviewSelect>>", self._on_select)

        right = ttk.Frame(body)
        body.add(right, weight=2)

        self.detail = tk.Text(right, wrap="word", height=18, font=("", 10),
                              relief="flat", background="#fafafa")
        self.detail.pack(fill="both", expand=True)
        self.detail.configure(state="disabled")

        btn = ttk.Frame(right)
        btn.pack(fill="x", pady=(6, 0))
        self.btn_run = ttk.Button(btn, text="执行本步", width=12, command=self._run_current)
        self.btn_run.pack(side="left")
        ttk.Button(btn, text="标记通过", width=10,
                   command=lambda: self._mark(STATUS_PASS)).pack(side="left", padx=6)
        ttk.Button(btn, text="标记失败", width=10,
                   command=lambda: self._mark(STATUS_FAIL)).pack(side="left")
        ttk.Button(btn, text="跳过", width=8,
                   command=lambda: self._mark(STATUS_SKIP)).pack(side="left", padx=6)

        # 底部：日志 + 工具
        logf = ttk.LabelFrame(self, text="日志", padding=4)
        logf.pack(fill="both", expand=False, padx=8, pady=(0, 4))
        self.txt_log = tk.Text(logf, height=7, font=("Consolas", 9))
        self.txt_log.pack(fill="both", expand=True)

        bar = ttk.Frame(self, padding=(8, 0, 8, 8))
        bar.pack(fill="x")
        ttk.Button(bar, text="导出报告", command=self._export_report).pack(side="left")
        ttk.Button(bar, text="打开计划文档", command=self._open_doc).pack(side="left", padx=6)
        ttk.Button(bar, text="重置状态", command=self._reset).pack(side="left")
        ttk.Button(bar, text="清空日志", command=lambda: self.txt_log.delete("1.0", "end")).pack(side="left", padx=6)
        ttk.Button(bar, text="全部停机", command=self._safe_stop).pack(side="right")

    # ------------------------------------------------------------ 串口
    def _refresh_ports(self):
        ports = []
        if list_ports is not None:
            for p in list_ports.comports():
                ports.append(p.device)
        self.cmb_port["values"] = ports
        if ports and not self.port_var.get():
            self.port_var.set(ports[0])

    def _toggle_conn(self):
        if self.busy:
            return
        if self.m and self.m.is_open:
            try:
                self.m.close()
            except Exception:               # noqa: BLE001
                pass
            self.m = None
            self.btn_conn.config(text="连接")
            self.conn_var.set("未连接")
            self.log("已断开")
            return

        port = self.port_var.get().strip()
        if not port:
            messagebox.showwarning("没有串口", "先在列表里选一个串口")
            return
        try:
            m = MotorController(port)
            m.open()
            info = m.read_info(timeout=1.0)
            self.m = m
            self.btn_conn.config(text="断开")
            self.conn_var.set(f"已连接 {port}")
            self.log(f"已连接 {port}"
                     + (f" · {info}" if info else "（没收到 $I，固件可能是旧版）"))
        except Exception as exc:            # noqa: BLE001
            self.m = None
            self.conn_var.set("未连接")
            messagebox.showerror("连接失败", str(exc))

    # ------------------------------------------------------------ 树
    def _refresh_tree(self):
        sel = self.tree.selection()
        sel_sid = None
        if sel:
            sel_sid = self.step_by_iid.get(sel[0]).sid if sel[0] in self.step_by_iid else None

        self.tree.delete(*self.tree.get_children())
        self.step_by_iid.clear()

        group_iid = None
        group = None
        for s in PLAN:
            if s.group != group:
                group = s.group
                group_iid = self.tree.insert("", "end", text=group, open=True, tags=("group",))
            status = self.results.get(s.sid, {}).get("status", STATUS_UNTESTED)
            tag = {"通过": "pass", "失败": "fail", "跳过": "skip"}.get(status, "")
            iid = self.tree.insert(group_iid, "end", text=f"{s.sid}  {s.title}",
                                   values=(status,), tags=(tag,) if tag else ())
            self.step_by_iid[iid] = s
            if sel_sid and s.sid == sel_sid:
                self.tree.selection_set(iid)

        total = len(PLAN)
        done = sum(1 for s in PLAN if self.results.get(s.sid, {}).get("status") == STATUS_PASS)
        bad = sum(1 for s in PLAN if self.results.get(s.sid, {}).get("status") == STATUS_FAIL)
        self.progress_var.set(f"通过 {done} / 失败 {bad} / 共 {total}")

    def _on_select(self, _evt=None):
        sel = self.tree.selection()
        if not sel:
            return
        s = self.step_by_iid.get(sel[0])
        if s is None:
            return
        self.current = s
        self._show_detail(s)

    def _show_detail(self, s: Step):
        st = self.results.get(s.sid, {})
        status = st.get("status", STATUS_UNTESTED)
        detail = st.get("detail", "")
        when = st.get("time", "")

        lines = [
            f"{s.sid}  {s.title}",
            f"状态：{status}" + (f"　（{when}）" if when else ""),
            "─" * 60,
            f"【目的】{s.purpose}",
            "",
            f"【操作】{s.how}",
            "",
            f"【判据】{s.expect}",
        ]
        if s.safety:
            lines += ["", f"【安全】{s.safety}"]
        lines += ["", f"【不通过怎么办】{s.hint}"]
        if s.auto:
            lines += ["", "【自动测试】有 —— 点下面『执行本步』，会自动采集并判定"]
        else:
            lines += ["", "【自动测试】无 —— 人工观察后点『标记通过 / 标记失败』"]
        if detail:
            lines += ["", "─" * 60, f"上次结果：{detail}"]

        self.detail.configure(state="normal")
        self.detail.delete("1.0", "end")
        self.detail.insert("1.0", "\n".join(lines))
        self.detail.configure(state="disabled")

        self.btn_run.configure(state="normal" if s.auto else "disabled")

    # ------------------------------------------------------------ 执行
    def _run_current(self):
        if self.busy:
            return
        s = self.current
        if s is None or not s.auto:
            return
        if not (self.m and self.m.is_open):
            messagebox.showwarning("未连接", "先连接串口")
            return
        if s.spins:
            if not messagebox.askokcancel(
                    f"{s.sid} {s.title}",
                    "这一步会让电机转动/出力。\n\n"
                    + (s.safety + "\n\n" if s.safety else "")
                    + "确认电机已架空、周围没有人和线缆，继续？"):
                return

        self.busy = True
        self.btn_run.configure(state="disabled")
        self.btn_conn.configure(state="disabled")
        self.progress_var.set(f"执行中：{s.sid} …")
        self.log(f"▶ 开始 {s.sid} {s.title}")

        m = self.m
        fn = AUTO_TESTS[s.auto]

        def work():
            try:
                ok, detail = fn(m)
                self.q.put(("result", s.sid, ok, detail))
            except Exception as exc:        # noqa: BLE001
                self.q.put(("result", s.sid, None, f"执行出错：{exc}"))
            finally:
                try:
                    m.stop()
                except Exception:           # noqa: BLE001
                    pass

        self.worker = threading.Thread(target=work, daemon=True)
        self.worker.start()

    def _poll_queue(self):
        try:
            while True:
                msg = self.q.get_nowait()
                if msg[0] == "result":
                    _, sid, ok, detail = msg
                    self._finish_step(sid, ok, detail)
        except queue.Empty:
            pass
        self.after(120, self._poll_queue)

    def _finish_step(self, sid: str, ok, detail: str):
        self.busy = False
        self.btn_conn.configure(state="normal")
        status = STATUS_UNTESTED if ok is None else (STATUS_PASS if ok else STATUS_FAIL)
        self.results[sid] = {
            "status": status,
            "detail": detail,
            "time": datetime.now().strftime("%m-%d %H:%M:%S"),
        }
        save_results(RESULTS_PATH, self.results)

        flag = "✔ 通过" if ok is True else ("✘ 失败" if ok is False else "⚠ 出错")
        self.log(f"{flag} {sid}：{detail}")
        self.progress_var.set("")

        self._refresh_tree()
        if self.current and self.current.sid == sid:
            self._show_detail(self.current)
            self.btn_run.configure(state="normal" if self.current.auto else "disabled")

    def _mark(self, status: str):
        s = self.current
        if s is None:
            return
        self.results[s.sid] = {
            "status": status,
            "detail": self.results.get(s.sid, {}).get("detail", "（人工标记）"),
            "time": datetime.now().strftime("%m-%d %H:%M:%S"),
        }
        save_results(RESULTS_PATH, self.results)
        self.log(f"人工标记 {s.sid} → {status}")
        self._refresh_tree()
        self._show_detail(s)

    # ------------------------------------------------------------ 工具
    def _safe_stop(self):
        if self.m and self.m.is_open:
            try:
                self.m.stop()
                self.log("已发送停机")
            except Exception as exc:        # noqa: BLE001
                self.log(f"停机失败：{exc}")

    def _export_report(self):
        default = os.path.join(HERE, f"调试报告_{datetime.now():%m%d_%H%M}.md")
        path = filedialog.asksaveasfilename(
            title="导出调试报告", defaultextension=".md",
            initialfile=os.path.basename(default),
            initialdir=HERE,
            filetypes=[("Markdown", "*.md"), ("所有文件", "*.*")])
        if not path:
            return
        try:
            export_markdown(path, self.results, title="电机调试报告")
            self.log(f"已导出报告：{path}")
            messagebox.showinfo("导出完成", path)
        except Exception as exc:            # noqa: BLE001
            messagebox.showerror("导出失败", str(exc))

    def _open_doc(self):
        path = DOC_PATH
        if not os.path.isfile(path):
            export_markdown(path, self.results)
        try:
            if sys.platform.startswith("win"):
                os.startfile(path)          # type: ignore[attr-defined]
            elif sys.platform == "darwin":
                subprocess.Popen(["open", path])
            else:
                subprocess.Popen(["xdg-open", path])
        except Exception as exc:            # noqa: BLE001
            messagebox.showinfo("计划文档位置", f"{path}\n\n（打不开：{exc}）")

    def _reset(self):
        if not messagebox.askyesno("重置", "清空所有步骤的测试状态？"):
            return
        self.results = {}
        save_results(RESULTS_PATH, self.results)
        self._refresh_tree()
        self.log("已重置状态")

    def log(self, text: str):
        ts = time.strftime("%H:%M:%S")
        self.txt_log.insert("end", f"[{ts}] {text}\n")
        self.txt_log.see("end")

    def on_close(self):
        if self.m and self.m.is_open:
            try:
                self.m.close()
            except Exception:               # noqa: BLE001
                pass
        self.destroy()


def main():
    app = DebugApp()
    app.mainloop()


if __name__ == "__main__":
    main()
