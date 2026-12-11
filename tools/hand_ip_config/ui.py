#!/usr/bin/env python3
"""Desktop IP configuration; opening the UI never connects to hardware."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
import sys

from client import DEFAULT_HOST, DEFAULT_PORT, Endpoint, change_ip, ipv4, read_ip, verify_ip


class Window:
    def __init__(self, root, endpoint):
        import tkinter as tk
        from tkinter import ttk
        from tkinter.scrolledtext import ScrolledText

        self.root = root
        self.timeout = endpoint.timeout
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="hand-ip")
        self.future = None
        self.closing = False
        self.after_id = None
        root.title("AVIATOR · 手部 IP 配置")
        root.geometry("820x650")
        root.minsize(760, 620)
        style = ttk.Style(root)
        style.theme_use("clam")
        style.configure("TFrame", background="#edf2f7")
        style.configure("TLabel", background="#edf2f7", foreground="#243449", font=("sans", 11))
        style.configure("Title.TLabel", font=("sans", 23, "bold"))
        style.configure("TButton", font=("sans", 11), padding=(12, 9))
        style.configure("Save.TButton", background="#1e6b55", foreground="white")
        style.map("Save.TButton", background=[("disabled", "#bac9c3"), ("active", "#285e4e")])
        self.host = tk.StringVar(value=endpoint.host)
        self.port = tk.StringVar(value=str(endpoint.port))
        self.unit = tk.StringVar(value=str(endpoint.unit))
        self.new_ip = tk.StringVar()
        self.stored = tk.StringVar(value="尚未读取")
        self.status = tk.StringVar(value="就绪 · 请输入当前地址并读取设备 IP")

        panel = ttk.Frame(root, padding=24)
        panel.pack(fill="both", expand=True)
        ttk.Label(panel, text="手部 IP 配置", style="Title.TLabel").pack(anchor="w")
        ttk.Label(panel, text="读取当前配置 → 写入并保存 → 重新上电 → 验证新地址").pack(
            anchor="w", pady=(6, 16)
        )
        fields = ttk.Frame(panel)
        fields.pack(fill="x")
        fields.columnconfigure(1, weight=1)
        self.entries = []
        for row, (label, variable) in enumerate((
            ("当前连接 IP", self.host), ("TCP 端口", self.port),
            ("单元 ID", self.unit), ("新 IP", self.new_ip),
        )):
            ttk.Label(fields, text=label, width=16).grid(row=row, column=0, sticky="w", pady=5)
            entry = ttk.Entry(fields, textvariable=variable, font=("sans", 12))
            entry.grid(row=row, column=1, sticky="ew", pady=5)
            self.entries.append(entry)
        ttk.Label(panel, textvariable=self.stored).pack(anchor="w", pady=(12, 10))
        toolbar = ttk.Frame(panel)
        toolbar.pack(fill="x")
        self.buttons = {}
        for action, label in (("read", "读取 IP"), ("write", "写入并保存"), ("verify", "验证新 IP")):
            button = ttk.Button(
                toolbar, text=label, command=lambda a=action: self.start(a),
                style="Save.TButton" if action == "write" else "TButton",
            )
            button.pack(side="left", padx=(0, 10))
            self.buttons[action] = button
        ttk.Label(
            panel,
            text="保存会将设备当前参数写入 Flash。请先退出手部控制程序。\n"
                 "新 IP 需重新上电生效；跨网段后，本机网卡须能访问新网段。",
            wraplength=720,
        ).pack(anchor="w", pady=12)
        ttk.Label(panel, textvariable=self.status, wraplength=720).pack(anchor="w", pady=(0, 8))
        self.log = ScrolledText(panel, height=7, wrap="word", font=("sans", 10), state="disabled")
        self.log.pack(fill="both", expand=True)
        root.protocol("WM_DELETE_WINDOW", self.close)

    def append(self, message):
        self.log.configure(state="normal")
        self.log.insert("end", f"{datetime.now():%H:%M:%S}  {message}\n")
        self.log.see("end")
        self.log.configure(state="disabled")

    def busy(self, active):
        for widget in [*self.entries, *self.buttons.values()]:
            widget.configure(state="disabled" if active else "normal")

    def start(self, action):
        if self.future is not None or self.closing:
            return
        try:
            port, unit = int(self.port.get()), int(self.unit.get())
            target = ipv4(self.new_ip.get(), target=True) if action != "read" else None
            endpoint = Endpoint(
                target if action == "verify" else self.host.get(), port, unit, self.timeout
            )
        except ValueError as error:
            self.status.set("输入无效，请检查地址、端口和单元 ID")
            self.append(str(error))
            return
        self.action, self.target, self.endpoint = action, target, endpoint
        self.busy(True)
        self.status.set("正在通信，请稍候…")
        self.append(
            f"{ {'read': '读取', 'write': '写入并保存', 'verify': '验证新地址'}[action] }："
            f"{endpoint.host}:{endpoint.port}"
            + (f" → {target}" if action == "write" else "")
        )
        operation = {"read": read_ip, "write": change_ip, "verify": verify_ip}[action]
        args = (endpoint, target) if action == "write" else (endpoint,)
        self.future = self.pool.submit(operation, *args)
        self.after_id = self.root.after(50, self.poll)

    def poll(self):
        self.after_id = None
        if not self.future.done():
            self.after_id = self.root.after(50, self.poll)
            return
        try:
            result = self.future.result()
            if self.action == "read":
                self.stored.set(f"设备 IP 配置：{result}  ·  连接地址：{self.endpoint.host}")
                message = "读取成功"
                if result != self.endpoint.host:
                    message += "；配置与连接地址不同，可能有待重新上电生效的修改"
            elif self.action == "write":
                self.stored.set(f"设备 IP 配置：{self.target}  ·  待重新上电验证")
                message = f"{result} → {self.target}：写入回读一致，保存指令已应答。"
                message += "请重新上电后点击“验证新 IP”。"
            else:
                self.host.set(result)
                self.stored.set(f"设备 IP 配置：{result}  ·  新地址通信已验证")
                message = f"验证通过：{result} 可访问，设备 IP 配置一致"
            self.status.set(message)
            self.append(message)
        except Exception as error:
            self.stored.set("本次操作未确认 · 请重新读取或验证地址")
            self.status.set("操作未确认，请查看下方日志")
            self.append(str(error))
        finally:
            self.future = None
        if self.closing:
            self.destroy()
        else:
            self.busy(False)

    def close(self):
        self.closing = True
        self.busy(True)
        if self.future is not None:
            self.status.set("等待当前通信完成后关闭…")
        else:
            self.destroy()

    def destroy(self):
        if self.after_id is not None:
            self.root.after_cancel(self.after_id)
        self.pool.shutdown(wait=False)
        self.root.destroy()


def main(argv=None):
    parser = argparse.ArgumentParser(description="通过 Modbus TCP 读取、修改手部 IP（重新上电生效）")
    parser.add_argument("--host", default=DEFAULT_HOST, help="当前设备 IP，默认 %(default)s")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help="TCP 端口，默认 %(default)s")
    parser.add_argument("--unit", type=int, default=1, help="Modbus 单元 ID，默认 %(default)s")
    parser.add_argument("--timeout", type=float, default=2.0, help="每次通信超时秒数，默认 %(default)s")
    args = parser.parse_args(argv)
    try:
        endpoint = Endpoint(args.host, args.port, args.unit, args.timeout)
    except ValueError as error:
        parser.error(str(error))
    try:
        import tkinter as tk
    except ImportError:
        print("缺少 tkinter；Ubuntu 可安装 python3-tk。", file=sys.stderr)
        return 1
    try:
        root = tk.Tk()
    except tk.TclError as error:
        print(f"无法打开桌面界面，请在图形会话中运行：{error}", file=sys.stderr)
        return 1
    Window(root, endpoint)
    root.mainloop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
