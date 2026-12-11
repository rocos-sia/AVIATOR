#!/usr/bin/env python3
"""AVIATOR sine tracking UI; motion stays in the existing gateway and Managed Core."""

import argparse
import signal
import time
import tkinter as tk
from tkinter import filedialog, ttk

from engine import Controller, Experiment, Settings, configuration, default_output


class App:
    def __init__(self, root, path, mode, system):
        self.root = root
        config = configuration(system)
        self.controller = Controller(path)
        self.experiment = Experiment(self.controller, mode, config)
        root.title("AVIATOR · 正弦跟随测试")
        root.geometry("1100x820")
        root.minsize(980, 760)
        style = ttk.Style(root)
        style.theme_use("clam")
        style.configure("TButton", padding=8)
        style.configure("TLabel", font=("sans-serif", 11))
        frame = ttk.Frame(root, padding=20)
        frame.pack(fill="both", expand=True)
        ttk.Label(frame, text="轮盘正弦跟随测试", font=("sans-serif", 22, "bold")).pack(anchor="w")
        ttk.Label(
            frame, text=f"{mode} · 抓握来源：{config['grasp_source']} · {config['robot_path']}"
        ).pack(anchor="w", pady=6)
        ttk.Label(
            frame,
            text="幅值为峰值；以开始时的抓握位置为中心。fake-hand 只模拟双手，机械臂仍真实运动。",
        ).pack(anchor="w")
        self.status = tk.StringVar(value="等待连接")
        ttk.Label(frame, textvariable=self.status).pack(anchor="w", pady=8)
        actions = ttk.Frame(frame)
        actions.pack(fill="x")
        self.operations = {}
        for caption, op in [
            ("Home", "enter_standby"),
            ("抓握", "grasp_wheel"),
            ("松手", "leave_wheel"),
            ("复位错误", "reset_error"),
        ]:
            b = ttk.Button(
                actions,
                text=caption,
                command=lambda op=op: self.perform(lambda: self.controller.operation(op)),
            )
            b.pack(side="left", padx=(0, 8))
            self.operations[op] = b
        form = ttk.Frame(frame)
        form.pack(fill="x", pady=12)
        self.axis = tk.StringVar(value="滚转 / deg")
        self.feedback = tk.StringVar(
            value="轮盘实测 / 仿真" if "MuJoCo" in mode else "关节 FK 估计"
        )
        self.amplitude, self.frequency = tk.StringVar(value="3"), tk.StringVar(value="0.2")
        self.settle, self.cycles = tk.StringVar(value="2"), tk.StringVar(value="3")
        self.inputs = []
        fields = [
            ("运动轴", self.axis, ["滚转 / deg", "推拉 / mm"]),
            ("幅值（° / mm）", self.amplitude, None),
            ("频率（0.05～6 Hz）", self.frequency, None),
            ("稳定周期", self.settle, None),
            ("测量周期", self.cycles, None),
            ("反馈通道", self.feedback, ["关节 FK 估计", "轮盘实测 / 仿真"]),
        ]
        for i, (caption, variable, choices) in enumerate(fields):
            ttk.Label(form, text=caption).grid(row=0, column=i, sticky="w", padx=4)
            widget = (
                ttk.Combobox(
                    form, textvariable=variable, values=choices, state="readonly", width=18
                )
                if choices
                else ttk.Entry(form, textvariable=variable, width=10)
            )
            widget.grid(row=1, column=i, sticky="ew", padx=4, pady=5)
            self.inputs.append((widget, "readonly" if choices else "normal"))
        self.output = tk.StringVar(value=str(default_output()))
        storage = ttk.Frame(frame)
        storage.pack(fill="x")
        ttk.Label(storage, text="CSV 目录").pack(side="left")
        entry = ttk.Entry(storage, textvariable=self.output)
        entry.pack(side="left", fill="x", expand=True, padx=8)
        self.inputs.append((entry, "normal"))
        self.browse = ttk.Button(storage, text="选择目录", command=self.choose)
        self.browse.pack(side="left")
        controls = ttk.Frame(frame)
        controls.pack(fill="x", pady=10)
        self.start_button = ttk.Button(
            controls, text="开始正弦测试", command=lambda: self.perform(self.start)
        )
        self.start_button.pack(side="left", padx=(0, 10))
        self.stop_button = ttk.Button(
            controls, text="停止 / 退出控制", command=lambda: self.perform(self.stop)
        )
        self.stop_button.pack(side="left")
        self.message = tk.StringVar(value=self.experiment.message)
        ttk.Label(frame, textvariable=self.message, wraplength=1030).pack(anchor="w")
        self.result = tk.StringVar(value="相位结果：等待测试完成")
        ttk.Label(
            frame, textvariable=self.result, font=("sans-serif", 12, "bold"), wraplength=1030
        ).pack(anchor="w", pady=8)
        self.canvas = tk.Canvas(frame, background="#122033", highlightthickness=0)
        self.canvas.pack(fill="both", expand=True)
        ttk.Label(
            frame,
            text="蓝色：发送目标　绿色：所选反馈　灰色：内部参考（仅诊断）\n"
            "相位滞后为正表示反馈落后，负值表示超前；单频相位有整周期歧义。FK 估计不等同于轮盘外部实测。",
            wraplength=1030,
        ).pack(anchor="w", pady=(8, 0))
        self.last_draw = 0
        self.last_render = 0
        self.closed = False
        root.protocol("WM_DELETE_WINDOW", self.close)
        signal.signal(signal.SIGTERM, lambda *_: self.close())
        signal.signal(signal.SIGINT, lambda *_: self.close())
        self.update()

    def choose(self):
        directory = filedialog.askdirectory(parent=self.root, initialdir=self.output.get())
        if directory:
            self.output.set(directory)

    def perform(self, action):
        try:
            action()
        except (ValueError, OSError, KeyError, TypeError) as error:
            self.experiment.message = str(error)

    def start(self):
        settings = Settings(
            axis="rotation" if self.axis.get().startswith("滚转") else "translation",
            amplitude=float(self.amplitude.get()),
            frequency=float(self.frequency.get()),
            settle_cycles=int(self.settle.get()),
            measure_cycles=int(self.cycles.get()),
            feedback="wheel_joint_measurement"
            if self.feedback.get().startswith("关节")
            else "wheel_measurement",
        )
        self.experiment.start(settings, self.output.get())
        self.result.set("相位结果：采集中；稳定段结束后计算")

    def stop(self):
        if self.experiment.active:
            self.experiment.finish(False, "用户停止")
        elif self.experiment.stop_deadline is not None:
            self.experiment.check_stop()
        elif self.controller.ready and self.controller.phase == "CONTROL":
            self.controller.operation("exit_control")

    def plot(self):
        canvas = self.canvas
        canvas.delete("all")
        w, h = max(canvas.winfo_width(), 300), max(canvas.winfo_height(), 180)
        rows = self.experiment.rows
        if not rows:
            canvas.create_text(
                w / 2, h / 2, text="抓握就绪后开始测试，曲线将在这里显示", fill="#a3b5ca"
            )
            return
        # Draw a bounded number of points; retain the full record in CSV and analysis.
        step = max(1, len(rows) // 1200)
        points = rows[::step]
        if points[-1] is not rows[-1]:
            points.append(rows[-1])
        low = min(r[k] for r in points for k in ("command", "feedback", "reference"))
        high = max(r[k] for r in points for k in ("command", "feedback", "reference"))
        margin = max((high - low) * 0.1, 0.1)
        low, high = low - margin, high + margin
        end = max(rows[-1]["t_s"], 1.0)
        x = lambda t: 70 + t / end * (w - 95)  # noqa: E731  # Local expression callback retained to preserve existing callable behavior.
        y = lambda v: h - 40 - (v - low) / (high - low) * (h - 65)  # noqa: E731  # Local expression callback retained to preserve existing callable behavior.
        for i in range(6):
            value = low + (high - low) * i / 5
            canvas.create_line(70, y(value), w - 25, y(value), fill="#283b52")
            canvas.create_text(60, y(value), text=f"{value:.2f}", fill="#b6c7da", anchor="e")
            t = end * i / 5
            canvas.create_text(x(t), h - 22, text=f"{t:.1f}", fill="#b6c7da")
        canvas.create_text(w - 40, h - 9, text="t / s", fill="#b6c7da")
        canvas.create_text(8, 12, text=self.experiment.settings.unit, fill="#b6c7da", anchor="w")
        for key, color in [
            ("reference", "#718096"),
            ("command", "#62adff"),
            ("feedback", "#52ddb4"),
        ]:
            coords = [v for r in points for v in (x(r["t_s"]), y(r[key]))]
            if len(coords) >= 4:
                canvas.create_line(*coords, fill=color, width=2)

    def update(self):
        if self.closed:
            return
        c, e = self.controller, self.experiment
        c.tick()
        try:
            e.tick()
        except OSError as error:
            e.message = f"文件保存失败：{error}；已停止输出"
            c.close()
        now = time.monotonic()
        if now - self.last_render >= 0.05:
            self.render()
            self.last_render = now
        self.root.after(5, self.update)

    def render(self):
        c, e = self.controller, self.experiment
        busy = e.active or e.saving or c.pending is not None or e.stop_deadline is not None
        settled = c.state.get("system", {}).get("settled", False)
        self.status.set(f"{c.phase} · {'反馈正常' if c.fresh else '等待 / 反馈过期'} · {c.message}")
        enabled = dict(
            enter_standby=c.phase in ("READY", "STANDBY", "FOLLOWING"),
            grasp_wheel=c.phase == "STANDBY" and settled,
            leave_wheel=c.phase in ("FOLLOWING", "CONTROL"),
            reset_error=c.phase == "ERROR",
        )
        for op, button in self.operations.items():
            button.configure(state="normal" if c.ready and not busy and enabled[op] else "disabled")
        self.start_button.configure(
            state="normal"
            if c.ready and not busy and c.phase == "FOLLOWING" and settled
            else "disabled"
        )
        self.stop_button.configure(
            state="normal" if e.active or c.phase == "CONTROL" else "disabled"
        )
        for widget, normal in self.inputs:
            widget.configure(state="disabled" if busy else normal)
        self.browse.configure(state="disabled" if busy else "normal")
        self.message.set(e.message + ("；正在保存 CSV…" if e.saving and not e.active else ""))
        if e.result:
            r = e.result
            text = (
                f"相位滞后 {r['phase_lag_deg']:+.2f}° · 等效延迟 {r['delay_ms']:+.2f} ms · 幅值比 {r['gain']:.3f}"
                if r["valid"]
                else "相位不可用：" + r["reason"]
            )
            sampling = (
                f" · 反馈 {r['sample_rate_hz']:.1f} Hz / 每周期 {r['samples_per_cycle']:.1f} 点"
                if "sample_rate_hz" in r
                else ""
            )
            self.result.set(f"{text}{sampling}\n数据：{e.directory}")
        if time.monotonic() - self.last_draw > 0.1:
            self.plot()
            self.last_draw = time.monotonic()

    def close(self):
        if self.closed:
            return
        self.closed = True
        try:
            self.experiment.finish(False, "窗口关闭 / 启动器停止")
        finally:
            self.controller.close()
            self.experiment.close_files()
            self.root.destroy()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--socket", required=True)
    parser.add_argument("--mode", default="真机 + 真实双手")
    parser.add_argument("--system-config", required=True)
    args = parser.parse_args()
    App(tk.Tk(), args.socket, args.mode, args.system_config).root.mainloop()
