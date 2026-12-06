"""人机对战驾驶员面板 —— HiveSim 原创布局（非照搬第三方 HUD）。"""
from __future__ import annotations

import tkinter as tk
from typing import Dict

from .manual_binds import HELP_ROWS
from .theme import ACCENT, BLUE, CARD, FG, GOLD, GREEN, MUTED, RED


class DriverPanel:
    """画面左上：紧凑战术条，强调联盟色与 tip 进度。"""

    def __init__(self, canvas: tk.Canvas):
        self.canvas = canvas
        self.visible = True
        self.win = None
        self.lock_on = False
        self.fly_rpm = 0.0
        self.fly_target = 0.0

        self.root = tk.Frame(canvas, bg="#101820", padx=12, pady=10,
                             highlightbackground=ACCENT, highlightthickness=1)

        head = tk.Frame(self.root, bg="#101820")
        head.pack(fill="x")
        self.title = tk.StringVar(value="HiveSim · 红 A")
        self.sub = tk.StringVar(value="人机对战  ·  麦轮")
        tk.Label(head, textvariable=self.title, bg="#101820", fg=ACCENT,
                 font=("Microsoft YaHei UI", 12, "bold")).pack(side="left")
        tk.Label(head, textvariable=self.sub, bg="#101820", fg=MUTED,
                 font=("Consolas", 8)).pack(side="right")

        self.cargo = tk.Frame(self.root, bg="#101820")
        self.cargo.pack(anchor="w", pady=(8, 4))
        tk.Label(self.cargo, text="载荷", bg="#101820", fg=MUTED,
                 font=("Microsoft YaHei UI", 8)).pack(side="left", padx=(0, 6))
        self._slots = []
        for _ in range(4):
            lab = tk.Label(self.cargo, text="□", bg="#101820", fg="#2a3642",
                           font=("Consolas", 14))
            lab.pack(side="left", padx=1)
            self._slots.append(lab)

        self.status = tk.StringVar(value="场地移动")
        tk.Label(self.root, textvariable=self.status, bg="#1a2834", fg=GREEN,
                 font=("Microsoft YaHei UI", 9), padx=8, pady=3).pack(
                     anchor="w", pady=(2, 6))

        aim = tk.Frame(self.root, bg="#101820")
        aim.pack(fill="x")
        self.aim = tk.StringVar(value="瞄准 —")
        self.aim_lab = tk.Label(aim, textvariable=self.aim, bg="#101820",
                                fg=GOLD, font=("Consolas", 10, "bold"))
        self.aim_lab.pack(anchor="w")

        self.mech = tk.StringVar(value="飞轮 EST  0 → 0")
        tk.Label(self.root, textvariable=self.mech, bg="#101820", fg=FG,
                 font=("Consolas", 9)).pack(anchor="w", pady=(4, 0))

        self.hive = tk.StringVar(value="红 HIVE · 上格")
        tk.Label(self.root, textvariable=self.hive, bg="#101820", fg=MUTED,
                 font=("Microsoft YaHei UI", 8)).pack(anchor="w", pady=(6, 0))
        tip_row = tk.Frame(self.root, bg="#101820")
        tip_row.pack(fill="x", pady=(2, 0))
        self.tip = tk.StringVar(value="翻转 0%")
        tk.Label(tip_row, textvariable=self.tip, bg="#101820", fg=GOLD,
                 font=("Consolas", 10, "bold")).pack(side="left")
        self.tip_bar = tk.Canvas(tip_row, width=140, height=7, bg="#1c2730",
                                 highlightthickness=0)
        self.tip_bar.pack(side="right", padx=(8, 0))

        foot = tk.Frame(self.root, bg="#101820")
        foot.pack(fill="x", pady=(8, 0))
        self.shots = tk.StringVar(value="出手 0 · 命中 0")
        self.spd = tk.StringVar(value="0 m/s")
        tk.Label(foot, textvariable=self.shots, bg="#101820", fg=MUTED,
                 font=("Consolas", 8)).pack(side="left")
        tk.Label(foot, textvariable=self.spd, bg="#101820", fg=MUTED,
                 font=("Consolas", 8)).pack(side="right")
        self._place()

    def _place(self) -> None:
        if self.win is None:
            self.win = self.canvas.create_window(14, 14, anchor="nw",
                                                 window=self.root)
        else:
            self.canvas.coords(self.win, 14, 14)
        self.canvas.itemconfigure(
            self.win, state="normal" if self.visible else "hidden")

    def set_visible(self, on: bool) -> None:
        self.visible = bool(on)
        self._place()

    def update(self, snap: Dict) -> None:
        if not self.visible:
            return
        self.title.set(str(snap.get("name", "HiveSim · 红 A")))
        self.sub.set(str(snap.get("meta", "人机对战  ·  麦轮")))
        kinds = list(snap.get("carried_kinds") or [])
        for i, lab in enumerate(self._slots):
            if i < len(kinds):
                kind = kinds[i]
                if "POLLEN" in kind:
                    lab.config(text="●", fg=GOLD)
                elif "NECTAR_red" in kind:
                    lab.config(text="●", fg=RED)
                else:
                    lab.config(text="●", fg=BLUE)
            else:
                lab.config(text="□", fg="#2a3642")

        has_ball = bool(kinds)
        turret_ok = float(snap.get("turret_ok", 1.0)) >= 0.5
        if self.lock_on and has_ball and not turret_ok:
            self.status.set("炮台无解 · 再退远一点")
        elif self.lock_on:
            self.status.set("自动炮台 · 锁 HIVE")
        elif snap.get("has_pollen") or snap.get("has_nectar"):
            self.status.set("有球 · 可投 / 可放花")
        else:
            self.status.set(str(snap.get("zone", "场地移动")))

        err = float(snap.get("aim_err_deg", 99.0))
        pitch = float(snap.get("pitch_deg", 0.0))
        spd = float(snap.get("shot_speed", 0.0))
        on_tgt = abs(err) < 8.0 and turret_ok
        if not has_ball:
            self.aim.set("未载球 · 待命")
            self.aim_lab.config(fg=MUTED)
        elif not turret_ok:
            self.aim.set("不可进格 · 换到正前方站位")
            self.aim_lab.config(fg=GOLD)
        else:
            aim_txt = (f"仰角 {pitch:.0f}° · {spd:.1f} m/s"
                       + (" · 对准" if on_tgt else f" · 偏 {err:+.0f}°"))
            self.aim.set(aim_txt)
            self.aim_lab.config(fg=GREEN if on_tgt else GOLD)

        self.fly_target = float(snap.get("fly_target", 0.0))
        self.fly_rpm += 0.35 * (self.fly_target - self.fly_rpm)
        self.mech.set(f"飞轮 EST  {self.fly_rpm:3.0f} → {self.fly_target:3.0f}")
        self.hive.set(str(snap.get("hive", "红 HIVE · 上格")))
        pct = float(snap.get("tip_pct", 0.0))
        self.tip.set(f"翻转 {pct:.0f}%")
        self.tip_bar.delete("all")
        w = max(0, min(140, int(140 * pct / 100.0)))
        self.tip_bar.create_rectangle(0, 0, w, 7, fill=ACCENT, outline="")
        self.shots.set(f"出手 {snap.get('shots', 0)} · 命中 {snap.get('made', 0)}")
        # snap speed_in_s 仍可用；面板改显示 m/s
        spd_in = float(snap.get("speed_in_s", 0.0))
        self.spd.set(f"{spd_in * 0.0254:.2f} m/s")


class ControlsHelp:
    """HiveSim 键位浮层。"""

    def __init__(self, canvas: tk.Canvas):
        self.canvas = canvas
        self.visible = False
        self.win = None
        self.root = tk.Frame(canvas, bg=CARD, padx=20, pady=16,
                             highlightbackground=ACCENT, highlightthickness=1)
        tk.Label(self.root, text="HiveSim 操控", bg=CARD, fg=ACCENT,
                 font=("Microsoft YaHei UI", 13, "bold")).pack(anchor="w")
        tk.Label(self.root, text="麦轮全向  ·  MANUAL", bg=CARD, fg=MUTED,
                 font=("Consolas", 8)).pack(anchor="w", pady=(0, 10))
        grid = tk.Frame(self.root, bg=CARD)
        grid.pack()
        for keys, label in HELP_ROWS:
            row = tk.Frame(grid, bg=CARD)
            row.pack(anchor="w", pady=1)
            tk.Label(row, text=keys, bg="#1c2730", fg=FG,
                     font=("Consolas", 9), width=12, anchor="center",
                     padx=4, pady=2).pack(side="left")
            tk.Label(row, text=f"  {label}", bg=CARD, fg=MUTED,
                     font=("Microsoft YaHei UI", 9), anchor="w").pack(side="left")
        tk.Label(self.root, text="Team 38361  ·  FTC-HiveSim",
                 bg=CARD, fg="#3d4a56",
                 font=("Consolas", 8)).pack(anchor="e", pady=(12, 0))

    def toggle(self) -> None:
        self.set_visible(not self.visible)

    def set_visible(self, on: bool) -> None:
        self.visible = bool(on)
        cw = max(1, self.canvas.winfo_width())
        ch = max(1, self.canvas.winfo_height())
        if self.win is None:
            self.win = self.canvas.create_window(
                cw // 2, ch // 2, anchor="center", window=self.root)
        else:
            self.canvas.coords(self.win, cw // 2, ch // 2)
        self.canvas.itemconfigure(
            self.win, state="normal" if self.visible else "hidden")
