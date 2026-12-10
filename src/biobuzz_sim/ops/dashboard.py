"""本机运维大屏（Tk HUD）+ 独立 OpenGL 观赛窗。

MuJoCo 只做物理；3D 默认由 pygame/OpenGL 绘制。GL 不可用时降级
低分辨率 MuJoCo Renderer → Tk canvas。

    python run_ops.py
"""
from __future__ import annotations

import math
import time
import tkinter as tk
from tkinter import ttk
from typing import Dict, List, Optional, Tuple

import numpy as np
from PIL import Image, ImageTk

from biobuzz_sim.gui.camera import PRESET_LABELS, PRESET_ORDER, letterbox_image
from biobuzz_sim.gui.manual_binds import ManualBinder, tk_key_to_code
from biobuzz_sim.gui.theme import (
    BG, BLUE, FG, GOLD, GREEN, MUTED, PANEL, RED,
)
from biobuzz_sim.match.policies import ManualPolicy
from biobuzz_sim.ops.session import RENDER_H, RENDER_W, MatchSession
from biobuzz_sim.present import try_open_present

VIEW_BG = "#000000"
RAIL = "#121a24"
LINE = "#243041"
CYAN = "#4ec4d9"
AMBER = GOLD


class Sparkline(tk.Canvas):
    def __init__(self, master, color="#4ec4d9", **kw):
        super().__init__(master, height=56, bg=RAIL, highlightthickness=0,
                         **kw)
        self.color = color
        self._data: List[float] = []

    def set_data(self, data: List[float]) -> None:
        self._data = list(data or [])
        self._draw()

    def _draw(self) -> None:
        self.delete("all")
        w = max(self.winfo_width(), 40)
        h = max(self.winfo_height(), 40)
        if len(self._data) < 2:
            self.create_text(w // 2, h // 2, text="—", fill=MUTED,
                             font=("Consolas", 10))
            return
        lo = min(self._data)
        hi = max(self._data)
        span = (hi - lo) or 1.0
        pts = []
        n = len(self._data)
        for i, v in enumerate(self._data):
            x = i * (w - 4) / (n - 1) + 2
            y = h - 4 - (v - lo) / span * (h - 8)
            pts.extend([x, y])
        self.create_line(*pts, fill=self.color, width=1.5, smooth=True)


def _mk_btn(parent, text, cmd, width=8):
    return tk.Button(
        parent, text=text, command=cmd, width=width,
        bg="#182230", fg=FG, activebackground="#243041",
        activeforeground=FG, relief="flat", bd=0,
        font=("Microsoft YaHei UI", 9),
        highlightthickness=1, highlightbackground=LINE,
        highlightcolor=CYAN)


class OpsDashboard:
    def __init__(self, seed: int = 0):
        # 先建 Tk，再尝试独立 OpenGL 观赛窗（失败则降级 MuJoCo Renderer）
        self.root = tk.Tk()
        self.root.title("BIOBUZZ · 本机运维大屏")
        self.root.configure(bg=BG)
        self.root.geometry("1440x900")
        self.root.minsize(1200, 720)
        self.root.update_idletasks()
        self.session = MatchSession(seed=seed, prefer_gl_present=True)
        # 与 Tk 同进程禁止 GLUT（Windows 上会 No valid context / 闪退）
        self.present = try_open_present(width=1440, height=900,
                                        allow_glut=False)
        if self.present is not None:
            self.session.enable_gl_present(True)
            self._status_mode = "OpenGL 观赛大屏 · MuJoCo 仅物理"
            # 观赛窗 1–8 与 Tk 相机预设同步
            self.present.set_preset_callback(self._on_present_preset)
        else:
            self.session.enable_gl_present(False)
            self._status_mode = "MuJoCo Renderer（ops LOD）"
        print(f"[ops] seed={seed} ready  robots="
              f"{list(self.session.runner.world.robots)}  "
              f"present={self._status_mode}", flush=True)

        self.binder = ManualBinder()
        self.photo = None
        self._drag = {"on": False, "x": 0, "y": 0}
        self._hud_t = 0.0
        self._dirty = True
        self._cached_rgb = None
        self._drag_frames = 0
        self._loop_t0 = time.perf_counter()
        self.TARGET_DT = 1.0 / 60.0
        self._cfg_t = 0.0
        self._blit_size: Tuple[int, int] = (0, 0)
        self._resize_blit_t = 0.0
        self._cam_btns: Dict[str, tk.Button] = {}
        self._seat_var = tk.StringVar(value="off")
        self._speed_var = tk.DoubleVar(value=1.0)
        self._seed_var = tk.StringVar(value=str(seed))
        self._java_var = tk.StringVar(value="autoshoot")
        self._accept_key = tk.StringVar(value="all_auto")
        self._status_conn = tk.StringVar(value=self._status_mode)
        self._phase_var = tk.StringVar(value="—")
        self._score_var = tk.StringVar(value="0  :  0")
        self._meta_var = tk.StringVar(value="")
        self._tip_r = tk.StringVar(value="红 TIP 0%")
        self._tip_b = tk.StringVar(value="蓝 TIP 0%")
        self._fly_var = tk.StringVar(value="飞轮 —")
        self._aim_var = tk.StringVar(value="对准 —")
        self._events_var = tk.StringVar(value="")
        self._accept_detail = tk.StringVar(value="")
        self._java_detail = tk.StringVar(value="")
        self._robot_rows: Dict[str, tk.StringVar] = {
            k: tk.StringVar(value=f"{k} —") for k in ("A", "B", "C", "D")
        }
        self._lamps: Dict[str, tk.Label] = {}
        self._gl_hint_id = None

        self._build()
        self._bind_keys()
        self.root.bind("<Configure>", self._on_root_configure)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.after(16, self._loop)

    # ---------------------------------------------------------------- UI
    def _build(self) -> None:
        top = tk.Frame(self.root, bg=BG, height=40)
        top.pack(fill="x", side="top")
        tk.Label(top, text="BIOBUZZ  OPS", bg=BG, fg=CYAN,
                 font=("Segoe UI", 11, "bold")).pack(side="left", padx=(12, 6))
        tk.Label(top, text="Tk 控制台 · 3D 独立 OpenGL（可降级）", bg=BG, fg=MUTED,
                 font=("Microsoft YaHei UI", 9)).pack(side="left")
        tk.Label(top, textvariable=self._status_conn, bg=BG, fg=GREEN,
                 font=("Consolas", 9)).pack(side="right", padx=12)

        body = tk.Frame(self.root, bg=BG)
        body.pack(fill="both", expand=True)

        left = tk.Frame(body, bg=RAIL, width=220)
        left.pack(side="left", fill="y")
        left.pack_propagate(False)
        self._build_left(left)

        center = tk.Frame(body, bg=VIEW_BG)
        center.pack(side="left", fill="both", expand=True)
        self.canvas = tk.Canvas(center, bg=VIEW_BG, highlightthickness=0)
        self.canvas.pack(fill="both", expand=True)
        self._img_id = None
        self.hud = tk.Frame(self.canvas, bg="#000000")
        self.hud_win = self.canvas.create_window(12, 10, anchor="nw",
                                                 window=self.hud)
        tk.Label(self.hud, textvariable=self._phase_var, bg="#000000", fg=AMBER,
                 font=("Consolas", 12, "bold")).pack(anchor="w")
        tk.Label(self.hud, textvariable=self._score_var, bg="#000000", fg=FG,
                 font=("Consolas", 18, "bold")).pack(anchor="w")
        tk.Label(self.hud, textvariable=self._meta_var, bg="#000000", fg="#c5d0dc",
                 font=("Consolas", 9)).pack(anchor="w")

        self.canvas.bind("<ButtonPress-1>", self._orbit_press)
        self.canvas.bind("<B1-Motion>", self._orbit_move)
        self.canvas.bind("<ButtonRelease-1>", self._orbit_release)
        self.canvas.bind("<MouseWheel>", self._orbit_wheel)
        if self.present is not None:
            self._gl_hint_id = self.canvas.create_text(
                24, 80, anchor="nw", fill="#8aa0b5",
                font=("Microsoft YaHei UI", 12),
                text="3D 观赛大屏已弹出（比分/TIP/事件叠在画面上）\n"
                     "拖拽旋转 · 滚轮缩放 · 1–8 相机 · F11 全屏\n"
                     "本窗为控制台：座位 / 倍速 / 验收 / Java AUTO")

        right = tk.Frame(body, bg=RAIL, width=300)
        right.pack(side="right", fill="y")
        right.pack_propagate(False)
        self._build_right(right)

        bottom = tk.Frame(self.root, bg=BG, height=160)
        bottom.pack(fill="x", side="bottom")
        bottom.pack_propagate(False)
        self._build_bottom(bottom)

    def _sect(self, parent, title: str) -> tk.Frame:
        tk.Label(parent, text=title, bg=RAIL, fg=MUTED,
                 font=("Segoe UI", 8, "bold")).pack(anchor="w", pady=(10, 2))
        box = tk.Frame(parent, bg=RAIL)
        box.pack(fill="x")
        return box

    def _build_left(self, parent: tk.Frame) -> None:
        pad = tk.Frame(parent, bg=RAIL)
        pad.pack(fill="both", expand=True, padx=10, pady=6)

        box = self._sect(pad, "仿真")
        row = tk.Frame(box, bg=RAIL)
        row.pack(fill="x")
        _mk_btn(row, "暂停", self._toggle_pause, 6).pack(side="left", padx=1)
        _mk_btn(row, "重开", self._restart, 6).pack(side="left", padx=1)
        tk.Label(box, text="seed", bg=RAIL, fg=MUTED,
                 font=("Consolas", 8)).pack(anchor="w", pady=(6, 0))
        tk.Entry(box, textvariable=self._seed_var, bg="#182230", fg=FG,
                 insertbackground=FG, relief="flat",
                 font=("Consolas", 10)).pack(fill="x")

        box = self._sect(pad, "倍速")
        tk.Scale(box, from_=0.25, to=4.0, resolution=0.25, orient="horizontal",
                 variable=self._speed_var, command=self._on_speed,
                 bg=RAIL, fg=FG, troughcolor="#182230", highlightthickness=0,
                 length=180).pack(fill="x")

        box = self._sect(pad, "人手座位")
        for val, lab in (("off", "关闭"), ("red_a", "红 A"),
                         ("blue_c", "蓝 C"), ("red_ab", "红 A+B")):
            tk.Radiobutton(
                box, text=lab, value=val, variable=self._seat_var,
                command=self._on_seat, bg=RAIL, fg=FG, selectcolor="#182230",
                activebackground=RAIL, activeforeground=FG,
                font=("Microsoft YaHei UI", 9), anchor="w",
            ).pack(fill="x")
        tk.Label(box, text="TELEOP: WASD/QE · 副驾 IJKL/UO\nG=AIM MAP  P=暂停",
                 bg=RAIL, fg=MUTED, justify="left",
                 font=("Consolas", 8)).pack(anchor="w", pady=4)

        box = self._sect(pad, "相机")
        grid = tk.Frame(box, bg=RAIL)
        grid.pack(fill="x")
        for i, name in enumerate(PRESET_ORDER):
            lab = PRESET_LABELS.get(name, name)[:4]
            b = _mk_btn(grid, lab, lambda n=name: self._set_cam(n), 5)
            b.grid(row=i // 4, column=i % 4, padx=1, pady=1)
            self._cam_btns[name] = b

        box = self._sect(pad, "叠加")
        self._aim_btn = _mk_btn(box, "AIM MAP", self._toggle_aim, 12)
        self._aim_btn.pack(anchor="w")

        box = self._sect(pad, "Java AUTO（后台）")
        ttk.Combobox(box, textvariable=self._java_var, state="readonly",
                     values=("autoshoot", "pinpoint", "dual"),
                     width=16).pack(fill="x")
        _mk_btn(box, "跑 Java→26", self._run_java, 12).pack(anchor="w", pady=4)
        tk.Label(box, textvariable=self._java_detail, bg=RAIL, fg=MUTED,
                 wraplength=190, justify="left",
                 font=("Consolas", 8)).pack(anchor="w")

        box = self._sect(pad, "验收自动")
        ttk.Combobox(box, textvariable=self._accept_key, state="readonly",
                     values=("all_auto", "env", "cad_frame", "pytest_manual",
                             "pytest_physics", "java_autoshoot",
                             "java_pinpoint", "java_dual"),
                     width=16).pack(fill="x")
        _mk_btn(box, "跑验收项", self._run_accept, 12).pack(anchor="w", pady=4)

    def _build_right(self, parent: tk.Frame) -> None:
        pad = tk.Frame(parent, bg=RAIL)
        pad.pack(fill="both", expand=True, padx=10, pady=8)

        sc = tk.Frame(pad, bg=RAIL)
        sc.pack(fill="x")
        tk.Label(sc, text="RED", bg=RAIL, fg=RED,
                 font=("Segoe UI", 8, "bold")).grid(row=0, column=0)
        tk.Label(sc, text="BLUE", bg=RAIL, fg=BLUE,
                 font=("Segoe UI", 8, "bold")).grid(row=0, column=2)
        self._score_r = tk.StringVar(value="0")
        self._score_b = tk.StringVar(value="0")
        tk.Label(sc, textvariable=self._score_r, bg=RAIL, fg=RED,
                 font=("Consolas", 28, "bold")).grid(row=1, column=0)
        tk.Label(sc, text=":", bg=RAIL, fg=MUTED,
                 font=("Consolas", 22)).grid(row=1, column=1, padx=8)
        tk.Label(sc, textvariable=self._score_b, bg=RAIL, fg=BLUE,
                 font=("Consolas", 28, "bold")).grid(row=1, column=2)

        tk.Label(pad, textvariable=self._tip_r, bg=RAIL, fg=MUTED,
                 font=("Consolas", 9)).pack(anchor="w", pady=(8, 0))
        self.tip_r_bar = tk.Canvas(pad, height=7, bg="#1c2730",
                                   highlightthickness=0)
        self.tip_r_bar.pack(fill="x", pady=2)
        tk.Label(pad, textvariable=self._tip_b, bg=RAIL, fg=MUTED,
                 font=("Consolas", 9)).pack(anchor="w")
        self.tip_b_bar = tk.Canvas(pad, height=7, bg="#1c2730",
                                   highlightthickness=0)
        self.tip_b_bar.pack(fill="x", pady=2)

        tk.Label(pad, text="四车", bg=RAIL, fg=MUTED,
                 font=("Segoe UI", 8, "bold")).pack(anchor="w", pady=(10, 2))
        for k in ("A", "B", "C", "D"):
            col = RED if k in ("A", "B") else BLUE
            tk.Label(pad, textvariable=self._robot_rows[k], bg=RAIL, fg=col,
                     font=("Consolas", 8), anchor="w",
                     justify="left").pack(fill="x")

        tk.Label(pad, textvariable=self._fly_var, bg=RAIL, fg=FG,
                 font=("Consolas", 9)).pack(anchor="w", pady=(10, 0))
        tk.Label(pad, textvariable=self._aim_var, bg=RAIL, fg=AMBER,
                 font=("Consolas", 9)).pack(anchor="w")

        tk.Label(pad, text="事件", bg=RAIL, fg=MUTED,
                 font=("Segoe UI", 8, "bold")).pack(anchor="w", pady=(10, 2))
        self.events_box = tk.Text(pad, height=8, bg="#0e141c", fg=MUTED,
                                  relief="flat", font=("Consolas", 8),
                                  wrap="word")
        self.events_box.pack(fill="both", expand=True)

    def _build_bottom(self, parent: tk.Frame) -> None:
        charts = tk.Frame(parent, bg=BG)
        charts.pack(side="left", fill="both", expand=True, padx=8, pady=6)
        self.sparks: Dict[str, Sparkline] = {}
        for key, title, color in (
            ("diff", "比分差 R−B", CYAN),
            ("tip", "红 TIP%", AMBER),
            ("spd", "A 车速 m/s", GREEN),
        ):
            card = tk.Frame(charts, bg=RAIL, highlightthickness=1,
                            highlightbackground=LINE)
            card.pack(side="left", fill="both", expand=True, padx=3)
            tk.Label(card, text=title, bg=RAIL, fg=MUTED,
                     font=("Segoe UI", 8)).pack(anchor="w", padx=6, pady=(4, 0))
            sp = Sparkline(card, color=color)
            sp.pack(fill="both", expand=True, padx=4, pady=4)
            self.sparks[key] = sp

        acc = tk.Frame(parent, bg=RAIL, width=420,
                       highlightthickness=1, highlightbackground=LINE)
        acc.pack(side="right", fill="y", padx=(0, 8), pady=6)
        acc.pack_propagate(False)
        tk.Label(acc, text="验收灯", bg=RAIL, fg=MUTED,
                 font=("Segoe UI", 8, "bold")).pack(anchor="w", padx=8, pady=4)
        row = tk.Frame(acc, bg=RAIL)
        row.pack(fill="x", padx=6)
        for key in ("all_auto", "env", "cad_frame", "java_autoshoot",
                    "java_pinpoint", "java_dual"):
            lab = tk.Label(row, text=key[:10], bg="#1a222c", fg=MUTED,
                           font=("Consolas", 7), padx=4, pady=2)
            lab.pack(side="left", padx=2, pady=2)
            self._lamps[key] = lab
        tk.Label(acc, textvariable=self._accept_detail, bg=RAIL, fg=MUTED,
                 wraplength=400, justify="left",
                 font=("Consolas", 8)).pack(anchor="w", padx=8, pady=4)

    # ---------------------------------------------------------------- controls
    def _toggle_pause(self) -> None:
        self.session.toggle_pause()

    def _restart(self) -> None:
        try:
            seed = int(self._seed_var.get())
        except ValueError:
            seed = self.session.seed
        self.session.rebuild(seed=seed)
        self._seat_var.set(self.session.seat)

    def _on_speed(self, _v=None) -> None:
        self.session.set_speed(float(self._speed_var.get()))

    def _on_seat(self) -> None:
        self.session.set_seat(self._seat_var.get())

    def _on_present_preset(self, name: str) -> None:
        """观赛窗快捷键切相机时，同步 session / Tk 高亮。"""
        self.session.set_camera(name)
        for n, b in self._cam_btns.items():
            b.configure(bg="#1e3a4a" if n == name else "#182230",
                        fg=CYAN if n == name else FG)

    def _set_cam(self, name: str) -> None:
        self.session.set_camera(name)
        self._dirty = True
        for n, b in self._cam_btns.items():
            b.configure(bg="#1e3a4a" if n == name else "#182230",
                        fg=CYAN if n == name else FG)

    def _toggle_aim(self) -> None:
        self.session.toggle_aim_map()
        self._dirty = True
        on = self.session.aim_map
        self._aim_btn.configure(
            bg="#1e3a4a" if on else "#182230",
            fg=CYAN if on else FG)

    def _run_java(self) -> None:
        self.session.run_java_async(self._java_var.get())
        self._java_detail.set("running…")

    def _run_accept(self) -> None:
        key = self._accept_key.get()
        self.session.run_accept_async(key)
        if key in self._lamps:
            self._lamps[key].configure(fg=AMBER, text=f"{key[:8]}…")

    # ---------------------------------------------------------------- input
    def _bind_keys(self) -> None:
        self.root.bind("<KeyPress>", self._on_key)
        self.root.bind("<KeyRelease>", self._on_key_up)
        self.root.bind("<FocusOut>", lambda _e: self.binder.blur())

    def _on_key(self, e) -> None:
        code = tk_key_to_code(e)
        if code in ("p", "escape"):
            self._toggle_pause()
            return
        if code == "g":
            self._toggle_aim()
            return
        if code.isdigit() and code != "0":
            idx = int(code) - 1
            if 0 <= idx < len(PRESET_ORDER):
                self._set_cam(PRESET_ORDER[idx])
            return
        if self.session.human_on:
            self.binder.press(code)

    def _on_key_up(self, e) -> None:
        self.binder.release(tk_key_to_code(e))

    def _apply_manual(self) -> None:
        s = self.session
        if not s.human_on or s.runner is None:
            return
        if s.runner.clock.phase != "TELEOP":
            return
        keys = s.human_keys
        if not keys:
            return
        intent = self.binder.poll("primary")
        s.set_manual_axes(keys[0], intent.vx, intent.vy, intent.wz)
        # intake on primary
        ex = s.runner.executors.get(keys[0])
        if ex is not None:
            ex.manual_intake = bool(intent.intake)
            if intent.shoot_edge or intent.force_edge:
                ex.force_fire(loose_deg=50.0)
            if intent.outtake_edge:
                ex.outtake_one()
        if len(keys) >= 2:
            sec = self.binder.poll("secondary")
            s.set_manual_axes(keys[1], sec.vx, sec.vy, sec.wz)

    def _orbit_press(self, e) -> None:
        self._drag.update(on=True, x=e.x, y=e.y)
        self._dirty = True

    def _orbit_move(self, e) -> None:
        if not self._drag["on"]:
            return
        self.session.orbit_drag(e.x - self._drag["x"], e.y - self._drag["y"])
        self._drag.update(x=e.x, y=e.y)
        self._dirty = True

    def _orbit_release(self, _e=None) -> None:
        self._drag["on"] = False
        self._dirty = True

    def _orbit_wheel(self, e) -> None:
        self.session.zoom(0.9 if e.delta > 0 else 1.1)
        self._dirty = True

    def _on_root_configure(self, event) -> None:
        if event.widget is not self.root:
            return
        self._cfg_t = time.perf_counter()

    def _window_moving(self) -> bool:
        """拖动标题栏或拉边框时，Windows 会嵌套处理 Configure。"""
        return (time.perf_counter() - self._cfg_t) < 0.20

    def _blit_cached_throttled(self) -> None:
        if self._cached_rgb is None:
            return
        cw = max(1, self.canvas.winfo_width())
        ch = max(1, self.canvas.winfo_height())
        if (cw, ch) == self._blit_size:
            return
        now = time.perf_counter()
        if now - self._resize_blit_t < 0.08:
            return
        self._resize_blit_t = now
        self._blit(self._cached_rgb)

    # ---------------------------------------------------------------- loop
    def _loop(self) -> None:
        if self._window_moving() and self.present is None:
            try:
                self._blit_cached_throttled()
            except Exception:  # noqa: BLE001
                pass
            self.root.after(16, self._loop)
            return
        t0 = time.perf_counter()
        try:
            self._apply_manual()
            dragging = bool(self._drag["on"])
            catch = 2 if dragging else max(
                2, min(12, int(2 + float(self.session.speed) * 2)))
            self.session.tick(max_catchup=catch)

            if self.present is not None:
                try:
                    if not self.present.poll(self.session.orbit):
                        self._fallback_mujoco("观赛窗已关")
                    else:
                        snap = self.session.pose_snapshot()
                        if snap is not None:
                            self.present.draw(snap, self.session.orbit)
                except Exception as exc:  # noqa: BLE001
                    print(f"[ops] 观赛窗异常，降级：{exc}", flush=True)
                    self._fallback_mujoco("观赛窗异常")
            if self.present is None:
                need_draw = (
                    (not self.session.paused) or self._dirty
                    or self._cached_rgb is None)
                if dragging:
                    self._drag_frames += 1
                    if (self._drag_frames % 3 != 0
                            and self._cached_rgb is not None):
                        need_draw = False
                else:
                    self._drag_frames = 0
                if need_draw:
                    rgb = self.session.render_rgb_array()
                    if rgb is not None:
                        self._cached_rgb = rgb
                        self._blit(rgb)
                        self._dirty = False
                elif self._cached_rgb is not None and self._dirty:
                    self._blit(self._cached_rgb)
                    self._dirty = False
            now = time.perf_counter()
            if now - self._hud_t >= 0.1:
                self._hud_t = now
                self._refresh_hud()
        except Exception:  # noqa: BLE001
            import traceback
            traceback.print_exc()
        elapsed = time.perf_counter() - t0
        delay_ms = int(round((self.TARGET_DT - elapsed) * 1000.0))
        self.root.after(max(1, delay_ms), self._loop)

    def _blit(self, rgb) -> None:
        cw = max(1, self.canvas.winfo_width())
        ch = max(1, self.canvas.winfo_height())
        # 优先按渲染缓冲 letterbox（同尺寸时零缩放）
        img, ox, oy = letterbox_image(rgb, cw, ch)
        self.photo = ImageTk.PhotoImage(img)
        self._blit_size = (cw, ch)
        if self._img_id is None:
            self._img_id = self.canvas.create_image(ox, oy, anchor="nw",
                                                    image=self.photo)
        else:
            self.canvas.itemconfigure(self._img_id, image=self.photo)
            self.canvas.coords(self._img_id, ox, oy)
        self.canvas.coords(self.hud_win, ox + 10, oy + 8)

    def _bar(self, canvas: tk.Canvas, pct: float, fill: str) -> None:
        canvas.delete("all")
        w = max(canvas.winfo_width(), 10)
        h = max(canvas.winfo_height(), 4)
        canvas.create_rectangle(0, 0, w * min(max(pct, 0), 100) / 100.0, h,
                                fill=fill, outline="")

    def _refresh_hud(self) -> None:
        tele = self.session.telemetry()
        phase = tele.get("phase", "—")
        rem = tele.get("remaining", 0)
        sc = tele.get("score") or {}
        self._phase_var.set(f"{phase}  ·  t={tele.get('t', 0):.1f}s  rem={rem:.0f}")
        self._score_var.set(f"{sc.get('red', 0)}  :  {sc.get('blue', 0)}")
        self._score_r.set(str(sc.get("red", 0)))
        self._score_b.set(str(sc.get("blue", 0)))
        tip = tele.get("tip_pct") or {}
        ht = tele.get("hive_tips") or {}
        self._tip_r.set(f"红 TIP载荷 {tip.get('red', 0):.0f}%  ·  tips={ht.get('red', 0)}")
        self._tip_b.set(f"蓝 TIP载荷 {tip.get('blue', 0):.0f}%  ·  tips={ht.get('blue', 0)}")
        self._bar(self.tip_r_bar, float(tip.get("red", 0)), "#e6b35a")
        self._bar(self.tip_b_bar, float(tip.get("blue", 0)), "#4ec4d9")
        seat = tele.get("seat", "off")
        self._meta_var.set(
            f"seed={tele.get('seed')}  ×{tele.get('speed'):g}  "
            f"seat={seat}  cam={tele.get('camera')}  "
            f"{'AIM' if tele.get('aim_map') else '—'}  "
            f"{'PAUSE' if tele.get('paused') else 'RUN'}"
        )
        robots = tele.get("robots") or {}
        for k, var in self._robot_rows.items():
            r = robots.get(k) or {}
            if not r.get("alive"):
                var.set(f"{k} —")
                continue
            var.set(
                f"{k} ({r.get('x'):+.2f},{r.get('y'):+.2f}) "
                f"θ{r.get('yaw_deg'):+.0f}°  v={r.get('speed'):.2f}  "
                f"n={r.get('carried')}"
            )
        prim = tele.get("primary") or {}
        self._fly_var.set(
            f"飞轮 ω={prim.get('fly_omega', 0):.0f}  rpm≈{prim.get('fly_rpm', 0):.0f}  "
            f"shots={prim.get('shots', 0)}"
        )
        self._aim_var.set(
            f"对准 {prim.get('aim_err_deg', 0):+.1f}°  ok={prim.get('turret_ok', 0):.0f}"
        )
        evs = tele.get("events") or []
        self.events_box.delete("1.0", "end")
        for e in reversed(evs):
            self.events_box.insert(
                "end",
                f"{e.get('t', 0):5.1f} {e.get('alliance', '?')[:1]} "
                f"{e.get('kind', ''):12} +{e.get('points', 0)}\n")

        hist = tele.get("history") or {}
        self.sparks["diff"].set_data(hist.get("score_diff") or [])
        self.sparks["tip"].set_data(hist.get("tip_red") or [])
        self.sparks["spd"].set_data(hist.get("speed_a") or [])

        # accept / java lamps
        for key, lab in self._lamps.items():
            st = (tele.get("accept") or {}).get(key) or {}
            state = st.get("state", "····")
            if state == "PASS":
                lab.configure(fg=GREEN, text=f"{key[:8]}✓")
            elif state == "FAIL":
                lab.configure(fg=RED, text=f"{key[:8]}✗")
            elif state == "running":
                lab.configure(fg=AMBER, text=f"{key[:8]}…")
        # detail from latest accept or java
        acc = tele.get("accept") or {}
        java = tele.get("java") or {}
        if java.get("state") and java.get("state") != "idle":
            self._java_detail.set(
                f"{java.get('which', '?')} {java.get('state')}\n"
                f"{(java.get('detail') or '')[:220]}")
        # show last accept detail
        for k in ("all_auto", self._accept_key.get()):
            if k in acc and acc[k].get("detail"):
                self._accept_detail.set(
                    f"[{k}] {acc[k].get('state')}\n{acc[k].get('detail', '')[:350]}")
                break

    def _fallback_mujoco(self, reason: str) -> None:
        try:
            if self.present is not None:
                self.present.close()
        except Exception:  # noqa: BLE001
            pass
        self.present = None
        self.session.enable_gl_present(False)
        self._status_conn.set(f"MuJoCo Renderer（{reason}）")
        if self._gl_hint_id is not None:
            try:
                self.canvas.delete(self._gl_hint_id)
            except Exception:  # noqa: BLE001
                pass
            self._gl_hint_id = None
        self._dirty = True
        self._cached_rgb = None

    def _on_close(self) -> None:
        try:
            if self.present is not None:
                self.present.close()
                self.present = None
        except Exception:  # noqa: BLE001
            pass
        try:
            self.session.close()
        except Exception:  # noqa: BLE001
            pass
        self.root.destroy()

    def run(self) -> None:
        self.root.mainloop()


def run_ops_dashboard(seed: int = 0) -> None:
    OpsDashboard(seed=seed).run()
