"""比赛模式桌面窗口：AI vs AI，实时记分牌 / 时钟 / 相机 / 重开。

    python run_match.py
    python run_match.py --auto examples/auto/red_2bot.json --mode auto-only

人机对战键位对齐 turtle-sim MANUAL V1（勾选「玩家开车」）：
  WASD 开车 · Q/E 转向 · SHIFT/J 进球 · K/CTRL 吐球
  SPACE 投篮 · X 强制开火 · ` 或 H 键位表
  详见 docs/VIEWER.md
"""
from __future__ import annotations

import json
import math
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

try:
    from biobuzz_sim.auto import AutoInterpreter, AutoLoadError, load_auto
    from biobuzz_sim.gui import gamepad as gp
    from biobuzz_sim.gui.driver_panel import ControlsHelp, DriverPanel
    from biobuzz_sim.gui.aim_map import make_overlay
    from biobuzz_sim.gui.human_seats import (
        SEAT_MODES, SEAT_ORDER, alliance_of_key, resolve_seat,
    )
    from biobuzz_sim.gui.manual_binds import ManualBinder, tk_key_to_code
    from biobuzz_sim.match import MatchRunner
    from biobuzz_sim.match.eval import build_policies
    from biobuzz_sim.match.opponents import opponent_names
    from biobuzz_sim.match.actions import Action
    from biobuzz_sim.match.policies import ManualPolicy, PhasePolicy, ScriptedPolicy
except ImportError:                      # 直接跑脚本时把 src/ 加进 sys.path
    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "src"))
    from biobuzz_sim.auto import AutoInterpreter, AutoLoadError, load_auto
    from biobuzz_sim.gui import gamepad as gp
    from biobuzz_sim.gui.driver_panel import ControlsHelp, DriverPanel
    from biobuzz_sim.gui.aim_map import make_overlay
    from biobuzz_sim.gui.human_seats import (
        SEAT_MODES, SEAT_ORDER, alliance_of_key, resolve_seat,
    )
    from biobuzz_sim.gui.manual_binds import ManualBinder, tk_key_to_code
    from biobuzz_sim.match import MatchRunner
    from biobuzz_sim.match.eval import build_policies
    from biobuzz_sim.match.opponents import opponent_names
    from biobuzz_sim.match.actions import Action
    from biobuzz_sim.match.policies import ManualPolicy, PhasePolicy, ScriptedPolicy

W, H = 960, 640
# 固定渲染分辨率（3:2）。窗口只做 letterbox，不重建 Renderer，避免拖窗卡顿/变形。
RENDER_SCALE = 1.0
MAX_RENDER_W, MAX_RENDER_H = 960, 640

from biobuzz_sim.gui.camera import (  # noqa: E402
    CAMERAS, OrbitCam, PRESET_LABELS, PRESET_ORDER, bind_orbit_mouse,
    letterbox_image, render_rgb,
)
from biobuzz_sim.gui.hud import phase_title, recent_events  # noqa: E402
from biobuzz_sim.gui.theme import (  # noqa: E402
    BG, BLUE, BTN_BG, BTN_ON, CARD, FG, GOLD, GREEN, MUTED, PANEL, RED,
)

GUI_BG = BG


class MatchView:
    """渲染 + 相机 + 墙钟节奏（与 Tk 解耦）。"""

    def __init__(self, seed: int = 7, width: int = W, height: int = H,
                 auto_program=None, auto_mode: str = "full",
                 opponent: str = "scripted_v020",
                 render_scale: float = RENDER_SCALE):
        self.seed = int(seed)
        self.opponent = opponent
        self.disp_w, self.disp_h = int(width), int(height)
        self.render_scale = float(render_scale)
        self.W = max(160, int(self.disp_w * self.render_scale))
        self.H = max(120, int(self.disp_h * self.render_scale))
        self.auto_program = auto_program
        self.auto_mode = auto_mode if auto_mode in ("full", "auto_only") else "full"
        self.auto_interp = None
        self.renderer = None
        self.orbit = OrbitCam("overview")
        self.orbit.elev_max = 10.0
        self._build()

    # ------------------------------------------------ 构建 / 重开
    def _make_runner(self) -> MatchRunner:
        prog = self.auto_program
        cand_side = prog.alliance if prog is not None else "red"
        policies = build_policies(self.seed, None, cand_side, self.opponent)

        auto = None
        if prog is not None:
            auto = AutoInterpreter(prog)
            self.auto_interp = auto
            base = policies[prog.alliance]
            if self.auto_mode == "auto_only":
                policies[prog.alliance] = auto
            else:
                policies[prog.alliance] = PhasePolicy(auto, base)

        return MatchRunner(
            seed=self.seed, visuals=True, field_collision=True,
            policies=policies,
            auto_only=(prog is not None and self.auto_mode == "auto_only"),
            auto_policy=auto,
            auto_alliance=(prog.alliance if prog is not None else None),
        )

    def opponent_snapshot(self):
        if self.auto_program is not None:
            opp_key = "blue" if self.auto_program.alliance == "red" else "red"
        else:
            opp_key = "blue"
        pol = self.runner.policies.get(opp_key)
        return pol.snapshot() if hasattr(pol, "snapshot") else None

    def _build(self) -> None:
        self.runner = self._make_runner()
        old = self.renderer
        self.renderer = mujoco.Renderer(self.runner.world.model,
                                       height=self.H, width=self.W)
        if old is not None:
            try:
                old.close()
            except Exception:
                pass
        self.paused = False
        self.speed = 1.0
        self.camera_mode = self.orbit.mode
        self.cam_obj = mujoco.MjvCamera()
        self.cam_obj.type = mujoco.mjtCamera.mjCAMERA_FREE
        self.cam = self.orbit.to_dict()
        self._wall_t0 = time.perf_counter()
        self._dirty = True          # 暂停时仅脏了才重绘 PhotoImage

    def load_auto(self, program) -> None:
        self.auto_program = program
        if getattr(self, "runner", None) is not None:
            self.runner.close()
        self._build()

    def clear_auto(self) -> None:
        self.auto_program = None
        self.auto_interp = None
        if getattr(self, "runner", None) is not None:
            self.runner.close()
        self._build()

    def restart(self, seed: int | None = None) -> None:
        if seed is not None:
            self.seed = int(seed)
        self.runner.close()
        self._build()

    # ------------------------------------------------ 相机
    def set_camera(self, mode: str) -> None:
        if mode == "follow":
            mode = "follow_A"
        if mode not in CAMERAS:
            return
        self.orbit.apply_preset(mode)
        self.camera_mode = self.orbit.mode
        self.cam = self.orbit.to_dict()
        self._dirty = True

    def _sync_cam_dict(self) -> None:
        """拖拽后把 orbit 写回兼容字段 cam。"""
        self.cam = self.orbit.to_dict()
        self.camera_mode = self.orbit.mode

    def render(self, overlays=None):
        # 兼容：外部若改了 view.cam，拉回 orbit
        if abs(self.cam.get("dist", self.orbit.dist) - self.orbit.dist) > 1e-6 \
                or abs(self.cam.get("azimuth", self.orbit.azimuth)
                       - self.orbit.azimuth) > 1e-6:
            self.orbit.sync_from_dict(self.cam)
        img = render_rgb(self.renderer, self.runner.world.data, self.orbit,
                         world=self.runner.world, cam_obj=self.cam_obj,
                         overlays=overlays)
        self._dirty = False
        return img

    def resize(self, w: int, h: int) -> None:
        """只记录画布尺寸，不重建 Renderer（拖窗口时重建会导致严重卡顿）。"""
        self.disp_w, self.disp_h = max(1, int(w)), max(1, int(h))

    def resync_clock(self) -> None:
        """暂停解除 / 改速后重锚墙钟，避免一下子狂追。"""
        sp = max(float(self.speed), 1e-6)
        self._wall_t0 = time.perf_counter() - self.runner.clock.t / sp

    def advance(self, wall_dt: float) -> None:
        """兼容旧接口：按墙钟 dt × 倍速推进。"""
        if not self.paused and not self.runner.finished:
            self.runner.advance(wall_dt * self.speed)

    def tick_realtime(self, max_catchup: int = 4) -> int:
        """墙钟追赶：落后则连步，超前则停（不硬推进，稳帧）。返回本帧推进次数。"""
        if self.paused or self.runner.finished:
            return 0
        sp = max(float(self.speed), 1e-6)
        target = (time.perf_counter() - self._wall_t0) * sp
        steps = 0
        chunk = 1.0 / 60.0
        # 落后太多直接重锚，宁可掉模拟也不卡成幻灯（高倍速时按倍速放宽阈值）
        if target - self.runner.clock.t > max(0.40, 0.25 * sp):
            self.resync_clock()
            return 0
        while (not self.runner.finished
               and self.runner.clock.t + 1e-9 < target
               and steps < max_catchup):
            self.runner.advance(chunk)
            steps += 1
        return steps

    def close(self) -> None:
        self.runner.close()
        try:
            self.renderer.close()
        except Exception:
            pass


# ---------------------------------------------------------------- Tk
def _examples_dir() -> Path:
    """找到仓库里的 examples/auto（安装版可能没有，退回当前目录）。"""
    for base in Path(__file__).resolve().parents:
        cand = base / "examples" / "auto"
        if cand.is_dir():
            return cand
    return Path.cwd()


def _format_issues(exc: AutoLoadError) -> str:
    lines = [f"{i.path or '<root>'}: {i.message}" for i in exc.issues[:12]]
    if len(exc.issues) > 12:
        lines.append(f"… 还有 {len(exc.issues) - 12} 处")
    return "\n".join(lines)


def _report_startup_error(root, exc: BaseException) -> None:
    import traceback
    from tkinter import messagebox

    traceback.print_exc()
    try:
        messagebox.showerror("比赛模式启动失败",
                             f"{type(exc).__name__}: {exc}\n\n"
                             "常见原因：缺依赖 / 显卡不支持 OpenGL。\n"
                             "依赖：pip install mujoco numpy pyyaml pillow")
    except Exception:
        print(exc)
    try:
        root.destroy()
    except Exception:
        pass


def run_match_gui(seed: int = 7, auto_path: str | None = None,
                  auto_mode: str = "full",
                  opponent: str = "scripted_v020",
                  speed: float = 1.0) -> int:
    import tkinter as tk
    from tkinter import filedialog, messagebox
    from PIL import Image, ImageTk

    root = tk.Tk()
    root.withdraw()

    program = None
    if auto_path:
        try:
            program = load_auto(auto_path)
        except AutoLoadError as exc:
            messagebox.showerror(
                "AUTO 程序不合法",
                f"{auto_path}\n\n" + "\n".join(
                    f"{i.path or '<root>'}: {i.message}" for i in exc.issues[:12]))
            root.destroy()
            return 2
        except BaseException as exc:      # noqa: BLE001
            _report_startup_error(root, exc)
            return 1

    try:
        view = MatchView(seed=seed, auto_program=program, auto_mode=auto_mode,
                         opponent=opponent)
    except BaseException as exc:          # noqa: BLE001
        _report_startup_error(root, exc)
        return 1
    view.speed = max(0.1, min(float(speed), 10.0))
    view.resync_clock()
    root.deiconify()
    title = "BIOBUZZ 比赛观赛"
    if program is not None:
        title += f" · AUTO: {program.name}"
    root.title(title)
    root.configure(bg=GUI_BG)
    root.geometry(f"{W}x{H + 280}")
    root.minsize(720, 480)
    root.grid_rowconfigure(0, weight=0)
    root.grid_columnconfigure(0, weight=1)

    # 顶栏 HUD
    hud = tk.Frame(root, bg=CARD)
    hud.grid(row=0, column=0, sticky="ew")
    phase_var = tk.StringVar(value="自动阶段")
    clock_var = tk.StringVar(value="30.0")
    red_var = tk.StringVar(value="0")
    blue_var = tk.StringVar(value="0")
    tip_var = tk.StringVar(value="TIP 0 : 0")
    tk.Label(hud, textvariable=phase_var, font=("Microsoft YaHei UI", 14, "bold"),
             bg=CARD, fg=GOLD).pack(side="left", padx=(16, 8), pady=10)
    tk.Label(hud, textvariable=clock_var, font=("Consolas", 28, "bold"),
             bg=CARD, fg=FG).pack(side="left", padx=4)
    tk.Label(hud, text="s", font=("Consolas", 12), bg=CARD, fg=MUTED).pack(
        side="left")
    score_box = tk.Frame(hud, bg=CARD)
    score_box.pack(side="left", padx=28)
    tk.Label(score_box, textvariable=red_var, font=("Consolas", 26, "bold"),
             bg=CARD, fg=RED).pack(side="left")
    tk.Label(score_box, text=" : ", font=("Consolas", 22, "bold"),
             bg=CARD, fg=MUTED).pack(side="left")
    tk.Label(score_box, textvariable=blue_var, font=("Consolas", 26, "bold"),
             bg=CARD, fg=BLUE).pack(side="left")
    tk.Label(hud, textvariable=tip_var, font=("Consolas", 11),
             bg=CARD, fg=MUTED).pack(side="left", padx=16)
    fps_var = tk.StringVar(value="")
    tk.Label(hud, textvariable=fps_var, font=("Consolas", 10),
             bg=CARD, fg=MUTED).pack(side="right", padx=16)

    canvas = tk.Canvas(root, highlightthickness=0, bg="#000000", width=W, height=H)
    canvas.grid(row=1, column=0, sticky="nsew")
    root.grid_rowconfigure(1, weight=1)

    # 事件条
    event_var = tk.StringVar(value="")
    tk.Label(root, textvariable=event_var, anchor="w", bg=PANEL, fg=GREEN,
             font=("Consolas", 9)).grid(row=2, column=0, sticky="ew",
                                        padx=10, pady=(2, 0))

    panel = tk.Frame(root, bg=GUI_BG)
    panel.grid(row=3, column=0, sticky="ew", padx=10, pady=(4, 8))

    end_overlay = {"item": None, "frame": None}

    def _clear_end_overlay():
        if end_overlay["item"] is not None:
            try:
                canvas.delete(end_overlay["item"])
            except Exception:
                pass
            end_overlay["item"] = None
        if end_overlay["frame"] is not None:
            try:
                end_overlay["frame"].destroy()
            except Exception:
                pass
            end_overlay["frame"] = None

    def _reset_manual_ui():
        manual_var.set(False)
        manual["on"] = False
        view.runner.manual = None
        for ex in view.runner.executors.values():
            ex.human_locked = False
            ex.manual_intake = None
        driver_hud.set_visible(False)
        binder.blur()
        drive_state["made"] = 0
        drive_state["lock"] = False
        driver_hud.lock_on = False

    def mk(parent, text, cmd, primary=False, width=8):
        return tk.Button(parent, text=text, command=cmd, width=width,
                         bg=BTN_ON if primary else BTN_BG, fg="#ffffff",
                         activebackground="#1f2830", activeforeground="#ffffff",
                         relief="flat", font=("Microsoft YaHei UI", 10))

    row = tk.Frame(panel, bg=GUI_BG)
    row.grid(row=0, column=0, columnspan=3, sticky="w", pady=(0, 0))

    def toggle_pause():
        view.paused = not view.paused
        btn_pause.config(text="继续" if view.paused else "暂停")
        if not view.paused:
            view.resync_clock()
        view._dirty = True

    def restart():
        view.restart()
        set_speed(view.speed)
        btn_pause.config(text="暂停")
        _clear_end_overlay()
        if view.auto_program is None:
            _reset_manual_ui()
            view.runner.policies["red"] = ScriptedPolicy("red", view.runner.rng)

    def set_speed(s):
        view.speed = float(s)
        view.resync_clock()
        for b in speed_btns:
            b.config(bg=BTN_ON if abs(b.s - view.speed) < 1e-6 else BTN_BG)

    def cam(mode):
        view.set_camera(mode)
        for k, b in cam_btns.items():
            b.config(bg=BTN_ON if k == view.camera_mode else BTN_BG)

    btn_pause = mk(row, "暂停", toggle_pause)
    btn_pause.pack(side="left", padx=3)
    mk(row, "重开", restart).pack(side="left", padx=3)
    speed_btns = []
    for s, txt in ((0.5, "0.5×"), (1.0, "1×"), (2.0, "2×"), (4.0, "4×")):
        b = mk(row, txt, lambda s=s: set_speed(s), width=5,
               primary=(abs(s - view.speed) < 1e-6))
        b.s = s
        b.pack(side="left", padx=2)
        speed_btns.append(b)
    set_speed(view.speed)
    tk.Label(row, text="  ", bg=GUI_BG).pack(side="left")
    cam_btns = {}
    cam_modes = [("overview", "全景"), ("red", "红HIVE"), ("blue", "蓝HIVE"),
                 ("topdown", "俯视"), ("follow_A", "A"), ("follow_B", "B"),
                 ("follow_C", "C"), ("follow_D", "D")]
    for mode, txt in cam_modes:
        b = mk(row, txt, lambda m=mode: cam(m), width=max(4, len(txt) + 1),
               primary=(mode == "overview"))
        b.pack(side="left", padx=1)
        cam_btns[mode] = b

    # ---- 玩家接管：红A / 蓝C / 红A+B
    manual = {"on": False}
    manual_var = tk.BooleanVar(value=False)
    seat_var = tk.StringVar(value="red_a")
    seat_labels = {k: SEAT_MODES[k][2] for k in SEAT_ORDER}

    driver_hud = DriverPanel(canvas)
    driver_hud.set_visible(False)
    controls_help = ControlsHelp(canvas)
    binder = ManualBinder()
    drive_state = {"lock": False, "cam_i": 0, "made": 0, "ui": True,
                   "aim_map": False, "keys": ("A",), "drive": "A"}

    def _clear_human_locks():
        for ex in view.runner.executors.values():
            ex.human_locked = False
            ex.manual_intake = None

    def _apply_seat(on: bool):
        keys, drive, label = resolve_seat(seat_var.get())
        drive_state["keys"] = keys
        drive_state["drive"] = drive
        _clear_human_locks()
        if not on:
            view.runner.manual = None
            for al in ("red", "blue"):
                view.runner.policies[al] = ScriptedPolicy(al, view.runner.rng)
            manual["on"] = False
            driver_hud.set_visible(False)
            binder.blur()
            return
        view.runner.manual = ManualPolicy(keys, drive_key=drive)
        # 被接管联盟仍挂 ScriptedPolicy，供未接管队友用
        als = {alliance_of_key(k) for k in keys}
        for al in ("red", "blue"):
            if al in als and not isinstance(view.runner.policies.get(al),
                                           ScriptedPolicy):
                view.runner.policies[al] = ScriptedPolicy(al, view.runner.rng)
            elif al not in als:
                view.runner.policies[al] = ScriptedPolicy(al, view.runner.rng)
        for k in keys:
            ex = view.runner.executors.get(k)
            if ex is not None:
                ex.human_locked = True
                ex.manual_intake = False
        manual["on"] = True
        live = view.runner.clock.phase == "TELEOP"
        driver_hud.set_visible(drive_state["ui"] and live)
        driver_hud.title.set(f"HiveSim · {label}")
        binder.blur()

    def toggle_manual():
        if view.auto_program is not None:
            manual_var.set(False)
            return
        _apply_seat(bool(manual_var.get()))

    def on_seat_change(*_a):
        if manual_var.get() and view.auto_program is None:
            _apply_seat(True)

    chk_manual = tk.Checkbutton(row, text="人机", variable=manual_var,
                                command=toggle_manual, bg=GUI_BG, fg="#9fe3b0",
                                selectcolor="#222a33", activebackground=GUI_BG,
                                font=("Microsoft YaHei UI", 10))
    chk_manual.pack(side="left", padx=(12, 0))
    seat_menu = tk.OptionMenu(row, seat_var, *SEAT_ORDER)
    seat_menu.config(bg=BTN_BG, fg="#ffffff", highlightthickness=0,
                     font=("Microsoft YaHei UI", 9))
    seat_menu.pack(side="left", padx=(4, 0))
    # 显示中文标签
    def _sync_seat_label(*_a):
        lab = seat_labels.get(seat_var.get(), seat_var.get())
        manual_hint.set(f"{lab}  ·  TELEOP  ·  `键位  ·  G地图")
    seat_var.trace_add("write", lambda *_: (on_seat_change(), _sync_seat_label()))
    manual_hint = tk.StringVar(value="红A  ·  TELEOP  ·  `键位  ·  G地图")
    tk.Label(row, textvariable=manual_hint, bg=GUI_BG, fg="#6d7883",
             font=("Consolas", 9)).pack(side="left", padx=(6, 0))

    # ---- AUTO 程序：载入 / 模式 / 导出
    auto_row = tk.Frame(panel, bg=GUI_BG)
    auto_row.grid(row=2, column=0, columnspan=3, sticky="w", pady=(8, 0))

    auto_var = tk.StringVar()
    auto_detail = tk.StringVar()
    mode_var = tk.StringVar(value=view.auto_mode)

    def _refresh_auto_labels():
        prog = view.auto_program
        if prog is None:
            auto_var.set("AUTO：未载入（纯 AI 对 AI）")
            auto_detail.set("")
            return
        mode_txt = ("只跑 AUTO 30 s" if view.auto_mode == "auto_only"
                    else "AUTO 30 s + AI 接管整场")
        auto_var.set(f"AUTO：{prog.name} · {prog.alliance} 联盟 · {mode_txt}")
        auto_detail.set(f"文件 {prog.source}    指纹 {prog.fingerprint}    "
                        f"{prog.total_steps()} 步")

    def _apply_program(prog) -> None:
        view.auto_mode = "auto_only" if mode_var.get() == "auto_only" else "full"
        view.load_auto(prog)
        set_speed(view.speed)
        view.paused = False
        btn_pause.config(text="暂停")
        _clear_end_overlay()
        _reset_manual_ui()
        chk_manual.config(state="disabled")
        root.title(f"BIOBUZZ 比赛观赛 · AUTO: {prog.name}")
        _refresh_auto_labels()

    def load_auto_file() -> None:
        path = filedialog.askopenfilename(
            title="选择 AUTO 程序", initialdir=str(_examples_dir()),
            filetypes=[("AUTO 程序", "*.json *.yaml *.yml"),
                       ("所有文件", "*.*")])
        if not path:
            return
        try:
            prog = load_auto(path)
        except AutoLoadError as exc:
            messagebox.showerror("AUTO 程序不合法",
                                 f"{path}\n\n{_format_issues(exc)}")
            return
        except BaseException as exc:      # noqa: BLE001
            messagebox.showerror("AUTO 程序读取失败",
                                 f"{path}\n\n{type(exc).__name__}: {exc}")
            return
        _apply_program(prog)

    def clear_auto() -> None:
        view.auto_mode = "full"
        mode_var.set("full")
        view.clear_auto()
        set_speed(view.speed)
        btn_pause.config(text="暂停")
        _clear_end_overlay()
        _reset_manual_ui()
        chk_manual.config(state="normal")
        _refresh_auto_labels()
        root.title("BIOBUZZ 比赛观赛")

    def change_mode() -> None:
        if view.auto_program is None:
            return
        _apply_program(view.auto_program)

    def export_report() -> None:
        r = view.runner
        payload = {
            "auto": r.auto_result(),
            "match": r.result(),
            "program": (view.auto_program.as_dict()
                        if view.auto_program is not None else None),
        }
        path = filedialog.asksaveasfilename(
            title="导出 AUTO 报告", defaultextension=".json",
            initialfile="auto_report.json",
            filetypes=[("JSON", "*.json")])
        if not path:
            return
        try:
            Path(path).write_text(
                json.dumps(payload, ensure_ascii=False, indent=2),
                encoding="utf-8")
        except OSError as exc:
            messagebox.showerror("导出失败", f"{path}\n\n{exc}")
            return
        messagebox.showinfo("导出完成", f"报告已写入\n{path}")

    mk(auto_row, "载入 AUTO 程序…", load_auto_file, primary=True,
       width=16).pack(side="left", padx=(0, 3))
    mk(auto_row, "清除", clear_auto, width=6).pack(side="left", padx=3)
    for val, txt in (("auto_only", "只跑 AUTO"), ("full", "AUTO + AI")):
        tk.Radiobutton(auto_row, text=txt, variable=mode_var, value=val,
                       command=change_mode, bg=GUI_BG, fg="#ffffff",
                       selectcolor="#222a33", activebackground=GUI_BG,
                       activeforeground="#ffffff",
                       font=("Microsoft YaHei UI", 10)).pack(side="left", padx=4)
    mk(auto_row, "导出报告", export_report, width=9).pack(side="left", padx=(12, 3))
    tk.Label(auto_row, textvariable=auto_var, bg=GUI_BG, fg="#9fe3b0",
             font=("Microsoft YaHei UI", 10)).pack(side="left", padx=(12, 0))
    tk.Label(panel, textvariable=auto_detail, bg=GUI_BG, fg="#6d7883",
             font=("Consolas", 9)).grid(row=3, column=0, columnspan=3,
                                        sticky="w", pady=(2, 0))

    # ---- 对手策略（M1/M2）：换一个会反应的对手
    opp_row = tk.Frame(panel, bg=GUI_BG)
    opp_row.grid(row=4, column=0, columnspan=3, sticky="w", pady=(6, 0))
    tk.Label(opp_row, text="对手", bg=GUI_BG, fg="#8b959f",
             font=("Microsoft YaHei UI", 10)).pack(side="left", padx=(0, 6))
    opp_var = tk.StringVar(value=view.opponent)
    opp_menu = tk.OptionMenu(opp_row, opp_var, *opponent_names())
    opp_menu.configure(bg=BTN_BG, fg="#ffffff", activebackground="#1f2830",
                       activeforeground="#ffffff", relief="flat",
                       highlightthickness=0, font=("Microsoft YaHei UI", 10),
                       width=18)
    opp_menu["menu"].configure(bg=BTN_BG, fg="#ffffff",
                               font=("Microsoft YaHei UI", 10))
    opp_menu.pack(side="left")

    opp_info = tk.StringVar(value="")

    def change_opponent(*_):
        new_opp = opp_var.get()
        if new_opp == view.opponent:
            return
        view.opponent = new_opp
        view.restart()
        set_speed(view.speed)
        btn_pause.config(text="暂停")
        _clear_end_overlay()
        _reset_manual_ui()
        _refresh_auto_labels()

    opp_var.trace_add("write", change_opponent)
    tk.Label(opp_row, textvariable=opp_info, bg=GUI_BG, fg="#9fe3b0",
             font=("Consolas", 9)).pack(side="left", padx=(12, 0))

    _refresh_auto_labels()
    if view.auto_program is not None:
        chk_manual.config(state="disabled")

    # ---- 键盘 / 手柄：MANUAL V1（turtle-sim）
    def _driver_snapshot():
        w = view.runner.world
        key = drive_state.get("drive", "A")
        r = w.robots[key]
        al = alliance_of_key(key)
        kinds = []
        for bid in r.carried:
            kinds.append(w.elements[bid]['kind'])
        load = 0.0
        up = w.up_cell_index(al)
        for b, rec in w.elements.items():
            if rec.get('carried') or rec.get('disabled'):
                continue
            if w._inside_cell(al, b, up, strict=True):
                load += float(rec.get('mass', 0.0))
        tip_pct = 100.0 * load / max(1e-6, w.tip_mass_kg)
        ex = view.runner.executors[key]
        err = math.degrees(ex._aim_error())
        adr = w._qvel_adr(r.body)
        spd = float(np.linalg.norm(w.data.qvel[adr:adr+2]))
        lab = SEAT_MODES.get(seat_var.get(), SEAT_MODES["red_a"])[2]
        return {
            "name": f"HiveSim · {lab}",
            "meta": "人机对战  ·  麦轮",
            "carried_kinds": kinds,
            "zone": ("自动炮台 · 锁 HIVE" if drive_state["lock"]
                     else "场地移动"),
            "has_pollen": any("POLLEN" in k for k in kinds),
            "has_nectar": any(k.startswith("NECTAR") for k in kinds),
            "aim_err_deg": err,
            "pitch_deg": float(math.degrees(ex.turret.get("pitch", 0.0)))
            if kinds else 0.0,
            "shot_speed": float(ex.turret.get("speed", 0.0)) if kinds else 0.0,
            "fly_target": (
                float(ex.compute_turret()["rpm"]) if kinds else
                driver_hud.fly_rpm * 0.9),
            "turret_ok": (float(ex.turret.get("ok", 0.0)) if kinds else 0.0),
            "hive": f"{'红' if al=='red' else '蓝'} HIVE · 上格 {up}",
            "tip_pct": tip_pct,
            "shots": ex.shots,
            "made": drive_state["made"],
            "speed_in_s": spd / 0.0254,
        }

    def _manual_live() -> bool:
        """勾选了人机对战，且当前是 TELEOP。"""
        return (manual["on"] and view.runner.manual is not None
                and view.runner.clock.phase == "TELEOP")

    def _apply_manual_intent() -> None:
        m = view.runner.manual
        if not manual["on"] or m is None:
            return
        if view.runner.clock.phase != "TELEOP":
            # AUTO / 换场：清摇杆，不抢 AI
            for hk in drive_state.get("keys", ("A",)):
                m.set_axes(0.0, 0.0, 0.0, key=hk)
                ex0 = view.runner.executors.get(hk)
                if ex0 is not None:
                    ex0.manual_intake = False
            binder.blur()
            return
        keys = drive_state.get("keys", ("A",))
        drive = drive_state.get("drive", keys[0])
        intent = binder.poll("primary")
        vx, vy, wz = intent.vx, intent.vy, intent.wz
        pad = gp.read_axes(0)
        if pad is not None:
            lx, ly, rx = pad
            vx = float(np.clip(vx / ManualPolicy.MAX_VX + ly, -1.0, 1.0)
                       * ManualPolicy.MAX_VX)
            vy = float(np.clip(vy / ManualPolicy.MAX_VY - lx, -1.0, 1.0)
                       * ManualPolicy.MAX_VY)
            wz = float(np.clip(wz / ManualPolicy.MAX_WZ - rx, -1.0, 1.0)
                       * ManualPolicy.MAX_WZ)
        ex = view.runner.executors[drive]
        # 自动炮台：解弹道 + 飞轮 EST；锁定时持续对准格口
        sol = ex.compute_turret() if ex.robot.carried else None
        if drive_state["lock"] and ex.robot.carried:
            err = ex._aim_error()
            assist = float(np.clip(3.0 * err, -ManualPolicy.MAX_WZ,
                                   ManualPolicy.MAX_WZ))
            if abs(vx) + abs(vy) + abs(wz) < 1e-6:
                wz = assist
            else:
                wz = float(np.clip(wz + 0.7 * assist,
                                   -ManualPolicy.MAX_WZ, ManualPolicy.MAX_WZ))
            if intent.aim_nudge:
                wz += intent.aim_nudge * 1.2
            if sol is not None:
                driver_hud.fly_target = float(sol["rpm"])
        elif intent.aim_nudge and drive_state["lock"]:
            wz += intent.aim_nudge * 1.2
        elif sol is not None:
            # 未锁定也预热飞轮到当前解
            driver_hud.fly_target = float(sol["rpm"]) * 0.85
        m.set_axes(vx=vx, vy=vy, wz=wz, key=drive)
        ex.human_locked = True
        ex.manual_intake = bool(intent.intake)
        # 红双车：副驾 IJKL/UO
        if len(keys) >= 2:
            sec = binder.poll("secondary")
            m.set_axes(vx=sec.vx, vy=sec.vy, wz=sec.wz, key=keys[1])
            ex2 = view.runner.executors.get(keys[1])
            if ex2 is not None:
                ex2.human_locked = True

        obs = view.runner.obs or view.runner.observe()
        if not view.paused:
            if intent.shoot_edge or intent.force_edge:
                # SPACE/X：就地出手（弹道解），绝不切到 shoot 站位 AI
                before = ex.shots
                loose = 55.0 if drive_state["lock"] else 45.0
                if ex.force_fire(loose_deg=loose):
                    if ex.shots > before:
                        drive_state['made'] += 1
                if sol is not None:
                    driver_hud.fly_target = float(sol["rpm"])
            elif intent.outtake_edge:
                ex.outtake_one()
            elif intent.flower_edge and obs.flowers:
                # 找最近的花，够得到才放，不开过去
                p = view.runner.world.data.xpos[view.runner.world.robots[drive].body]
                fl = min(obs.flowers,
                         key=lambda f: (f.x - p[0]) ** 2 + (f.y - p[1]) ** 2)
                if (fl.x - p[0]) ** 2 + (fl.y - p[1]) ** 2 < 0.55 ** 2:
                    ex._maybe_place_flower((fl.x, fl.y))
        if intent.lock_edge:
            drive_state['lock'] = not drive_state['lock']
            driver_hud.lock_on = drive_state['lock']
        if intent.camera_edge:
            drive_state['cam_i'] = (drive_state['cam_i'] + 1) % len(PRESET_ORDER)
            cam(PRESET_ORDER[drive_state['cam_i']])
        if intent.pause_edge:
            toggle_pause()
        if intent.hide_ui_edge:
            drive_state['ui'] = not drive_state['ui']
            driver_hud.set_visible(drive_state['ui'] and manual['on'])
        if intent.reset_edge:
            restart()
        if intent.help_edge:
            controls_help.toggle()
        if intent.map_edge:
            drive_state["aim_map"] = not drive_state["aim_map"]
        if intent.drive_focus_edge:
            cam(f'follow_{drive}')

    def _on_key_press(e):
        code = tk_key_to_code(e)
        if code in ('plus', 'equal'):
            if view.speed < 1.0:
                set_speed(min(4.0, round(view.speed * 2.0, 2)))
            else:
                set_speed(min(4.0, view.speed + 1.0))
            return
        if code == 'minus':
            if view.speed <= 1.0:
                set_speed(0.5)
            else:
                set_speed(max(0.5, view.speed - 1.0))
            return
        if code.isdigit():
            if code == '0':
                view.orbit.dist = 6.5
                view._sync_cam_dict()
                view._dirty = True
            else:
                idx = int(code) - 1
                if 0 <= idx < len(PRESET_ORDER):
                    cam(PRESET_ORDER[idx])
            return
        if not manual['on'] or view.runner.clock.phase != "TELEOP":
            if code in ('p', 'escape'):
                toggle_pause()
            if code in ('grave', 'h', 'slash'):
                controls_help.toggle()
            return
        binder.press(code)

    def _on_key_release(e):
        binder.release(tk_key_to_code(e))

    root.bind('<KeyPress>', _on_key_press)
    root.bind('<KeyRelease>', _on_key_release)
    root.bind('<FocusOut>', lambda _e: binder.blur())

    def _on_orbit():
        view._sync_cam_dict()
        view._dirty = True

    bind_orbit_mouse(canvas, view.orbit, on_drag=_on_orbit)

    # ---- 窗口尺寸：只 letterbox，拖动中降载
    ui = {"dragging": False, "job": None, "last_cw": 0, "last_ch": 0}

    def _end_drag():
        ui["dragging"] = False
        ui["job"] = None
        view._dirty = True
        if end_overlay["item"] is not None:
            try:
                canvas.coords(end_overlay["item"],
                              canvas.winfo_width() // 2,
                              canvas.winfo_height() // 2)
            except Exception:
                pass

    def schedule_resize(_e=None):
        ui["dragging"] = True
        if ui["job"] is not None:
            root.after_cancel(ui["job"])
        ui["job"] = root.after(200, _end_drag)

    canvas.bind("<Configure>", schedule_resize)

    def show_end_screen():
        if end_overlay["item"] is not None:
            return
        sc = view.runner.score.summary()
        rr = bb = 0
        if view.runner.final is not None:
            rr = view.runner.final["red"].get("rp", {}).get("rp", 0)
            bb = view.runner.final["blue"].get("rp", {}).get("rp", 0)
        win = tk.Frame(canvas, bg=CARD, padx=24, pady=18)
        tk.Label(win, text="比赛结束", font=("Microsoft YaHei UI", 18, "bold"),
                 bg=CARD, fg=GOLD).pack()
        tk.Label(win, text=f"{sc['red']['score']}  :  {sc['blue']['score']}",
                 font=("Consolas", 32, "bold"), bg=CARD, fg=FG).pack(pady=8)
        tk.Label(win, text=f"RP  {rr} : {bb}", font=("Consolas", 14),
                 bg=CARD, fg=MUTED).pack()
        mk(win, "再来一局", restart, primary=True, width=12).pack(pady=(12, 0))
        end_overlay["frame"] = win
        end_overlay["item"] = canvas.create_window(
            canvas.winfo_width() // 2, canvas.winfo_height() // 2,
            window=win)

    # ---- 主循环：目标 60 fps；追帧封顶，避免卡顿螺旋
    img_ref = {"photo": None, "item": None, "paused_skip": 0, "rgb": None,
               "frame_i": 0, "last_cw": 0, "last_ch": 0}
    fps = {"t": time.perf_counter(), "n": 0, "v": 0.0}
    TARGET_DT = 1.0 / 60.0
    HUD_DT = 0.10
    hud_t = {"last": 0.0}

    def _blit(rgb, cw, ch):
        pil, ox, oy = letterbox_image(rgb, cw, ch)
        photo = ImageTk.PhotoImage(pil)
        if img_ref["item"] is None:
            img_ref["item"] = canvas.create_image(ox, oy, anchor="nw",
                                                 image=photo)
        else:
            canvas.itemconfig(img_ref["item"], image=photo)
            canvas.coords(img_ref["item"], ox, oy)
        img_ref["photo"] = photo
        img_ref["last_cw"], img_ref["last_ch"] = cw, ch

    def loop():
        now = time.perf_counter()
        dragging = ui["dragging"]
        if manual["on"]:
            _apply_manual_intent()
            live = _manual_live()
            driver_hud.set_visible(drive_state["ui"] and live)
            if live:
                try:
                    driver_hud.update(_driver_snapshot())
                except Exception:
                    pass
            phase = view.runner.clock.phase
            if phase == "TELEOP":
                manual_hint.set("TELEOP 操控中  ·  ` 键位")
                # AUTO/换场会清 human_locked；进 TELEOP 重新锁回人手
                for hk in drive_state.get("keys", ("A",)):
                    ex_h = view.runner.executors.get(hk)
                    if ex_h is not None:
                        ex_h.human_locked = True
            elif phase == "AUTO":
                manual_hint.set("AUTO 中 AI 开车  ·  等 TELEOP")
            else:
                manual_hint.set(f"{phase} 全体静止  ·  ` 键位")
            if controls_help.visible:
                controls_help.set_visible(True)
        catch = 2 if dragging else max(2, min(12, int(2 + view.speed * 2)))
        view.tick_realtime(max_catchup=catch)
        need_draw = (not view.paused) or view._dirty or img_ref["photo"] is None
        if view.paused and not need_draw:
            img_ref["paused_skip"] += 1
            if img_ref["paused_skip"] % 4 != 0:
                root.after(16, loop)
                return
        else:
            img_ref["paused_skip"] = 0

        cw = max(1, canvas.winfo_width())
        ch = max(1, canvas.winfo_height())
        img_ref["frame_i"] += 1

        def _shot_overlay():
            if not (manual["on"] and view.runner.manual is not None
                    and view.runner.clock.phase == "TELEOP"):
                return None
            drive = drive_state.get("drive", "A")
            keys = drive_state.get("keys", (drive,))
            ex = view.runner.executors.get(drive)
            arc = None
            if ex is not None and ex.robot.carried:
                arc = ex.predict_shot_arc()
            if drive_state.get("aim_map"):
                al = alliance_of_key(drive)
                return make_overlay(view.runner.world, al, keys, arc)
            return arc

        if dragging:
            # 拖窗：降采样重绘，用缓存帧 letterbox
            if img_ref["rgb"] is not None and img_ref["frame_i"] % 3 == 0:
                _blit(img_ref["rgb"], cw, ch)
            elif need_draw and img_ref["frame_i"] % 3 == 0:
                img_ref["rgb"] = view.render(overlays=_shot_overlay())
                _blit(img_ref["rgb"], cw, ch)
        elif need_draw:
            img_ref["rgb"] = view.render(overlays=_shot_overlay())
            _blit(img_ref["rgb"], cw, ch)

        fps["n"] += 1
        if now - fps["t"] >= 0.5:
            fps["v"] = fps["n"] / (now - fps["t"])
            fps["t"], fps["n"] = now, 0

        # HUD 文字降到 ~10 Hz，省 Tk 开销
        if now - hud_t["last"] >= HUD_DT or view.runner.finished:
            hud_t["last"] = now
            snap = view.opponent_snapshot()
            if snap:
                bits = []
                if "blocks" in snap:
                    bits.append(f"封站位 {snap['blocks']}")
                if "poaches" in snap:
                    bits.append(f"抢球 {snap['poaches']}")
                if "utility_swaps" in snap:
                    bits.append(f"改写 {snap['utility_swaps']}")
                th = snap.get("threat")
                if th:
                    bits.append(f"威胁 L{th['level']}")
                opp_info.set(" · ".join(bits))
            else:
                opp_info.set("")
            runner = view.runner
            clock = runner.clock
            phase_var.set(phase_title(clock.phase))
            clock_var.set(f"{clock.remaining:5.1f}")
            sc = runner.score.summary()
            red_var.set(str(sc["red"]["score"]))
            blue_var.set(str(sc["blue"]["score"]))
            tip_var.set(f"TIP {sc['red']['tips']} : {sc['blue']['tips']}"
                        f"   ×{view.speed:g}"
                        + ("  暂停" if view.paused else ""))
            fps_var.set(f"{fps['v']:.0f} fps  {view.W}×{view.H}")
            lines = recent_events(runner.score.events, 5)
            event_var.set("  |  ".join(lines) if lines else "（暂无得分事件）")
            if runner.finished:
                show_end_screen()

        elapsed = time.perf_counter() - now
        delay_ms = int(round((TARGET_DT - elapsed) * 1000.0))
        root.after(max(1, delay_ms), loop)

    root.after(80, loop)
    root.mainloop()
    view.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(run_match_gui())
