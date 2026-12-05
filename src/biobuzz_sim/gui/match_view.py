"""比赛模式桌面窗口：AI vs AI，实时记分牌 / 时钟 / 相机 / 重开。

    python run_match.py
    python run_match.py --auto examples/auto/red_2bot.json --mode auto-only

键盘（勾选「玩家接管红队」后生效）：
  W/S/A/D  让红队 A 车在场地上移动（按 0.6 m 步进给目标点）
  空格     让 A 车去红方站位投篮
  E        让 A 车去捡最近的球
  Q        停车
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
    from biobuzz_sim.match import MatchRunner
    from biobuzz_sim.match.eval import build_policies
    from biobuzz_sim.match.opponents import opponent_names
    from biobuzz_sim.match.actions import Action
    from biobuzz_sim.match.policies import ManualPolicy, PhasePolicy, ScriptedPolicy
except ImportError:                      # 直接跑脚本时把 src/ 加进 sys.path
    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "src"))
    from biobuzz_sim.auto import AutoInterpreter, AutoLoadError, load_auto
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
        self._build()

    def clear_auto(self) -> None:
        self.auto_program = None
        self.auto_interp = None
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

    def render(self):
        # 兼容：外部若改了 view.cam，拉回 orbit
        if abs(self.cam.get("dist", self.orbit.dist) - self.orbit.dist) > 1e-6 \
                or abs(self.cam.get("azimuth", self.orbit.azimuth)
                       - self.orbit.azimuth) > 1e-6:
            self.orbit.sync_from_dict(self.cam)
        img = render_rgb(self.renderer, self.runner.world.data, self.orbit,
                         world=self.runner.world, cam_obj=self.cam_obj)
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

    def tick_realtime(self, max_catchup: int = 24) -> int:
        """墙钟追赶：落后则连步，超前则停。返回本帧推进次数。"""
        if self.paused or self.runner.finished:
            return 0
        sp = max(float(self.speed), 1e-6)
        target = (time.perf_counter() - self._wall_t0) * sp
        steps = 0
        chunk = 1.0 / 60.0
        # 落后太多时重锚，避免拖窗后狂追把 UI 卡死
        if target - self.runner.clock.t > 1.5:
            self.resync_clock()
            target = self.runner.clock.t + chunk
        while (not self.runner.finished
               and self.runner.clock.t < target
               and steps < max_catchup):
            self.runner.advance(chunk)
            steps += 1
        if steps == 0 and not self.runner.finished:
            self.runner.advance(chunk)
            steps = 1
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
    root.grid_rowconfigure(0, weight=1)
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

    end_overlay = {"win": None}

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
        view.resync_clock()
        btn_pause.config(text="暂停")
        if end_overlay["win"] is not None:
            try:
                end_overlay["win"].destroy()
            except Exception:
                pass
            end_overlay["win"] = None
        if view.auto_program is None:
            manual_var.set(False)
            manual["on"] = False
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

    # ---- 玩家接管（预留）：只接管红队 A 车
    manual = {"on": False}
    manual_var = tk.BooleanVar(value=False)

    def toggle_manual():
        if view.auto_program is not None:
            manual_var.set(False)
            return
        if manual_var.get():
            view.runner.manual = ManualPolicy(("A", "B"))
            view.runner.policies["red"] = view.runner.manual
            manual["on"] = True
        else:
            view.runner.manual = None
            view.runner.policies["red"] = ScriptedPolicy("red", view.runner.rng)
            manual["on"] = False

    chk_manual = tk.Checkbutton(row, text="玩家接管红队", variable=manual_var,
                                command=toggle_manual, bg=GUI_BG, fg="#9fe3b0",
                                selectcolor="#222a33", activebackground=GUI_BG,
                                font=("Microsoft YaHei UI", 10))
    chk_manual.pack(side="left", padx=(12, 0))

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
        view.paused = False
        btn_pause.config(text="暂停")
        manual_var.set(False)
        manual["on"] = False
        view.runner.manual = None
        chk_manual.config(state="disabled")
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
        view.clear_auto()
        view.auto_mode = "full"
        mode_var.set("full")
        chk_manual.config(state="normal")
        manual_var.set(False)
        manual["on"] = False
        view.runner.manual = None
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
        view.opponent = opp_var.get()
        view.restart()
        view.resync_clock()
        btn_pause.config(text="暂停")
        manual_var.set(False)
        manual["on"] = False
        view.runner.manual = None
        _refresh_auto_labels()

    opp_var.trace_add("write", change_opponent)
    tk.Label(opp_row, textvariable=opp_info, bg=GUI_BG, fg="#9fe3b0",
             font=("Consolas", 9)).pack(side="left", padx=(12, 0))

    _refresh_auto_labels()
    if view.auto_program is not None:
        chk_manual.config(state="disabled")

    # ---- 键盘
    def move(dx, dy):
        if not manual["on"] or view.runner.manual is None:
            return
        w = view.runner.world
        p = w.data.xpos[w.robots["A"].body]
        view.runner.manual.set("A", Action("goto", target=(float(p[0] + dx),
                                                           float(p[1] + dy))))

    def key_shoot():
        if not manual["on"] or view.runner.manual is None:
            return
        obs = view.runner.obs or view.runner.observe()
        st = obs.hives["red"].stances[0]
        view.runner.manual.set("A", Action("shoot", target=st, hive="red"))

    def key_pick():
        if not manual["on"] or view.runner.manual is None:
            return
        obs = view.runner.obs or view.runner.observe()
        p = view.runner.world.data.xpos[view.runner.world.robots["A"].body]
        if obs.balls:
            b = min(obs.balls, key=lambda b: (b.x - p[0]) ** 2 + (b.y - p[1]) ** 2)
            view.runner.manual.set("A", Action("collect", ball=b.id))

    def key_idle(_=None):
        if manual["on"] and view.runner.manual is not None:
            view.runner.manual.set("A", Action("idle"))

    def key_pause(_e=None):
        toggle_pause()

    def key_speed_up(_e=None):
        if view.speed < 1.0:
            set_speed(min(4.0, round(view.speed * 2.0, 2)))
        else:
            set_speed(min(4.0, view.speed + 1.0))

    def key_speed_down(_e=None):
        if view.speed <= 1.0:
            set_speed(0.5)
        else:
            set_speed(max(0.5, view.speed - 1.0))

    def key_preset(idx: int, _e=None):
        if 0 <= idx < len(PRESET_ORDER):
            cam(PRESET_ORDER[idx])

    root.bind("<KeyPress-w>", lambda e: move(0.0, 0.6))
    root.bind("<KeyPress-s>", lambda e: move(0.0, -0.6))
    root.bind("<KeyPress-a>", lambda e: move(-0.6, 0.0))
    root.bind("<KeyPress-d>", lambda e: move(0.6, 0.0))
    root.bind("<space>", lambda e: key_shoot())
    root.bind("<KeyPress-e>", lambda e: key_pick())
    root.bind("<KeyPress-q>", key_idle)
    root.bind("<KeyPress-p>", key_pause)
    root.bind("<KeyPress-P>", key_pause)
    root.bind("<KeyPress-plus>", key_speed_up)
    root.bind("<KeyPress-equal>", key_speed_up)
    root.bind("<KeyPress-minus>", key_speed_down)
    for i in range(8):
        root.bind(f"<KeyPress-{i + 1}>", lambda e, i=i: key_preset(i))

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
        if end_overlay["win"] is not None:
            try:
                canvas.coords(end_overlay["win"],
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
        if end_overlay["win"] is not None:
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
        end_overlay["win"] = canvas.create_window(
            canvas.winfo_width() // 2, canvas.winfo_height() // 2,
            window=win)

    # ---- 主循环：墙钟追赶 + 等比 letterbox（不拉伸）
    img_ref = {"photo": None, "item": None, "paused_skip": 0, "rgb": None,
               "frame_i": 0}
    fps = {"t": time.perf_counter(), "n": 0, "v": 0.0}
    TARGET_DT = 1.0 / 30.0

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

    def loop():
        now = time.perf_counter()
        dragging = ui["dragging"]
        view.tick_realtime(max_catchup=4 if dragging else 24)
        need_draw = (not view.paused) or view._dirty or img_ref["photo"] is None
        if view.paused and not need_draw:
            img_ref["paused_skip"] += 1
            if img_ref["paused_skip"] % 4 != 0:
                root.after(33, loop)
                return
        else:
            img_ref["paused_skip"] = 0

        cw = max(1, canvas.winfo_width())
        ch = max(1, canvas.winfo_height())
        img_ref["frame_i"] += 1

        if dragging:
            # 拖窗：降到约 10fps 重绘，用缓存帧 letterbox，不重建 Renderer
            if img_ref["rgb"] is not None and img_ref["frame_i"] % 3 == 0:
                _blit(img_ref["rgb"], cw, ch)
            elif need_draw and img_ref["frame_i"] % 3 == 0:
                img_ref["rgb"] = view.render()
                _blit(img_ref["rgb"], cw, ch)
        elif need_draw:
            img_ref["rgb"] = view.render()
            _blit(img_ref["rgb"], cw, ch)

        fps["n"] += 1
        if now - fps["t"] >= 0.5:
            fps["v"] = fps["n"] / (now - fps["t"])
            fps["t"], fps["n"] = now, 0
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
        root.after(max(1, int((TARGET_DT - elapsed) * 1000)), loop)

    root.after(80, loop)
    root.mainloop()
    view.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(run_match_gui())
