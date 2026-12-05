"""HIVE 翻转沙盒（桌面应用，Tkinter + MuJoCo）。

启动：
    python run.py                    # 仓库根目录，不用 pip install
    python -m biobuzz_sim            # 装成包以后
    biobuzz-sim                      # 装成包以后的命令行入口

功能：
  · 选择投红队还是蓝队 HIVE
  · 数量滑条 1–30 + 预设按钮 1/4/7/8/10，投花粉或投花蜜
  · 暂停继续 / 速度 1× 0.5× 0.1×
  · 实时读数：两边角度、格内载荷（克）、翻转阈值、帧率
  · 鼠标拖动旋转视角、滚轮缩放、窗口可自由拉伸

球和场地是实时物理。HIVE 的翻转是**固定动画**（由格内载荷触发）：
载荷达到 8 个花粉（199.2 g）或等效重量即翻到对称的另一侧，可反复翻转。
"""
from __future__ import annotations

import math
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

try:
    from biobuzz_sim.physics.mj_match import MjMatch
except ImportError:                      # 直接跑脚本时把 src/ 加进 sys.path
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    from biobuzz_sim.physics.mj_match import MjMatch
from biobuzz_sim.physics import cell_geometry  # noqa: E402

W, H = 960, 640

# 单帧最多允许的物理子步数（防止拖窗口后 dt 巨大时卡死）
MAX_SUBSTEPS = 240


class Sandbox:
    """物理世界 + 操作（与 GUI 解耦，便于单独测试）。"""

    def __init__(self):
        self.m = MjMatch(seed=5, use_gui=False, visuals=True)
        self.m.build()
        self.paused = False
        self.speed = 1.0
        self.used: set = set()
        self.dropped = 0
        self.fire_queue: list = []
        self._next_fire = 0.0
        self.W, self.H = W, H
        self._sim_accum = 0.0        # 未消耗的仿真时间（避免 int() 截断累积误差）
        # 把机器人停在场内角落（之前停在 2.6,2.6 是围墙外，会飘在场地外）
        # 站位间距 0.8 m：0.35 m 会让相邻车体互相插入（实测 wheel↔chassis −51 mm），
        # 开局就把整车顶歪。
        for i, r in enumerate(self.m.robots.values()):
            qa = self.m._qpos_adr(r.body)
            self.m.data.qpos[qa:qa + 3] = [-1.2 + 0.8 * i, -1.55, 0.153]
            self.m.data.qvel[self.m._qvel_adr(r.body):self.m._qvel_adr(r.body) + 6] = 0
        mujoco.mj_forward(self.m.model, self.m.data)
        # 球池按半径分类
        pool = [b for b, rec in self.m.elements.items() if not rec["carried"]]
        self.pollen = [b for b in pool
                       if self.m.elements[b].get("kind") == "POLLEN"]
        self.nectar = [b for b in pool
                       if self.m.elements[b].get("kind", "").startswith("NECTAR")]
        # 全部球先停放，等待用户投放。
        # 注意：这里原先是 `for b in ...` 却用了上个循环残留的 `i`，导致 56 个球
        # **全部叠在同一个点**；每次 step 放开 6 个子步，互相弹射出 40+ m/s，
        # 日志里 −400 mm 的"穿地板"和"球满天飞"大多来自这里，不是 HIVE 物理。
        self.parked = {}
        for i, b in enumerate(self.m.elements):
            self.m.elements[b]["carried"] = True
            self.m.elements[b]["disabled"] = True
            self._place(b, self._park_slot(i))
            self.parked[b] = self.m.data.qpos[self.m._qpos_adr(b):
                                             self.m._qpos_adr(b) + 3].copy()
        mujoco.mj_forward(self.m.model, self.m.data)
        # 小篮子里多球挤压容易数值爆炸：缩小时步 + 增加解算器迭代
        # 用精确的 1/240 而不是 0.0041666667：后者比真值大 7e-10，
        # 累计会让「10 s 墙钟只推进 9.996 s」这种看得见的偏差。
        self.m.model.opt.timestep = 1.0 / 240.0
        self.m.model.opt.iterations = 30
        self.m.model.opt.tolerance = 1e-8
        self.renderer = mujoco.Renderer(self.m.model, height=self.H, width=self.W)
        self.cam_obj = mujoco.MjvCamera()
        self.cam_obj.type = mujoco.mjtCamera.mjCAMERA_FREE
        self._init_camera()

    def resize(self, w: int, h: int) -> None:
        """窗口尺寸变化时重建渲染器（自适应窗口）。

        · 受 MuJoCo 离屏帧缓冲上限约束（model.vis.global_.offwidth/offheight）
          超出会被夹紧，否则 Renderer 会抛 ValueError。
        · 先建新的、成功后再关旧的；失败就保留旧渲染器，避免主循环崩溃。
        """
        w = max(200, int(w))
        h = max(150, int(h))
        vg = self.m.model.vis.global_
        w = min(w, int(vg.offwidth))
        h = min(h, int(vg.offheight))
        if (w, h) == (self.W, self.H):
            return
        try:
            new_r = mujoco.Renderer(self.m.model, height=h, width=w)
        except Exception:
            return
        old = self.renderer
        self.renderer = new_r
        self.W, self.H = w, h
        try:
            old.close()
        except Exception:
            pass

    # ------------------------------------------------ 停放
    @staticmethod
    def _park_slot(i: int) -> list:
        """停放网格：间距 0.26 m（> 最大球直径 0.183 m），悬在场地上方。"""
        return [-1.80 + 0.26 * (i % 10), -1.80 + 0.26 * (i // 10), 2.20]

    def _place(self, bid: int, pos) -> None:
        """把球放到指定位姿并清零速度，同时**关闭碰撞**（停放的球不在场上）。

        停放的球只在 fire 时重新打开碰撞；否则它们会与地面/彼此持续产生
        接触，既污染穿透统计，也会在子步里互相弹射。
        """
        qb = self.m._qpos_adr(bid)
        vb = self.m._qvel_adr(bid)
        self.m.data.qpos[qb:qb + 3] = pos
        self.m.data.qpos[qb + 3:qb + 7] = [1, 0, 0, 0]
        self.m.data.qvel[vb:vb + 6] = 0.0
        self.m.set_ball_active(bid, False)
        self.m.set_ball_visible(bid, False)

    # ------------------------------------------------ 相机
    def _init_camera(self):
        from biobuzz_sim.gui.camera import OrbitCam
        c = self._up_cell()
        self.orbit = OrbitCam("red")
        self.orbit.dist = 1.3
        self.orbit.azimuth = 205.0
        self.orbit.elevation = -6.0
        self.orbit.look = [float(c[0]), float(c[1]), float(c[2])]
        self.cam = self.orbit.to_dict()

    def _up_cell(self, alliance: str = "red") -> np.ndarray:
        up = self.m.up_cell_index(alliance)
        return self.m._cell_world_centers(alliance)[up]

    # ------------------------------------------------ 操作
    def drop(self, n: int, kind: str, alliance: str = "red"):
        """机器人式发射：从站位用抛射器抛物线打进指定 HIVE 的朝上格。

        kind: "pollen"（花粉，黄）/ "nectar"（花蜜，红或蓝）
        alliance: "red" / "blue"，指定投哪个 HIVE
        """
        cell = self._up_cell(alliance)
        stance = self.m._pick_stance(alliance, cell)
        # 格口点：用 cell_geometry 的真实开口方向（cell0 开口 -y，cell1 开口 +y）
        up_idx = self.m.up_cell_index(alliance)
        rot = self.m.data.xmat[self.m.hive_body[alliance]].reshape(3, 3)
        mouth = cell_geometry.mouth_dir(up_idx)
        mouth_center_local = np.array(cell_geometry.mouth_point_local(up_idx))
        mouth_axis = (rot @ np.array([0.0, float(mouth), 0.0]))
        mouth_axis /= np.linalg.norm(mouth_axis)
        mouth_center = self.m.data.xpos[self.m.hive_body[alliance]] + rot @ mouth_center_local
        # 瞄点：格口中心往里一点、再压低 —— 球以**下降**姿态落进格子
        mouth_point = (mouth_center - mouth_axis * 0.05
                       - np.array([0.0, 0.0, 0.04]))
        # 出手朝向：从站位指向格口点（水平面内）
        aim = math.atan2(mouth_point[1] - stance[1], mouth_point[0] - stance[0])
        if kind == "nectar":
            src = [b for b in self.nectar
                   if self.m.elements[b]["kind"] == f"NECTAR_{alliance}"]
        else:
            src = self.pollen
        free = [b for b in src if b not in self.used]
        if not free:
            free = [b for b in self.pollen + self.nectar if b not in self.used]
        for i, bid in enumerate(free[:n]):
            qb = self.m._qpos_adr(bid)
            vb = self.m._qvel_adr(bid)
            # 落点：2×2 网格（±4 cm，相邻球距 8 cm > 球直径 7.1 cm，互不重叠），
            # 每层 4 个、层间抬高 7.5 cm
            slot = i % 4
            sx = 0.04 if slot in (1, 3) else -0.04
            sy = 0.04 if slot in (2, 3) else -0.04
            layer = i // 4
            # 抛物线解算：给定出手角 70°，求解飞行时间与速度，命中格口点
            start = np.array([stance[0] + 0.13 * math.cos(aim),
                              stance[1] + 0.13 * math.sin(aim),
                              0.36 + 0.03 * layer])
            tgt = mouth_point + np.array([sx, sy, 0.0])
            horiz = tgt[:2] - start[:2]
            d = float(np.linalg.norm(horiz))
            if d < 1e-6:
                d = 1e-6
            h = float(tgt[2] - start[2])
            pitch = math.radians(70.0)
            g = 9.81
            # h = d·tanθ − ½g t²  →  t = sqrt(2(d·tanθ − h)/g)
            denom = d * math.tan(pitch) - h
            if denom <= 0.02:
                pitch = math.radians(55.0)
                denom = d * math.tan(pitch) - h
            tflight = math.sqrt(max(0.02, 2 * denom / g))
            speed = d / (tflight * math.cos(pitch))
            speed = min(max(speed, 2.0), 9.0)
            dirn = horiz / (np.linalg.norm(horiz) + 1e-9)
            vel = np.array([dirn[0] * speed * math.cos(pitch),
                            dirn[1] * speed * math.cos(pitch),
                            speed * math.sin(pitch)])
            tr = type("T", (), {"origin": start, "velocity": vel})()
            self.fire_queue.append((bid, tr))
            self.used.add(bid)
        self.dropped += len(free[:n])
        mujoco.mj_forward(self.m.model, self.m.data)

    def clear(self):
        """清空：先把球全部收到远处，再回正 HIVE 和机器人（避免"满天飞"）。"""
        # 1) 所有球：标记携带并放到高处的大网格（彼此不重叠，避免互相弹飞）
        for i, b in enumerate(self.m.elements):
            self._place(b, self._park_slot(i))
            self.m.elements[b]["carried"] = True
            self.m.elements[b]["disabled"] = True
        # 2) HIVE 回正（此时格内没有球，不会弹飞）
        jid = mujoco.mj_name2id(self.m.model, mujoco.mjtObj.mjOBJ_JOINT,
                                "hive_red_hinge")
        qa = self.m.model.jnt_qposadr[jid]
        da = self.m.model.jnt_dofadr[jid]
        self.m.data.qpos[qa] = self.m.cfg.hive.stop_angle_rad
        self.m.data.qvel[da] = 0.0
        # 3) 机器人回到初始站位（否则上次实验的位置会被带下去）
        for i, r in enumerate(self.m.robots.values()):
            qa = self.m._qpos_adr(r.body)
            va = self.m._qvel_adr(r.body)
            self.m.data.qpos[qa:qa + 3] = [-1.2 + 0.8 * i, -1.55, 0.153]
            self.m.data.qvel[va:va + 6] = 0.0
        self.parked = {}
        for b in self.m.elements:
            qb = self.m._qpos_adr(b)
            self.parked[b] = self.m.data.qpos[qb:qb + 3].copy()
        mujoco.mj_forward(self.m.model, self.m.data)
        self.used = set()
        self.dropped = 0
        self.fire_queue = []
        # 重置翻转状态机（两个 HIVE 各自独立）
        for a in ("red", "blue"):
            self.m.tipping[a] = {"state": "idle", "timer": 0.0,
                                 "start": math.radians(30.0),
                                 "end": math.radians(30.0),
                                 "rest": math.radians(30.0),
                                 "cooldown": 0.0}
        for a in ("red", "blue"):
            self.m.data.qpos[self.m.hive_joint_q[a]] = self.m.cfg.hive.stop_angle_rad
            jid = mujoco.mj_name2id(self.m.model, mujoco.mjtObj.mjOBJ_JOINT,
                                    f"hive_{a}_hinge")
            self.m.data.qvel[self.m.model.jnt_dofadr[jid]] = 0.0
        mujoco.mj_forward(self.m.model, self.m.data)

    # ------------------------------------------------ 推进 / 渲染
    def step(self, dt: float):
        """按墙钟时间 dt 推进物理。

        ⚠ 不能用 `int(dt / timestep)`：30 fps 下 1/30 ÷ 0.0041666667 = 7.999999936，
        int() 会截断成 7，每帧少算一个子步 → 仿真比墙钟慢 12.5%。
        这里改成累计余数，保证长跑不漂。
        """
        ts = self.m.model.opt.timestep
        self._sim_accum += dt
        n = int(self._sim_accum / ts)
        if n > MAX_SUBSTEPS:
            n = MAX_SUBSTEPS
            self._sim_accum = 0.0          # 追赶不上就丢弃余量，避免雪崩
        else:
            self._sim_accum -= n * ts
        for _ in range(max(1, n)):
            self.m.step(ts)
        # 停放的球钉在原地（否则 m.step 会把它们挪到机器人料仓并互相挤压）
        for b, pos in getattr(self, "parked", {}).items():
            qb = self.m._qpos_adr(b)
            vb = self.m._qvel_adr(b)
            self.m.data.qpos[qb:qb + 3] = pos
            self.m.data.qvel[vb:vb + 6] = 0
        # 发射队列：一发一发打（每 0.7 s），不受 HIVE 角度限制，
        # 翻转后也能继续投篮（上锁只有在 clear() 时）。
        if self.fire_queue and self.m.data.time >= self._next_fire:
            bid, tr = self.fire_queue.pop(0)
            qb = self.m._qpos_adr(bid)
            vb = self.m._qvel_adr(bid)
            self.m.data.qpos[qb:qb + 3] = tr.origin
            self.m.data.qpos[qb + 3:qb + 7] = [1, 0, 0, 0]
            self.m.data.qvel[vb:vb + 6] = list(tr.velocity) + [0, 0, 0]
            self.m.elements[bid]["carried"] = False
            self.m.elements[bid]["disabled"] = False
            self.m.set_ball_active(bid, True)      # 进入场上，恢复碰撞
            self.m.set_ball_visible(bid, True)
            self.parked.pop(bid, None)
            self._next_fire = self.m.data.time + 0.7

    def readout(self) -> dict:
        m = self.m
        out = {}
        for a in ("red", "blue"):
            jid = mujoco.mj_name2id(m.model, mujoco.mjtObj.mjOBJ_JOINT,
                                    f"hive_{a}_hinge")
            ang = math.degrees(float(m.data.qpos[m.model.jnt_qposadr[jid]]))
            up = m.up_cell_index(a)
            n_in = 0
            load = 0.0
            for b, rec in m.elements.items():
                if rec["carried"] or rec["disabled"]:
                    continue
                if m._inside_cell(a, b, up):
                    n_in += 1
                    load += float(rec.get("mass", 0.0))
            st = m.tipping[a]["state"]
            out[a] = {"angle": ang, "in_cell": n_in,
                      "load_g": load * 1000.0,
                      "state": "翻转中" if st == "tipping" else "待翻"}
        out["dropped"] = self.dropped
        out["tip_mass_g"] = m.tip_mass_kg * 1000.0
        return out

    def render(self):
        cam = self.cam_obj
        cam.distance = self.cam["dist"]
        cam.azimuth = self.cam["azimuth"]
        cam.elevation = self.cam["elevation"]
        cam.lookat[:] = self.cam["look"]
        self.renderer.update_scene(self.m.data, camera=cam)
        # HIVE 是半透明薄壳：不关背面剔除的话，从一侧看会"整块消失"
        try:
            self.renderer.scene.flags[mujoco.mjtRndFlag.mjRND_CULL_FACE] = 0
        except Exception:
            pass
        return self.renderer.render()


# ---------------------------------------------------------------- GUI
GUI_BG = "#14181d"
BTN_BG = "#222a33"
BTN_ON = "#2b9dff"


def _explain_startup_error(exc: BaseException) -> str:
    """把启动期的异常翻译成用户看得懂的提示。"""
    text = f"{type(exc).__name__}: {exc}"
    low = text.lower()

    if isinstance(exc, ModuleNotFoundError) or "no module named" in low:
        return (
            "缺少 Python 依赖，仿真无法启动。\n\n"
            f"{text}\n\n"
            "在仓库目录里执行：\n"
            "    pip install mujoco numpy pyyaml pillow"
        )

    if any(k in low for k in ("opengl", "glfw", "glad", "wgl", "fatalerror")):
        return (
            "显卡/驱动不支持 OpenGL，3D 画面无法创建。\n\n"
            f"{text}\n\n"
            "常见原因：\n"
            "  · 在虚拟机 / 远程桌面里运行\n"
            "  · 显卡驱动太旧或未安装\n"
            "  · 独显未启用（笔记本请检查显卡切换设置）\n\n"
            "处理：更新显卡驱动，或换一台有可用 OpenGL 3.1+ 的机器。"
        )

    return (
        "启动时发生未预期的错误。\n\n"
        f"{text}\n\n"
        "详细信息见控制台输出。"
    )


def _report_startup_error(root, exc: BaseException) -> None:
    """弹窗报告启动失败；没有 tkinter 对话框时退回控制台。"""
    import traceback

    msg = _explain_startup_error(exc)
    traceback.print_exc()
    try:
        from tkinter import messagebox
        messagebox.showerror("BIOBUZZ HIVE Sim 启动失败", msg)
    except Exception:
        print("\n[启动失败]\n" + msg)
    try:
        root.destroy()
    except Exception:
        pass


def run_gui() -> int:
    """启动沙盒。返回进程退出码（0 = 正常退出，1 = 启动失败）。"""
    import tkinter as tk
    from PIL import Image, ImageTk

    # 先建 root 再建物理世界：这样 Sandbox() 抛异常时还能弹窗，
    # 而不是「双击 run.py 什么都不发生、只有一闪而过的 traceback」。
    root = tk.Tk()
    root.withdraw()
    try:
        sb = Sandbox()
    except BaseException as exc:            # noqa: BLE001 - 启动期一律兜住
        _report_startup_error(root, exc)
        return 1
    root.deiconify()

    root.title("HIVE 翻转沙盒 · 实时物理")
    root.configure(bg=GUI_BG)
    root.geometry(f"{W}x{H + 170}")
    root.minsize(520, 380)
    root.grid_rowconfigure(0, weight=1)      # 画布吃掉所有多余空间
    root.grid_columnconfigure(0, weight=1)

    canvas = tk.Canvas(root, highlightthickness=0, bg="black", width=W, height=H)
    canvas.grid(row=0, column=0, sticky="nsew")

    panel = tk.Frame(root, bg=GUI_BG)
    panel.grid(row=1, column=0, sticky="ew", padx=8, pady=(4, 6))
    panel.grid_columnconfigure(1, weight=1)

    info = tk.StringVar()
    tk.Label(panel, textvariable=info, font=("Consolas", 11),
             bg=GUI_BG, fg="#9fe3b0", anchor="w", justify="left").grid(
        row=4, column=0, columnspan=8, sticky="w", pady=(4, 0))

    def mk(parent, text, cmd, primary=False, width=9):
        b = tk.Button(parent, text=text, command=cmd, width=width,
                      bg=BTN_ON if primary else BTN_BG, fg="#ffffff",
                      activebackground="#1f2830", activeforeground="#ffffff",
                      relief="flat", font=("Microsoft YaHei UI", 10))
        return b

    # ---- 第 0 行：目标 HIVE + 图例
    row0 = tk.Frame(panel, bg=GUI_BG)
    row0.grid(row=0, column=0, columnspan=8, sticky="w")
    tk.Label(row0, text="投球目标:", bg=GUI_BG, fg="#9fe3b0",
             font=("Microsoft YaHei UI", 10)).pack(side="left", padx=(0, 6))

    target = {"alliance": "red"}
    btn_targets = {}

    def set_target(a):
        target["alliance"] = a
        for k, b in btn_targets.items():
            b.config(bg=BTN_ON if k == a else BTN_BG)

    for a, txt in (("red", "红色 HIVE"), ("blue", "蓝色 HIVE")):
        b = mk(row0, txt, lambda a=a: set_target(a), primary=(a == "red"))
        b.pack(side="left", padx=3)
        btn_targets[a] = b

    tk.Label(row0, text="   球色：花粉=黄 · 红队花蜜=红 · 蓝队花蜜=蓝",
             bg=GUI_BG, fg="#7d8894", font=("Microsoft YaHei UI", 10)).pack(side="left")

    # ---- 第 1 行：数量滑条 + 投球按钮
    row1 = tk.Frame(panel, bg=GUI_BG)
    row1.grid(row=1, column=0, columnspan=8, sticky="ew", pady=(6, 0))

    count = {"n": 8}
    count_lbl = tk.Label(row1, text="8", width=3, bg=GUI_BG, fg="#ffd166",
                         font=("Consolas", 14, "bold"))
    max_balls = len(sb.pollen) + len(sb.nectar)

    def on_scale(v):
        count["n"] = int(float(v))
        count_lbl.config(text=str(count["n"]))

    def set_count(n: int):
        """程序化设置数量。

        ⚠ tkinter 的 Scale.set() **不会**触发 command 回调，所以必须
        自己同步 count / 标签，否则预设按钮会「滑块动了但投球数没变」。
        """
        n = max(1, min(int(n), scale.cget("to")))
        count["n"] = n
        scale.set(n)
        count_lbl.config(text=str(n))

    scale = tk.Scale(row1, from_=1, to=max(1, min(30, max_balls)),
                     orient="horizontal", showvalue=0, length=260,
                     bg=GUI_BG, fg="#9fe3b0", troughcolor="#2a333d",
                     highlightthickness=0, sliderrelief="flat",
                     command=on_scale)
    scale.set(count["n"])

    tk.Label(row1, text="投放数量", bg=GUI_BG, fg="#9fe3b0",
             font=("Microsoft YaHei UI", 10)).pack(side="left", padx=(0, 4))
    scale.pack(side="left", padx=(0, 4))
    count_lbl.pack(side="left", padx=(0, 10))

    btn_pollen = mk(row1, "投花粉", lambda: sb.drop(count["n"], "pollen",
                                                  target["alliance"]), primary=True)
    btn_pollen.pack(side="left", padx=3)
    btn_nectar = mk(row1, "投花蜜", lambda: sb.drop(count["n"], "nectar",
                                                  target["alliance"]))
    btn_nectar.pack(side="left", padx=3)

    tk.Label(row1, text="  ", bg=GUI_BG).pack(side="left")
    mk(row1, "清空重来", sb.clear).pack(side="left", padx=3)

    # ---- 第 2 行：预设 + 暂停 / 速度
    row2 = tk.Frame(panel, bg=GUI_BG)
    row2.grid(row=2, column=0, columnspan=8, sticky="w", pady=(6, 0))

    for n in (1, 4, 7, 8, 10):
        mk(row2, f"{n}", lambda n=n: set_count(n), width=4).pack(side="left", padx=2)
    tk.Label(row2, text="   ", bg=GUI_BG).pack(side="left")

    def toggle():
        sb.paused = not sb.paused
        btn_play.config(text="继续" if sb.paused else "暂停")

    def set_speed(s):
        sb.speed = s
        for b_ in (btn_s1, btn_s05, btn_s01):
            b_.config(bg=BTN_ON if b_.s == s else BTN_BG)

    btn_play = mk(row2, "暂停", toggle, width=6)
    btn_play.pack(side="left", padx=3)
    btn_s1 = mk(row2, "1×", lambda: set_speed(1.0), width=5, primary=True)
    btn_s1.s = 1.0
    btn_s1.pack(side="left", padx=2)
    btn_s05 = mk(row2, "0.5×", lambda: set_speed(0.5), width=5)
    btn_s05.s = 0.5
    btn_s05.pack(side="left", padx=2)
    btn_s01 = mk(row2, "0.1×", lambda: set_speed(0.1), width=5)
    btn_s01.s = 0.1
    btn_s01.pack(side="left", padx=2)

    tk.Label(row2, text="   拖动画面旋转 · 滚轮缩放 · 窗口可自由拉伸",
             bg=GUI_BG, fg="#7d8894", font=("Microsoft YaHei UI", 9)).pack(side="left")

    # ---- 相机拖动
    drag = {"on": False, "x": 0, "y": 0}

    def on_press(e):
        drag.update(on=True, x=e.x, y=e.y)

    def on_move(e):
        if not drag["on"]:
            return
        sb.cam["azimuth"] -= (e.x - drag["x"]) * 0.5
        sb.cam["elevation"] = max(-89, min(25,
                                           sb.cam["elevation"] + (e.y - drag["y"]) * 0.35))
        drag.update(x=e.x, y=e.y)

    def on_release(_):
        drag["on"] = False

    def on_wheel(e):
        f = 0.9 if e.delta > 0 else 1.1
        sb.cam["dist"] = max(0.5, min(8.0, sb.cam["dist"] * f))

    canvas.bind("<ButtonPress-1>", on_press)
    canvas.bind("<B1-Motion>", on_move)
    canvas.bind("<ButtonRelease-1>", on_release)
    canvas.bind("<MouseWheel>", on_wheel)

    # ---- 自适应窗口：尺寸稳定 150 ms 后重建渲染器
    resize = {"job": None}

    def schedule_resize(event=None):
        if resize["job"] is not None:
            root.after_cancel(resize["job"])
        resize["job"] = root.after(150, apply_resize)

    def apply_resize():
        resize["job"] = None
        w, h = canvas.winfo_width(), canvas.winfo_height()
        if w > 60 and h > 60:
            sb.resize(w, h)

    canvas.bind("<Configure>", schedule_resize)

    # ---- 主循环：实时步进 + 渲染（固定 30 fps 节奏，不叠加处理耗时）
    img_ref = {"photo": None, "item": None}
    last = time.perf_counter()
    TARGET_DT = 1.0 / 30.0
    fps = {"t": time.perf_counter(), "n": 0, "v": 0.0, "err": ""}

    def loop():
        nonlocal last
        now = time.perf_counter()
        dt = min(now - last, 0.1)
        last = now
        if not sb.paused:
            sb.step(dt * sb.speed)
        try:
            img = sb.render()
            fps["err"] = ""
        except Exception as exc:            # 渲染失败不要拖垮整个循环
            fps["err"] = f"render err: {exc}"
            root.after(200, loop)
            return
        photo = ImageTk.PhotoImage(Image.fromarray(img))
        cw, ch = canvas.winfo_width(), canvas.winfo_height()
        ox = max(0, (cw - sb.W) // 2)
        oy = max(0, (ch - sb.H) // 2)
        if img_ref["item"] is None:
            img_ref["item"] = canvas.create_image(ox, oy, anchor="nw", image=photo)
        else:
            canvas.coords(img_ref["item"], ox, oy)
            canvas.itemconfig(img_ref["item"], image=photo)
        img_ref["photo"] = photo
        fps["n"] += 1
        if now - fps["t"] >= 0.5:
            fps["v"] = fps["n"] / (now - fps["t"])
            fps["t"] = now
            fps["n"] = 0
        r = sb.readout()
        rd, bl = r["red"], r["blue"]
        info.set(f"红 {rd['angle']:+6.1f}° 载荷{rd['load_g']:5.0f}g {rd['state']}   "
                 f"蓝 {bl['angle']:+6.1f}° 载荷{bl['load_g']:5.0f}g {bl['state']}   "
                 f"阈值 {r['tip_mass_g']:.0f}g   已投 {r['dropped']}   "
                 f"{sb.W}×{sb.H}   {fps['v']:.0f} fps"
                 + (f"   {fps['err']}" if fps["err"] else ""))
        elapsed = time.perf_counter() - now
        root.after(max(1, int((TARGET_DT - elapsed) * 1000)), loop)

    root.after(60, loop)
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(run_gui())
