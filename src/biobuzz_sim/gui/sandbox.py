"""HIVE 翻转沙盒（桌面应用，Tkinter + MuJoCo 实时物理）。

运行：``python run.py``（源码直跑）或 ``python -m biobuzz_sim`` / ``biobuzz-sim``（装成包后）。

功能：
  · 目标 HIVE 切换：红色 / 蓝色，各自独立翻转
  · 投放数量滑条 + 预设按钮（1 / 4 / 7 / 8 / 10）
  · 投花粉 / 投花蜜、清空重来、暂停继续、速度 1× / 0.5× / 0.1×
  · 实时读数：两侧角度、格内载荷、是否翻转、已投球数、fps
  · 鼠标拖动旋转视角、滚轮缩放、窗口任意拉伸

物理：球与球、球与格壁、球与场地的接触全部由 MuJoCo 实时求解。
**HIVE 的翻转是状态机动画**（`MjMatch._update_hive_tipping`：格内载荷达到
阈值后按缓入曲线从 +30° 转到 −30°），不是刚体动力学算出来的——所以
`physics_config.yaml` 里的阻尼器 / 静摩擦 / 配重那组参数目前不参与计算，
改它们不会有任何效果。

渲染需要 OpenGL 3.1+：虚拟机、远程桌面、老显卡驱动下会起不来，
``run_gui`` 会弹窗提示原因而不是抛一堆 traceback。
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
from biobuzz_sim.match import TIP_POINTS, MatchClock  # noqa: E402
from biobuzz_sim.physics import cell_geometry  # noqa: E402

W, H = 960, 640


def clamp_count(n, upper) -> int:
    """投放数量夹到 [1, upper]（滑条上界可能小于预设值）。"""
    return max(1, min(int(upper), int(n)))


def advance_budget(accum: float, dt: float, timestep: float,
                   max_steps: int = 40) -> tuple[int, float]:
    """把墙钟时间换算成 MuJoCo 子步数，并把余数留到下一帧。

    原实现是 ``n = int(dt / timestep)``：30 fps 下 dt=1/30、timestep=1/240，
    商恰好是 7.9999…，``int()`` 截断成 7 —— 每帧少算 1 个子步，实测
    14 s 墙钟只推进 12.3 s 仿真（慢 12%）。这里改成累计余数，长跑不漂移。

    >>> total = 0.0
    >>> acc, n_all = 0.0, 0
    >>> for _ in range(100):
    ...     n, acc = advance_budget(acc, 1 / 30, 1 / 240)
    ...     n_all += n
    >>> n_all
    800
    """
    accum += float(dt)
    n = int(accum / float(timestep) + 1e-6)     # 容差吸收 1/240 的浮点误差
    n = max(0, min(n, max_steps))
    return n, accum - n * float(timestep)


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
        self._step_accum = 0.0          # 子步余数（见 advance_budget）
        self.W, self.H = W, H
        # 比赛时钟：AUTO 30 s → TRANSITION 8 s → TELEOP 120 s（手册 §10）
        self.clock = MatchClock.from_config(self.m.cfg.match)
        self._last_tips = {"red": 0, "blue": 0}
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
        self.m.model.opt.timestep = 0.0041666667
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
        c = self._up_cell()
        self.cam = {"dist": 1.3, "azimuth": 205.0, "elevation": -6.0,
                    "look": [float(c[0]), float(c[1]), float(c[2])]}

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
        up_idx = self.m.up_cell_index(alliance)
        rot = self.m.data.xmat[self.m.hive_body[alliance]].reshape(3, 3)
        # 瞄点：**内腔中心**（不是格口中心）。原来瞄"格口往里 5 cm、再压低 4 cm"，
        # 这个偏移是沿格口法线算的，HIVE 翻到另一侧后法线方向变了，落点会偏到
        # 格口外沿（球撞边缘、能量被吃掉、堆在靠近格口的一侧），导致「翻过去之后
        # 再投球推不回来」。瞄内腔中心 → 两个方向的落点一致，球都滚到格底角落。
        cavity_local = np.array([0.0, cell_geometry.cell_center_y(up_idx),
                                 0.5 * (cell_geometry.FLOOR_Z + cell_geometry.TOP_Z)])
        hive_pos = self.m.data.xpos[self.m.hive_body[alliance]]
        mouth_point = hive_pos + rot @ cavity_local - np.array([0.0, 0.0, 0.03])
        # 出手朝向：从站位指向瞄点（水平面内）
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
        self.clock.reset()
        self._last_tips = {"red": 0, "blue": 0}
        # 重置翻转观测状态（物理翻转不用改 qpos，只要把「上次停在哪侧」对齐）
        for a in ("red", "blue"):
            self.m.tipping[a] = {"state": "idle", "side": 1, "angle": 0.0,
                                 "cooldown": 0.0, "boost": 0.0, "boost_dir": 1.0}
            self.m.tipping[a]["angle"] = self.m.data.qpos[self.m.hive_joint_q[a]]
            self.m.tipping[a]["side"] = 1 if self.m.tipping[a]["angle"] >= 0 else -1
            self.m.data.qpos[self.m.hive_joint_q[a]] = self.m.cfg.hive.stop_angle_rad
            self.m.data.qvel[self.m.hive_joint_v[a]] = 0.0
        mujoco.mj_forward(self.m.model, self.m.data)

    # ------------------------------------------------ 推进 / 渲染
    def step(self, dt: float):
        n, self._step_accum = advance_budget(self._step_accum, dt,
                                             self.m.model.opt.timestep)
        if n <= 0:
            return
        for _ in range(n):
            self.m.step(self.m.model.opt.timestep)
        # 比赛时钟：只在「开始比赛」后推进，顺便把翻转记进事件日志
        if self.clock.running:
            self.clock.tick(dt)
            for a in ("red", "blue"):
                tips = int(self.m._tips.get(a, 0))
                if tips > self._last_tips[a]:
                    self.clock.log("tip", alliance=a, tips=tips,
                                   score=tips * TIP_POINTS)
                    self._last_tips[a] = tips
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
                      "tips": int(m._tips.get(a, 0)),
                      "state": "翻转中" if st == "tipping" else "待翻"}
        out["dropped"] = self.dropped
        out["remaining"] = len(self.pollen) + len(self.nectar) - len(self.used)
        out["tip_mass_g"] = m.tip_mass_kg * 1000.0
        # 比赛层
        clk = self.clock
        out["phase"] = clk.phase
        out["phase_label"] = clk.label
        out["phase_remaining"] = clk.phase_remaining
        out["match_elapsed"] = clk.elapsed
        out["match_running"] = clk.running
        out["score"] = MatchClock.score({a: int(m._tips.get(a, 0)) for a in ("red", "blue")})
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


def _startup_error_text(exc: BaseException) -> str:
    return (
        f"HIVE 沙盒无法启动：{type(exc).__name__}: {exc}\n\n"
        "常见原因：\n"
        "  1) 依赖没装 —— 在仓库目录执行\n"
        "     pip install mujoco numpy pyyaml pillow\n"
        "  2) 显卡/驱动不支持 OpenGL 3.1+（虚拟机、远程桌面、老驱动最常见）\n"
        "     MuJoCo 的离屏渲染需要可用的 OpenGL，换本机跑或更新显卡驱动。"
    )


def report_startup_error(message: str) -> None:
    """启动失败时给用户看得懂的提示：能弹窗就弹窗，弹不出来至少写 stderr。

    双击 run.py 时控制台通常一闪而过，所以窗口优先；`messagebox` 也失败
    （没有 Tk/没有桌面）就退回 stderr，绝不吞掉错误。
    """
    print(message, file=sys.stderr)
    try:
        import tkinter as tk
        from tkinter import messagebox
        r = tk.Tk()
        r.withdraw()
        messagebox.showerror("HIVE 沙盒启动失败", message)
        r.destroy()
    except Exception as exc:                     # 连 Tk 都没有就到此为止
        print(f"[提示] 无法弹窗（{type(exc).__name__}），错误见上。", file=sys.stderr)


def run_gui() -> int:
    """启动沙盒窗口。返回进程退出码（0 正常，1 启动失败）。"""
    import tkinter as tk

    from PIL import Image, ImageTk

    try:
        sb = Sandbox()
    except Exception as exc:                     # 依赖缺失 / 无 OpenGL
        report_startup_error(_startup_error_text(exc))
        return 1

    root = tk.Tk()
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

    scale = tk.Scale(row1, from_=1, to=max(1, min(30, max_balls)),
                     orient="horizontal", showvalue=0, length=260,
                     bg=GUI_BG, fg="#9fe3b0", troughcolor="#2a333d",
                     highlightthickness=0, sliderrelief="flat")

    def on_scale(v):
        """滑条被拖动：同步状态与数字。"""
        count["n"] = max(1, int(float(v)))
        count_lbl.config(text=str(count["n"]))

    def set_count(n: int):
        """预设按钮用：**必须同时改状态和滑条位置**。

        tkinter 的 ``Scale.set()`` 不会触发 ``command`` 回调（实测：设完
        get() 变了，回调一次都没进），所以原来只调 ``scale.set(n)`` 的预设
        按钮只会移动滑条，``count["n"]`` 还是旧值 —— 点 "1" 再投球，实际
        投出去的是上一次的数量。
        """
        n = clamp_count(n, scale.cget("to"))
        count["n"] = n
        scale.set(n)
        count_lbl.config(text=str(n))

    scale.config(command=on_scale)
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

    # ---- 比赛：开始 / 暂停（AUTO 30s → 换场 8s → TELEOP 120s）
    def toggle_match():
        if sb.clock.running:
            sb.clock.pause()
        else:
            sb.clock.start()
        btn_match.config(text="暂停比赛" if sb.clock.running else "开始比赛")

    tk.Label(row2, text="  ", bg=GUI_BG).pack(side="left")
    btn_match = mk(row2, "开始比赛", toggle_match, width=8)
    btn_match.pack(side="left", padx=3)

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
        sc = r["score"]
        clock_txt = (f"{r['phase_label']} {int(r['phase_remaining'] // 60):d}:"
                     f"{int(r['phase_remaining'] % 60):02d}"
                     if r["match_running"] or r["match_elapsed"] > 0 else "待开始")
        info.set(f"比分 红{sc['red']:3d} : 蓝{sc['blue']:3d}   {clock_txt}   "
                 f"红 {rd['angle']:+6.1f}° 载荷{rd['load_g']:5.0f}g 翻{rd['tips']}次 {rd['state']}   "
                 f"蓝 {bl['angle']:+6.1f}° 载荷{bl['load_g']:5.0f}g 翻{bl['tips']}次 {bl['state']}   "
                 f"阈值 {r['tip_mass_g']:.0f}g   已投 {r['dropped']} / 余 {r['remaining']}   "
                 f"{sb.W}×{sb.H}   {fps['v']:.0f} fps"
                 + (f"   {fps['err']}" if fps["err"] else ""))
        elapsed = time.perf_counter() - now
        root.after(max(1, int((TARGET_DT - elapsed) * 1000)), loop)

    root.after(60, loop)
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(run_gui())
