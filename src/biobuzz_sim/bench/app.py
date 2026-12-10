"""机构台窗口：电机转速指令 + 鼠标弹簧拖动。"""
from __future__ import annotations

import time
import tkinter as tk
import mujoco
import numpy as np
from PIL import Image, ImageTk

from biobuzz_sim.bench.world import MOTORS, build_model
from biobuzz_sim.gui.camera import OrbitCam, letterbox_image, render_rgb
from biobuzz_sim.physics.mj_match import MjMatch
from biobuzz_sim.physics.robot_model import (
    MOTOR_DRIVE_RPM, TRACK_W, WHEEL_R, WHEELBASE,
)

RENDER_W, RENDER_H = 800, 520


def _rpm_to_rad(rpm: float) -> float:
    return float(rpm) * 2.0 * np.pi / 60.0


class MechBench:
    def __init__(self) -> None:
        self.model = build_model()
        self.data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, self.data)
        self.renderer = mujoco.Renderer(self.model, RENDER_H, RENDER_W)
        self.cam = OrbitCam("overview")
        self.cam.dist = 1.15
        self.cam.elevation = -22
        self.cam.azimuth = 125
        self.cam.look = [0.0, 0.0, 0.08]
        self.cam_obj = mujoco.MjvCamera()
        self._home = self.cam.to_dict()

        self.actuators = {
            name: mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
            for name, _label, _lim in MOTORS
        }
        self.rpm_vars = {}
        self._grab = None  # (body, local_point)
        self._orbit = {"on": False, "x": 0, "y": 0}
        self._cfg_t = 0.0
        self._photo = None
        self._cached = None
        self._stick = {"on": False, "nx": 0.0, "ny": 0.0}

        self.root = tk.Tk()
        self.root.title("BIOBUZZ · 机构台")
        self.root.geometry("1280x760")
        self.root.configure(bg="#121418")
        self._build()
        self.root.bind("<Configure>", self._on_configure)
        self.root.protocol("WM_DELETE_WINDOW", self._close)
        self._last = time.perf_counter()
        self.root.after(16, self._loop)

    def _build(self) -> None:
        side = tk.Frame(self.root, bg="#1b212b", width=300)
        side.pack(side="left", fill="y")
        side.pack_propagate(False)
        tk.Label(side, text="虚拟摇杆", bg="#1b212b", fg="#d5dde6",
                 font=("Microsoft YaHei UI", 12, "bold")).pack(anchor="w", padx=12, pady=(12, 2))
        tk.Label(side, text="拖动圆点 · 上前进 · 右平移 · 松开回中",
                 bg="#1b212b", fg="#8ea0b5",
                 font=("Microsoft YaHei UI", 9)).pack(anchor="w", padx=12)
        self.stick = tk.Canvas(side, width=220, height=220, bg="#12161c",
                               highlightthickness=1, highlightbackground="#2a3342")
        self.stick.pack(padx=12, pady=6)
        self._stick_r = 78
        self.stick.bind("<ButtonPress-1>", self._stick_down)
        self.stick.bind("<B1-Motion>", self._stick_move)
        self.stick.bind("<ButtonRelease-1>", self._stick_up)
        self._draw_stick()
        tk.Label(side, text="电机转速指令", bg="#1b212b", fg="#d5dde6",
                 font=("Microsoft YaHei UI", 12, "bold")).pack(anchor="w", padx=12, pady=(12, 4))
        tk.Label(
            side,
            text="速度执行器，力矩不超过堵转。\n和地面接触、滚子自旋仍由求解器计算。",
            bg="#1b212b", fg="#8ea0b5", justify="left",
            font=("Microsoft YaHei UI", 9),
        ).pack(anchor="w", padx=12, pady=(0, 8))
        for name, label, limit in MOTORS:
            var = tk.DoubleVar(value=0.0)
            self.rpm_vars[name] = (var, limit)
            box = tk.Frame(side, bg="#1b212b")
            box.pack(fill="x", padx=12, pady=4)
            tk.Label(box, text=f"{label}  ±{limit:.0f} rpm", bg="#1b212b",
                     fg="#c5d0dc", font=("Microsoft YaHei UI", 9)).pack(anchor="w")
            tk.Scale(
                box, from_=-limit, to=limit, resolution=1, orient="horizontal",
                variable=var, bg="#1b212b", fg="#d5dde6",
                highlightthickness=0, troughcolor="#2a3342",
            ).pack(fill="x")
        row = tk.Frame(side, bg="#1b212b")
        row.pack(fill="x", padx=12, pady=(8, 2))
        tk.Button(row, text="重置", command=self._reset_sim,
                  bg="#243041", fg="#d5dde6", relief="flat").pack(side="left", expand=True, fill="x", padx=(0, 4))
        tk.Button(row, text="自由视角", command=self._free_view,
                  bg="#243041", fg="#d5dde6", relief="flat").pack(side="left", expand=True, fill="x")
        views = tk.Frame(side, bg="#1b212b")
        views.pack(fill="x", padx=12, pady=2)
        for text, cmd in (("正视", self._view_front), ("侧视", self._view_side), ("俯视", self._view_top)):
            tk.Button(views, text=text, command=cmd, bg="#182230", fg="#d5dde6",
                      relief="flat").pack(side="left", expand=True, fill="x", padx=2)
        tk.Button(side, text="电机回零", command=self._zero_motors,
                  bg="#243041", fg="#d5dde6", relief="flat").pack(fill="x", padx=12, pady=8)
        self.status = tk.StringVar(value="左键旋转 · 中键平移 · 滚轮缩放 · 右键拖零件")
        tk.Label(side, textvariable=self.status, bg="#1b212b", fg="#e7c36a",
                 wraplength=250, justify="left",
                 font=("Microsoft YaHei UI", 9)).pack(anchor="w", padx=12, pady=8)
        self.rate = tk.StringVar(value="")
        tk.Label(side, textvariable=self.rate, bg="#1b212b", fg="#8ea0b5",
                 font=("Consolas", 9)).pack(anchor="w", padx=12)

        self.canvas = tk.Canvas(self.root, bg="#000000", highlightthickness=0)
        self.canvas.pack(side="left", fill="both", expand=True)
        self.canvas.bind("<ButtonPress-1>", self._orbit_down)
        self.canvas.bind("<B1-Motion>", self._orbit_move)
        self.canvas.bind("<ButtonRelease-1>", self._orbit_up)
        self.canvas.bind("<ButtonPress-2>", self._pan_down)
        self.canvas.bind("<B2-Motion>", self._pan_move)
        self.canvas.bind("<ButtonRelease-2>", self._pan_up)
        self.canvas.bind("<Shift-ButtonPress-1>", self._pan_down)
        self.canvas.bind("<Shift-B1-Motion>", self._pan_move)
        self.canvas.bind("<ButtonPress-3>", self._grab_down)
        self.canvas.bind("<B3-Motion>", self._grab_move)
        self.canvas.bind("<ButtonRelease-3>", self._grab_up)
        self.canvas.bind("<MouseWheel>", self._zoom)

    def _zero_motors(self) -> None:
        for var, _lim in self.rpm_vars.values():
            var.set(0.0)
        self._stick.update(on=False, nx=0.0, ny=0.0)
        self._draw_stick()

    def _draw_stick(self) -> None:
        c = self.stick
        c.delete("all")
        cx = cy = 110
        r = self._stick_r
        c.create_oval(cx - r, cy - r, cx + r, cy + r, outline="#3d4c60", width=2)
        c.create_line(cx - r, cy, cx + r, cy, fill="#2a3342")
        c.create_line(cx, cy - r, cx, cy + r, fill="#2a3342")
        kx = cx + self._stick["nx"] * r
        ky = cy + self._stick["ny"] * r
        c.create_oval(kx - 14, ky - 14, kx + 14, ky + 14, fill="#4ec4d9", outline="")

    def _stick_set(self, x: float, y: float) -> None:
        dx, dy = x - 110, y - 110
        dist = max(1e-6, (dx * dx + dy * dy) ** 0.5)
        if dist > self._stick_r:
            dx *= self._stick_r / dist
            dy *= self._stick_r / dist
        self._stick["nx"] = dx / self._stick_r
        self._stick["ny"] = dy / self._stick_r
        self._draw_stick()
        self._apply_stick()

    def _stick_down(self, e) -> None:
        self._stick["on"] = True
        self._stick_set(e.x, e.y)

    def _stick_move(self, e) -> None:
        if self._stick["on"]:
            self._stick_set(e.x, e.y)

    def _stick_up(self, _e=None) -> None:
        self._stick.update(on=False, nx=0.0, ny=0.0)
        self._draw_stick()
        for name in ("drv0", "drv1", "drv2", "drv3"):
            self.rpm_vars[name][0].set(0.0)

    def _apply_stick(self) -> None:
        """圆点偏移 → 车体 vx/vy → 四轮转速。屏幕向上为前进，向右为右移。"""
        v_max = MOTOR_DRIVE_RPM * 2.0 * np.pi / 60.0 * WHEEL_R
        vx = -self._stick["ny"] * v_max
        vy = -self._stick["nx"] * v_max
        spins = MjMatch.mecanum_wheel_speeds(
            vx, vy, 0.0, WHEEL_R, WHEELBASE * 0.5, TRACK_W * 0.5)
        for name, w in zip(("drv0", "drv1", "drv2", "drv3"), spins):
            rpm = float(w) * 60.0 / (2.0 * np.pi)
            lim = self.rpm_vars[name][1]
            self.rpm_vars[name][0].set(max(-lim, min(lim, rpm)))

    def _on_configure(self, event) -> None:
        if event.widget is self.root:
            self._cfg_t = time.perf_counter()

    def _apply_motors(self) -> None:
        if self._stick["on"]:
            self._apply_stick()
        for name, (var, _lim) in self.rpm_vars.items():
            aid = self.actuators[name]
            if aid >= 0:
                self.data.ctrl[aid] = _rpm_to_rad(var.get())

    def _ray(self, x: int, y: int):
        w = max(1, self.canvas.winfo_width())
        h = max(1, self.canvas.winfo_height())
        # 画布 letterbox 后的有效画面
        scale = min(w / RENDER_W, h / RENDER_H)
        nw, nh = RENDER_W * scale, RENDER_H * scale
        ox, oy = (w - nw) / 2, (h - nh) / 2
        if not (ox <= x <= ox + nw and oy <= y <= oy + nh):
            return -1, None
        relx = (x - ox) / nw * 2 - 1
        rely = (y - oy) / nh * 2 - 1
        rely = -rely
        render_rgb(self.renderer, self.data, self.cam, cam_obj=self.cam_obj)
        vopt = mujoco.MjvOption()
        for i in range(6):
            vopt.geomgroup[i] = 1
        sel = np.zeros(3)
        geomid = np.array([-1], dtype=np.int32)
        flexid = np.array([-1], dtype=np.int32)
        skinid = np.array([-1], dtype=np.int32)
        body = int(mujoco.mjv_select(
            self.model, self.data, vopt, RENDER_W / RENDER_H,
            relx, rely, self.renderer.scene, sel, geomid, flexid, skinid))
        if body <= 0:
            return -1, None
        return body, sel

    def _orbit_down(self, e) -> None:
        self._orbit.update(on=True, x=e.x, y=e.y)

    def _orbit_move(self, e) -> None:
        if not self._orbit["on"] or self._orbit.get("pan"):
            return
        dx, dy = e.x - self._orbit["x"], e.y - self._orbit["y"]
        # 向右拖：绕场景顺时针转；向上拖：抬头
        self.cam.azimuth += dx * 0.45
        self.cam.elevation = max(
            self.cam.elev_min, min(self.cam.elev_max, self.cam.elevation - dy * 0.35))
        self._orbit.update(x=e.x, y=e.y)

    def _orbit_up(self, _e=None) -> None:
        self._orbit["on"] = False
        self._orbit["pan"] = False

    def _cam_axes(self):
        az = np.deg2rad(self.cam.azimuth)
        el = np.deg2rad(self.cam.elevation)
        forward = np.array([
            np.cos(el) * np.cos(az),
            np.cos(el) * np.sin(az),
            np.sin(el),
        ])
        right = np.cross(forward, np.array([0.0, 0.0, 1.0]))
        n = np.linalg.norm(right) or 1.0
        right /= n
        up = np.cross(right, forward)
        up /= np.linalg.norm(up) or 1.0
        return right, up

    def _pan_down(self, e) -> None:
        self._orbit.update(on=True, pan=True, x=e.x, y=e.y)

    def _pan_move(self, e) -> None:
        if not self._orbit.get("pan"):
            return
        dx, dy = e.x - self._orbit["x"], e.y - self._orbit["y"]
        right, up = self._cam_axes()
        scale = 0.0022 * self.cam.dist
        look = np.asarray(self.cam.look, dtype=float)
        look -= right * dx * scale
        look += up * dy * scale
        self.cam.look = look.tolist()
        self._orbit.update(x=e.x, y=e.y)

    def _pan_up(self, _e=None) -> None:
        self._orbit["pan"] = False
        self._orbit["on"] = False

    def _set_view(self, azimuth: float, elevation: float, dist: float) -> None:
        self.cam.azimuth = azimuth
        self.cam.elevation = elevation
        self.cam.dist = dist
        self.cam.look = [0.0, 0.0, 0.08]
        self.cam.mode = "overview"

    def _free_view(self) -> None:
        self.cam.sync_from_dict(self._home)
        self.cam.mode = "overview"
        self.status.set("自由视角：左键旋转 · 中键或 Shift+左键平移 · 滚轮缩放")

    def _view_front(self) -> None:
        self._set_view(180.0, -12.0, 1.25)

    def _view_side(self) -> None:
        self._set_view(90.0, -12.0, 1.25)

    def _view_top(self) -> None:
        self._set_view(90.0, -89.0, 1.6)

    def _reset_sim(self) -> None:
        mujoco.mj_resetData(self.model, self.data)
        mujoco.mj_forward(self.model, self.data)
        self._grab = None
        self._zero_motors()
        self._free_view()
        self.status.set("已重置姿态、转速和视角")

    def _zoom(self, e) -> None:
        self.cam.zoom(0.9 if e.delta > 0 else 1.1)

    def _grab_down(self, e) -> None:
        body, sel = self._ray(e.x, e.y)
        if body < 0 or sel is None:
            self._grab = None
            self.status.set("没有点到零件")
            return
        xpos = self.data.xpos[body]
        xmat = self.data.xmat[body].reshape(3, 3)
        local = xmat.T @ (sel - xpos)
        self._grab = {"body": body, "local": local, "target": sel.copy()}
        name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_BODY, body) or str(body)
        self.status.set(f"拖动 {name}")

    def _grab_move(self, e) -> None:
        if not self._grab:
            return
        body, sel = self._ray(e.x, e.y)
        if sel is not None:
            self._grab["target"] = sel

    def _grab_up(self, _e=None) -> None:
        self._grab = None
        self.status.set("左键转视角 · 右键按住零件拖动")

    def _apply_drag(self) -> None:
        self.data.xfrc_applied[:] = 0.0
        if not self._grab:
            return
        bid = self._grab["body"]
        local = self._grab["local"]
        xmat = self.data.xmat[bid].reshape(3, 3)
        point = self.data.xpos[bid] + xmat @ local
        target = self._grab["target"]
        delta = target - point
        force = np.clip(900.0 * delta, -120.0, 120.0)
        # 点力换到质心：力 + 力矩
        torque = np.cross(point - self.data.xpos[bid], force)
        self.data.xfrc_applied[bid, :3] = force
        self.data.xfrc_applied[bid, 3:] = torque

    def _loop(self) -> None:
        moving = (time.perf_counter() - self._cfg_t) < 0.2
        t0 = time.perf_counter()
        if not moving:
            self._apply_motors()
            dt = min(0.05, t0 - self._last)
            self._last = t0
            n = max(1, min(8, int(dt / float(self.model.opt.timestep))))
            for _ in range(n):
                self._apply_drag()
                mujoco.mj_step(self.model, self.data)
            rgb = render_rgb(self.renderer, self.data, self.cam, cam_obj=self.cam_obj)
            self._cached = rgb
            self._blit(rgb)
            elapsed = max(1e-3, time.perf_counter() - t0)
            self.rate.set(f"本帧物理步 {n} · 绘制约 {1.0/elapsed:.0f} Hz")
        elif self._cached is not None:
            self._blit(self._cached)
        delay = max(1, int((1 / 30 - (time.perf_counter() - t0)) * 1000))
        self.root.after(delay, self._loop)

    def _blit(self, rgb) -> None:
        cw = max(1, self.canvas.winfo_width())
        ch = max(1, self.canvas.winfo_height())
        img, ox, oy = letterbox_image(rgb, cw, ch)
        self._photo = ImageTk.PhotoImage(img)
        if getattr(self, "_img", None) is None:
            self._img = self.canvas.create_image(ox, oy, anchor="nw", image=self._photo)
        else:
            self.canvas.itemconfigure(self._img, image=self._photo)
            self.canvas.coords(self._img, ox, oy)

    def _close(self) -> None:
        self.root.destroy()

    def run(self) -> None:
        self.root.mainloop()


def main() -> None:
    MechBench().run()
