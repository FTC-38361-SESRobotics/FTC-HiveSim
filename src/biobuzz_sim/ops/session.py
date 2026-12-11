"""运维大屏仿真会话：MatchRunner + 渲染 + 人手/验收状态。"""
from __future__ import annotations

import base64
import io
import math
import threading
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import mujoco
import numpy as np
from PIL import Image

from biobuzz_sim.gui.aim_map import make_overlay
from biobuzz_sim.gui.camera import PRESET_ORDER, OrbitCam, render_rgb
from biobuzz_sim.gui.human_seats import alliance_of_key, resolve_seat
from biobuzz_sim.match.policies import ManualPolicy, ScriptedPolicy
from biobuzz_sim.match.runner import MatchRunner
from biobuzz_sim.ops.telemetry import build_telemetry

ROOT = Path(__file__).resolve().parents[3]
# 降级路径分辨率（独立 OpenGL 观赛时不建 Renderer）
# 640×400 在大屏上会被严重拉伸发糊；720p 在集显上仍可接受
RENDER_W, RENDER_H = 1280, 720
JPEG_QUALITY = 72


class MatchSession:
    def __init__(self, seed: int = 0, prefer_gl_present: bool = True):
        self.seed = int(seed)
        self.speed = 1.0
        self.paused = False
        self.mode = "ai"          # ai | java_idle
        self.seat = "off"         # off | red_a | blue_c | red_ab
        self.human_on = False
        self.aim_map = False
        self.drive_key = "A"
        self.human_keys: Tuple[str, ...] = ()
        self.accept_status: Dict[str, Any] = {}
        self.java_status: Dict[str, Any] = {"state": "idle"}
        self.hist_score_diff: List[float] = []
        self.hist_tip_red: List[float] = []
        self.hist_speed_a: List[float] = []
        self._axes: Dict[str, Tuple[float, float, float]] = {}
        self._lock = threading.RLock()
        self._wall0 = time.perf_counter()
        self._last_wall = self._wall0
        self._sim_anchor = 0.0
        self._clock_run = False
        self._clock_thread: Optional[threading.Thread] = None
        self._snap_lock = threading.Lock()
        self._published: Optional[dict] = None
        self._pub_t = 0.0
        self.runner: Optional[MatchRunner] = None
        self.renderer = None
        self.orbit = OrbitCam("overview")
        self.cam_obj = mujoco.MjvCamera()
        self._last_jpeg = b""
        self._frame_i = 0
        self.prefer_gl_present = bool(prefer_gl_present)
        # 先按观赛窗路径建，避免先建 MuJoCo Renderer 抢走 OpenGL 上下文
        self.use_gl_present = bool(prefer_gl_present)
        self.rebuild()

    # ---------------------------------------------------------------- build
    def rebuild(self, seed: Optional[int] = None) -> None:
        running = bool(self._clock_run)
        self.stop_realtime()
        with self._lock:
            if seed is not None:
                self.seed = int(seed)
            if self.runner is not None:
                try:
                    self.runner.close()
                except Exception:  # noqa: BLE001
                    pass
            self.runner = MatchRunner(
                seed=self.seed, visuals=True, field_collision=True)
            # Scripted AI both sides
            self.runner.policies["red"] = ScriptedPolicy(
                "red", self.runner.rng)
            self.runner.policies["blue"] = ScriptedPolicy(
                "blue", self.runner.rng)
            self.runner.manual = None
            # GL 观赛时不建 MuJoCo Renderer（全屏卡顿主因，也会抢走 pygame 上下文）
            if self.renderer is not None:
                try:
                    self.renderer.close()
                except Exception:  # noqa: BLE001
                    pass
                self.renderer = None
            if not self.use_gl_present:
                self.renderer = mujoco.Renderer(
                    self.runner.world.model, height=RENDER_H, width=RENDER_W)
            self.orbit.apply_preset("overview")
            self._wall0 = time.perf_counter()
            self._last_wall = self._wall0
            self._sim_anchor = float(self.runner.clock.t)
            self.hist_score_diff.clear()
            self.hist_tip_red.clear()
            self.hist_speed_a.clear()
            self.java_status = {"state": "idle"}
            self._published = None
            self._apply_seat_locked()
        if running:
            self.start_realtime()

    def enable_gl_present(self, on: bool) -> None:
        """切换呈现后端；会重建 Renderer（开 GL 时拆掉）。"""
        on = bool(on)
        if on == self.use_gl_present:
            return
        self.use_gl_present = on
        with self._lock:
            if on:
                if self.renderer is not None:
                    try:
                        self.renderer.close()
                    except Exception:  # noqa: BLE001
                        pass
                self.renderer = None
            elif self.runner is not None and self.renderer is None:
                self.renderer = mujoco.Renderer(
                    self.runner.world.model, height=RENDER_H, width=RENDER_W)

    def pose_snapshot(self) -> Optional[dict]:
        # 已发布的快照不走物理锁，避免和 mj_step 互相等待
        if self._clock_run:
            with self._snap_lock:
                snap = self._published
            if snap is not None:
                self._follow_locked(snap)
                return snap
        with self._lock:
            m = self.runner
            if m is None:
                return None
            snap = self._decorate_snap_locked(m.world.pose_snapshot())
            self._follow_locked(snap)
            self._frame_i += 1
            if self._frame_i % 2 == 0:
                self._push_history_locked()
            return snap

    def _follow_locked(self, snap: dict) -> None:
        fk = self.orbit.follow_key
        if fk and fk in (snap.get("robots") or {}):
            p = snap["robots"][fk]["pos"]
            self.orbit.look = [float(p[0]), float(p[1]),
                               float(p[2]) + 0.15]

    def _decorate_snap_locked(self, snap: dict) -> dict:
        m = self.runner
        if m is None:
            return snap
        # 观赛窗 HUD：比分 / 阶段 / TIP 载荷（不经 Renderer）
        try:
            from biobuzz_sim.ops.telemetry import tip_load_pct
            sc = m.score.summary()
            snap["hud"] = {
                "t": float(m.clock.t),
                "phase": str(m.clock.phase),
                "remaining": float(m.clock.remaining),
                "paused": bool(self.paused),
                "speed": float(self.speed),
                "seed": int(self.seed),
                "score": {
                    "red": int(sc["red"]["score"]),
                    "blue": int(sc["blue"]["score"]),
                },
                "tips": {
                    "red": int(sc["red"]["tips"]),
                    "blue": int(sc["blue"]["tips"]),
                },
                "tip_pct": {
                    "red": float(tip_load_pct(m.world, "red")),
                    "blue": float(tip_load_pct(m.world, "blue")),
                },
                "camera": self.orbit.mode,
            }
            evs = []
            for e in list(m.score.events)[-6:]:
                evs.append({
                    "t": round(float(e.t), 1),
                    "alliance": e.alliance,
                    "kind": e.kind,
                    "points": int(e.points),
                })
            snap["hud"]["events"] = evs
        except Exception:  # noqa: BLE001
            snap["hud"] = {"t": float(snap.get("t", 0.0)), "phase": "—"}
        return snap

    def close(self) -> None:
        self.stop_realtime()
        with self._lock:
            if self.runner is not None:
                try:
                    self.runner.close()
                except Exception:  # noqa: BLE001
                    pass
            self.runner = None
            self.renderer = None

    # ---------------------------------------------------------------- seat / control
    def set_seat(self, seat: str) -> None:
        with self._lock:
            self.seat = seat if seat in (
                "off", "red_a", "blue_c", "red_ab") else "off"
            self._apply_seat_locked()

    def _apply_seat_locked(self) -> None:
        m = self.runner
        if m is None:
            return
        for ex in m.executors.values():
            ex.human_locked = False
            ex.manual_intake = None
        if self.seat == "off":
            self.human_on = False
            self.human_keys = ()
            m.manual = None
            return
        keys, drive, _lab = resolve_seat(self.seat)
        self.human_keys = keys
        self.drive_key = drive
        self.human_on = True
        m.manual = ManualPolicy(keys, drive_key=drive)
        for k in keys:
            ex = m.executors.get(k)
            if ex is not None:
                ex.human_locked = True
                ex.manual_intake = False

    def set_manual_axes(self, key: str, vx: float, vy: float, wz: float) -> None:
        with self._lock:
            self._axes[key] = (float(vx), float(vy), float(wz))
            m = self.runner
            if m is None or m.manual is None:
                return
            if key not in m.manual.keys:
                return
            m.manual.set_axes(vx=vx, vy=vy, wz=wz, key=key)

    def apply_manual_drive(self, key: str, vx: float, vy: float, wz: float,
                           intake: bool = False, shoot: bool = False,
                           outtake: bool = False) -> None:
        """网页控制台：速度 + 吸球/出手/吐球。"""
        self.set_manual_axes(key, vx, vy, wz)
        with self._lock:
            m = self.runner
            if m is None:
                return
            ex = m.executors.get(str(key))
            if ex is None:
                return
            ex.manual_intake = bool(intake)
            if shoot:
                try:
                    ex.force_fire(loose_deg=50.0)
                except Exception:  # noqa: BLE001
                    pass
            if outtake:
                try:
                    ex.outtake_one()
                except Exception:  # noqa: BLE001
                    pass

    def set_speed(self, speed: float) -> None:
        with self._lock:
            self.speed = float(max(0.25, min(4.0, speed)))
            self._resync_clock()

    def set_paused(self, paused: bool) -> None:
        with self._lock:
            self.paused = bool(paused)
            if not self.paused:
                self._resync_clock()

    def toggle_pause(self) -> None:
        self.set_paused(not self.paused)

    def set_camera(self, name: str) -> None:
        with self._lock:
            self.orbit.apply_preset(name)

    def orbit_drag(self, dx: float, dy: float) -> None:
        with self._lock:
            self.orbit.orbit(dx, dy)

    def zoom(self, factor: float) -> None:
        with self._lock:
            self.orbit.zoom(factor)

    def set_aim_map(self, on: bool) -> None:
        with self._lock:
            self.aim_map = bool(on)

    def toggle_aim_map(self) -> None:
        with self._lock:
            self.aim_map = not self.aim_map

    def _resync_clock(self) -> None:
        if self.runner is None:
            return
        sp = max(self.speed, 1e-6)
        now = time.perf_counter()
        self._wall0 = now - float(self.runner.clock.t) / sp
        self._last_wall = now
        self._sim_anchor = float(self.runner.clock.t)

    def _apply_teleop_axes_locked(self) -> None:
        m = self.runner
        if m is None:
            return
        if self.human_on and m.clock.phase == "TELEOP":
            for k in self.human_keys:
                ex = m.executors.get(k)
                if ex is not None:
                    ex.human_locked = True
            for k, ax in self._axes.items():
                if m.manual is not None and k in m.manual.keys:
                    m.manual.set_axes(vx=ax[0], vy=ax[1], wz=ax[2], key=k)
        elif self.human_on and m.clock.phase != "TELEOP":
            if m.manual is not None:
                for k in self.human_keys:
                    m.manual.set_axes(0.0, 0.0, 0.0, key=k)

    # ---------------------------------------------------------------- step / render
    def tick(self, *_args, **_kwargs) -> float:
        """没有实时线程时：按墙钟 Δt 推进。线程已启动则由线程独占步进。"""
        if self._clock_run:
            return 0.0
        with self._lock:
            return self._advance_wall_locked()

    def start_realtime(self) -> None:
        """物理与画面拆开：本线程按墙钟推进，绘制只读最近快照。"""
        if self._clock_thread is not None and self._clock_thread.is_alive():
            return
        self._resync_clock()
        self._clock_run = True
        self._clock_thread = threading.Thread(
            target=self._clock_loop, name="biobuzz-physics", daemon=True)
        self._clock_thread.start()

    def stop_realtime(self) -> None:
        self._clock_run = False
        th = self._clock_thread
        self._clock_thread = None
        if th is not None and th.is_alive() and threading.current_thread() is not th:
            th.join(timeout=2.0)

    def _clock_loop(self) -> None:
        # 锁只包住步进；观赛窗 draw 在锁外，所以能和物理重叠
        while self._clock_run:
            idle = True
            with self._lock:
                m = self.runner
                if m is None or self.paused or m.finished:
                    now = time.perf_counter()
                    self._last_wall = now
                    if m is not None and not m.finished:
                        sp = max(self.speed, 1e-6)
                        self._wall0 = now - float(m.clock.t) / sp
                else:
                    self._apply_teleop_axes_locked()
                    now = time.perf_counter()
                    self._last_wall = now
                    sp = max(self.speed, 1e-6)
                    behind = (now - self._wall0) * sp - float(m.clock.t)
                    if behind > 0.5:
                        self._resync_clock()
                        behind = 0.0
                    elif behind > 1e-4:
                        m.advance(float(min(behind, 0.05)))
                    if now - self._pub_t >= 1.0 / 60.0:
                        snap = self._decorate_snap_locked(m.world.pose_snapshot())
                        with self._snap_lock:
                            self._published = snap
                        self._pub_t = now
                        self._frame_i += 1
                        if self._frame_i % 4 == 0:
                            self._push_history_locked()
                    idle = behind < 0.003
            time.sleep(0.002 if idle else 0.0)

    def _advance_wall_locked(self) -> float:
        """持锁。返回推进前落后的仿真秒数。"""
        m = self.runner
        now = time.perf_counter()
        self._last_wall = now
        if m is None or m.finished or self.paused:
            return 0.0
        self._apply_teleop_axes_locked()
        sp = max(self.speed, 1e-6)
        target = (now - self._wall0) * sp
        behind = target - float(m.clock.t)
        if behind > 0.5:
            # 切窗/卡死：锚回墙钟，避免一次补几百毫秒把线程拖死
            self._resync_clock()
            return 0.0
        if behind > 1e-4:
            m.advance(float(behind))
        return float(behind)

    def _overlays_locked(self):
        m = self.runner
        if m is None:
            return None
        if not (self.aim_map or self.human_on):
            return None
        drive = self.drive_key
        keys = self.human_keys or (drive,)
        ex = m.executors.get(drive)
        arc = None
        if ex is not None and ex.robot.carried:
            try:
                arc = ex.predict_shot_arc()
            except Exception:  # noqa: BLE001
                arc = None
        if self.aim_map:
            al = alliance_of_key(drive)
            return make_overlay(m.world, al, keys, arc)
        return arc

    def render_rgb_array(self):
        """本机大屏用：返回 RGB ndarray；失败返回 None。

        锁内只快照渲染所需引用；实际 GL 渲染在锁外，避免后台 Java/验收卡帧。
        """
        with self._lock:
            m = self.runner
            if m is None or self.renderer is None:
                return None
            renderer = self.renderer
            data = m.world.data
            world = m.world
            orbit = self.orbit
            cam_obj = self.cam_obj
            overlays = self._overlays_locked()
        try:
            rgb = render_rgb(
                renderer, data, orbit,
                world=world, cam_obj=cam_obj, overlays=overlays)
        except Exception:  # noqa: BLE001
            return None
        with self._lock:
            self._frame_i += 1
            if self._frame_i % 2 == 0:
                self._push_history_locked()
        return rgb

    def render_jpeg(self) -> bytes:
        rgb = self.render_rgb_array()
        if rgb is None:
            return self._last_jpeg
        img = Image.fromarray(rgb)
        buf = io.BytesIO()
        img.save(buf, format="JPEG", quality=JPEG_QUALITY, optimize=True)
        self._last_jpeg = buf.getvalue()
        return self._last_jpeg

    def _push_history_locked(self) -> None:
        m = self.runner
        if m is None:
            return
        sc = m.score.summary()
        diff = float(sc["red"]["score"] - sc["blue"]["score"])
        from biobuzz_sim.ops.telemetry import tip_load_pct
        tip = tip_load_pct(m.world, "red")
        spd = 0.0
        if "A" in m.world.robots:
            va = m.world._qvel_adr(m.world.robots["A"].body)
            spd = float(math.hypot(m.world.data.qvel[va],
                                   m.world.data.qvel[va + 1]))
        self.hist_score_diff.append(diff)
        self.hist_tip_red.append(tip)
        self.hist_speed_a.append(spd)
        if len(self.hist_score_diff) > 180:
            self.hist_score_diff = self.hist_score_diff[-180:]
            self.hist_tip_red = self.hist_tip_red[-180:]
            self.hist_speed_a = self.hist_speed_a[-180:]

    def telemetry(self) -> Dict[str, Any]:
        with self._lock:
            return build_telemetry(self)

    def frame_message(self) -> Dict[str, Any]:
        jpeg = self.render_jpeg()
        b64 = base64.b64encode(jpeg).decode("ascii") if jpeg else ""
        return {
            "type": "frame",
            "t": float(self.runner.clock.t) if self.runner else 0.0,
            "jpeg": b64,
            "w": RENDER_W,
            "h": RENDER_H,
        }

    # ---------------------------------------------------------------- accept / java
    def run_accept_async(self, key: str = "all_auto") -> None:
        def _job():
            self.accept_status[key] = {"state": "running"}
            try:
                from biobuzz_sim.accept import runners
                fn = runners.AUTO_HANDLERS.get(key)
                if fn is None:
                    self.accept_status[key] = {
                        "state": "FAIL", "detail": f"unknown {key}"}
                    return
                ok, detail = fn()
                self.accept_status[key] = {
                    "state": "PASS" if ok else "FAIL",
                    "detail": detail[-1500:],
                    "ok": ok,
                }
            except Exception as e:  # noqa: BLE001
                self.accept_status[key] = {
                    "state": "FAIL", "detail": str(e), "ok": False}

        threading.Thread(target=_job, daemon=True).start()

    def run_java_async(self, which: str = "autoshoot") -> None:
        """后台跑开环/闭环 Java AUTO，结果写入 java_status（不卡推流）。"""
        mapping = {
            "autoshoot": (
                "examples/java/AutoShoot.java",
                "examples/java/robot_config_A.yaml"),
            "pinpoint": (
                "examples/java/AutoShootPinpoint.java",
                "examples/java/robot_config_A_pinpoint.yaml"),
            "dual": (
                "examples/java/DualStarterbotAuto.java",
                "examples/java/robot_config_starterbot_AB.yaml"),
        }
        if which not in mapping:
            self.java_status = {"state": "FAIL", "detail": f"unknown {which}"}
            return

        java_rel, cfg_rel = mapping[which]

        def _job():
            self.java_status = {"state": "running", "which": which}
            try:
                from biobuzz_sim.accept.runners import run_java_auto
                ok, detail = run_java_auto(java_rel, cfg_rel)
                self.java_status = {
                    "state": "PASS" if ok else "FAIL",
                    "which": which,
                    "ok": ok,
                    "detail": detail[-1500:],
                }
            except Exception as e:  # noqa: BLE001
                self.java_status = {
                    "state": "FAIL", "which": which, "detail": str(e)}

        threading.Thread(target=_job, daemon=True).start()
