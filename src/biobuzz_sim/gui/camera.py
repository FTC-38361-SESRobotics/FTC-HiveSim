"""共享轨道相机：预设 + 自由拖拽 / 滚轮 / 跟随某车。"""
from __future__ import annotations

from copy import deepcopy
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import mujoco
import numpy as np

# 键位 1–7 对应顺序
PRESET_ORDER: Tuple[str, ...] = (
    "overview", "red", "blue", "topdown",
    "follow_A", "follow_B", "follow_C", "follow_D",
)

PRESET_LABELS: Dict[str, str] = {
    "overview": "全景",
    "red": "红 HIVE",
    "blue": "蓝 HIVE",
    "topdown": "俯视",
    "follow_A": "跟 A",
    "follow_B": "跟 B",
    "follow_C": "跟 C",
    "follow_D": "跟 D",
}

CAMERAS: Dict[str, dict] = {
    "overview": {"dist": 4.2, "azimuth": 90.0, "elevation": -52.0,
                 "look": [0.0, 0.0, 0.55]},
    "red": {"dist": 1.9, "azimuth": 200.0, "elevation": -12.0,
            "look": [-0.32, 0.4, 1.35]},
    "blue": {"dist": 1.9, "azimuth": 340.0, "elevation": -12.0,
             "look": [0.32, 0.4, 1.35]},
    "topdown": {"dist": 5.0, "azimuth": 90.0, "elevation": -89.0,
                "look": [0.0, 0.0, 0.3]},
    "follow_A": {"dist": 1.6, "azimuth": 90.0, "elevation": -35.0,
                 "look": [0.0, 0.0, 0.3]},
    "follow_B": {"dist": 1.6, "azimuth": 90.0, "elevation": -35.0,
                 "look": [0.0, 0.0, 0.3]},
    "follow_C": {"dist": 1.6, "azimuth": 270.0, "elevation": -35.0,
                 "look": [0.0, 0.0, 0.3]},
    "follow_D": {"dist": 1.6, "azimuth": 270.0, "elevation": -35.0,
                 "look": [0.0, 0.0, 0.3]},
    # 兼容旧名
    "follow": {"dist": 1.6, "azimuth": 90.0, "elevation": -35.0,
               "look": [0.0, 0.0, 0.3]},
}

FOLLOW_KEYS = {
    "follow": "A",
    "follow_A": "A",
    "follow_B": "B",
    "follow_C": "C",
    "follow_D": "D",
}


def copy_preset(name: str) -> dict:
    src = CAMERAS.get(name) or CAMERAS["overview"]
    return {k: (list(v) if isinstance(v, list) else v) for k, v in src.items()}


class OrbitCam:
    """轨道相机状态（与 MuJoCo MjvCamera 解耦）。"""

    def __init__(self, preset: str = "overview"):
        self.mode = preset if preset in CAMERAS else "overview"
        self.dist = 4.2
        self.azimuth = 90.0
        self.elevation = -52.0
        self.look: List[float] = [0.0, 0.0, 0.55]
        self.elev_min = -89.0
        self.elev_max = 25.0
        self.dist_min = 0.6
        self.dist_max = 9.0
        self.apply_preset(self.mode)

    def apply_preset(self, name: str) -> None:
        if name == "follow":
            name = "follow_A"
        if name not in CAMERAS:
            return
        p = copy_preset(name)
        self.mode = name
        self.dist = float(p["dist"])
        self.azimuth = float(p["azimuth"])
        self.elevation = float(p["elevation"])
        self.look = list(p["look"])

    @property
    def follow_key(self) -> Optional[str]:
        return FOLLOW_KEYS.get(self.mode)

    def orbit(self, dx: float, dy: float) -> None:
        self.azimuth -= dx * 0.5
        self.elevation = max(self.elev_min,
                             min(self.elev_max, self.elevation + dy * 0.35))
        # 拖拽后保留跟随目标，但标记为自由偏移（mode 仍 follow_*）

    def zoom(self, factor: float) -> None:
        self.dist = max(self.dist_min, min(self.dist_max, self.dist * factor))

    def to_dict(self) -> dict:
        return {"dist": self.dist, "azimuth": self.azimuth,
                "elevation": self.elevation, "look": list(self.look)}

    def sync_from_dict(self, d: dict) -> None:
        self.dist = float(d["dist"])
        self.azimuth = float(d["azimuth"])
        self.elevation = float(d["elevation"])
        self.look = list(d["look"])


def follow_lookat(world, key: str) -> Optional[List[float]]:
    rob = getattr(world, "robots", {}).get(key)
    if rob is None:
        return None
    p = world.data.xpos[rob.body]
    return [float(p[0]), float(p[1]), float(p[2]) + 0.15]


def apply_to_mjv(cam_obj: mujoco.MjvCamera, state: OrbitCam,
                 world=None) -> None:
    cam_obj.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam_obj.distance = state.dist
    cam_obj.azimuth = state.azimuth
    cam_obj.elevation = state.elevation
    look = list(state.look)
    fk = state.follow_key
    if fk and world is not None:
        fl = follow_lookat(world, fk)
        if fl is not None:
            look = fl
    cam_obj.lookat[:] = look


def add_polyline(scene, points, rgba=(1.0, 0.85, 0.15, 0.95),
                 width: float = 0.012) -> None:
    """在 MjvScene 上追加折线（投篮预瞄等）。"""
    if not points or len(points) < 2:
        return
    for i in range(len(points) - 1):
        if scene.ngeom >= scene.maxgeom:
            break
        a = np.asarray(points[i], dtype=float)
        b = np.asarray(points[i + 1], dtype=float)
        geom = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(
            geom,
            mujoco.mjtGeom.mjGEOM_CAPSULE,
            np.zeros(3),
            np.zeros(3),
            np.eye(3).flatten(),
            np.asarray(rgba, dtype=float),
        )
        mujoco.mjv_connector(
            geom, mujoco.mjtGeom.mjGEOM_CAPSULE, float(width), a, b)
        scene.ngeom += 1


def render_rgb(renderer, data, state: OrbitCam, world=None,
               cam_obj: Optional[mujoco.MjvCamera] = None,
               overlays=None):
    """统一渲染路径：MjvCamera → Renderer.render()。

    overlays: 可选 callable(scene) 或折线点列 list[(x,y,z)]。
    """
    c = cam_obj if cam_obj is not None else mujoco.MjvCamera()
    apply_to_mjv(c, state, world)
    # 默认 MjvOption.geomgroup 只开 0/1/2；结构若误标 ≥3 会「消失」。全开兜底。
    vopt = mujoco.MjvOption()
    for gi in range(6):
        vopt.geomgroup[gi] = 1
    renderer.update_scene(data, camera=c, scene_option=vopt)
    try:
        # CAD/体素壳常有翻转法线；关面剔除以免车架/轮「破洞」
        renderer.scene.flags[mujoco.mjtRndFlag.mjRND_CULL_FACE] = 0
    except Exception:  # noqa: BLE001
        pass
    if overlays is not None:
        try:
            if callable(overlays):
                overlays(renderer.scene)
            else:
                add_polyline(renderer.scene, overlays)
        except Exception:  # noqa: BLE001
            pass
    return renderer.render()


def letterbox_image(img, cw: int, ch: int):
    """按原图比例缩放入画布，黑边留空（不拉伸变形）。返回 (pil, ox, oy)。"""
    from PIL import Image
    import numpy as np
    if not hasattr(img, "shape"):
        img = np.asarray(img)
    pil = Image.fromarray(img)
    iw, ih = pil.size
    cw, ch = max(1, int(cw)), max(1, int(ch))
    # 画布刚好等于渲染分辨率时跳过缩放（60fps 热路径）
    if cw == iw and ch == ih:
        return pil, 0, 0
    scale = min(cw / iw, ch / ih)
    nw = max(1, int(round(iw * scale)))
    nh = max(1, int(round(ih * scale)))
    if (nw, nh) != (iw, ih):
        pil = pil.resize((nw, nh), Image.BILINEAR)
    ox = (cw - nw) // 2
    oy = (ch - nh) // 2
    return pil, ox, oy


def bind_orbit_mouse(canvas, state: OrbitCam, on_drag: Optional[Callable] = None):
    """给 Tk Canvas 绑左键轨道 + 滚轮缩放。返回 handlers dict。"""
    drag = {"on": False, "x": 0, "y": 0}

    def on_press(e):
        drag.update(on=True, x=e.x, y=e.y)

    def on_move(e):
        if not drag["on"]:
            return
        state.orbit(e.x - drag["x"], e.y - drag["y"])
        drag.update(x=e.x, y=e.y)
        if on_drag:
            on_drag()

    def on_release(_e=None):
        drag["on"] = False

    def on_wheel(e):
        state.zoom(0.9 if e.delta > 0 else 1.1)
        if on_drag:
            on_drag()

    canvas.bind("<ButtonPress-1>", on_press)
    canvas.bind("<B1-Motion>", on_move)
    canvas.bind("<ButtonRelease-1>", on_release)
    canvas.bind("<MouseWheel>", on_wheel)
    return drag
