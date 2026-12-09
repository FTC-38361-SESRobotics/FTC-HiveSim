"""AIM MAP：站位 / 格口扇区简图（MuJoCo scene 折线叠加）。"""
from __future__ import annotations

import math
from typing import List, Optional, Sequence, Tuple

import numpy as np

from biobuzz_sim.gui.camera import add_polyline


Point = Tuple[float, float, float]


def _ring(cx: float, cy: float, r: float, z: float = 0.04,
          n: int = 20) -> List[Point]:
    pts: List[Point] = []
    for i in range(n + 1):
        a = 2.0 * math.pi * i / n
        pts.append((cx + r * math.cos(a), cy + r * math.sin(a), z))
    return pts


def _cross(cx: float, cy: float, s: float = 0.08,
           z: float = 0.05) -> List[Point]:
    return [(cx - s, cy, z), (cx + s, cy, z), (cx, cy, z),
            (cx, cy - s, z), (cx, cy + s, z)]


def build_aim_map_polylines(world, alliance: str,
                           robot_keys: Sequence[str]
                           ) -> List[List[Point]]:
    """本方 HIVE 上格格口、两侧站位、本车位置。"""
    lines: List[List[Point]] = []
    try:
        up = world.up_cell_index(alliance)
        mouth = world.mouth_world_point(alliance, up)
        cell = world._cell_world_centers(alliance)[up]
        s0 = world._pick_stance(alliance, cell, prefer_dx=-0.32)
        s1 = world._pick_stance(alliance, cell, prefer_dx=+0.32)
    except Exception:  # noqa: BLE001
        return lines

    mx, my = float(mouth[0]), float(mouth[1])
    lines.append(_ring(mx, my, 0.12, z=0.06))
    # 格口外法向短箭
    try:
        axis = world.mouth_dir_world(alliance, up)
        nx, ny = float(axis[0]), float(axis[1])
        n = math.hypot(nx, ny) or 1.0
        nx, ny = nx / n, ny / n
        lines.append([(mx, my, 0.07),
                      (mx + 0.35 * nx, my + 0.35 * ny, 0.07)])
        # 扇区两侧
        ang = math.atan2(ny, nx)
        for da in (-0.55, 0.55):
            a = ang + da
            lines.append([(mx, my, 0.05),
                          (mx + 0.55 * math.cos(a),
                           my + 0.55 * math.sin(a), 0.05)])
    except Exception:  # noqa: BLE001
        pass

    for s in (s0, s1):
        lines.append(_ring(float(s[0]), float(s[1]), 0.18, z=0.04))
        lines.append(_cross(float(s[0]), float(s[1])))

    for key in robot_keys:
        rob = world.robots.get(key)
        if rob is None:
            continue
        p = world.data.xpos[rob.body]
        lines.append(_ring(float(p[0]), float(p[1]), 0.10, z=0.05, n=12))
    return lines


def make_overlay(world, alliance: str, robot_keys: Sequence[str],
                 shot_arc: Optional[Sequence[Point]] = None):
    """返回 render_rgb 可用的 overlays callable。"""

    def _draw(scene) -> None:
        for poly in build_aim_map_polylines(world, alliance, robot_keys):
            if len(poly) >= 2:
                add_polyline(scene, poly, rgba=(0.2, 0.95, 0.55, 0.9),
                             width=0.012)
        if shot_arc and len(shot_arc) >= 2:
            add_polyline(scene, list(shot_arc),
                         rgba=(1.0, 0.85, 0.2, 0.95), width=0.014)

    return _draw
