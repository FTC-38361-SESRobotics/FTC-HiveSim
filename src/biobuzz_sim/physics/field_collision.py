"""场地碰撞体素过滤 + A 架腿/斜撑/脚边横撑（防穿模、中央可过）。"""
from __future__ import annotations

import math
from typing import Any, List, Mapping, Sequence, Tuple


# 车身可碰高度；斜撑中上段也要挡（顶梁 ~1.05 m 仍高于此）
ROBOT_HIT_Z_MAX = 0.72
# 水平跨度超过此值的低矮体素 = CAD 扫出来的假墙（真腿是短 stub）
SLAB_SPAN_M = 0.22

# A 架四角腿（CAD 体素簇中心）
AFRAME_FEET: Sequence[Tuple[float, float]] = (
    (-0.58, -0.44),
    (-0.58, 0.47),
    (0.58, -0.44),
    (0.58, 0.47),
)
AFRAME_LEG_HALF = (0.050, 0.050, 0.30)
AFRAME_LEG_Z = 0.32
# 顶汇聚点（手册/STEP：顶梁附近）
AFRAME_PEAK = (0.0, 0.015, 1.02)


def voxel_blocks_robot(entry: Mapping[str, Any]) -> bool:
    """该体素是否应作为机器人碰撞 / 导航障碍。

    跳过：
      · perimeter（坐标错位的幽灵墙，真围墙另建）
      · 完全在车顶之上的横梁
      · 低矮且水平跨度过大的「地板扫掠条」（HIVE 下方空气墙主因）
      · 场心地板通道内的碎 stub（斜腿另用 aframe_leg_boxes 建）
    """
    if entry.get("cat") == "perimeter":
        return False
    pos = entry["pos"]
    half = entry["half"]
    lo = float(pos[2]) - float(half[2])
    hi = float(pos[2]) + float(half[2])
    if hi < 0.0 or lo > ROBOT_HIT_Z_MAX:
        return False
    span = 2.0 * max(float(half[0]), float(half[1]))
    if span > SLAB_SPAN_M and hi < 0.18:
        return False
    # 场心低矮碎块交给专用 aframe 盒；避免体素糊成假墙
    if (abs(float(pos[0])) < 0.35 and abs(float(pos[1])) < 0.25
            and hi < 0.35):
        return False
    return True


def _seg_boxes(p0: Tuple[float, float, float],
               p1: Tuple[float, float, float],
               radius: float,
               n: int = 5) -> List[Tuple[Tuple[float, float, float],
                                          Tuple[float, float, float]]]:
    """把一段斜杆拆成 n 个轴对齐盒（近似胶囊）。"""
    out: List[Tuple[Tuple[float, float, float],
                    Tuple[float, float, float]]] = []
    x0, y0, z0 = p0
    x1, y1, z1 = p1
    length = math.sqrt((x1 - x0) ** 2 + (y1 - y0) ** 2 + (z1 - z0) ** 2)
    if length < 1e-6:
        return out
    half_along = 0.5 * length / n + 0.01
    r = radius
    for i in range(n):
        t = (i + 0.5) / n
        cx = x0 + (x1 - x0) * t
        cy = y0 + (y1 - y0) * t
        cz = z0 + (z1 - z0) * t
        # 按段方向分配半尺寸，保证覆盖杆粗
        dx = abs(x1 - x0) / n * 0.55 + r
        dy = abs(y1 - y0) / n * 0.55 + r
        dz = abs(z1 - z0) / n * 0.55 + r
        out.append(((cx, cy, cz), (max(dx, r), max(dy, r), max(dz, r))))
    return out


# 车身（含 18 in 挡板）顶大约 0.22 m。低于这条线、又伸进四腿之间的盒子会把人手挡在外面。
CHASSIS_TOP_Z = 0.24
# 四腿之间、人手要能开进去的区域（车心大约还能再往里 0.23 m）
DRIVE_LANE_X = 0.50
DRIVE_LANE_Y = 0.36


def _blocks_drive_lane(pos: Tuple[float, float, float],
                       half: Tuple[float, float, float]) -> bool:
    """底盘高度上、盒子是否伸进四腿之间的通道。"""
    z0 = pos[2] - half[2]
    if z0 >= CHASSIS_TOP_Z:
        return False
    x0, x1 = pos[0] - half[0], pos[0] + half[0]
    y0, y1 = pos[1] - half[1], pos[1] + half[1]
    return not (x1 < -DRIVE_LANE_X or x0 > DRIVE_LANE_X
                or y1 < -DRIVE_LANE_Y or y0 > DRIVE_LANE_Y)


def aframe_leg_boxes() -> List[Tuple[Tuple[float, float, float],
                                       Tuple[float, float, float]]]:
    """四角立柱 + 高于底盘的斜腿/横撑。

    底盘高度（≤0.24 m）只留脚柱，不把斜撑/横杆伸进四腿之间，
    否则导航能规划进去、人手一偏就被空气墙挡住。
    """
    hx, hy, hz = AFRAME_LEG_HALF
    out: List[Tuple[Tuple[float, float, float],
                    Tuple[float, float, float]]] = []
    px, py, pz = AFRAME_PEAK

    for fx, fy in AFRAME_FEET:
        out.append(((fx, fy, AFRAME_LEG_Z), (hx, hy, hz)))
        out.append(((fx, fy, 0.58), (0.042, 0.042, 0.16)))
        # 斜腿从略高处起，避免贴地胖脚垫把西/南进站位走廊堵死（StarterBot 挡板外沿）
        out.extend(_seg_boxes((fx, fy, 0.22), (px, py, pz), radius=0.028, n=6))
        out.append(((fx, fy, 0.16), (0.045, 0.045, 0.08)))

    # 横撑放在挡板上方，连住腿，车从下面过
    for fy in (-0.44, 0.47):
        out.append(((0.0, fy, 0.55), (0.50, 0.036, 0.04)))
        out.append(((0.0, fy, 0.78), (0.46, 0.032, 0.035)))
    for fx in (-0.58, 0.58):
        out.append(((fx, 0.015, 0.55), (0.036, 0.40, 0.04)))
        out.append(((fx, 0.015, 0.78), (0.032, 0.36, 0.035)))

    kept: List[Tuple[Tuple[float, float, float],
                     Tuple[float, float, float]]] = []
    for pos, half in out:
        # 底盘高度上凡是伸进四腿之间的，一律去掉（含贴脚斜撑的胖包围盒）
        if _blocks_drive_lane(pos, half):
            continue
        kept.append((pos, half))
    return kept
