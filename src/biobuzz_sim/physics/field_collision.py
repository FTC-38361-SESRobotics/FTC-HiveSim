"""场地碰撞体素过滤 + A 架腿/斜撑/横梁（防穿模）。"""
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

# 贴地脚垫：仅这些允许用通道过滤；横梁/斜撑不再「为了从下面过」删掉
FOOT_PAD_Z_MAX = 0.20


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
    r = radius
    for i in range(n):
        t = (i + 0.5) / n
        cx = x0 + (x1 - x0) * t
        cy = y0 + (y1 - y0) * t
        cz = z0 + (z1 - z0) * t
        dx = abs(x1 - x0) / n * 0.55 + r
        dy = abs(y1 - y0) / n * 0.55 + r
        dz = abs(z1 - z0) / n * 0.55 + r
        out.append(((cx, cy, cz), (max(dx, r), max(dy, r), max(dz, r))))
    return out


def _is_foot_pad(pos: Tuple[float, float, float],
                 half: Tuple[float, float, float]) -> bool:
    """贴地胖脚垫（会堵进站走廊）；横梁/斜撑不是脚垫。"""
    return (pos[2] + half[2]) <= FOOT_PAD_Z_MAX


def aframe_leg_boxes() -> List[Tuple[Tuple[float, float, float],
                                       Tuple[float, float, float]]]:
    """四角立柱 + 斜腿 + 与视觉对齐的中低横梁。

    横梁中心约 0.30 / 0.42 m：StarterBot 上车架/飞轮会撞到，不能再穿「梁下」。
    仅滤掉贴地脚垫；斜撑与横梁完整保留。
    """
    hx, hy, hz = AFRAME_LEG_HALF
    out: List[Tuple[Tuple[float, float, float],
                    Tuple[float, float, float]]] = []
    px, py, pz = AFRAME_PEAK

    for fx, fy in AFRAME_FEET:
        out.append(((fx, fy, AFRAME_LEG_Z), (hx, hy, hz)))
        out.append(((fx, fy, 0.58), (0.042, 0.042, 0.16)))
        # 斜腿从脚柱上方接到顶；整段保留，避免车从斜杆中间穿过去
        out.extend(_seg_boxes((fx, fy, 0.18), (px, py, pz), radius=0.030, n=8))
        out.append(((fx, fy, 0.10), (0.045, 0.045, 0.06)))

    # 前后/左右横梁：对齐 A 架可视外轮廓，高度落在车体会碰到的区间
    for fy in (-0.44, 0.47):
        out.append(((0.0, fy, 0.30), (0.52, 0.038, 0.035)))
        out.append(((0.0, fy, 0.42), (0.50, 0.036, 0.035)))
        out.append(((0.0, fy, 0.78), (0.46, 0.032, 0.035)))
    for fx in (-0.58, 0.58):
        out.append(((fx, 0.015, 0.30), (0.038, 0.42, 0.035)))
        out.append(((fx, 0.015, 0.42), (0.036, 0.40, 0.035)))
        out.append(((fx, 0.015, 0.78), (0.032, 0.36, 0.035)))

    # 底座四边横连：frame 视觉/体素在 z≈0.02–0.07（跨度大，曾被 slab 过滤成「假墙」）
    # 这是支架脚下真实的连接管，车会撞到，必须进碰撞。
    out.extend(aframe_base_rails())

    kept: List[Tuple[Tuple[float, float, float],
                     Tuple[float, float, float]]] = []
    for pos, half in out:
        if _is_foot_pad(pos, half):
            # 脚垫只留在四角附近，不伸进场心
            if abs(pos[0]) < 0.40 and abs(pos[1]) < 0.30:
                continue
        kept.append((pos, half))
    return kept


def aframe_base_rails() -> List[Tuple[Tuple[float, float, float],
                                        Tuple[float, float, float]]]:
    """A 架底部四周横连（CAD frame mesh / collision_voxel 量得）。

    体素里有长条：
      · y≈±0.42 的前后杆（z 贴地，hi≈0）→ 埋进地砖，不单独建
      · x≈±0.60 的左右杆（z≈0.015 / 0.06）→ 高出地面，车架会穿
      · 视觉 mesh 在 y≈±0.45 亦有 z≈0.02–0.05 的前后管
    """
    z_c, h_z = 0.040, 0.032  # 覆盖约 z=0.008–0.072
    return [
        # 前后
        ((0.0, -0.450, z_c), (0.58, 0.032, h_z)),
        ((0.0, 0.450, z_c), (0.58, 0.032, h_z)),
        # 左右
        ((-0.600, 0.015, z_c), (0.032, 0.45, h_z)),
        ((0.600, 0.015, z_c), (0.032, 0.45, h_z)),
    ]
