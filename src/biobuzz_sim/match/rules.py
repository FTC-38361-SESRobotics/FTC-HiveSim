"""TU09 规则库（v2）——只放手册里有出处的常数与判定函数。

来源：`biobuzz_model/BIOBUZZ Competition Manual - TU09.htm`（文本版 `TU09_text.txt`）：
  · 10.4 MATCH Periods：AUTO 30 s / 换场 8 s / TELEOP 120 s
  · 10.5.5 Table 10‑2：BIOBUZZ Point Values
  · 10.5.1 HIVE TIP / CELL 残留
  · 10.5.2 FLOWER：scoring volume、Bottom NECTAR Bonus、FLOWER Owner
  · 10.5.3 GARDEN
  · 10.5.4 LEAVE / PARK
  · 10.6 Table 10‑4：MINOR FOUL +5 / MAJOR FOUL +20
  · Table 10‑3：SWARM 16 分、POLLINATOR 1 = 4 TIPS、POLLINATOR 2 = 7 TIPS

场地坐标来自 CAD 网格实测（`assets/field/step/lines_*.obj` 的红色/蓝色胶带），
不是手册文字里的近似值：
  · LOADING ZONE：23 × 11 in，贴在东西两侧围墙
  · GARDEN：23 × 2 in，在**对角**角上（红西北、蓝东南）
  · FLOWER 开口中心：从花基座向外偏 0.025 m（取 CAD 环/管实测）
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional, Tuple

# ---------------------------------------------------------------- 时间
AUTO_S = 30.0
TRANSITION_S = 8.0
TELEOP_S = 120.0
TOTAL_S = AUTO_S + TRANSITION_S + TELEOP_S
NECTAR_UNLOCK_REMAINING_S = 60.0   # G410：最后 60 s NECTAR 才可进花

# ---------------------------------------------------------------- 得分表
# (AUTO, TELEOP)；- 表示该阶段不计
POINTS: Dict[str, Tuple[int, int]] = {
    "leave": (3, 0),
    "park": (5, 5),
    "tip": (20, 20),
    "cell_remnant": (0, 2),
    "flower_bottom": (0, 5),
    "flower_owned": (0, 2),
    "garden": (0, 1),
}
FOUL_MINOR = 5
FOUL_MAJOR = 20

# ---------------------------------------------------------------- RP（Table 10-3, All Other Events）
RP_WIN = 3
RP_TIE = 1
SWARM_LEAVE_PARK_POINTS = 16
POLLINATOR_1_TIPS = 4
POLLINATOR_2_TIPS = 7

# ---------------------------------------------------------------- 场地
FIELD_HALF_M = 1.79
ROBOT_HALF_M = 0.2286          # 挡板外沿（18 in）

# 矩形 = (x_min, x_max, y_min, y_max)，单位 m，场地中心原点
Rect = Tuple[float, float, float, float]

# 红在西南墙、蓝在东北墙（180° 旋转对称；见 CAD 胶带）
LOADING_ZONE: Dict[str, Rect] = {
    "red": (-1.781, -1.501, -1.184, -0.607),
    "blue": (1.501, 1.781, 0.607, 1.184),
}
GARDEN: Dict[str, Rect] = {
    "red": (-1.781, -1.204, 1.730, 1.781),
    "blue": (1.204, 1.781, -1.781, -1.730),
}

# 4 基 FLOWER 的基座中心（CAD 实测）与开口中心（外偏 0.025 m）
FLOWER_BASES = ((0.59, 1.73), (1.73, -0.59), (-1.73, 0.59), (-0.59, -1.73))
# 开口中心 = 花基座中心（CAD 环/管实测：正中 (0,0) 偏移能落进球，
# 往外偏 0.025 m 会砸在环上；初始 4 个 POLLEN 也放在这里）
FLOWER_OPENINGS = FLOWER_BASES
FLOWER_SCORING_Z = (0.30, 0.58)    # 上环与中环之间（CAD 环实测）
FLOWER_RADIUS_M = 0.06             # 内腔半径（约 4 in 开口）
# 手册 9.7 / Event Field Setup：底环贴地砖，孔径 ≈ 2.79 in，花粉卡在槽里；
# 底部取出口 3.55 in 高 × 3.57 in 深，只有从这里才能取出 POLLEN。
FLOWER_BOTTOM_HOLE_R = 0.03543     # 2.79 in / 2
FLOWER_RING_H = 0.01016            # 0.4 in
FLOWER_RETRIEVAL_H = 0.09017       # 3.55 in
FLOWER_RETRIEVAL_D = 0.09068       # 3.57 in
FLOWER_TOP_R = 0.0508              # 4 in / 2
FLOWER_TOP_Z = 0.5461              # 21.5 in

# 初始元素（10.3.1）
POLLEN_TOTAL = 40
NECTAR_PER_COLOR = 8
PRELOAD_PER_ROBOT = 4
CONTROL_LIMIT = 4                  # G407
POLLEN_R = 0.0356
NECTAR_R = 0.0457


# ---------------------------------------------------------------- 判定
def in_rect(x: float, y: float, rect: Rect, margin: float = 0.0) -> bool:
    x0, x1, y0, y1 = rect
    return (x0 - margin) <= x <= (x1 + margin) and (y0 - margin) <= y <= (y1 + margin)


def robot_park(robot_xy: Tuple[float, float], alliance: str) -> bool:
    """PARK：机器人至少部分在 LOADING ZONE 内（按车身半宽外扩判定）。"""
    return in_rect(robot_xy[0], robot_xy[1], LOADING_ZONE[alliance], ROBOT_HALF_M)


def robot_touching_wall(robot_xy: Tuple[float, float], tol: float = 0.03) -> bool:
    """车身外沿是否够到围墙内侧面。

    内侧面在 |x| 或 |y| = FIELD_HALF − 4 cm。用规则半宽判断，
    这样贴墙但不嵌入的出生点仍算接触，开出去之后才算 LEAVE。
    """
    inner = FIELD_HALF_M - 0.04
    x, y = robot_xy
    return (abs(x) + ROBOT_HALF_M >= inner - tol
            or abs(y) + ROBOT_HALF_M >= inner - tol)


def ball_in_garden(x: float, y: float, alliance: str) -> bool:
    """GARDEN：球至少部分在区域内（球心按球半径外扩）。"""
    return in_rect(x, y, GARDEN[alliance], NECTAR_R)


def flower_inward(flower_idx: int) -> Tuple[float, float]:
    """花的场内法向：从底环指向场地，也是取出口方向。"""
    ox, oy = FLOWER_OPENINGS[int(flower_idx)]
    if abs(ox) >= abs(oy):
        return (-1.0 if ox > 0.0 else 1.0, 0.0)
    return (0.0, -1.0 if oy > 0.0 else 1.0)


def ball_in_flower_well(x: float, y: float, z: float, flower_idx: int,
                        radius: float = POLLEN_R) -> bool:
    """整根花筒（地砖到顶口）。开局花粉堆在底环槽里，不在 scoring volume。"""
    ox, oy = FLOWER_OPENINGS[int(flower_idx)]
    if z + radius < -0.04 or z - radius > FLOWER_TOP_Z + 0.05:
        return False
    lim = FLOWER_TOP_R + 0.025 + radius
    return (x - ox) ** 2 + (y - oy) ** 2 <= lim * lim


def ball_in_flower_volume(x: float, y: float, z: float, flower_idx: int,
                          radius: float = NECTAR_R) -> bool:
    """FLOWER scoring volume：**至少部分**在开口半径内、上环与中环之间。

    10.5.2 的判定是 "at least partially within"，所以球心可以在带外，
    只要球体与体积相交；球半径按该球自身半径传入（默认取较大的 NECTAR）。
    """
    ox, oy = FLOWER_OPENINGS[flower_idx]
    if z + radius < FLOWER_SCORING_Z[0] or z - radius > FLOWER_SCORING_Z[1]:
        return False
    return (x - ox) ** 2 + (y - oy) ** 2 <= (FLOWER_RADIUS_M + radius) ** 2


@dataclass
class FlowerTally:
    """一基花的赛末统计。"""
    flower_idx: int
    count: int = 0                  # scoring volume 内元素总数
    owner: Optional[str] = None     # 最高 NECTAR 的颜色
    bottom_color: Optional[str] = None
    owned_points: int = 0
    bottom_points: int = 0


def tally_flower(flower_idx: int, balls: Iterable[dict]) -> FlowerTally:
    """balls: [{"kind": "POLLEN"/"NECTAR_red"/..., "pos": (x,y,z)}]。"""
    t = FlowerTally(flower_idx)
    nectars: List[Tuple[float, str]] = []
    for b in balls:
        x, y, z = b["pos"]
        if not ball_in_flower_volume(x, y, z, flower_idx):
            continue
        t.count += 1
        kind = b["kind"]
        if kind.startswith("NECTAR_"):
            nectars.append((z, kind.split("_")[1]))
    if nectars:
        t.owner = max(nectars, key=lambda p: p[0])[1]
        t.bottom_color = min(nectars, key=lambda p: p[0])[1]
        t.owned_points = t.count * POINTS["flower_owned"][1]
        t.bottom_points = POINTS["flower_bottom"][1]
    return t


def tally_garden(alliance: str, balls: Iterable[dict]) -> int:
    n = 0
    for b in balls:
        x, y, _z = b["pos"]
        if in_rect(x, y, GARDEN[alliance], 0.0457):
            n += 1
    return n


def ranking_points(leave_park_points: int, tips: int, won: bool, tied: bool) -> dict:
    """Table 10-3（All Other Events）。"""
    swarm = leave_park_points >= SWARM_LEAVE_PARK_POINTS
    p1 = tips >= POLLINATOR_1_TIPS
    p2 = tips >= POLLINATOR_2_TIPS
    rp = 0
    if won:
        rp += RP_WIN
    elif tied:
        rp += RP_TIE
    rp += int(swarm) + int(p1) + int(p2)
    return {"swarm": swarm, "pollinator_1": p1, "pollinator_2": p2,
            "win": bool(won), "tie": bool(tied), "rp": rp}
