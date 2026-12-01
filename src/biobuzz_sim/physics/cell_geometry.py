"""
CELL 碰撞几何的唯一来源（single source of truth）。

**所有边界值都是对视觉网格做射线实测得到的**（见 tools/_ray_cell6.py 的输出）：
  x 侧壁内表面        = ±0.256
  地板内表面 z        = -0.103
  顶板内表面 z        = +0.257   ← 旧版写成 +0.110，凭空多了一层地板，
                                   球进格后被"看不见的顶板"挡住/弹飞
  cell0：背壁 y=-0.278（朝 +y 一侧封死），格口 y=-0.583（朝 -y 开）
  cell1：背壁 y=+0.202（朝 -y 一侧封死），格口 y=+0.507（朝 +y 开）
两格背靠背、各自朝外开口：翻到 ±30° 时朝上的那一格开口正好朝外上方。

`biobuzz_sim/physics/mj_match.py`（主运行）与 `biobuzz_sim/physics/mj_model.py`（标定台）必须共用
这里生成的盒子，否则两者不是同一个世界，标定结果不可信。
"""
from __future__ import annotations

from typing import Dict, List

# 内腔实测（米，body 局部）
FLOOR_Z = -0.103
TOP_Z = 0.257
HALF_X = 0.256
T = 0.030                      # 壁厚

# 每格的背壁 / 格口 y（body 局部）
CELL_Y_BACK = (-0.278, +0.202)
CELL_Y_MOUTH = (-0.583, +0.507)
CELL_MOUTH_SIGN = (-1, +1)     # 开口朝 -y / +y


def mouth_dir(idx: int) -> int:
    """该格的开口方向（体坐标 y 符号）。"""
    return CELL_MOUTH_SIGN[idx]


def cell_center_y(idx: int) -> float:
    """该格内腔的 y 中心。"""
    return 0.5 * (CELL_Y_BACK[idx] + CELL_Y_MOUTH[idx])


def cell_half_y(idx: int) -> float:
    return 0.5 * abs(CELL_Y_MOUTH[idx] - CELL_Y_BACK[idx])


def cell_boxes(hp=None) -> List[Dict[str, List[float]]]:
    """两个 CELL 的碰撞盒（body 局部，相对 HIVE 枢轴）。

    每格 5 个盒子：地板、顶板、背壁、两端盖（格口一侧不封）。
    可直接拼进 MJCF：
      <geom type="box" pos="..." size="..." quat="..."
            friction="0.5" rgba="0 0 0 0" group="3" contype="8" conaffinity="4"/>
    """
    out: List[Dict[str, List[float]]] = []
    for idx in (0, 1):
        y_back = CELL_Y_BACK[idx]
        y_mouth = CELL_Y_MOUTH[idx]
        sign = CELL_MOUTH_SIGN[idx]
        y_mid = cell_center_y(idx)
        y_half = cell_half_y(idx)
        z_mid = 0.5 * (FLOOR_Z + TOP_Z)
        z_half = 0.5 * (TOP_Z - FLOOR_Z)
        boxes = [
            # 地板（法向 +z）
            ((0.0, y_mid, FLOOR_Z - T / 2), (HALF_X, y_half, T / 2)),
            # 顶板（法向 -z）
            ((0.0, y_mid, TOP_Z + T / 2), (HALF_X, y_half, T / 2)),
            # 背壁（封住与格口相反的一侧）
            ((0.0, y_back - sign * T / 2, z_mid), (HALF_X, T / 2, z_half + T)),
        ]
        # 两端盖（法向 ±x）
        for sx in (-1, 1):
            boxes.append(((sx * (HALF_X + T / 2), y_mid, z_mid),
                          (T / 2, y_half, z_half + T)))
        for pos, half in boxes:
            out.append({"pos": [float(v) for v in pos],
                        "half": [float(v) for v in half],
                        "quat": [1.0, 0.0, 0.0, 0.0]})
    return out


def point_in_cell(local_xyz, idx: int, margin: float = 0.02) -> bool:
    """(x, y, z) 体坐标下的点是否在 CELL 内腔里（不含墙壁本身）。"""
    x, y, z = local_xyz
    y_lo = min(CELL_Y_BACK[idx], CELL_Y_MOUTH[idx]) - margin
    y_hi = max(CELL_Y_BACK[idx], CELL_Y_MOUTH[idx]) + margin
    return (abs(x) <= HALF_X + margin
            and y_lo <= y <= y_hi
            and FLOOR_Z - margin <= z <= TOP_Z + margin)


def mouth_point_local(idx: int) -> List[float]:
    """格口中心（body 局部）。"""
    return [0.0, CELL_Y_MOUTH[idx], 0.5 * (FLOOR_Z + TOP_Z)]


# ---------------------------------------------------------------- 联盟翻转
# CAD 实测（2026-12-01）：蓝方 HIVE 是红方的 **180° 旋转**，不是平移。
#   红 hive bbox y[-0.638, +0.510]；蓝 hive bbox y[-0.510, +0.638] = −红
#   红 centroid (-0.324,-0.045)；蓝 (+0.325,+0.047) = −红
# 所以蓝方的 CELL 几何必须在 body 局部绕 z 转 180°：(x, y, z) → (−x, −y, z)。
# 盒子是轴对齐的，半长不变、朝向不变，只有位置取反。
BLUE_FLIP = True


def flip_local(alliance: str, vec) -> List[float]:
    """把 body 局部的点换到「该联盟的 CELL 朝向」坐标系。"""
    if alliance == "blue" and BLUE_FLIP:
        return [-float(vec[0]), -float(vec[1]), float(vec[2])]
    return [float(vec[0]), float(vec[1]), float(vec[2])]


def cell_center_local(idx: int, alliance: str = "red") -> List[float]:
    return flip_local(alliance, [0.0, cell_center_y(idx),
                                 0.5 * (FLOOR_Z + TOP_Z)])


def mouth_point_local_for(idx: int, alliance: str = "red") -> List[float]:
    return flip_local(alliance, mouth_point_local(idx))


def mouth_dir_for(idx: int, alliance: str = "red") -> int:
    d = CELL_MOUTH_SIGN[idx]
    return -d if (alliance == "blue" and BLUE_FLIP) else d


def cell_boxes_for(hp, alliance: str = "red") -> List[Dict[str, List[float]]]:
    """按联盟翻转后的碰撞盒（蓝方绕 z 转 180°）。"""
    if not (alliance == "blue" and BLUE_FLIP):
        return cell_boxes(hp)
    out = []
    for b in cell_boxes(hp):
        px, py, pz = b["pos"]
        out.append({"pos": [-px, -py, pz], "half": list(b["half"]),
                    "quat": [1.0, 0.0, 0.0, 0.0]})
    return out
