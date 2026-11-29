"""
BIOBUZZ 物理层 — 单位与坐标约定

MuJoCo 使用米（m）、秒（s）、千克（kg）。
本模块统一单位换算：仿真内部全部米制，`physics_config.yaml` 里用英寸（in）。

坐标约定：
- x 轴：场地长边（红方 ALLIANCE AREA 在 -x 方向，蓝方在 +x 方向）
- y 轴：场地短边
- z 轴：竖直向上，z=0 为地面（TILE 顶面）

手册尺寸（英寸）→ 米：1 in = 0.0254 m
"""
from __future__ import annotations

import math

INCH_TO_M = 0.0254
M_TO_INCH = 1.0 / INCH_TO_M


def inch(value: float) -> float:
    """英寸 → 米"""
    return value * INCH_TO_M


def inch3(values) -> tuple:
    """英寸三元组 → 米三元组"""
    return tuple(v * INCH_TO_M for v in values)


# 场地（TU09 Section 9）
FIELD_W_IN = 144.0
FIELD_D_IN = 144.0
TILE_IN = 24.0

FIELD_W_M = inch(FIELD_W_IN)        # 3.6576 m
FIELD_D_M = inch(FIELD_D_IN)
TILE_M = inch(TILE_IN)

HALF_FIELD_W_M = FIELD_W_M / 2.0
HALF_FIELD_D_M = FIELD_D_M / 2.0

# 机器人（R102 / R105）
ROBOT_START_M = inch3((18.0, 18.0, 18.0))
ROBOT_EXPAND_M = inch3((18.0, 24.0, 29.0))

# SCORING ELEMENTS（9.8）——直径官方 5.6 in / 7.2 in
POLLEN_RADIUS_M = inch(2.8) / 2.0     # 1.4 in 半径
NECTAR_RADIUS_M = inch(3.6) / 2.0     # 1.8 in 半径

# 质量：用 AndyMark 官方产品页的实测质量（am-5851 / am-5852）。
# 旧版按"实心聚乙烯球 0.95 g/cm³"估算，给出 179 g / 380 g —— 比真实值大
# 7 倍以上（球是空心的），只保留纠正后的数值。
# 唯一数据源仍是 physics_config.yaml，这里只作为换算参考。
POLLEN_MASS_KG = 0.0249               # am-5851: 0.055 lb
NECTAR_MASS_KG = 0.0413               # am-5852: 0.091 lb

# 重力
GRAVITY_M_S2 = -9.81

# 便于校验：球体积（用于核对密度是否合理）
POLLEN_VOLUME_M3 = (4.0 / 3.0) * math.pi * POLLEN_RADIUS_M ** 3
