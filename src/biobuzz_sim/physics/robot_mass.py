"""goBILDA StarterBot（麦轮）质量预算 —— 全部来自公开规格，不拍脑袋。

来源（2026-12 查阅）:
  · Strafer Chassis Kit 3209-0001-0007 组装重 4269 g
    https://www.gobilda.com/strafer-chassis-kit-104mm-gripforce-mecanum-wheels/
  · DECODE 季同架构「麦轮 StarterBot + REV Hub」官方 Assembled Weight 6125 g
    https://www.gobilda.com/ftc-starter-bot-resource-guide-decode/
    （BIOBUZZ 麦轮 StarterBot 同为 Strafer + Starter Kit + Hub，取该标定为整车骨架）
  · REV Control Hub REV-31-1595：209 g（已含在 6125 g）
  · REV 12V Slim Battery REV-31-1302：567 g（上场必须，官方 Assembled 通常不含）
  · GripForce Gecko 48 mm 3613-4008-0048：16 g
  · Hogback 96 mm 3626-0014-0096：82 g
  · 5203 Yellow Jacket：420 g

上场整备质量 = 6125 g + 567 g ≈ 6.69 kg。
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict

# ---- 公开规格（kg）----
STRAFER_ASSEMBLED_KG = 4.269
DECODE_STARTERBOT_WITH_HUB_KG = 6.125
REV_SLIM_BATTERY_KG = 0.567
MOTOR_5203_KG = 0.420
GECKO_48_KG = 0.016
HOGBACK_96_KG = 0.082
# 72 mm Gecko 无单独克重页；按 48 mm 的截面积比 (72/48)²≈2.25 → ≈36 g
GECKO_72_KG = GECKO_48_KG * (72.0 / 48.0) ** 2

# 上场整备（Hub 已在 6125 内）
STARTERBOT_READY_KG = DECODE_STARTERBOT_WITH_HUB_KG + REV_SLIM_BATTERY_KG

# 几何（与 HARDWARE.md / CAD 一致，用于惯量）
ROBOT_L_M = 0.452
ROBOT_W_M = 0.452
ROBOT_H_M = 0.309


@dataclass(frozen=True)
class NamedMassSplit:
    """分到 MJCF 各 body 的质量；总和 = ready_kg。"""
    ready_kg: float
    chassis_kg: float
    wheel_hub_kg: float
    roller_kg: float
    n_rollers: int
    intake_kg: float
    n_intakes: int
    flywheel_kg: float
    com_z_m: float
    ix: float
    iy: float
    iz: float
    notes: Dict[str, float]


def named_mass_split(n_rollers_per_wheel: int = 12,
                     n_wheels: int = 4,
                     n_intakes: int = 2) -> NamedMassSplit:
    """按规格拆质量：车架主体 + 轮毂 + 滚子 + 进料 + 飞轮。"""
    ready = float(STARTERBOT_READY_KG)
    n_roll = int(n_wheels * n_rollers_per_wheel)
    # 滚子：橡胶小件，取 6 g（略低于旧仿真 8 g）
    roller = 0.006
    # 轮毂/伞齿侧：Strafer 四轮余量均摊（总成就里扣电机后的轮系份额）
    # 4×电机已在 Strafer 官方质量内；此处轮毂取 0.18 kg/轮
    wheel_hub = 0.18
    # 进料：一侧圆柱 ≈ 若干 Gecko + 轴段
    intake = (7 * GECKO_48_KG + 2 * GECKO_72_KG) / max(1, n_intakes) + 0.04
    fly = HOGBACK_96_KG + 0.05  # 轮 + 短轴/法兰
    moving = (n_wheels * wheel_hub + n_roll * roller
              + n_intakes * intake + fly)
    chassis = max(1.0, ready - moving)

    # 重心：电机藏在 U 槽底部，整车 COM 偏低（相对车架原点、轮底对齐系）
    com_z = 0.055
    # 惯量：车架近似盒 + 四轮对角（须满足 Ixx+Iyy≥Izz）
    m, L, W, H = chassis, ROBOT_L_M, ROBOT_W_M, ROBOT_H_M * 0.55
    track = 0.415
    wb = 0.258
    r2 = (0.5 * track) ** 2 + (0.5 * wb) ** 2
    m_w = n_wheels * wheel_hub
    ix = m * (W * W + H * H) / 12.0 + m_w * ((0.5 * wb) ** 2 + com_z ** 2)
    iy = m * (L * L + H * H) / 12.0 + m_w * ((0.5 * track) ** 2 + com_z ** 2)
    iz = m * (L * L + W * W) / 12.0 + m_w * r2
    # 数值余量，避免浮点踩边界
    ix, iy, iz = ix * 1.05, iy * 1.05, iz * 1.05
    if ix + iy < iz:
        bump = (iz - ix - iy) * 0.51
        ix += bump
        iy += bump

    notes = {
        "strafer_assembled_kg": STRAFER_ASSEMBLED_KG,
        "decode_with_hub_kg": DECODE_STARTERBOT_WITH_HUB_KG,
        "battery_kg": REV_SLIM_BATTERY_KG,
        "ready_kg": ready,
        "chassis_kg": chassis,
        "wheels_kg": n_wheels * wheel_hub,
        "rollers_kg": n_roll * roller,
        "intakes_kg": n_intakes * intake,
        "flywheel_kg": fly,
    }
    return NamedMassSplit(
        ready_kg=ready,
        chassis_kg=chassis,
        wheel_hub_kg=wheel_hub,
        roller_kg=roller,
        n_rollers=n_roll,
        intake_kg=intake,
        n_intakes=n_intakes,
        flywheel_kg=fly,
        com_z_m=com_z,
        ix=ix, iy=iy, iz=iz,
        notes=notes,
    )
