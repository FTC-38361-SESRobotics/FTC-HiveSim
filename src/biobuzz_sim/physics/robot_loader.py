"""
BIOBUZZ 物理层 — 机器人模型加载器（不写死）

从 assets/robots/<name>/config.yaml 读取机器人物理参数与模型路径。
换机器人 = 换目录里的 URDF + config.yaml，代码零改动。

支持：
- 驱动类型：mecanum（麦轮）/ differential（差速）
- 尺寸、质量、速度、加速度
- 发射机构：飞轮（flywheel）/ 弹射（catapult）
- 捡球机构参数（预留）
- 能否投花 / 投 HIVE（队伍能力变量）
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import List, Tuple

import yaml

from biobuzz_sim.config.units import inch


@dataclass
class ShooterConfig:
    """发射机构参数（全部可配置）。"""
    type: str = "flywheel"               # flywheel / catapult
    launch_height_m: float = inch(25.0)  # 发射口离地高度
    launch_forward_m: float = 0.0        # 发射口相对机器人中心的前向偏移
    launch_side_m: float = 0.0           # 侧向偏移
    exit_speed_m_s: float = 10.0         # 出球初速
    launch_angle_deg: float = 30.0       # 发射角（相对水平）
    spin_rpm: float = 0.0                # 附加旋转（可选）
    spread_deg: float = 1.0              # 出球随机散布（半角）


@dataclass
class IntakeConfig:
    """捡球机构参数（预留，后续按实际机构细化）。"""
    enabled: bool = True
    pickup_radius_m: float = inch(7.0)   # 拾取判定半径
    carry_slots: int = 4                 # 携带上限（G407 CONTROL ≤ 4）


@dataclass
class RobotModelConfig:
    name: str
    urdf_path: str
    chassis_half_m: Tuple[float, float, float]
    mass_kg: float
    drive_type: str = "mecanum"          # mecanum / differential
    wheel_radius_m: float = inch(2.0)    # 4 in 直径
    wheelbase_m: float = inch(12.0)
    track_m: float = inch(14.0)
    max_speed_m_s: float = 2.5
    max_accel_m_s2: float = 3.5
    turn_rate_rad_s: float = 4.0
    control_limit: int = 4
    can_shoot_hive: bool = True
    can_shoot_flower: bool = False
    can_place_garden: bool = True
    intake: IntakeConfig = field(default_factory=IntakeConfig)
    shooter: ShooterConfig = field(default_factory=ShooterConfig)
    color: Tuple[float, float, float, float] = (1.0, 0.0, 0.0, 1.0)


def load_robot_config(config_path: str | Path) -> RobotModelConfig:
    config_path = Path(config_path)
    with open(config_path, encoding="utf-8") as f:
        d = yaml.safe_load(f)

    name = d.get("name", config_path.parent.name)
    urdf_rel = d.get("urdf", f"{name}.urdf")
    urdf_path = config_path.parent / urdf_rel

    chassis_in = d.get("chassis_in", [16, 16, 16])
    chassis_half = tuple(inch(float(v)) / 2.0 for v in chassis_in)

    sh = d.get("shooter", {}) or {}
    shooter = ShooterConfig(
        type=sh.get("type", "flywheel"),
        launch_height_m=inch(float(sh.get("launch_height_in", 25.0))),
        launch_forward_m=inch(float(sh.get("launch_forward_in", 0.0))),
        launch_side_m=inch(float(sh.get("launch_side_in", 0.0))),
        exit_speed_m_s=float(sh.get("exit_speed_m_s", 10.0)),
        launch_angle_deg=float(sh.get("launch_angle_deg", 30.0)),
        spin_rpm=float(sh.get("spin_rpm", 0.0)),
        spread_deg=float(sh.get("spread_deg", 1.0)),
    )

    it = d.get("intake", {}) or {}
    intake = IntakeConfig(
        enabled=bool(it.get("enabled", True)),
        pickup_radius_m=inch(float(it.get("pickup_radius_in", 7.0))),
        carry_slots=int(it.get("carry_slots", 4)),
    )

    return RobotModelConfig(
        name=name,
        urdf_path=str(urdf_path),
        chassis_half_m=chassis_half,
        mass_kg=float(d.get("mass_kg", 7.0)),
        drive_type=d.get("drive_type", "mecanum"),
        wheel_radius_m=inch(float(d.get("wheel_radius_in", 2.0))),
        wheelbase_m=inch(float(d.get("wheelbase_in", 12.0))),
        track_m=inch(float(d.get("track_in", 14.0))),
        max_speed_m_s=float(d.get("max_speed_m_s", 2.5)),
        max_accel_m_s2=float(d.get("max_accel_m_s2", 3.5)),
        turn_rate_rad_s=float(d.get("turn_rate_rad_s", 4.0)),
        control_limit=int(d.get("control_limit", 4)),
        can_shoot_hive=bool(d.get("can_shoot_hive", True)),
        can_shoot_flower=bool(d.get("can_shoot_flower", False)),
        can_place_garden=bool(d.get("can_place_garden", True)),
        intake=intake,
        shooter=shooter,
        color=tuple(d.get("color", (1.0, 0.0, 0.0, 1.0))),
    )


def discover_robots(robots_dir: str | Path) -> List[RobotModelConfig]:
    robots_dir = Path(robots_dir)
    result = []
    if not robots_dir.exists():
        return result
    for cfg in sorted(robots_dir.glob("*/config.yaml")):
        try:
            result.append(load_robot_config(cfg))
        except Exception as e:
            print(f"[warn] 跳过 {cfg}: {e}")
    return result
