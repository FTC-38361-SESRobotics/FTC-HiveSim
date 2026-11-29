"""
BIOBUZZ 物理层 — 参数加载（全部可配置）

从 physics_config.yaml 读取全局物理参数，英寸自动转米。
所有数值均可在 YAML 中修改，不需要改代码。
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Tuple

import yaml

from biobuzz_sim.config.units import inch


def _in(v: float) -> float:
    return inch(float(v))


def _in3(v) -> Tuple[float, float, float]:
    return tuple(inch(float(x)) for x in v)


@dataclass
class ElementParams:
    pollen_radius_m: float
    nectar_radius_m: float
    pollen_mass_kg: float
    nectar_mass_kg: float
    friction: float
    restitution: float
    rolling_friction: float


@dataclass
class HiveParams:
    hive_x_m: float
    cell_offset_y_m: float
    cell_offset_z_m: float
    cell_half_m: Tuple[float, float, float]
    pivot_height_m: float
    tip_threshold: int
    frame_corner_x_m: float
    frame_corner_y_m: float
    frame_post_half_m: Tuple[float, float, float]
    frame_crossbar_z_m: float
    # 铰链销轴高度（对 HIVE 视觉网格 y-z 剖面实测：中心凸台在 world z=1.113）
    bearing_z_m: float
    # ---- 物理翻转：质心在铰链轴正上方 + 双端硬限位 + 铰链摩擦 ----
    mass_kg: float
    com_offset_m: float            # 质心相对铰链轴的竖直偏移（双稳手感来源）
    joint_friction_n_m: float      # 铰链库仑摩擦（等效挡块/阻尼器的保持力矩）
    joint_limit_solref: Tuple[float, float]
    # ---- 以下字段在翻转改为物理驱动后不再参与计算（保留以兼容旧配置）----
    overcenter_stiffness_n_m: float
    stiction_n_m: float
    mj_com_height_m: float
    tip_mass_kg: float
    hold_torque_n_m: float
    kinetic_torque_n_m: float
    ballast_mass_kg: float
    ballast_height_m: float
    stop_angle_rad: float
    joint_limit_force: float
    angular_damping: float
    cell_wall_thickness_m: float
    cell_collision_inset_m: float
    cell_voxel_z_shift_m: float
    damper_stiffness: float
    damper_damping: float
    damper_springlength: float
    damper_stroke_min: float
    damper_stroke_max: float
    cell_radius_m: float
    cell_depth_m: float


@dataclass
class FlowerParams:
    interior_half_m: Tuple[float, float]
    floor_height_m: float
    opening_height_m: float
    max_pollen: int
    wall_thickness_m: float


@dataclass
class GardenParams:
    half_m: Tuple[float, float]


@dataclass
class VolunteerParams:
    delay_min_s: float
    delay_max_s: float
    margin_m: float
    respawn_height_m: float


@dataclass
class MatchParams:
    auto_s: float
    transition_s: float
    teleop_s: float
    physics_dt: float
    control_dt: float

    @property
    def total_s(self) -> float:
        return self.auto_s + self.transition_s + self.teleop_s


@dataclass
class RandomDriverParams:
    seed: int
    action_interval_s: float
    pickup_radius_m: float
    shoot_range_m: float
    shoot_standoff_m: float


@dataclass
class PhysicsConfig:
    element: ElementParams
    hive: HiveParams
    flower: FlowerParams
    garden: GardenParams
    volunteer: VolunteerParams
    match: MatchParams
    random: RandomDriverParams


def load_physics_config(path: str | Path | None = None) -> PhysicsConfig:
    if path is None:
        path = Path(__file__).resolve().parent / "physics_config.yaml"
    path = Path(path)
    with open(path, encoding="utf-8") as f:
        d = yaml.safe_load(f)

    e = d["element"]
    h = d["hive"]
    fl = d["flower"]
    g = d["garden"]
    v = d["volunteer"]
    m = d["match"]
    r = d["random_driver"]

    cell = h["cell_size_in"]
    post = h["frame_post_half_in"]

    return PhysicsConfig(
        element=ElementParams(
            pollen_radius_m=_in(e["pollen_radius_in"]) / 2.0,
            nectar_radius_m=_in(e["nectar_radius_in"]) / 2.0,
            pollen_mass_kg=float(e["pollen_mass_kg"]),
            nectar_mass_kg=float(e["nectar_mass_kg"]),
            friction=float(e["friction"]),
            restitution=float(e["restitution"]),
            rolling_friction=float(e["rolling_friction"]),
        ),
        hive=HiveParams(
            hive_x_m=_in(h["hive_x_in"]),
            cell_offset_y_m=_in(h["cell_offset_y_in"]),
            cell_offset_z_m=_in(h["cell_offset_z_in"]),
            cell_half_m=(_in(cell[0]) / 2.0, _in(cell[1]) / 2.0, _in(cell[2]) / 2.0),
            pivot_height_m=_in(h["pivot_height_in"]),
            tip_threshold=int(h["tip_threshold_pollen"]),
            tip_mass_kg=int(h["tip_threshold_pollen"]) * float(e["pollen_mass_kg"]),
            frame_corner_x_m=_in(h["frame_corner_x_in"]),
            frame_corner_y_m=_in(h["frame_corner_y_in"]),
            frame_post_half_m=(_in(post[0]), _in(post[1]), _in(post[2])),
            frame_crossbar_z_m=_in(h["frame_crossbar_z_in"]),
            bearing_z_m=_in(h["bearing_z_in"]),
            mass_kg=float(h["mass_kg"]),
            com_offset_m=_in(h.get("com_offset_in", 0.787)),
            joint_friction_n_m=float(h.get("joint_friction_n_m", 0.15)),
            joint_limit_solref=tuple(float(v) for v in h.get("joint_limit_solref", (0.006, 1.0))),
            overcenter_stiffness_n_m=float(h["overcenter_stiffness_n_m"]),
            stiction_n_m=float(h["stiction_n_m"]),
            mj_com_height_m=_in(h["mj_com_height_in"]),
            hold_torque_n_m=float(h["hold_torque_n_m"]),
            kinetic_torque_n_m=float(h["kinetic_torque_n_m"]),
            ballast_mass_kg=float(h["ballast_mass_kg"]),
            ballast_height_m=_in(h["ballast_height_in"]),
            stop_angle_rad=float(h["stop_angle_deg"]) * 3.141592653589793 / 180.0,
            joint_limit_force=float(h["joint_limit_force_n_m"]),
            angular_damping=float(h["angular_damping"]),
            cell_wall_thickness_m=_in(h["cell_wall_thickness_in"]),
            cell_collision_inset_m=_in(h.get("cell_collision_inset_in", 0.0)),
            cell_voxel_z_shift_m=float(h.get("cell_voxel_z_shift_m", 0.0)),
            damper_stiffness=float(h.get("damper_stiffness", 0.0)),
            damper_damping=float(h.get("damper_damping", 40.0)),
            damper_springlength=float(h.get("damper_springlength", 0.2055)),
            damper_stroke_min=float(h.get("damper_stroke_min", 0.2050)),
            damper_stroke_max=float(h.get("damper_stroke_max", 0.2630)),
            cell_radius_m=_in(h["cell_radius_in"]),
            cell_depth_m=_in(h["cell_depth_in"]),
        ),
        flower=FlowerParams(
            interior_half_m=(_in(fl["interior_in"][0]) / 2.0, _in(fl["interior_in"][1]) / 2.0),
            floor_height_m=_in(fl["floor_height_in"]),
            opening_height_m=_in(fl["opening_height_in"]),
            max_pollen=int(fl["max_pollen"]),
            wall_thickness_m=_in(fl["wall_thickness_in"]),
        ),
        garden=GardenParams(
            half_m=(_in(g["size_in"][0]) / 2.0, _in(g["size_in"][1]) / 2.0),
        ),
        volunteer=VolunteerParams(
            delay_min_s=float(v["delay_min_s"]),
            delay_max_s=float(v["delay_max_s"]),
            margin_m=_in(v["margin_in"]),
            respawn_height_m=_in(v["respawn_height_in"]),
        ),
        match=MatchParams(
            auto_s=float(m["auto_duration_s"]),
            transition_s=float(m["transition_s"]),
            teleop_s=float(m["teleop_s"]),
            physics_dt=float(m["physics_dt"]),
            control_dt=float(m["control_dt"]),
        ),
        random=RandomDriverParams(
            seed=int(r["seed"]),
            action_interval_s=float(r["action_interval_s"]),
            pickup_radius_m=_in(r["pickup_radius_in"]),
            shoot_range_m=_in(r["shoot_range_in"]),
            shoot_standoff_m=_in(r["shoot_standoff_in"]),
        ),
    )
