"""
BIOBUZZ 机器人精细模型（MJCF 生成）

按真实 FTC 器材建模，所有质量/尺寸/转速都来自公开规格：

| 部件 | 真实规格 | 来源 |
|---|---|---|
| goBILDA 5203 13.7:1 驱动电机 | 435 rpm，堵转 18.7 kg·cm = 1.83 N·m，420 g | goBILDA/RS 产品页 |
| goBILDA 5203 3.7:1 发射电机 | 1620 rpm，堵转 5.4 kg·cm = 0.53 N·m，420 g | 同上 |
| goBILDA 96mm mecanum 轮 | 直径 96 mm，207 g，70A 滚子 | goBILDA 产品页 |
| REV Control Hub | 143×103×29.5 mm | REV 手册 |
| 底盘尺寸 | 18×18 in（0.457 m） | FTC 规则 R101 |
| 电机上限 | 8 电机 + 8 舵机 | 规则 R503 |

结构（本模型）：
  铝型材框架（1120 系列 48×48，2 mm 壁）
  + 4 个 96mm 滚子轮（轮毂 + 12 个 45° 滚子）
  + 4 个驱动电机（内置在框架里）
  + 前部进料辊（2 个硅胶辊）
  + 顶部**双飞轮发射器**（2 个 50mm 飞轮，间隙按球径）
  + 电池 / Control Hub / 手机 / 料仓
共 7 个电机（4 驱动 + 1 进料 + 2 发射），符合 8 电机上限。
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple

INCH = 0.0254

_STARTERBOT_DIR = (
    Path(__file__).resolve().parents[1]
    / "assets" / "robots" / "gobilda_starterbot_mecanum"
)
_PARTS_DIR = _STARTERBOT_DIR / "meshes" / "parts"
_WHEEL_PART_NAMES = ("wheel_LF", "wheel_RF", "wheel_LB", "wheel_RB")

# ---------------------------------------------------------------- 真实规格
# goBILDA StarterBot Mecanum（Strafer）：官方 312 RPM 驱动 + 104 mm 麦轮
MOTOR_DRIVE_RPM = 312.0        # 5203-2402-0019 19.2:1
MOTOR_DRIVE_STALL = 1.83       # N·m（同系列堵转量级）
MOTOR_DRIVE_MASS = 0.420       # kg
MOTOR_INTAKE_RPM = 117.0       # 5203-2402-0051 50.9:1
MOTOR_LAUNCH_RPM = 2680.0      # 1:1 Hogback；TeleOp 目标 ≈1250 ticks/s @28CPR
MOTOR_LAUNCH_STALL = 0.53      # N·m
MOTOR_LAUNCH_MASS = 0.420

WHEEL_R = 0.052                # 104 mm GripForce mecanum
WHEEL_MASS = 0.180             # 轮毂侧份额（整备预算见 robot_mass）
WHEEL_ROLLERS = 12
ROLLER_R = 0.010
ROLLER_MASS = 0.006
# CAD：轮心距 415 mm，轴距 258 mm，轴组相对车架中心后移 24 mm
TRACK_W = 0.415
WHEELBASE = 0.258
AXLE_SHIFT_X = -0.024

FRAME_W = 0.048                # 1120 系列 U 型槽宽
FRAME_T = 0.002
AL_DENSITY = 2700.0

ROBOT_L = 0.384                # 15 孔侧轨 384 mm（CAD）
ROBOT_W = 0.415                # 与轮心距一致
CHASSIS_H = 0.09

CONTROL_HUB = (0.143, 0.103, 0.0295)
BATTERY = (0.135, 0.045, 0.055)
PHONE = (0.160, 0.078, 0.010)

FLYWHEEL_R = 0.048            # 96 mm Hogback（StarterBot）
FLYWHEEL_W = 0.024
FLYWHEEL_MASS = 0.10
# 罩板仰角 ~37°；比赛弹道仍由站位求解，视觉件按 CAD 后倾
LAUNCH_PITCH = math.radians(37.0)
HOOD_TILT = math.radians(37.0)

INTAKE_R = 0.024               # 48 mm Gecko
INTAKE_W = 0.184               # 七轮轴长 ~184 mm
GECKO72_R = 0.036              # 72 mm 角 Gecko
# 球 contype=4。conaffinity：地(1) + 车体结构(2) + 球(4) + 墙(8) + 进料/飞轮(32)。
MECH_CT, MECH_CA = 32, 4
BALL_GEOM_CA = 1 + 2 + 4 + 8 + 32
MECH_SOL = 'solref="0.012 1" solimp="0.9 0.95 0.001"'
# 机体系仓体积：37° 料道内（进料口后、飞轮前）。zmin 高于场地球心。
HOPPER_AABB = (-0.10, 0.20, -0.11, 0.11, 0.045, 0.30)
MOTOR_GECKO_RPM = 100.0
MOTOR_WINDMILL_RPM = 180.0
# 花粉半径（rules.POLLEN_R）；料道按此开间隙，避免循环 import
PATH_BALL_R = 0.0356


def _channel_ramp(intake_x: float, fly_x: float, fly_z: float,
                  z_off: float) -> Tuple[float, float, float, float]:
    """进料辊后方台阶接到仓底；仓底抬高到飞轮赤道附近，方便拨上轮缘。"""
    x_a = float(intake_x) - 0.010
    z_a = 0.006 + z_off
    x_b = 0.050
    # 球心约在飞轮中心高度：风车一拨就能蹭到轮缘
    z_b = float(fly_z) - 0.020
    return x_a, z_a, x_b, z_b


def ball_mech_attr(friction: str = "1.8 0.08 0.001") -> str:
    """进料辊 / 飞轮 / Gecko / 风车：只与球碰。"""
    return (
        f'contype="{MECH_CT}" conaffinity="{MECH_CA}" group="3" '
        f'condim="6" friction="{friction}" {MECH_SOL}'
    )


def hopper_z_off(named: bool) -> float:
    """CAD z=0 在地砖；简单底盘 body 原点在轮心，需下移 WHEEL_R。"""
    return 0.0 if named else -WHEEL_R


def hopper_aabb(named: bool = True) -> Tuple[float, float, float, float, float, float]:
    dz = hopper_z_off(named)
    xmin, xmax, ymin, ymax, zmin, zmax = HOPPER_AABB
    return (xmin, xmax, ymin, ymax, zmin + dz, zmax + dz)


def hopper_slots_local(named: bool = True) -> List[Tuple[float, float, float]]:
    """开局预装：落在 CAD 罩板下方、飞轮前方的空腔里，保持碰撞。"""
    dz = hopper_z_off(named)
    if named:
        # 一列排在飞轮前方中线。左右并排会互相挤出弹道（球直径 71 mm）。
        # 第一颗贴在轮缘上前方，其余沿 +X 隔开一个直径。
        return [
            (-0.020, 0.0, 0.248 + dz),
            ( 0.060, 0.0, 0.170 + dz),
            ( 0.140, 0.0, 0.140 + dz),
            ( 0.210, 0.0, 0.120 + dz),
        ]
    z_hop = 0.152 + 0.010 + PATH_BALL_R + dz
    return [
        (0.025, -0.018, z_hop),
        (0.025,  0.018, z_hop),
        (0.005, -0.018, z_hop),
        (0.005,  0.018, z_hop),
    ]


def append_ball_path(out: List[str], f, key: str,
                     intake_c: Tuple[float, float, float],
                     fly_c: Tuple[float, float, float],
                     z_off: float = 0.0) -> None:
    """球料道：真碰撞空腔。进料口开口，台阶进仓，风车拨球，飞轮+罩板摩擦出射。

    原版网格凸包不碰球（ct=2 ca=8）。这里只补空腔盒和 CAD 风车位拨轮。
    """
    wall = ball_mech_attr("0.40 0.05 0.001")
    chute = ball_mech_attr("0.30 0.03 0.001")
    ix = float(intake_c[0])
    fx, fy, fz = float(fly_c[0]), float(fly_c[1]), float(fly_c[2]) + z_off
    _x_a, _z_a, _x_b, hop_z = _channel_ramp(ix, fx, fz, z_off)
    # 厚台阶：薄斜板会被球从底下钻过。辊先接触场地球，再一阶一阶走上仓。
    out.append(
        f'      <geom name="{key}_feed" type="box" pos="{f(ix - 0.065)} 0 {f(0.010 + z_off)}" '
        f'size="0.035 0.080 0.010" mass="0" rgba="0 0 0 0" {chute}/>')
    out.append(
        f'      <geom name="{key}_ramp" type="box" pos="{f(0.110)} 0 {f(0.055 + z_off)}" '
        f'size="0.032 0.080 0.014" mass="0" rgba="0 0 0 0" {chute}/>')
    out.append(
        f'      <geom name="{key}_ch_floor" type="box" pos="{f(0.015)} 0 {f(hop_z)}" '
        f'size="0.070 0.080 0.010" mass="0" rgba="0 0 0 0" {chute}/>')
    out.append(
        f'      <geom name="{key}_ch_l" type="box" pos="{f(0.5 * (ix + fx))} {f(0.092)} {f(0.110 + z_off)}" '
        f'size="0.13 0.006 0.070" mass="0" rgba="0 0 0 0" {wall}/>')
    out.append(
        f'      <geom name="{key}_ch_r" type="box" pos="{f(0.5 * (ix + fx))} {f(-0.092)} {f(0.110 + z_off)}" '
        f'size="0.13 0.006 0.070" mass="0" rgba="0 0 0 0" {wall}/>')
    # 送料辊：仓高、飞轮前方。正转把球拨向飞轮轮缘
    wx, wy, wz = fx + 0.045, fy, fz - 0.005
    out.append(
        f'      <body name="windmill_{key}" pos="{f(wx)} {f(wy)} {f(wz)}">')
    out.append(
        f'        <joint name="windmill_{key}_j" type="hinge" axis="0 1 0" '
        'damping="0.006" armature="0.001"/>')
    out.append(
        '        <inertial pos="0 0 0" mass="0.03" diaginertia="3e-5 2e-5 3e-5"/>')
    feed = ball_mech_attr("1.6 0.08 0.001")
    out.append(
        f'        <geom name="windmill_{key}_p0" type="cylinder" '
        f'size="0.028 0.040" euler="1.5707963 0 0" '
        f'rgba="0.9 0.85 0.2 1" {feed}/>')
    out.append("      </body>")
    # 罩盖引导出射（CAD hood）
    hood = ball_mech_attr("0.55 0.04 0.001")
    out.append(
        f'      <geom name="{key}_fly_hood" type="box" pos="{f(0.026)} {f(fy)} {f(0.20 + z_off)}" '
        f'size="0.090 0.055 0.004" euler="0 {f(-LAUNCH_PITCH)} 0" '
        f'mass="0" rgba="0 0 0 0" {hood}/>')
    out.append(
        f'      <geom name="{key}_hp_back" type="box" pos="{f(fx - 0.055)} 0 {f(hop_z + 0.055)}" '
        f'size="0.008 0.055 0.070" mass="0" rgba="0 0 0 0" {wall}/>')

@dataclass
class RobotBuild:
    xml: str
    body: str
    wheel_joints: List[str] = field(default_factory=list)
    wheel_actuators: List[str] = field(default_factory=list)
    intake_joints: List[str] = field(default_factory=list)
    launch_joints: List[str] = field(default_factory=list)
    mass: float = 0.0


def _rail_mass(length: float) -> float:
    area = FRAME_W ** 2 - (FRAME_W - 2 * FRAME_T) ** 2
    return area * length * AL_DENSITY


def _box_inertia(m: float, sx: float, sy: float, sz: float) -> Tuple[float, float, float]:
    return (m * (sy ** 2 + sz ** 2) / 12.0,
            m * (sx ** 2 + sz ** 2) / 12.0,
            m * (sx ** 2 + sy ** 2) / 12.0)


def build_robot(key: str, name: str, x: float, y: float, yaw_deg: float = 0.0,
                fmt=lambda v: f"{v:.6g}") -> RobotBuild:
    """生成一台机器人的 MJCF 片段（不含 worldbody 标签）。"""
    f = fmt
    hl, hw = ROBOT_L / 2.0, ROBOT_W / 2.0
    z0 = CHASSIS_H / 2.0                     # 底盘中心高度
    out: List[str] = []
    wheels: List[str] = []
    act_wheels: List[str] = []

    # ---------------- 质量预算：DECODE 麦轮 StarterBot 公开 Assembled + 电池 ----------------
    from biobuzz_sim.physics.robot_mass import STARTERBOT_READY_KG, named_mass_split
    ms = named_mass_split()
    body_mass = float(ms.chassis_kg)
    # 轮/滚子质量在子 body；此处车架主体对齐 ready − moving

    qz = (math.cos(math.radians(yaw_deg) / 2), 0.0, 0.0,
          math.sin(math.radians(yaw_deg) / 2))
    # 出生高度：轮子刚好接地（轮心 z = WHEEL_R）
    spawn_z = WHEEL_R + z0 - 0.004   # 略压入地面，保证四轮同时受力
    out.append(f'    <body name="{name}" pos="{f(x)} {f(y)} {f(spawn_z)}" '
               f'quat="{f(qz[0])} {f(qz[1])} {f(qz[2])} {f(qz[3])}">')
    out.append('      <freejoint/>')
    out.append(f'      <inertial pos="0 0 {f(ms.com_z_m - z0)}" mass="{f(body_mass)}" '
               f'diaginertia="{f(ms.ix)} {f(ms.iy)} {f(ms.iz)}"/>')

    # ---------------- 铝型材框架（4 长 + 4 短，双层） ----------------
    for dx, dy in ((0, 1), (0, -1)):
        for zc in (0.0, -CHASSIS_H * 0.30):
            out.append(f'      <geom type="box" pos="0 {f(dy * (hw - FRAME_W / 2))} {f(zc)}" '
                       f'size="{f(hl)} {f(FRAME_W / 2)} {f(FRAME_W / 2)}" '
                       f'mass="{f(_rail_mass(ROBOT_L))}" friction="0.4" '
                       'rgba="0.72 0.72 0.75 1" contype="0" conaffinity="0"/>')
    for dx, dy in ((1, 0), (-1, 0)):
        out.append(f'      <geom type="box" pos="{f(dx * (hl - FRAME_W / 2))} 0 {f(-CHASSIS_H * 0.30)}" '
                   f'size="{f(FRAME_W / 2)} {f(hw)} {f(FRAME_W / 2)}" '
                   f'mass="{f(_rail_mass(ROBOT_W))}" friction="0.4" '
                   'rgba="0.72 0.72 0.75 1" contype="0" conaffinity="0"/>')

    # ---------------- 电子设备 ----------------
    out.append(f'      <geom type="box" pos="0 0 {f(0.01)}" '
               f'size="{f(CONTROL_HUB[0]/2)} {f(CONTROL_HUB[1]/2)} {f(CONTROL_HUB[2]/2)}" '
               f'mass="0.20" friction="0.5" rgba="0.15 0.15 0.18 1"/>')
    out.append(f'      <geom type="box" pos="{f(-0.02)} {f(-0.10)} {f(-0.01)}" '
               f'size="{f(BATTERY[0]/2)} {f(BATTERY[1]/2)} {f(BATTERY[2]/2)}" '
               f'mass="0.42" friction="0.5" rgba="0.1 0.1 0.12 1"/>')
    out.append(f'      <geom type="box" pos="{f(0.0)} {f(0.13)} {f(0.03)}" '
               f'size="{f(PHONE[0]/2)} {f(PHONE[1]/2)} {f(PHONE[2]/2)}" '
               f'mass="0.18" friction="0.5" rgba="0.9 0.9 0.9 1"/>')

    # ---------------- 料仓（后部） ----------------
    out.append(f'      <geom type="box" pos="{f(-0.13)} 0 {f(0.06)}" '
               f'size="0.07 0.12 0.075" mass="0.30" friction="0.4" '
               'rgba="0.2 0.5 0.85 0.55" contype="0" conaffinity="0"/>')

    # ---------------- 进料辊（前部，2 个） ----------------
    for i, zz in enumerate((0.02, 0.065)):
        jn = f"intake_{key}{i}"
        out.append(f'      <body name="{jn}_b" pos="{f(hl - 0.01)} 0 {f(zz)}">')
        out.append(f'        <joint name="{jn}" type="hinge" axis="0 1 0" damping="0.002"/>')
        out.append('        <inertial pos="0 0 0" mass="0.05" diaginertia="1e-4 1e-4 1e-4"/>')
        out.append(f'        <geom name="{jn}_g" type="cylinder" size="{f(INTAKE_R)} {f(INTAKE_W/2)}" '
                   'euler="1.5707963 0 0" friction="2.0" rgba="0.95 0.55 0.15 1" '
                   'contype="0" conaffinity="0"/>')
        out.append("      </body>")
        wheels.append(jn)

    # ---------------- 双飞轮发射器（顶部进料 + 55° 仰角） ----------------
    # 真实发射器都带仰角；水平发射永远打不到 1.2–1.4 m 高的 CELL。
    # 两个飞轮挂在沿 y 的滑轨 + 弹簧上（弹性夹持），整个组件绕 y 抬起 LAUNCH_PITCH。
    mast_z = 0.28
    out.append(f'      <geom type="box" pos="{f(hl - 0.10)} 0 {f(mast_z/2)}" '
               f'size="0.02 0.03 {f(mast_z/2)}" mass="0.35" friction="0.4" '
               'rgba="0.6 0.6 0.62 1" contype="0" conaffinity="0"/>')
    qw = math.cos(LAUNCH_PITCH / 2.0)
    qy = -math.sin(LAUNCH_PITCH / 2.0)   # 负号=抬头
    out.append(f'      <body name="launcher_{key}" pos="{f(hl - 0.10)} 0 {f(mast_z + 0.02)}" '
               f'quat="{f(qw)} 0 {f(qy)} 0">')
    out.append('        <inertial pos="0 0 0" mass="0.25" diaginertia="2e-3 3e-3 2e-3"/>')
    # 支架/护罩（跟着一起抬）
    out.append('        <geom type="box" pos="0 0 -0.02" size="0.055 0.075 0.008" '
               'mass="0.15" friction="0.3" rgba="0.55 0.55 0.6 1" '
               'contype="0" conaffinity="0"/>')
    launch_gap = 0.068
    fw_y = launch_gap / 2 + FLYWHEEL_W / 2
    for i, sy in enumerate((-1, +1)):
        jn = f"launch_{key}{i}"
        out.append(f'        <body name="{jn}_b" pos="0 {f(sy * fw_y)} 0">')
        out.append(f'          <joint name="{jn}_slide" type="slide" axis="0 1 0" '
                   'stiffness="1500" damping="8"/>')
        out.append(f'          <joint name="{jn}" type="hinge" axis="0 1 0" damping="0.001"/>')
        out.append(f'          <inertial pos="0 0 0" mass="{f(FLYWHEEL_MASS)}" '
                   f'diaginertia="2e-4 1e-4 2e-4"/>')
        out.append(f'          <geom name="{jn}_g" type="cylinder" size="{f(FLYWHEEL_R)} '
                   f'{f(FLYWHEEL_W/2)}" euler="1.5707963 0 0" friction="1.8" '
                   'rgba="0.9 0.25 0.2 1" contype="0" conaffinity="0"/>')
        out.append("        </body>")
        wheels.append(jn)
    out.append("      </body>")

    # 简化碰撞体（不可见）：结构细节都是视觉件，碰撞用这一个盒子 + 四个轮球，
    # 这是实测最稳的组合（整装细节当碰撞体时会出现只有 2 轮着地）。
    # 碰撞盒：μ≈0.55（场砖+麦轮社区估计）；solref 偏软减少「轻飘弹开」
    out.append('      <geom name="{n}_body" type="box" pos="0 0 -0.01" '
               'size="0.20 0.20 0.062" mass="0" friction="0.7 0.15 0.01" '
               'solref="0.012 1" solimp="0.9 0.95 0.001" '
               'rgba="0 0 0 0" contype="2" conaffinity="5"/>'.replace("{n}", name))

    # ---------------- 2 个舵机（hood / claw） ----------------
    # 2026-12-04：让 FTC 的 `Servo.setPosition()` 有东西可驱动。
    # 都是**纯视觉件**（contype=0），不参与碰撞，也不影响现有物理与计分。
    # hood：发射器前的挡板，绕 y 转 0..180°；claw：车头夹爪，绕 z 转。
    for servo_key, axis, pos_xyz, half in (
            ("hood", "0 1 0", (hl - 0.16, 0.0, mast_z + 0.02), (0.030, 0.060, 0.004)),
            ("claw", "0 0 1", (hl - 0.02, 0.0, 0.06), (0.045, 0.012, 0.020))):
        jn = f"servo_{key}_{servo_key}_j"
        out.append(f'      <body name="servo_{key}_{servo_key}" '
                   f'pos="{f(pos_xyz[0])} {f(pos_xyz[1])} {f(pos_xyz[2])}">')
        out.append(f'        <joint name="{jn}" type="hinge" axis="{axis}" '
                   f'range="0 3.14159265" damping="0.02"/>')
        out.append('        <inertial pos="0 0 0" mass="0.05" diaginertia="1e-5 1e-5 1e-5"/>')
        out.append(f'        <geom type="box" pos="0 0 0" '
                   f'size="{f(half[0])} {f(half[1])} {f(half[2])}" '
                   'rgba="0.35 0.75 0.45 1" contype="0" conaffinity="0"/>')
        out.append("      </body>")
        wheels.append(jn)

    # ---------------- 4 个 mecanum 轮 ----------------
    wx = ROBOT_L / 2 - 0.02
    wy = ROBOT_W / 2 + 0.005
    for wi, (sx, sy) in enumerate(((+1, +1), (+1, -1), (-1, +1), (-1, -1))):
        wname = f"wheel_{key}{wi}"
        out.append(f'      <body name="{wname}" pos="{f(sx * wx)} {f(sy * wy)} {f(-z0)}">')
        out.append(f'        <joint name="{wname}_j" type="hinge" axis="0 1 0" damping="0.005"/>')
        out.append(f'        <inertial pos="0 0 0" mass="{f(WHEEL_MASS)}" '
                   f'diaginertia="4e-4 2e-4 4e-4"/>')
        # 驱动轮：球轮（接触点唯一、滚动稳定）。
        # 45° 滚子做成**纯视觉**（contype=0）：8~12 个滚子同时接触会把轮子拖死，
        # 侧向全向性仍由底盘力控滚子推力提供。
        out.append(f'        <geom name="{wname}_drive" type="sphere" '
                   f'size="{f(WHEEL_R - 2 * ROLLER_R)}" '
                   'friction="0.8 0.05 0.002" rgba="0.12 0.12 0.12 1" '
                   'contype="4" conaffinity="1"/>')
        # 45° 滚子（左右镜像）
        sign = -1.0 if sy < 0 else 1.0
        for ri in range(WHEEL_ROLLERS):
            th = 2 * math.pi * ri / WHEEL_ROLLERS
            px = (WHEEL_R - ROLLER_R) * math.cos(th)
            pz = (WHEEL_R - ROLLER_R) * math.sin(th)
            # 真实 mecanum：滚子轴夹在「切向」与「轮轴 y」之间 45°
            tx, tz = -math.sin(th), math.cos(th)
            c45, s45 = math.cos(math.pi / 4), math.sin(math.pi / 4)
            ux, uy, uz = c45 * tx, sign * s45, c45 * tz
            L = 0.010
            out.append(f'        <body name="{wname}_r{ri}" pos="{f(px)} 0 {f(pz)}">')
            out.append(f'          <joint name="{wname}_r{ri}_j" type="hinge" '
                       f'axis="{f(ux)} {f(uy)} {f(uz)}" damping="0" armature="0.0002"/>')
            out.append(f'          <inertial pos="0 0 0" mass="{f(ROLLER_MASS)}" '
                       'diaginertia="1e-6 1e-6 1e-6"/>')
            out.append(f'          <geom name="{wname}_r{ri}_g" type="capsule" size="{f(ROLLER_R)}" '
                       f'fromto="{f(-L*ux)} {f(-L*uy)} {f(-L*uz)} {f(L*ux)} {f(L*uy)} {f(L*uz)}" '
                       'friction="0.4 0.05 0.002" rgba="0.35 0.35 0.35 1" '
                       'contype="0" conaffinity="0"/>')
            out.append("        </body>")
        out.append("      </body>")
        wheels.append(wname)
        act_wheels.append(f"{wname}_j")

    out.append("    </body>")
    return RobotBuild(xml="\n".join(out), body=name,
                      wheel_joints=wheels, wheel_actuators=act_wheels,
                      mass=float(STARTERBOT_READY_KG))


def actuator_xml(key: str, fmt=lambda v: f"{v:.6g}", simple: bool = False) -> str:
    """执行器：4 驱动 + 1 进料 + 1～2 发射（≤8 电机上限）。

    simple=True（比赛默认）：StarterBot 布局 — 单 intake + launch0（+ 可选 launch1）。
    """
    drive_vel = MOTOR_DRIVE_RPM * 2 * math.pi / 60.0
    intake_vel = MOTOR_INTAKE_RPM * 2 * math.pi / 60.0
    launch_vel = MOTOR_LAUNCH_RPM * 2 * math.pi / 60.0
    out = []
    for wi in range(4):
        # 堵转按规格；峰值 ≤1.15×，多滚子接触时避免把车顶飞
        peak = MOTOR_DRIVE_STALL * 1.15
        out.append(f'    <velocity name="m_{key}{wi}" joint="wheel_{key}{wi}_j" '
                   f'kv="22" ctrlrange="{-drive_vel:.1f} {drive_vel:.1f}" '
                   f'forcerange="{-peak:.3f} {peak:.3f}"/>')
    # CR 舵机不进执行器（CORE：舵机不进物理）；Java 侧只记功率。
    out.append(f'    <velocity name="m_{key}_intake" joint="intake_{key}0" kv="8" '
               f'ctrlrange="{-intake_vel:.1f} {intake_vel:.1f}" forcerange="-4.0 4.0"/>')
    out.append(f'    <velocity name="m_{key}_launch0" joint="launch_{key}0" '
               f'kv="2" ctrlrange="0 {launch_vel:.1f}" '
               f'forcerange="{-MOTOR_LAUNCH_STALL:.3f} {MOTOR_LAUNCH_STALL:.3f}"/>')
    if not simple:
        out.append(f'    <velocity name="m_{key}_intake2" joint="intake_{key}1" kv="4" '
                   f'ctrlrange="{-intake_vel:.1f} {intake_vel:.1f}" forcerange="-1.5 1.5"/>')
        out.append(f'    <velocity name="m_{key}_launch1" joint="launch_{key}1" '
                   f'kv="2" ctrlrange="0 {launch_vel:.1f}" '
                   f'forcerange="{-MOTOR_LAUNCH_STALL:.3f} {MOTOR_LAUNCH_STALL:.3f}"/>')
    mill_vel = MOTOR_WINDMILL_RPM * 2 * math.pi / 60.0
    out.append(
        f'    <velocity name="m_{key}_windmill" joint="windmill_{key}_j" '
        f'kv="3" ctrlrange="{-mill_vel:.1f} {mill_vel:.1f}" forcerange="-2.0 2.0"/>')
    return "\n".join(out)


def launcher_infeed_local(radius: float) -> Tuple[float, float, float]:
    """发射器进料点（机器人坐标）：CAD Hogback 中心略上方。"""
    # CAD：launcher at (-40, -5, 172) mm
    return (-0.040, 0.0, 0.172 + 0.55 * FLYWHEEL_R)


def starterbot_mesh_path() -> Path | None:
    """体素糊块已弃用；分部件 OBJ 见 starterbot_parts_manifest。"""
    return None


def starterbot_parts_dir() -> Path:
    return _PARTS_DIR


def starterbot_parts_manifest() -> Optional[Dict]:
    """Optional STEP part OBJs (frame / intake / launcher / wheels).

    Default visuals are procedural (readable). Opt-in via manifest flags:
    ``use_cad_frame``, ``use_cad_intake_launcher``, ``use_cad_wheels``.
    """
    man = _PARTS_DIR / "manifest.json"
    if not man.is_file():
        return None
    return json.loads(man.read_text(encoding="utf-8"))


def starterbot_parts_asset_xml() -> str:
    """Shared <asset> mesh declarations when CAD visuals are opted in."""
    man = starterbot_parts_manifest()
    if man is None:
        return ""
    parts = man.get("parts") or {}
    want = set()
    if man.get("use_cad_frame"):
        want.add("frame")
    if man.get("use_cad_intake_launcher"):
        want.update(("intake", "launcher"))
    if man.get("use_cad_wheels"):
        want.update(_WHEEL_PART_NAMES)
    if not want:
        return ""
    lines = ["  <asset>"]
    for name in want:
        info = parts.get(name) or {}
        fn = info.get("file")
        if not fn:
            continue
        path = (_PARTS_DIR / fn).resolve()
        if not path.is_file():
            continue
        lines.append(f'    <mesh name="sb_{name}" file="{path.as_posix()}"/>')
    lines.append("  </asset>")
    return "\n".join(lines) if len(lines) > 2 else ""


def _wheel_xy(wi: int) -> Tuple[float, float]:
    """0=LF 1=RF 2=LB 3=RB；+X 车头，+Y 左侧。"""
    half_b, half_t = WHEELBASE * 0.5, TRACK_W * 0.5
    fx = (+1, +1, -1, -1)[wi]
    ly = (+1, -1, +1, -1)[wi]
    return (AXLE_SHIFT_X + fx * half_b, ly * half_t)


def _append_chassis_pads(out: List[str], f, key: str, wheel_r: float) -> None:
    """车架固连接触球（不跟轮铰转）。

    垫若挂在 ``wheel_*`` 铰链体上，轮一转触点就飞离地面 → 穿地/抖动。
    牵引改由平面 wrench；此处只负责稳定撑地。
    """
    pad_r = 0.014
    for wi in range(4):
        wx, wy = _wheel_xy(wi)
        # 低摩擦：垫只负责撑地；平移/转向由平面 wrench 负责（高 μ 会把车粘死）
        out.append(
            f'      <geom name="wheel_{key}{wi}_pad" type="sphere" '
            f'size="{f(pad_r)}" pos="{f(wx)} {f(wy)} {f(-(wheel_r - pad_r))}" '
            f'friction="0.22 0.01 0.0005" solref="0.008 1" '
            f'solimp="0.9 0.95 0.001" rgba="0.2 0.2 0.22 0.0" '
            f'contype="4" conaffinity="1"/>')


def _append_mecanum_rollers(out: List[str], f, wn: str, wy: float,
                            wheel_r: float, n_rollers: int = 6,
                            collide: bool = True) -> None:
    """视觉滚子（纯装饰）。``collide`` 保留参数兼容旧调用，不再生成接触垫。"""
    del collide  # 接触改由 ``_append_chassis_pads``
    sign = -1.0 if wy < 0 else 1.0
    L = 0.011
    for ri in range(n_rollers):
        th = 2 * math.pi * ri / n_rollers
        px = (wheel_r - ROLLER_R) * math.cos(th)
        pz = (wheel_r - ROLLER_R) * math.sin(th)
        tx, tz = -math.sin(th), math.cos(th)
        c45, s45 = math.cos(math.pi / 4), math.sin(math.pi / 4)
        ux, uy, uz = c45 * tx, sign * s45, c45 * tz
        out.append(f'        <body name="{wn}_r{ri}" pos="{f(px)} 0 {f(pz)}">')
        out.append(f'          <joint name="{wn}_r{ri}_j" type="hinge" '
                   f'axis="{f(ux)} {f(uy)} {f(uz)}" damping="0.001" '
                   'armature="0.0002"/>')
        out.append(f'          <inertial pos="0 0 0" mass="{f(ROLLER_MASS)}" '
                   'diaginertia="1e-6 1e-6 1e-6"/>')
        out.append(f'          <geom name="{wn}_r{ri}_g" type="capsule" '
                   f'size="{f(ROLLER_R)}" '
                   f'fromto="{f(-L*ux)} {f(-L*uy)} {f(-L*uz)} '
                   f'{f(L*ux)} {f(L*uy)} {f(L*uz)}" '
                   f'friction="0.4 0.05 0.002" rgba="0.28 0.28 0.3 1" '
                   f'contype="0" conaffinity="0"/>')
        out.append('        </body>')

def build_simple_robot(key: str, name: str, x: float, y: float,
                       fmt=lambda v: f"{v:.6g}",
                       color: Tuple[float, float, float, float] = (0.85, 0.15, 0.15, 1.0),
                       cad_mesh: bool = False,
                       yaw_deg: float = 0.0,
                       ) -> RobotBuild:
    """goBILDA StarterBot Mecanum：结构碰撞 + 电机质量 + 接触滚子驱动。

    - 车架：U 槽/横梁/裙边 **有质量有碰撞**（不再一块隐形大板扛一切）
    - 电机：四驱动壳体带真实质量，装在轮内侧
    - 轮：铰链 + velocity 执行器；**6 接触滚子**落地；CAD 轮网格纯视觉
    - CR 舵机仅几何占位（CORE：不进动力学）
    """
    f = fmt
    wheel_r = WHEEL_R
    floor_z = -0.02
    # 1.5 mm 预压：保证四垫持续接触，避免「刚贴地就跳开」接触闪断
    spawn_z = wheel_r + floor_z - 0.0015
    al = (0.72, 0.72, 0.75, 1.0)
    dark = (0.12, 0.12, 0.14, 1.0)
    parts = starterbot_parts_manifest() if cad_mesh else None
    use_cad_wheels = bool(parts and parts.get("use_cad_wheels"))
    use_cad_frame = bool(parts and parts.get("use_cad_frame")
                         and (parts.get("parts") or {}).get("frame"))
    # 车架 ct=2 aff=10(墙bit3+他车bit1)：不碰地板/球，避免被球顶飞、铲地抖动。
    # group=0：默认渲染开 0/1/2。
    struct = 'contype="2" conaffinity="10" group="0"'
    vis0 = 'contype="0" conaffinity="0" group="0"'
    # 结构/电机必须看得见：有 CAD 车架时轨略透，否则实心铝色；电机始终不透明
    col_a = "0.25" if use_cad_frame else "1"
    motor_a = "1"

    from biobuzz_sim.physics.robot_mass import STARTERBOT_READY_KG, named_mass_split
    ms = named_mass_split()
    body_mass = float(ms.chassis_kg)
    # 结构 geom 质量归零：整车惯量由 body inertial + 轮/飞轮子树承担，避免叠算
    rail_m = cross_m = motor_m = hub_m = batt_m = tower_m = 0.0

    half = math.radians(float(yaw_deg)) * 0.5
    qw, qz = math.cos(half), math.sin(half)
    out = [f'    <body name="{name}" pos="{f(x)} {f(y)} {f(spawn_z)}" '
           f'quat="{f(qw)} 0 0 {f(qz)}">',
           '      <freejoint/>',
           f'      <inertial pos="0 0 {f(ms.com_z_m)}" mass="{f(body_mass)}" '
           f'diaginertia="{f(ms.ix)} {f(ms.iy)} {f(ms.iz)}"/>']

    # ---- 结构轨（碰撞 + 质量；锐利轮廓；底边抬高，避免沉车时铲地）----
    for sy in (+1.0, -1.0):
        out.append(f'      <geom name="{name}_rail_y{sy:+.0f}" type="box" '
                   f'pos="0 {f(sy * (ROBOT_W * 0.5 - 0.012))} 0.022" '
                   f'size="{f(ROBOT_L * 0.5)} 0.012 0.018" '
                   f'mass="{f(rail_m)}" friction="0.45" '
                   f'rgba="{f(al[0])} {f(al[1])} {f(al[2])} {col_a}" {struct}/>')
    for sx in (+1.0, -1.0):
        out.append(f'      <geom name="{name}_rail_x{sx:+.0f}" type="box" '
                   f'pos="{f(sx * (ROBOT_L * 0.5 - 0.012))} 0 0.022" '
                   f'size="0.012 {f(ROBOT_W * 0.5 - 0.02)} 0.018" '
                   f'mass="{f(cross_m)}" friction="0.45" '
                   f'rgba="{f(al[0])} {f(al[1])} {f(al[2])} {col_a}" {struct}/>')
    # 防撞裙：底边抬到 ~body_z+0.03，沉车也不铲地
    skirt_half, skirt_t, skirt_hz, skirt_cz = 0.226, 0.006, 0.045, 0.075
    for sy in (+1.0, -1.0):
        out.append(f'      <geom name="{name}_skirt_y{sy:+.0f}" type="box" '
                   f'pos="0 {f(sy * (skirt_half - skirt_t))} {f(skirt_cz)}" '
                   f'size="{f(skirt_half)} {f(skirt_t)} {f(skirt_hz)}" mass="0.05" '
                   f'friction="0.4" rgba="{f(color[0]*0.5)} {f(color[1]*0.5)} '
                   f'{f(color[2]*0.5)} {col_a}" {struct}/>')
    for sx in (+1.0, -1.0):
        out.append(f'      <geom name="{name}_skirt_x{sx:+.0f}" type="box" '
                   f'pos="{f(sx * (skirt_half - skirt_t))} 0 {f(skirt_cz)}" '
                   f'size="{f(skirt_t)} {f(skirt_half)} {f(skirt_hz)}" mass="0.05" '
                   f'friction="0.4" rgba="{f(color[0]*0.5)} {f(color[1]*0.5)} '
                   f'{f(color[2]*0.5)} {col_a}" {struct}/>')

    # ---- 驱动电机壳体（有质量，装在轮内侧）----
    for wi in range(4):
        wx, wy = _wheel_xy(wi)
        iny = -0.04 if wy > 0 else 0.04
        out.append(f'      <geom name="{name}_motor{wi}" type="cylinder" '
                   f'pos="{f(wx)} {f(wy + iny)} {f(0.035)}" '
                   f'size="0.022 0.045" euler="1.5707963 0 0" '
                   f'mass="{f(motor_m)}" friction="0.4" '
                   f'rgba="0.95 0.78 0.12 {motor_a}" {struct}/>')
    out.append(f'      <geom name="{name}_hub" type="box" '
               f'pos="0.02 0 {f(0.045)}" '
               f'size="{f(CONTROL_HUB[0]*0.5)} {f(CONTROL_HUB[1]*0.5)} '
               f'{f(CONTROL_HUB[2]*0.5)}" mass="{f(hub_m)}" '
               f'rgba="{f(dark[0])} {f(dark[1])} {f(dark[2])} 1" {vis0}/>')
    out.append(f'      <geom name="{name}_batt" type="box" '
               f'pos="-0.08 {f(-0.08)} {f(0.03)}" '
               f'size="{f(BATTERY[0]*0.5)} {f(BATTERY[1]*0.5)} '
               f'{f(BATTERY[2]*0.5)}" mass="{f(batt_m)}" '
               f'rgba="0.08 0.08 0.1 1" {vis0}/>')
    out.append(f'      <geom name="{name}_tower" type="box" '
               f'pos="{f(-0.088)} 0 {f(0.044 + 0.132)}" '
               f'size="0.024 0.092 0.132" mass="{f(tower_m)}" '
               f'rgba="{f(al[0])} {f(al[1])} {f(al[2])} {col_a}" {struct}/>')

    if use_cad_frame:
        out.append(
            f'      <geom name="{name}_cad_frame" type="mesh" mesh="sb_frame" '
            f'mass="0" rgba="{f(al[0])} {f(al[1])} {f(al[2])} 1" {vis0}/>')
    else:
        hq = math.cos(HOOD_TILT / 2.0)
        hy = -math.sin(HOOD_TILT / 2.0)
        out.append(f'      <body name="hood_{key}" pos="{f(0.026)} 0 {f(0.175)}" '
                   f'quat="{f(hq)} 0 {f(hy)} 0">')
        out.append(f'        <geom name="{name}_hood" type="box" '
                   f'size="0.090 0.088 0.004" mass="0" '
                   f'rgba="0.55 0.58 0.62 0.85" {vis0}/>')
        out.append('      </body>')
        for side, sy in (("L", 0.156), ("R", -0.156)):
            out.append(f'      <geom name="{name}_corner_{side}" type="cylinder" '
                       f'pos="{f(0.224)} {f(sy)} {f(0.039)}" '
                       f'size="0.036 0.012" rgba="0.2 0.2 0.22 1" {vis0}/>')

    for sy in (+1.0, -1.0):
        out.append(f'      <geom name="{name}_bump_y{sy:+.0f}" type="box" '
                   f'pos="0 {f(sy * (skirt_half + 0.002))} {f(0.06)}" '
                   f'size="{f(skirt_half * 0.9)} 0.008 0.022" mass="0.02" '
                   f'rgba="{f(color[0])} {f(color[1])} {f(color[2])} 1" {vis0}/>')
    out.append(f'      <geom name="{name}_tag0" type="box" pos="0 0 0.11" '
               f'size="0.035 0.035 0.01" mass="0" rgba="1 1 1 1" {vis0}/>')
    out.append(f'      <geom name="{name}_tag1" type="box" pos="0 0 0.122" '
               f'size="0.024 0.024 0.008" mass="0" '
               f'rgba="{f(color[0])} {f(color[1])} {f(color[2])} 1" {vis0}/>')
    if key in ("B", "D"):
        out.append(f'      <geom name="{name}_tag2" type="box" pos="0.045 0 0.122" '
                   f'size="0.016 0.016 0.008" mass="0" rgba="1 1 1 1" {vis0}/>')

    # ---- intake：真碰撞搓球（CAD z=0 在地砖；本 body 原点在轮心）----
    z_off = hopper_z_off(False)
    ix, iy, iz = 0.185, -0.009, 0.088 + z_off
    out.append(f'      <body name="intake_{key}0_b" pos="{f(ix)} {f(iy)} {f(iz)}">')
    out.append(f'        <joint name="intake_{key}0" type="hinge" axis="0 1 0" '
               'damping="0.03" armature="0.004"/>')
    out.append('        <inertial pos="0 0 0" mass="0.08" diaginertia="1e-4 2e-4 1e-4"/>')
    out.append(f'        <geom name="intake_{key}0_g" type="cylinder" '
               f'size="{f(INTAKE_R + 0.010)} {f(INTAKE_W * 0.5)}" euler="1.5707963 0 0" '
               f'rgba="0.15 0.15 0.15 1" {ball_mech_attr("2.0 0.10 0.001")}/>')
    for kseg, sy in enumerate((-0.06, -0.02, 0.02, 0.06)):
        out.append(f'        <geom name="intake_{key}_g{kseg}" type="cylinder" '
                   f'pos="0 {f(sy)} 0" size="{f(INTAKE_R + 0.002)} 0.012" '
                   f'euler="1.5707963 0 0" rgba="0.95 0.55 0.12 1" {vis0}/>')
    out.append('      </body>')

    lx, ly, lz = -0.040, -0.005, 0.172 + z_off
    out.append(f'      <body name="launcher_{key}" pos="{f(lx)} {f(ly)} {f(lz)}">')
    out.append('        <inertial pos="0 0 0" mass="0.25" diaginertia="2e-3 3e-3 2e-3"/>')
    out.append(f'        <body name="launch_{key}0_b" pos="0 0 0">')
    out.append(f'          <joint name="launch_{key}0" type="hinge" axis="0 1 0" '
               'damping="0.001"/>')
    out.append(f'          <inertial pos="0 0 0" mass="{f(FLYWHEEL_MASS)}" '
               'diaginertia="2e-4 1e-4 2e-4"/>')
    out.append(f'          <geom name="launch_{key}0_g" type="cylinder" '
               f'size="{f(FLYWHEEL_R)} {f(FLYWHEEL_W * 0.5)}" '
               'euler="1.5707963 0 0" '
               f'rgba="0.85 0.2 0.15 1" {ball_mech_attr("1.8 0.08 0.001")}/>')
    out.append('        </body>')
    out.append('      </body>')
    append_ball_path(out, f, key, (ix, iy, iz - z_off), (lx, ly, lz - z_off),
                     z_off=z_off)

    out.append(f'      <body name="servo_{key}_hood" pos="{f(0.026)} 0 {f(0.20)}">')
    out.append(f'        <geom type="box" size="0.02 0.04 0.003" mass="0" '
               f'rgba="0.35 0.75 0.45 0.0" {vis0}/>')
    out.append('      </body>')
    out.append(f'      <body name="servo_{key}_claw" pos="{f(0.20)} 0 {f(0.04)}">')
    out.append(f'        <geom type="box" size="0.02 0.01 0.01" mass="0" '
               f'rgba="0.35 0.75 0.45 0.0" {vis0}/>')
    out.append('      </body>')

    # ---- 车架固连撑地垫（先于轮，名称仍 wheel_*_pad 兼容测试）----
    _append_chassis_pads(out, f, key, wheel_r)

    # ---- 四麦轮：铰链只转视觉；牵引 = 垫摩擦支撑 + 平面 wrench ----
    wheels: List[str] = []
    act: List[str] = []
    for wi in range(4):
        wx, wy = _wheel_xy(wi)
        wn = f"wheel_{key}{wi}"
        out.append(f'      <body name="{wn}" pos="{f(wx)} {f(wy)} 0">')
        out.append(f'        <joint name="{wn}_j" type="hinge" axis="0 1 0" '
                   'damping="0.008" armature="0.001"/>')
        out.append(f'        <inertial pos="0 0 0" mass="{f(WHEEL_MASS)}" '
                   'diaginertia="4e-4 2e-4 4e-4"/>')
        out.append(f'        <geom name="{wn}_hub" type="cylinder" '
                   f'size="{f(wheel_r * 0.42)} 0.010" euler="1.5707963 0 0" '
                   f'rgba="0.18 0.18 0.2 1" {vis0}/>')
        if use_cad_wheels:
            wpn = _WHEEL_PART_NAMES[wi]
            # mass=0 必须：否则编译器按惯性主轴重定向 mesh → 轮相对铰链「拧歪」
            out.append(
                f'        <geom name="{wn}_cad" type="mesh" mesh="sb_{wpn}" '
                f'mass="0" rgba="0.18 0.18 0.2 1" {vis0}/>')
        _append_mecanum_rollers(out, f, wn, wy, wheel_r, n_rollers=4,
                                collide=False)
        out.append('      </body>')
        wheels.append(wn)
        act.append(f'{wn}_j')
    out.append('    </body>')
    return RobotBuild(xml="\n".join(out), body=name, wheel_joints=wheels,
                      wheel_actuators=act, mass=float(STARTERBOT_READY_KG))
