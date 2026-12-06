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

import math
from dataclasses import dataclass, field
from typing import List, Tuple

INCH = 0.0254

# ---------------------------------------------------------------- 真实规格
MOTOR_DRIVE_RPM = 435.0        # 5203 13.7:1
MOTOR_DRIVE_STALL = 1.83       # N·m
MOTOR_DRIVE_MASS = 0.420       # kg
MOTOR_LAUNCH_RPM = 1620.0      # 5203 3.7:1
MOTOR_LAUNCH_STALL = 0.53      # N·m
MOTOR_LAUNCH_MASS = 0.420

WHEEL_R = 0.048                # 96 mm 轮
WHEEL_MASS = 0.207
WHEEL_ROLLERS = 12             # goBILDA 96mm 实际 12 个滚子
ROLLER_R = 0.010
ROLLER_MASS = 0.008

FRAME_W = 0.048                # 1120 系列 U 型槽宽
FRAME_T = 0.002                # 壁厚
AL_DENSITY = 2700.0            # 6061 kg/m³

ROBOT_L = 18 * INCH            # 0.457
ROBOT_W = 18 * INCH
CHASSIS_H = 0.09               # 框架高度

CONTROL_HUB = (0.143, 0.103, 0.0295)
BATTERY = (0.135, 0.045, 0.055)
PHONE = (0.160, 0.078, 0.010)

FLYWHEEL_R = 0.063            # 126 mm（5 in 级飞轮，真实队伍常用 4–6 in）
FLYWHEEL_W = 0.025
FLYWHEEL_MASS = 0.10
LAUNCH_PITCH = math.radians(58.0)   # 发射仰角（弹道解：格口处球心 ≈1.40 m）

INTAKE_R = 0.032
INTAKE_W = 0.24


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

    # ---------------- 质量预算（公开规格 + 竞技车典型值） ----------------
    # 参考：FTC 上限 42 lb≈19 kg；Logic Legion Neptune 9 kg；Onyx 优化器默认 29 lb≈13 kg
    frame_mass = sum(_rail_mass(L) for L in (ROBOT_L, ROBOT_L, ROBOT_W, ROBOT_W)) * 1.0
    frame_mass += 0.6 * 2                    # 两层横梁/角件
    electronics = 0.20 + 0.42 + 0.18 + 0.25  # hub + 电池 + 手机 + 走线
    motors = 4 * MOTOR_DRIVE_MASS + 2 * MOTOR_LAUNCH_MASS + MOTOR_DRIVE_MASS
    structure = 0.9                           # 发射器支架/料仓/护板
    wheels_m = 4 * WHEEL_MASS
    # 补齐到竞技整车 ~12.5 kg（含配重/护板/线材）
    body_mass = frame_mass + electronics + motors + structure + wheels_m
    body_mass = max(12.5, round(body_mass, 2))

    qz = (math.cos(math.radians(yaw_deg) / 2), 0.0, 0.0,
          math.sin(math.radians(yaw_deg) / 2))
    # 出生高度：轮子刚好接地（轮心 z = WHEEL_R）
    spawn_z = WHEEL_R + z0 - 0.004   # 略压入地面，保证四轮同时受力
    out.append(f'    <body name="{name}" pos="{f(x)} {f(y)} {f(spawn_z)}" '
               f'quat="{f(qz[0])} {f(qz[1])} {f(qz[2])} {f(qz[3])}">')
    out.append('      <freejoint/>')
    # 匀质板 I=m(L²+W²)/12 会偏小（质量在轮边）→ ×1.45 近似
    ix, iy, iz = _box_inertia(body_mass, ROBOT_L, ROBOT_W, CHASSIS_H + 0.20)
    ix, iy, iz = ix * 1.35, iy * 1.35, iz * 1.45
    out.append(f'      <inertial pos="0 0 {f(-0.02)}" mass="{f(body_mass)}" '
               f'diaginertia="{f(ix)} {f(iy)} {f(iz)}"/>')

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
                      mass=body_mass)


def actuator_xml(key: str, fmt=lambda v: f"{v:.6g}", simple: bool = False) -> str:
    """执行器：4 驱动 + 1 进料 + 2 发射（共 7 个，≤8 上限）。"""
    f = fmt
    drive_vel = MOTOR_DRIVE_RPM * 2 * math.pi / 60.0     # 45.6 rad/s
    launch_vel = MOTOR_LAUNCH_RPM * 2 * math.pi / 60.0   # 169.6 rad/s
    out = []
    for wi in range(4):
        out.append(f'    <velocity name="m_{key}{wi}" joint="wheel_{key}{wi}_j" '
                   f'kv="8" ctrlrange="{-drive_vel:.1f} {drive_vel:.1f}" '
                   f'forcerange="{-MOTOR_DRIVE_STALL:.3f} {MOTOR_DRIVE_STALL:.3f}"/>')
    # 舵机没有执行器：见上方 robot_body 里「weld 固定视觉件」的说明。
    # 舵机位置由 Java 侧记录，不参与物理（不影响任何计分）。
    if simple:
        for i in range(2):
            out.append(f'    <velocity name="m_{key}_launch{i}" joint="launch_{key}{i}" '
                       f'kv="2" ctrlrange="0 {launch_vel:.1f}" '
                       f'forcerange="{-MOTOR_LAUNCH_STALL:.3f} {MOTOR_LAUNCH_STALL:.3f}"/>')
        return "\n".join(out)
    out.append(f'    <velocity name="m_{key}_intake" joint="intake_{key}0" kv="4" '
               'ctrlrange="-120 120" forcerange="-0.8 0.8"/>')
    out.append(f'    <velocity name="m_{key}_intake2" joint="intake_{key}1" kv="4" '
               'ctrlrange="-120 120" forcerange="-0.8 0.8"/>')
    for i in range(2):
        out.append(f'    <velocity name="m_{key}_launch{i}" joint="launch_{key}{i}" '
                   f'kv="2" ctrlrange="0 {launch_vel:.1f}" '
                   f'forcerange="{-MOTOR_LAUNCH_STALL:.3f} {MOTOR_LAUNCH_STALL:.3f}"/>')
    return "\n".join(out)


def launcher_infeed_local(radius: float) -> Tuple[float, float, float]:
    """发射器进料点（机器人坐标）：球被两轮缘夹住的位置。

    两轮内表面间距 launch_gap < 球直径，所以球心只比两轮心连线高
    sqrt(r^2 - (gap/2)^2)，不是"轮半径之外"。放高了球会从轮子旁边掉下去。
    """
    import math as _m
    # 从略高处落进两轮之间（有初速才夹得住；正好放在夹点会被弹开）
    d = 0.80 * FLYWHEEL_R
    x = ROBOT_L / 2 - 0.10
    z = 0.30
    return (x + d * _m.sin(LAUNCH_PITCH), 0.0, z + d * _m.cos(LAUNCH_PITCH))


def build_simple_robot(key: str, name: str, x: float, y: float,
                       fmt=lambda v: f"{v:.6g}",
                       color: Tuple[float, float, float, float] = (0.85, 0.15, 0.15, 1.0),
                       ) -> RobotBuild:
    """**已验证可用的简化底盘**：一个碰撞盒 + 四个球轮（+ 视觉滚子）。

    精细模型（build_robot）的结构细节在碰撞上不稳定（实测只有 2 轮着地、
    原地打转），所以默认用这个简化底盘保证比赛能跑；精细模型保留备用。
    质量/轮径/电机参数仍取真实规格。

    ``color`` 用于红/蓝方车体着色（比赛模式按联盟传入）。
    """
    f = fmt
    wheel_r = 0.0508          # 4 in
    body_mass = 10.5          # 整机（框架+电子+电机+结构）

    # ---- 几何：挡板外沿 18 in 见方，麦轮收在挡板里面 ----
    # 挡板（skirt）从 z=-0.005 一直到 z=0.2075，底边离地 1.5 cm（< 球半径 3.56 cm），
    # 球钻不到车底；底盘板底 z=0.0075，同样低于球心，球只会被挡板/底盘推着走，
    # 不会把车头顶起来。
    skirt_half = 0.2286       # 18 in 见方挡板（外沿）
    skirt_t = 0.006
    skirt_bottom = 0.002
    skirt_top = 0.2075
    skirt_chz = 0.5 * (skirt_top - skirt_bottom)
    skirt_cz = 0.5 * (skirt_top + skirt_bottom) - 0.160
    chassis_half = 0.200
    chassis_bottom = 0.015
    chassis_hz = 0.100
    chassis_cz = chassis_bottom + chassis_hz - 0.160
    wheel_hz = 0.1292         # 轮心 z = 0.0308，轮底刚好在地面 (-0.02)
    z = 0.160                 # body 原点（轮子接地时的稳定高度）

    # 位掩码：16 = 机器人，1 = 地面/围墙，4 = 球。
    #   · 车-车互撞（16 & 21 = 16）；
    #   · 车-球互撞（4 & 21 = 4）：球被挡板/底盘推开，不参与吸球（吸球仍是运动学）；
    #   · 车-地面/围墙照常（1 & 21 = 1）；
    #   · 车-HIVE 不碰（8 & 21 = 0），车可以从架下穿过。
    mask = 'contype="16" conaffinity="21"'
    out = [f'    <body name="{name}" pos="{f(x)} {f(y)} {f(z)}">',
           '      <freejoint/>',
           f'      <inertial pos="0 0 -0.05" mass="{f(body_mass)}" '
           f'diaginertia="{f(body_mass*0.05)} {f(body_mass*0.05)} {f(body_mass*0.08)}"/>',
           f'      <geom name="{name}_chassis" type="box" '
           f'size="{f(chassis_half)} {f(chassis_half)} {f(chassis_hz)}" '
           f'pos="0 0 {f(chassis_cz)}" mass="{f(body_mass)}" friction="0.5" '
           f'rgba="{f(color[0])} {f(color[1])} {f(color[2])} {f(color[3])}" '
           f'{mask}/>']
    # 一圈挡板：前后 + 左右，底边离地 1.5 cm
    skirt_rgba = (color[0] * 0.55, color[1] * 0.55, color[2] * 0.55, 1.0)
    for sx, sy in ((0.0, 1.0), (0.0, -1.0)):
        out.append(f'      <geom name="{name}_skirt_y{sy:+.0f}" type="box" '
                   f'pos="0 {f(sy * (skirt_half - skirt_t))} {f(skirt_cz)}" '
                   f'size="{f(skirt_half)} {f(skirt_t)} {f(skirt_chz)}" mass="0" '
                   f'friction="0.4" rgba="{f(skirt_rgba[0])} {f(skirt_rgba[1])} '
                   f'{f(skirt_rgba[2])} 1" {mask}/>')
    for sx, sy in ((1.0, 0.0), (-1.0, 0.0)):
        out.append(f'      <geom name="{name}_skirt_x{sx:+.0f}" type="box" '
                   f'pos="{f(sx * (skirt_half - skirt_t))} 0 {f(skirt_cz)}" '
                   f'size="{f(skirt_t)} {f(skirt_half)} {f(skirt_chz)}" mass="0" '
                   f'friction="0.4" rgba="{f(skirt_rgba[0])} {f(skirt_rgba[1])} '
                   f'{f(skirt_rgba[2])} 1" {mask}/>')
    wheels = []
    act = []
    wx = 0.165
    wy = 0.165
    # ---- 发射器（真实飞轮，55° 仰角；简单底盘也要有，否则无法投篮）----
    qw = math.cos(LAUNCH_PITCH / 2.0)
    qy = -math.sin(LAUNCH_PITCH / 2.0)   # 负号=抬头
    # 与 launcher_infeed_local() 假设一致：(ROBOT_L/2 - 0.10, 0, 0.22)
    out.append(f'      <body name="launcher_{key}" pos="{f(ROBOT_L / 2 - 0.10)} 0 {f(0.30)}" '
               f'quat="{f(qw)} 0 {f(qy)} 0">')
    out.append('        <inertial pos="0 0 0" mass="0.25" diaginertia="2e-3 3e-3 2e-3"/>')
    out.append('        <geom type="box" pos="0 0 -0.03" size="0.05 0.07 0.008" '
               'mass="0.2" friction="0.3" rgba="0.55 0.55 0.6 1" '
               'contype="0" conaffinity="0"/>')
    gap = 0.068
    fw_y = gap / 2 + FLYWHEEL_W / 2
    for i, sy in enumerate((-1, +1)):
        jn = f"launch_{key}{i}"
        out.append(f'        <body name="{jn}_b" pos="0 {f(sy * fw_y)} 0">')
        out.append(f'          <joint name="{jn}" type="hinge" axis="0 1 0" damping="0.001"/>')
        out.append(f'          <inertial pos="0 0 0" mass="{f(FLYWHEEL_MASS)}" '
                   f'diaginertia="2e-4 1e-4 2e-4"/>')
        out.append(f'          <geom name="{jn}_g" type="cylinder" size="{f(FLYWHEEL_R)} '
                   f'{f(FLYWHEEL_W/2)}" euler="1.5707963 0 0" friction="1.8" '
                   'rgba="0.9 0.25 0.2 1" contype="8" conaffinity="4"/>')
        out.append("        </body>")
    out.append("      </body>")

    # ---------------- 2 个舵机（hood / claw） ----------------
    # 2026-12-04：让 FTC 的 `Servo.setPosition()` 有东西可驱动。
    # 纯视觉件（contype=0）：不参与碰撞，不影响现有物理与计分。
    # 2026-12-04 实测：给舵机加**可动关节**会让 MuJoCo 报
    # "Nan/Inf or huge value in QACC" 并连锁毁掉整车物理（车完全不动）。
    # 简化底盘本来就是验证过最稳的组合，不应为视觉件引入新动力学。
    # 改为 **weld 固定的视觉件**：位置/朝向由 Servo.setPosition 换算的后
    # 角度在 XML 里定死不了，但可以只做「有这个东西」的视觉呈现 ——
    # 舵机状态在 Java 侧记录，不参与物理。
    for servo_key, pos_xyz, half in (
            ("hood", (ROBOT_L / 2 - 0.22, 0.0, 0.16), (0.030, 0.060, 0.004)),
            ("claw", (ROBOT_L / 2 - 0.04, 0.0, -0.06), (0.045, 0.012, 0.020))):
        out.append(f'      <body name="servo_{key}_{servo_key}" '
                   f'pos="{f(pos_xyz[0])} {f(pos_xyz[1])} {f(pos_xyz[2])}">')
        out.append('        <freejoint/>') if False else None
        out.append(f'        <geom type="box" pos="0 0 0" '
                   f'size="{f(half[0])} {f(half[1])} {f(half[2])}" '
                   'mass="0" rgba="0.35 0.75 0.45 1" '
                   'contype="0" conaffinity="0"/>')
        out.append("      </body>")

    for wi, (sx, sy) in enumerate(((+1, +1), (+1, -1), (-1, +1), (-1, -1))):
        wn = f"wheel_{key}{wi}"
        out.append(f'      <body name="{wn}" pos="{f(sx*wx)} {f(sy*wy)} {f(-wheel_hz)}">')
        out.append(f'        <joint name="{wn}_j" type="hinge" axis="0 1 0" damping="0.005"/>')
        out.append(f'        <inertial pos="0 0 0" mass="{f(WHEEL_MASS)}" '
                   'diaginertia="4e-4 2e-4 4e-4"/>')
        out.append(f'        <geom name="{wn}_drive" type="sphere" '
                   f'size="{f(wheel_r)}" '
                   # 轮子收在挡板里：碰地面/围墙/别的车，也碰球（球进不到车底）。
                   'friction="0.8 0.05 0.002" rgba="0.1 0.1 0.1 1" '
                   f'{mask}/>')
        sign = -1.0 if sy < 0 else 1.0
        for ri in range(8):
            th = 2 * math.pi * ri / 8
            px = (wheel_r - ROLLER_R) * math.cos(th)
            pz = (wheel_r - ROLLER_R) * math.sin(th)
            tx, tz = -math.sin(th), math.cos(th)
            c45, s45 = math.cos(math.pi / 4), math.sin(math.pi / 4)
            ux, uy, uz = c45 * tx, sign * s45, c45 * tz
            L = 0.010
            out.append(f'        <body name="{wn}_r{ri}" pos="{f(px)} 0 {f(pz)}">')
            out.append(f'          <joint name="{wn}_r{ri}_j" type="hinge" '
                       f'axis="{f(ux)} {f(uy)} {f(uz)}" damping="0" armature="0.0002"/>')
            out.append('          <inertial pos="0 0 0" mass="0.008" '
                       'diaginertia="1e-6 1e-6 1e-6"/>')
            out.append(f'          <geom name="{wn}_r{ri}_g" type="capsule" size="{f(ROLLER_R)}" '
                       f'fromto="{f(-L*ux)} {f(-L*uy)} {f(-L*uz)} {f(L*ux)} {f(L*uy)} {f(L*uz)}" '
                       'friction="0.4 0.05 0.002" rgba="0.35 0.35 0.35 1" '
                       'contype="0" conaffinity="0"/>')
            out.append("        </body>")
        out.append("      </body>")
        wheels.append(wn)
        act.append(f"{wn}_j")
    out.append("    </body>")
    return RobotBuild(xml="\n".join(out), body=name, wheel_joints=wheels,
                      wheel_actuators=act, mass=body_mass)
