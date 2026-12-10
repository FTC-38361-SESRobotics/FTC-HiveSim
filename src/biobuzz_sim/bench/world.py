"""单车机构台：零件装配 + 带堵转力矩的速度电机。不含比赛代偿。"""
from __future__ import annotations

import math

import mujoco

from biobuzz_sim.physics.robot_model import (
    MOTOR_DRIVE_RPM,
    MOTOR_DRIVE_STALL,
    MOTOR_INTAKE_RPM,
    MOTOR_LAUNCH_RPM,
    MOTOR_LAUNCH_STALL,
)
from biobuzz_sim.physics.robot_named import asset_xml, body_xml, ready


def _f(v: float) -> str:
    return f"{float(v):.6g}"


def build_model() -> mujoco.MjModel:
    if not ready():
        raise SystemExit(
            "缺少零件装配。先在 local/ 运行:\n"
            "  python tools/build_named_assembly.py"
        )
    drive_vel = MOTOR_DRIVE_RPM * 2 * math.pi / 60.0
    intake_vel = MOTOR_INTAKE_RPM * 2 * math.pi / 60.0
    launch_vel = MOTOR_LAUNCH_RPM * 2 * math.pi / 60.0
    drive_peak = MOTOR_DRIVE_STALL * 1.15
    robot = body_xml("A", "robot_A", 0.0, 0.0, (0.62, 0.64, 0.67, 1.0), _f)
    xml = "\n".join([
        '<mujoco model="mech_bench">',
        '  <compiler angle="radian" autolimits="true"/>',
        '  <option timestep="0.0041666667" integrator="implicitfast" '
        'cone="elliptic" impratio="10" gravity="0 0 -9.81"/>',
        '  <default><geom friction="0.6" solref="0.012 1" '
        'solimp="0.9 0.95 0.001"/></default>',
        '  <visual>',
        '    <global offwidth="1280" offheight="800"/>',
        '    <headlight ambient="0.45 0.45 0.45" diffuse="0.65 0.65 0.65"/>',
        "  </visual>",
        asset_xml(),
        "  <worldbody>",
        '    <light pos="0.6 -0.8 1.4" dir="-0.3 0.4 -1"/>',
        '    <geom name="floor" type="plane" size="2 2 0.1" pos="0 0 -0.02" '
        'friction="0.9" rgba="0.30 0.32 0.34 1" solref="0.012 1" '
        'contype="1" conaffinity="4"/>',
        robot,
        "  </worldbody>",
        "  <actuator>",
        *[
            f'    <velocity name="drv{i}" joint="wheel_A{i}_j" kv="22" '
            f'ctrlrange="{-drive_vel:.2f} {drive_vel:.2f}" '
            f'forcerange="{-drive_peak:.3f} {drive_peak:.3f}"/>'
            for i in range(4)
        ],
        f'    <velocity name="intake" joint="intake_A0" kv="4" '
        f'ctrlrange="{-intake_vel:.2f} {intake_vel:.2f}" forcerange="-0.8 0.8"/>',
        f'    <velocity name="intake2" joint="intake_A1" kv="4" '
        f'ctrlrange="{-intake_vel:.2f} {intake_vel:.2f}" forcerange="-0.8 0.8"/>',
        f'    <velocity name="launch" joint="launch_A0" kv="2" '
        f'ctrlrange="{-launch_vel:.1f} {launch_vel:.1f}" '
        f'forcerange="{-MOTOR_LAUNCH_STALL:.3f} {MOTOR_LAUNCH_STALL:.3f}"/>',
        "  </actuator>",
        "</mujoco>",
    ])
    return mujoco.MjModel.from_xml_string(xml)


MOTORS = (
    ("drv0", "左前驱动", MOTOR_DRIVE_RPM),
    ("drv1", "右前驱动", MOTOR_DRIVE_RPM),
    ("drv2", "左后驱动", MOTOR_DRIVE_RPM),
    ("drv3", "右后驱动", MOTOR_DRIVE_RPM),
    ("intake", "进料辊左", MOTOR_INTAKE_RPM),
    ("intake2", "进料辊右", MOTOR_INTAKE_RPM),
    ("launch", "飞轮", MOTOR_LAUNCH_RPM),
)
