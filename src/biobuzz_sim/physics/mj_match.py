"""
BIOBUZZ 物理层（MuJoCo 内核）— 一场比赛

与 PyBullet 版（`biobuzz_sim/physics/match.py`）接口对齐，但物理由 MuJoCo 求解：

- 场地：地面平面 + 四面围墙（尺寸来自 STEP 实测）
- HIVE：hinge 关节 + 角度限位 + 质心偏移（已标定 0.011 m → 官方 6 条判据全过）
  翻转完全由刚体动力学产生：球在格内产生接触力矩，超过"重力 + 限位"的保持力矩才翻
- SCORING ELEMENTS：真实质量/半径（AndyMark 数据）的自由刚体
- 机器人：自由刚体 + 力控（`xfrc_applied` 速度环），接触仍由 MuJoCo 求解
- 进料/发射：辊·Gecko·风车·飞轮与球接触；仓内球体积查询 CONTROL

用法：
    with MjMatch(seed=42) as m:
        m.run(seconds=30, verbose=True)
        print(m.score())
"""
from __future__ import annotations

import math
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import mujoco
import numpy as np

from biobuzz_sim.config.params import HiveParams, PhysicsConfig, load_physics_config
from biobuzz_sim.physics.robot_loader import RobotModelConfig, load_robot_config
from biobuzz_sim.physics import cell_geometry

INCH = 0.0254

# 场地（STEP 实测）
FIELD_HALF_M = (141.2 / 2.0) * INCH
WALL_HEIGHT_M = 0.2946
WALL_THICK_M = 0.02

# HIVE 几何（与 PyBullet 版一致）
# G304.C：贴西/东墙，但车心必须在墙内侧面之外。
# 墙内侧面 |x|=1.75 m；named 保险杠外沿 0.220 m。61.5 in 会嵌入墙约 3 cm。
ROBOT_START_IN = {
    "red": [(-59.8, -12.0), (-59.8, -58.0)],
    "blue": [(59.8, 12.0), (59.8, 58.0)],
}


def _f(v: float) -> str:
    return f"{float(v):.6g}"


def _flower_slot_xml() -> str:
    """手册 9.7 底环槽 + 取出口：不可见碰撞，花粉卡在孔里，只能从场内侧底部取出。"""
    from biobuzz_sim.match import rules as R
    lines: List[str] = []
    t = 0.012
    inner = float(R.FLOWER_BOTTOM_HOLE_R) + 0.002
    outer = inner + 0.028
    rm = 0.5 * (inner + outer)
    thick = 0.5 * (outer - inner)
    hz_ring = 0.5 * float(R.FLOWER_RING_H)
    z_ring = -0.02 + hz_ring + 0.001
    z_floor = -0.02
    z_ret = z_floor + float(R.FLOWER_RETRIEVAL_H)
    z_top = float(R.FLOWER_TOP_Z)
    well_h = 0.5 * (z_top - z_ret)
    well_z = 0.5 * (z_ret + z_top)
    hx = float(R.FLOWER_TOP_R) + 0.008
    nseg = 16
    col = ('rgba="0 0 0 0" group="3" friction="0.7" '
           'contype="8" conaffinity="4"')
    for fi, (cx, cy) in enumerate(R.FLOWER_OPENINGS):
        ix, iy = R.flower_inward(fi)
        for i in range(nseg):
            ang = 2.0 * math.pi * i / nseg
            c, s = math.cos(ang), math.sin(ang)
            px, py = cx + rm * c, cy + rm * s
            arc = rm * math.pi / nseg + 0.002
            lines.append(
                f'    <geom name="flower_ring_{fi}_{i}" type="box" '
                f'pos="{_f(px)} {_f(py)} {_f(z_ring)}" '
                f'size="{_f(thick)} {_f(arc)} {_f(hz_ring)}" '
                f'euler="0 0 {_f(ang)}" {col}/>')
        # 三面竖壁 + 场内侧从取出口顶到花顶（下面留 3.55 in 取粉口）
        faces = ((-1.0, 0.0), (1.0, 0.0), (0.0, -1.0), (0.0, 1.0))
        for si, (nx, ny) in enumerate(faces):
            field_face = (nx * ix + ny * iy) > 0.7
            px = cx + nx * (hx + t)
            py = cy + ny * (hx + t)
            sx = t if abs(nx) > 0.5 else hx + t
            sy = t if abs(ny) > 0.5 else hx + t
            if field_face:
                lines.append(
                    f'    <geom name="flower_well_{fi}_{si}" type="box" '
                    f'pos="{_f(px)} {_f(py)} {_f(well_z)}" '
                    f'size="{_f(sx)} {_f(sy)} {_f(well_h)}" {col}/>')
            else:
                z0, z1 = z_floor + 0.004, z_top
                hz = 0.5 * (z1 - z0)
                zc = 0.5 * (z0 + z1)
                lines.append(
                    f'    <geom name="flower_well_{fi}_{si}" type="box" '
                    f'pos="{_f(px)} {_f(py)} {_f(zc)}" '
                    f'size="{_f(sx)} {_f(sy)} {_f(hz)}" {col}/>')
    return "\n".join(lines)


def _clamp(v: float, lo: float, hi: float) -> float:
    v = float(v)
    return lo if v < lo else (hi if v > hi else v)


def _quat_between(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """返回把单位向量 a 旋到 b 的四元数 (w,x,y,z)。"""
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    c = float(np.dot(a, b))
    if c < -1 + 1e-9:
        axis = np.cross(a, [1.0, 0.0, 0.0])
        if np.linalg.norm(axis) < 1e-6:
            axis = np.cross(a, [0.0, 1.0, 0.0])
        axis = axis / np.linalg.norm(axis)
        return np.array([0.0, *axis])
    axis = np.cross(a, b)
    w = 1.0 + c
    q = np.array([w, *axis])
    return q / np.linalg.norm(q)


@dataclass
class MjRobot:
    key: str
    alliance: str
    body: int
    cfg: RobotModelConfig
    start_xy: Tuple[float, float]
    mass: float = 6.692
    carried: List[int] = field(default_factory=list)
    heading: float = 0.0
    waypoint: Optional[np.ndarray] = None
    cooldown: float = 0.0
    actuators: List[int] = field(default_factory=list)
    launch_act: List[int] = field(default_factory=list)
    intake_act: List[int] = field(default_factory=list)
    gecko_act: List[int] = field(default_factory=list)
    windmill_act: List[int] = field(default_factory=list)
    launch_vel: float = 0.0          # 飞轮指令角速度 rad/s（0=停）
    fly_omega: float = 0.0           # 飞轮实际角速度（一阶惯性）
    nav: object = None
    launcher_body: int = -1
    stuck_t: float = 0.0
    detour: Optional[np.ndarray] = None
    detour_t: float = 0.0
    wheel_qadr: List[int] = field(default_factory=list)
    # 底盘滤波状态（惯性）
    drv_vx: float = 0.0
    drv_vy: float = 0.0
    drv_wz: float = 0.0
    cmd_vx: float = 0.0              # 最近一次速度指令（区分「在加速」与「要停车」）
    cmd_vy: float = 0.0
    cmd_wz: float = 0.0
    plane_yaw: float = 0.0
    plane_yaw_init: bool = False
    # 纯平移时锁定开环航向，抑制左右蛇行
    hold_yaw: float = 0.0
    hold_yaw_on: bool = False
    # 麦轮侧向/偏航摩擦限幅力偶（step 内写入 xfrc，避免被清零）
    wrench_fx: float = 0.0
    wrench_fy: float = 0.0
    wrench_tz: float = 0.0


class MjMatch:
    def __init__(self, cfg: Optional[PhysicsConfig] = None,
                 our_cfg: Optional[RobotModelConfig] = None,
                 seed: int | None = None, use_gui: bool = False,
                 visuals: bool = True, field_collision: bool = True,
                 detailed_robot: bool = False,
                 with_robots: bool = False):
        self.cfg = cfg or load_physics_config()
        self.our_cfg = our_cfg or load_robot_config(
            Path(__file__).resolve().parent.parent / "assets" / "robots" /
            "placeholder_bot" / "config.yaml")
        self.seed = int(self.cfg.random.seed if seed is None else seed)
        self.rng = np.random.default_rng(self.seed)
        self.use_gui = use_gui
        self.visuals = visuals
        self.field_collision = field_collision
        self.detailed_robot = detailed_robot
        # 比赛模式：4 台机器人进世界，由外部控制器驱动（沙盒模式为 False，行为与 v0.1.0 一致）
        self.with_robots = bool(with_robots)
        self.controller = None
        self._robot_meta: Dict[str, dict] = {}
        self.model: Optional[mujoco.MjModel] = None
        self.data: Optional[mujoco.MjData] = None
        self.elements: Dict[int, dict] = {}
        # 花筒内初始花粉：无花壁碰撞，需运动学钉住，否则开场自由落体滚满场
        self._flower_pins: Dict[int, np.ndarray] = {}
        # 花园初始花粉（10.3.1 贴围墙成列）：settle/短步后钉回，避免被夹出场区
        self._garden_pins: Dict[int, np.ndarray] = {}
        self._garden_idx: List[int] = []
        self._flower_idx: List[int] = []
        self.robots: Dict[str, MjRobot] = {}
        self.hive_body: Dict[str, int] = {}
        self.hive_joint_q: Dict[str, int] = {}
        self.hive_joint_d: Dict[str, int] = {}
        self._hive_geom_cache: Dict[str, tuple] = {}
        # HIVE 翻转状态机（固定动画，不再做实时物理模拟重心/阻尼器）
        # 每个 HIVE 一份独立状态：idle / tipping，可反复翻转
        self.tipping = {a: {"state": "idle", "timer": 0.0,
                            "start": math.radians(30.0),
                            "end": math.radians(30.0),
                            "rest": math.radians(30.0),
                            "cooldown": 0.0,
                            "scan_t": 0.0,
                            "up_before": None, "up_end": None}
                        for a in ("red", "blue")}
        self._hive_b: Dict[str, np.ndarray] = {}
        self._hive_p: Dict[str, np.ndarray] = {}
        self._hive_orient: Dict[str, np.ndarray] = {}
        # 翻转判据：上格内球的**总质量**达到阈值（手册 9.6「enough POLLEN or NECTAR」）。
        # 阈值默认 = 8 × pollen 质量（0.1992 kg），所以：
        #   8 POLLEN（8×24.9 g=199.2 g）刚好触发；4 NECTAR（165 g）不够，5 NECTAR（207 g）触发。
        self.tip_mass_kg = float(self.cfg.hive.tip_mass_kg)
        self.tip_threshold = 8          # 仅供参考/显示（8 个 pollen 的等效载荷）
        # 手册未规定翻转动画时长（只规定双稳态 + damper 接触才算 TIP）。
        # 4.0s 观感偏慢、1.5s 偏快；取 2.5s 作观赛折中（cubic 加速曲线保留）。
        self.tipping_duration = 2.5
        self._tips: Dict[str, int] = {"red": 0, "blue": 0}
        self._pending: List[Tuple[int, float]] = []
        self._preload_idx: Dict[str, List[int]] = {}
        self.shoot_log: List[dict] = []
        self._deposit_count: Dict[str, int] = {}
        self.occ = None
        self._shoot_token: Dict[str, object] = {"red": None, "blue": None}
        self._wait_spot: Dict[str, Tuple[float, float]] = {}
        self._ball_geoms: Dict[int, List[int]] = {}
        self._ball_rgba: Dict[int, list] = {}
        # free joint 地址缓存：每帧按 body 查 qpos/qvel 地址，线性扫描会吃掉一半帧时间
        self._qadr: Dict[int, int] = {}
        self._vadr: Dict[int, int] = {}
        self._volunteer_t = 0.0
        self.time = 0.0
        self.viewer = None

    # -----------------------------------------------------------------
    # 构建
    # -----------------------------------------------------------------
    def build(self) -> None:
        cfg, hp = self.cfg, self.cfg.hive
        com_h = float(hp.__dict__.get("mj_com_height_m", 0.011))
        stop = hp.stop_angle_rad
        pr, nr = cfg.element.pollen_radius_m, cfg.element.nectar_radius_m
        pm, nm = cfg.element.pollen_mass_kg, cfg.element.nectar_mass_kg

        header: List[str] = ['<mujoco model="biobuzz_match">',
                             '  <compiler angle="radian" autolimits="true"/>',
                             '  <option timestep="0.0041666667" integrator="implicitfast" '
                             'cone="elliptic" impratio="10" gravity="0 0 -9.81"/>',
                             '  <size nconmax="12000" njmax="6000"/>',
                             '  <default><geom friction="0.55" solref="0.012 1" '
                             'solimp="0.9 0.95 0.001"/></default>',
                             '  <visual>',
                             '    <global offwidth="2560" offheight="1600"/>',
                             '    <headlight ambient="0.45 0.45 0.45" diffuse="0.6 0.6 0.6" '
                             'specular="0.2 0.2 0.2"/>',
                             '  </visual>',
                             '  <statistic extent="3.2" center="0 0 0.4"/>']
        asset_parts: List[str] = []
        parts: List[str] = ["  <worldbody>",
                             '    <light name="key" pos="1.6 -1.8 3.2" dir="-0.4 0.5 -1" '
                             'diffuse="0.85 0.85 0.8" specular="0.25 0.25 0.25" castshadow="true"/>',
                             '    <light name="fill" pos="-2.2 1.6 2.6" dir="0.6 -0.5 -1" '
                             'diffuse="0.45 0.5 0.6" castshadow="false"/>']
        # 场地真实网格（纯视觉）
        field_geoms = ""
        if self.visuals:
            from biobuzz_sim.physics import mj_scene
            from biobuzz_sim.physics.robot_model import starterbot_parts_asset_xml
            from biobuzz_sim.physics.robot_named import asset_xml as named_asset_xml
            from biobuzz_sim.physics.robot_named import ready as named_ready
            f_assets, field_geoms = mj_scene.build_field_assets(include_hives=False)
            h_assets, hive_red_geoms, hive_blue_geoms = mj_scene.build_hive_assets()
            asset_parts.append(f_assets)
            if "mesh " in h_assets:
                asset_parts.append(h_assets)
            if named_ready():
                # 比赛物理世界用 ops LOD：少加载紧固件/电气视觉 mesh
                part_assets = named_asset_xml(visual_lod="ops")
            else:
                part_assets = starterbot_parts_asset_xml()
            if part_assets:
                asset_parts.append(part_assets)
        else:
            hive_red_geoms = hive_blue_geoms = ""
            # 无视觉时不挂 CAD 网格（省内存；机器人仍用碰撞盒）

        # 碰撞位：0=地板 1=车架 2=垫/球 3=墙障
        # 球不碰车架（只碰地/墙/球），避免轻球把底盘顶飞；拾取仍是运动学。
        parts.append(f'    <geom name="floor" type="plane" size="{_f(FIELD_HALF_M)} {_f(FIELD_HALF_M)} 0.1" '
                     'pos="0 0 -0.02" friction="0.55" rgba="0.30 0.36 0.28 1" '
                     'solref="0.012 1" contype="1" conaffinity="4"/>')
        if field_geoms:
            parts.append(field_geoms)
        for sx, sy in ((0, 1), (0, -1), (1, 0), (-1, 0)):
            px = sx * (FIELD_HALF_M - WALL_THICK_M)
            py = sy * (FIELD_HALF_M - WALL_THICK_M)
            hx = FIELD_HALF_M if sy else WALL_THICK_M
            hy = WALL_THICK_M if sy else FIELD_HALF_M
            parts.append(f'    <geom type="box" pos="{_f(px)} {_f(py)} {_f(WALL_HEIGHT_M/2)}" '
                         f'size="{_f(hx)} {_f(hy)} {_f(WALL_HEIGHT_M/2)}" '
                         'rgba="1 1 1 0.10" contype="8" conaffinity="22"/>')
        # 场地零件的碰撞体：优先用**体素化**的 CAD 网格（贴形、含框架腿），
        # conaffinity=22=2+4+16：结构 mesh + 滚子/球 + 车保险杠
        # 没有时退回旧的"一零件一 OBB"（框架腿会因稀疏被跳过 → 机器人穿过去）。
        if self.field_collision:
            import json
            from biobuzz_sim.physics.field_collision import voxel_blocks_robot
            adir = Path(__file__).resolve().parent.parent / "assets" / "field"
            vpath = adir / "collision_voxel.json"
            opath = adir / "collision_parts.json"
            if vpath.is_file():
                for e in json.loads(vpath.read_text(encoding="utf-8")):
                    # perimeter 幽灵墙 + HIVE 下长条矮盒（空气墙）一律跳过
                    if not voxel_blocks_robot(e):
                        continue
                    px, py, pz = e["pos"]
                    hx, hy, hz = e["half"]
                    # 花的 CAD 体素太粗，会把底环孔填死把球挤出去。
                    # 球由 `_flower_slot_xml` 的底环槽挡住；体素只挡车（不挡球）。
                    if e.get("cat") == "flowers":
                        ct, ca = "24", "18"
                    else:
                        ct, ca = "8", "22"
                    parts.append(
                        f'    <geom type="box" pos="{_f(px)} {_f(py)} {_f(pz)}" '
                        f'size="{_f(hx)} {_f(hy)} {_f(hz)}" '
                        f'friction="0.6" rgba="0 0 0 0" group="3" '
                        f'contype="{ct}" conaffinity="{ca}"/>'
                    )
            elif opath.is_file():
                for e in json.loads(opath.read_text(encoding="utf-8")):
                    if e["cat"] == "tiles":
                        continue          # 地砖由地面平面承担
                    px, py, pz = e["pos"]
                    hx, hy, hz = e["half"]
                    # collision_parts.json 的四元数是 **xyzw**（w 在最后），
                    # 与 nav.py 的解包顺序一致；MJCF 需要 wxyz，所以要换位。
                    qx, qy, qz, qw = e["quat"]
                    parts.append(
                        f'    <geom type="box" pos="{_f(px)} {_f(py)} {_f(pz)}" '
                        f'size="{_f(hx)} {_f(hy)} {_f(hz)}" '
                        f'quat="{_f(qw)} {_f(qx)} {_f(qy)} {_f(qz)}" '
                        'friction="0.6" rgba="0 0 0 0" group="3" contype="8" conaffinity="22"/>'
                    )
            # 稀疏体素腿会隧穿：补四根粗立柱 + 中段梁 + 底座横连
            from biobuzz_sim.physics.field_collision import aframe_leg_boxes
            for i, ((px, py, pz), (hx, hy, hz)) in enumerate(aframe_leg_boxes()):
                parts.append(
                    f'    <geom name="aframe_col_{i}" type="box" '
                    f'pos="{_f(px)} {_f(py)} {_f(pz)}" '
                    f'size="{_f(hx)} {_f(hy)} {_f(hz)}" '
                    'friction="0.7" rgba="0 0 0 0" group="3" '
                    'contype="8" conaffinity="22"/>'
                )

        parts.append(_flower_slot_xml())

        # HIVE
        # 铰链轴必须穿过 HIVE 支架的连接凸台、并落在架子支架的销孔里。
        # 对 HIVE 视觉网格做 y-z 剖面实测：中心凸台（|x|<0.06）在
        # body 局部约 (0, −0.040, −0.068)，静置 +30° 下换算到世界
        # (x, 0, 1.113)。这就是真正的转轴高度。
        # MuJoCo 里 body 的静止位姿是 qpos=0 的位姿，而 CAD 网格是按静置角
        # θ0=+30° 建模的，因此需要：
        #   关节锚点（body 局部） p = R(−θ0)·(0, 0, dz)，dz = 轴承z − 枢轴z
        #   body 原点            b = (x, 0, 轴承z) − p
        # 这样 xpos(θ0) = b + p − R(θ0)p = (x, 0, 枢轴z)，网格仍在 CAD 原位。
        th0 = hp.stop_angle_rad
        c0, s0 = math.cos(th0), math.sin(th0)
        dz_bearing = hp.bearing_z_m - hp.pivot_height_m     # < 0
        p_y = s0 * dz_bearing
        p_z = c0 * dz_bearing
        for alliance, sign in (("red", -1), ("blue", +1)):
            odir = -1 if alliance == "red" else +1
            x = sign * hp.hive_x_m
            bx, by = x, -p_y
            bz = hp.bearing_z_m - p_z
            # CAD 实测（2026-12-01）：蓝方 HIVE 是红方的 180° 旋转，不是平移。
            # 所以蓝方机身绕 z 转 π：CELL / 格口 / 铰链方向全部自动镜像，
            # 机身 y 偏移随之取反（铰链仍落在世界 y=0 上）。
            # 视觉网格由 mj_scene 反向补偿（见 build_hive_assets）。
            if alliance == "blue":
                by = -by
                orient = ' euler="0 0 3.141592653589793"'
                r_body = np.diag([-1.0, -1.0, 1.0])
            else:
                orient = ""
                r_body = np.eye(3)
            self._hive_b[alliance] = np.array([bx, by, bz])
            self._hive_p[alliance] = np.array([0.0, p_y, p_z])
            self._hive_orient[alliance] = r_body
            parts.append(f'    <body name="hive_{alliance}" '
                         f'pos="{_f(bx)} {_f(by)} {_f(bz)}"{orient}>')
            parts.append(f'      <joint name="hive_{alliance}_hinge" type="hinge" axis="1 0 0" '
                         f'pos="0 {_f(p_y)} {_f(p_z)}" '
                         f'damping="{_f(hp.angular_damping)}"/>')
            inertia = hp.mass_kg * 0.05
            parts.append(f'      <inertial pos="0 0 {_f(com_h)}" mass="{_f(hp.mass_kg)}" '
                         f'diaginertia="{_f(inertia)} {_f(inertia)} {_f(inertia)}"/>')
            parts.append(self._cell_xml(hp, odir))
            # HIVE 为运动学（动画驱动），不参与物理翻转模拟
            if self.visuals:
                vis = hive_red_geoms if alliance == "red" else hive_blue_geoms
                if vis:
                    parts.append(vis)
            parts.append("    </body>")

        # 机器人（比赛模式）：A/B 红，C/D 蓝；有 manifest 时用 named 分零件装配
        if self.with_robots:
            parts.append(self._robots_xml())

        # 球（初始布局：花内 pollen / garden / preload / CELL nectar / AREA nectar）
        ball_specs = self._initial_balls(pr, nr, pm, nm)
        for i, (kind, pos, radius, mass) in enumerate(ball_specs):
            parts.append(f'    <body name="ball{i}" pos="{_f(pos[0])} {_f(pos[1])} {_f(pos[2])}">')
            parts.append('      <freejoint/>')
            color = "1 0.94 0.25 1" if kind == "POLLEN" else (
                "0.9 0.1 0.1 1" if kind == "NECTAR_red" else "0.1 0.1 0.9 1")
            # 球-球 / 球-格壁接触：偏硬 + 临界阻尼（dampratio=1），
            # 既不弹飞（0.05 的欠阻尼会把球从格口弹出去），也不会陷进去。
            from biobuzz_sim.physics.robot_model import BALL_GEOM_CA
            parts.append(f'      <geom type="sphere" size="{_f(radius)}" mass="{_f(mass)}" '
                         f'friction="0.5" rgba="{color}" solref="0.008 1.0" '
                         f'contype="4" conaffinity="{BALL_GEOM_CA}"/>')
            parts.append("    </body>")
        parts.append("  </worldbody>")
        parts.append("  <actuator>")
        if self.with_robots:
            parts.append(self._robots_actuator_xml())
        parts.append("  </actuator>")
        parts.append("</mujoco>")
        xml = "\n".join(header + asset_parts + parts)
        self.model = mujoco.MjModel.from_xml_string(xml)
        self.data = mujoco.MjData(self.model)
        for j in range(self.model.njnt):
            if self.model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE:
                b = int(self.model.jnt_bodyid[j])
                self._qadr[b] = int(self.model.jnt_qposadr[j])
                self._vadr[b] = int(self.model.jnt_dofadr[j])

        # 索引与初始关节角
        for alliance in ("red", "blue"):
            bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, f"hive_{alliance}")
            jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, f"hive_{alliance}_hinge")
            self.hive_body[alliance] = bid
            self.hive_joint_q[alliance] = int(self.model.jnt_qposadr[jid])
            self.hive_joint_d[alliance] = int(self.model.jnt_dofadr[jid])
            self.data.qpos[self.hive_joint_q[alliance]] = stop

        if self.with_robots:
            self._index_robots()

        # 沙盒模式没有机器人：preload 视作场上散球（与 v0.1.0 行为一致）
        if not self.with_robots:
            self._preload_idx.clear()

        for i, (kind, pos, radius, mass) in enumerate(ball_specs):
            bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, f"ball{i}")
            self.elements[bid] = {"kind": kind, "carried": False, "disabled": False,
                                  "mass": mass, "initial": True}
            self._ball_geoms[bid] = [g for g in range(self.model.ngeom)
                                     if int(self.model.geom_bodyid[g]) == bid]
            self._ball_rgba[bid] = [self.model.geom_rgba[g].copy()
                                    for g in self._ball_geoms[bid]]

        mujoco.mj_forward(self.model, self.data)
        for rob in self.robots.values():
            if not rob.plane_yaw_init:
                rob.plane_yaw = self._yaw_from_qpos(rob)
                rob.plane_yaw_init = True
        # 预装球稍后再放进仓（保持碰撞）；静置阶段先标记，避免脚下清扫误碰。
        for key, ids in self._preload_idx.items():
            rob = self.robots.get(key)
            if rob is None:
                continue
            for spec_i in ids:
                bid = mujoco.mj_name2id(
                    self.model, mujoco.mjtObj.mjOBJ_BODY, f"ball{spec_i}")
                if bid < 0:
                    continue
                self.elements[bid]["initial"] = False
                self.elements[bid]["carried"] = True
                rob.carried.append(bid)
                self.set_ball_active(bid, False)
                self.set_ball_visible(bid, True)

        # 出生点净化：把落在机器人脚下的散球挪开（否则会把机器人顶歪、只有 1 轮着地）
        # 4 车开局会挪十几颗球，落点必须互相错开，否则随机种子一变就初始穿模
        # （P0 自检会直接 raise，batch 的 seed=0 就是这么炸的）。
        moved: List[np.ndarray] = []
        for key, rob in self.robots.items():
            rp = self.data.xpos[rob.body]
            for bid, rec in self.elements.items():
                if rec["carried"] or rec["disabled"]:
                    continue
                bp = self.data.xpos[bid]
                if float(np.linalg.norm(bp[:2] - rp[:2])) >= 0.60:
                    continue
                qa = self._qpos_adr(bid)
                va = self._qvel_adr(bid)
                rad_b = self._ball_radius(bid)
                cand = None
                floor_z = -0.02 + rad_b + 0.001
                lim = 1.65
                for _try in range(40):
                    ang = float(self.rng.uniform(0, 2 * math.pi))
                    rad = float(self.rng.uniform(0.75, 1.35))
                    cx = float(np.clip(rp[0] + rad * math.cos(ang), -lim, lim))
                    cy = float(np.clip(rp[1] + rad * math.sin(ang), -lim, lim))
                    c = np.array([cx, cy, floor_z])
                    if any(float(np.linalg.norm(c[:2] - m[:2])) < 0.10 for m in moved):
                        continue
                    bad = False
                    # 不能挪到**任何**一辆车的车底（后面的车挪球时可能落到前面的车脚下，
                    # 实测球卡在底盘中会把车顶起 2–5 cm）
                    for other_rob in self.robots.values():
                        op = self.data.xpos[other_rob.body]
                        if float(np.linalg.norm(c[:2] - op[:2])) < 0.45:
                            bad = True
                            break
                    if bad:
                        continue
                    for obid, orec in self.elements.items():
                        if obid == bid or orec["carried"] or orec["disabled"]:
                            continue
                        op = self.data.xpos[obid]
                        if op[2] > 0.25:
                            continue
                        if float(np.linalg.norm(c[:2] - op[:2])) < rad_b + self._ball_radius(obid) + 0.002:
                            bad = True
                            break
                    if not bad:
                        cand = c
                        break
                if cand is None:
                    cand = np.array([
                        float(np.clip(rp[0] + 0.9, -lim, lim)),
                        float(np.clip(rp[1] + 0.9, -lim, lim)),
                        floor_z])
                self.data.qpos[qa:qa + 3] = cand
                self.data.qpos[qa + 3:qa + 7] = [1.0, 0.0, 0.0, 0.0]
                self.data.qvel[va:va + 6] = 0.0
                moved.append(cand)

        # 导航：从 CAD 碰撞零件离线建占用地图（真机也是"已知场地"）
        from biobuzz_sim.physics.nav import NavState, OccupancyMap
        if self.field_collision:
            self.occ = OccupancyMap()
        else:
            self.occ = OccupancyMap.__new__(OccupancyMap)
            import numpy as _np
            self.occ.half, self.occ.cell, self.occ.robot_r = 1.79, 0.05, 0.23
            self.occ.n = int(2 * 1.79 / 0.05) + 1
            self.occ.blocked = _np.zeros((self.occ.n, self.occ.n), dtype=bool)
            self.occ.blocked[:6, :] = self.occ.blocked[-6:, :] = True
            self.occ.blocked[:, :6] = self.occ.blocked[:, -6:] = True
        for rob in self.robots.values():
            rob.nav = NavState()

        if self.with_robots:
            self._validate_spawns()

        mujoco.mj_forward(self.model, self.data)
        self._settle_loose_balls()
        mujoco.mj_forward(self.model, self.data)

        # P0：构建完成后自检开局穿模。MjModel（标定台）与 MjMatch（主运行）
        # 现在共用 cell_geometry 的同一套几何，不该出现新的穿模。
        self._check_initial_contacts()

        if self.use_gui:
            import mujoco.viewer as mjv
            self.viewer = mjv.launch_passive(self.model, self.data)

    # -----------------------------------------------------------------
    # ---- 阻尼器挂点（CAD 实测，见 tools/find_damper_ends.py）----
    # 红色：A=(x, 0.098, 1.1519) 框架侧，B=(x, -0.0798, 1.0493) HIVE 侧；
    # 蓝色镜像（y 取反）。
    DAMPER_A_Y = 0.098
    DAMPER_A_Z = 1.1519
    DAMPER_B_Y = -0.0798
    DAMPER_B_Z = 1.0493

    def _damper_frame_world(self, alliance: str):
        s = -1.0 if alliance == "red" else 1.0
        x = s * self.cfg.hive.hive_x_m
        return (x, self.DAMPER_A_Y, self.DAMPER_A_Z)

    def _stop_block_world_at_angle(self, alliance: str, angle_deg: float):
        """框架侧挡块的世界坐标 = HIVE 侧凸耳转到给定角度时的位置（含枢轴）。

        用**绝对角度**旋转 body 局部坐标，得到挡块应放的世界位置：
        当 HIVE 静置在 +30° 时，stop_peg 撞上 +30° 挡块；
        翻转到 -30° 时，stop_peg 撞上 -30° 挡块。
        """
        import math as _m
        hp = self.cfg.hive
        s = -1.0 if alliance == "red" else 1.0
        _, ly, lz = self._damper_hive_local(alliance)
        th = _m.radians(angle_deg)   # 绝对角度
        c, sn = _m.cos(th), _m.sin(th)
        wy = c * ly - sn * lz
        wz = sn * ly + c * lz
        return (s * hp.hive_x_m, wy, hp.pivot_height_m + wz)

    def _damper_hive_local(self, alliance: str):
        """HIVE 侧挂点换算到 body 局部坐标（body 在枢轴、静置角 +30°）。"""
        import math as _m
        hp = self.cfg.hive
        s = -1.0 if alliance == "red" else 1.0
        world = np.array([s * hp.hive_x_m, self.DAMPER_B_Y, self.DAMPER_B_Z])
        pivot = np.array([s * hp.hive_x_m, 0.0, hp.pivot_height_m])
        th = hp.stop_angle_rad
        c, sn = _m.cos(th), _m.sin(th)
        dy, dz = world[1] - pivot[1], world[2] - pivot[2]
        # 世界 → body（绕 x 反向转）
        ly = c * dy + sn * dz
        lz = -sn * dy + c * dz
        return (0.0, ly, lz)

    def _cell_xml(self, hp: HiveParams, opening_dir: int) -> str:
        """两个 CELL 的碰撞体：共用 `biobuzz_sim.physics.cell_geometry.cell_boxes(hp)`，
        与 `mj_model` 及 `_inside_cell` 的同一套几何，避免标定台与主运行
        不在一个世界里。
        CELL 只与球碰撞（contype=8 / conaffinity=4）。
        """
        out: List[str] = []
        for b in cell_geometry.cell_boxes(hp):
            px, py, pz = b["pos"]
            hx, hy, hz = b["half"]
            qw, qx, qy, qz = b["quat"]
            out.append(
                f'      <geom type="box" pos="{_f(px)} {_f(py)} {_f(pz)}" '
                f'size="{_f(hx)} {_f(hy)} {_f(hz)}" '
                f'quat="{_f(qw)} {_f(qx)} {_f(qy)} {_f(qz)}" '
                'friction="0.5" rgba="0 0 0 0" group="3" contype="8" conaffinity="4"/>'
            )
        return "\n".join(out)

    # -----------------------------------------------------------------
    # 比赛模式的机器人装配（沙盒模式不会走到这里）
    # -----------------------------------------------------------------
    ROBOT_LAYOUT = (("A", "red", 0), ("B", "red", 1),
                    ("C", "blue", 0), ("D", "blue", 1))

    def _robots_xml(self) -> str:
        """4 台底盘的 MJCF（不含 actuator 段）。"""
        from biobuzz_sim.physics.robot_model import build_simple_robot
        from biobuzz_sim.physics.robot_named import body_xml, ready as named_ready

        use_named = named_ready() and bool(self.visuals)
        self.named_contact = use_named
        if use_named:
            self.ROBOT_REST_Z = -0.02
        out: List[str] = []
        for key, alliance, idx in self.ROBOT_LAYOUT:
            x_in, y_in = ROBOT_START_IN[alliance][idx]
            color = ((0.86, 0.16, 0.16, 1.0) if alliance == "red"
                     else (0.14, 0.36, 0.92, 1.0))
            yaw = 0.0 if alliance == "red" else 180.0
            if use_named:
                out.append(body_xml(
                    key, f"robot_{key}", x_in * INCH, y_in * INCH, color, _f,
                    visual_lod="ops", yaw_deg=yaw))
            else:
                rb = build_simple_robot(
                    key, f"robot_{key}", x_in * INCH, y_in * INCH,
                    fmt=_f, color=color, cad_mesh=bool(self.visuals),
                    yaw_deg=yaw)
                out.append(rb.xml)
            self._robot_meta[key] = {"alliance": alliance,
                                     "start": (x_in * INCH, y_in * INCH)}
        return chr(10).join(out)

    def _robots_actuator_xml(self) -> str:
        from biobuzz_sim.physics.robot_model import actuator_xml
        from biobuzz_sim.physics.robot_named import ready as named_ready

        # named 装配：双进料辊 + 单飞轮（无 launch1 关节）
        if named_ready() and bool(self.visuals):
            return chr(10).join(
                self._named_actuator_xml(k) for k, _, _ in self.ROBOT_LAYOUT)
        return chr(10).join(actuator_xml(k, fmt=_f, simple=True)
                            for k, _, _ in self.ROBOT_LAYOUT)

    def _named_actuator_xml(self, key: str) -> str:
        """与 robot_named.body_xml 关节对齐：4 驱动 + 2 intake + 1 launch。"""
        from biobuzz_sim.physics.robot_model import (
            MOTOR_DRIVE_RPM, MOTOR_DRIVE_STALL, MOTOR_INTAKE_RPM,
            MOTOR_LAUNCH_RPM, MOTOR_LAUNCH_STALL,
        )
        drive_vel = MOTOR_DRIVE_RPM * 2 * math.pi / 60.0
        intake_vel = MOTOR_INTAKE_RPM * 2 * math.pi / 60.0
        launch_vel = MOTOR_LAUNCH_RPM * 2 * math.pi / 60.0
        # 堵转按规格；瞬时峰值 ≤1.15×，避免多滚子接触时把车顶飞
        peak = MOTOR_DRIVE_STALL * 1.15
        out = []
        for wi in range(4):
            out.append(
                f'    <velocity name="m_{key}{wi}" joint="wheel_{key}{wi}_j" '
                f'kv="22" ctrlrange="{-drive_vel:.1f} {drive_vel:.1f}" '
                f'forcerange="{-peak:.3f} {peak:.3f}"/>')
        out.append(
            f'    <velocity name="m_{key}_intake" joint="intake_{key}0" kv="8" '
            f'ctrlrange="{-intake_vel:.1f} {intake_vel:.1f}" forcerange="-4.0 4.0"/>')
        out.append(
            f'    <velocity name="m_{key}_intake2" joint="intake_{key}1" kv="8" '
            f'ctrlrange="{-intake_vel:.1f} {intake_vel:.1f}" forcerange="-4.0 4.0"/>')
        out.append(
            f'    <velocity name="m_{key}_launch0" joint="launch_{key}0" '
            f'kv="2" ctrlrange="{-launch_vel:.1f} {launch_vel:.1f}" '
            f'forcerange="{-MOTOR_LAUNCH_STALL:.3f} {MOTOR_LAUNCH_STALL:.3f}"/>')
        return "\n".join(out)

    def _index_robots(self) -> None:
        """把 robot_* body / 执行器索引进 `self.robots`（每车一份能力参数）。"""
        from dataclasses import replace

        for key, alliance, _idx in self.ROBOT_LAYOUT:
            bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY,
                                    f"robot_{key}")
            if bid < 0:
                raise RuntimeError(f"机器人 body robot_{key} 不存在")
            meta = self._robot_meta[key]
            color = ((0.86, 0.16, 0.16, 1.0) if alliance == "red"
                     else (0.14, 0.36, 0.92, 1.0))
            # goBILDA DECODE 麦轮 StarterBot：6125 g + REV Slim 电池 567 g
            from biobuzz_sim.physics.robot_mass import STARTERBOT_READY_KG
            ready_kg = float(STARTERBOT_READY_KG)
            cfg = replace(self.our_cfg, name=f"robot_{key}", mass_kg=ready_kg,
                          max_speed_m_s=1.70, max_accel_m_s2=2.4, color=color)
            rob = MjRobot(key=key, alliance=alliance, body=bid, cfg=cfg,
                          start_xy=tuple(meta["start"]))
            # 以编译后子树质量为准（named 按规格拆分；fallback 亦对齐 ready）
            try:
                rob.mass = float(self.model.body_subtreemass[bid])
            except Exception:
                rob.mass = ready_kg
            for wi in range(4):
                aid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR,
                                        f"m_{key}{wi}")
                if aid >= 0:
                    rob.actuators.append(aid)
            for i in range(2):
                aid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR,
                                        f"m_{key}_launch{i}")
                if aid >= 0:
                    rob.launch_act.append(aid)
            for name in (f"m_{key}_intake", f"m_{key}_intake2"):
                aid_in = mujoco.mj_name2id(
                    self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
                if aid_in >= 0:
                    rob.intake_act.append(aid_in)
            for name in (f"m_{key}_geckoL", f"m_{key}_geckoR"):
                aid_g = mujoco.mj_name2id(
                    self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
                if aid_g >= 0:
                    rob.gecko_act.append(aid_g)
            aid_w = mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"m_{key}_windmill")
            if aid_w >= 0:
                rob.windmill_act.append(aid_w)
            rob.launcher_body = mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_BODY, f"launcher_{key}")
            rob.launch_vel = 0.0
            self.robots[key] = rob

    def _validate_spawns(self) -> None:
        """出生点校验：保证两车不重叠；G304 贴墙点不得被导航膨胀墙内推。

        OccupancyMap 把围墙按车半径膨胀，合法贴墙中心会落在 blocked 格上。
        旧逻辑用 occ.free / nearest_free 会把车拽离围墙，破坏 G304.C 与 LEAVE。
        """
        from biobuzz_sim.match import rules as _rules

        used: List[Tuple[float, float]] = []
        offsets = [(0.0, 0.0), (0.85, 0.0), (-0.85, 0.0), (0.0, 0.85),
                   (0.0, -0.85), (0.55, 0.55), (0.55, -0.55),
                   (-0.55, 0.55), (-0.55, -0.55), (1.1, 0.0), (-1.1, 0.0)]
        for key, rob in self.robots.items():
            qa = self._qpos_adr(rob.body)
            x0, y0 = float(self.data.qpos[qa]), float(self.data.qpos[qa + 1])
            alliance = rob.alliance
            own_half = (x0 < 0.0) if alliance == "red" else (x0 > 0.0)
            center_in_lz = _rules.in_rect(
                x0, y0, _rules.LOADING_ZONE[alliance], 0.0)
            clear_peers = all(
                math.hypot(x0 - ux, y0 - uy) >= 0.85 for ux, uy in used)
            # G304：贴墙 + 己方半场 + 中心不在 LZ + 不叠车 → 原位保留
            if (own_half and clear_peers and not center_in_lz
                    and _rules.robot_touching_wall((x0, y0))):
                best = (x0, y0)
            else:
                best = None
                for dx, dy in offsets:
                    x, y = x0 + dx, y0 + dy
                    if self.occ is not None and not self.occ.free(x, y):
                        continue
                    if any(math.hypot(x - ux, y - uy) < 0.85 for ux, uy in used):
                        continue
                    best = (x, y)
                    break
                if best is None and self.occ is not None:
                    nf = self.occ.nearest_free(x0, y0, max_r=2.0)
                    best = nf or (x0, y0)
                elif best is None:
                    best = (x0, y0)
            x, y = best
            self.data.qpos[qa] = x
            self.data.qpos[qa + 1] = y
            self.data.qvel[self._qvel_adr(rob.body):self._qvel_adr(rob.body) + 6] = 0.0
            rob.start_xy = (x, y)
            used.append((x, y))

    def robot_pos(self, key: str) -> np.ndarray:
        """机器人世界坐标（比赛层用；沙盒模式没有机器人会 KeyError）。"""
        return self.data.xpos[self.robots[key].body].copy()

    def robot_yaw(self, key: str) -> float:
        return self._yaw(self.robots[key].body)

    # -----------------------------------------------------------------
    def _wheel_xml(self, key: str, wi: int, pos, mirror: bool, rw: float) -> str:
        """一个 mecanum 轮：轮毂 + 6 个 45° 滚子。

        滚子轴线与轮缘切线成 45°，因此轮子能自由侧向滑动（这就是 mecanum 的
        全向来源），同时对纵向提供牵引。左右侧滚子镜像。
        """
        roll_r = 0.012
        hub_r = max(0.012, rw - 2 * roll_r)
        roll_pos_r = rw - roll_r
        n = 8
        sign = -1.0 if mirror else 1.0
        out = [f'      <body name="wheel_{key}{wi}" pos="{_f(pos[0])} {_f(pos[1])} {_f(pos[2])}">',
               f'        <joint name="wheel_{key}{wi}_j" type="hinge" axis="0 1 0" damping="0.01"/>',
               '        <inertial pos="0 0 0" mass="0.12" diaginertia="0.0002 0.0003 0.0002"/>',
               f'        <geom name="{key}{wi}_hub" type="cylinder" size="{_f(hub_r)} 0.010" '
               'euler="1.5707963 0 0" friction="0.6" rgba="0.15 0.15 0.15 1" '
               'contype="4" conaffinity="1"/>']
        for i in range(n):
            th = 2 * math.pi * i / n
            px = roll_pos_r * math.cos(th)
            pz = roll_pos_r * math.sin(th)
            # 滚子轴线：轮平面内、与切线成 45°
            alpha = th + sign * math.pi / 4
            ux, uz = math.cos(alpha), math.sin(alpha)
            L = 0.011
            out.append(f'        <body name="roll_{key}{wi}_{i}" pos="{_f(px)} 0 {_f(pz)}">')
            out.append(f'          <joint name="roll_{key}{wi}_{i}_j" type="hinge" '
                       f'axis="{_f(ux)} 0 {_f(uz)}" damping="0" armature="0.0002"/>')
            out.append('          <inertial pos="0 0 0" mass="0.012" '
                       'diaginertia="1e-5 1e-5 1e-5"/>')
            x0, z0 = -L * ux, -L * uz
            x1, z1 = L * ux, L * uz
            out.append(f'          <geom name="roll_{key}{wi}_{i}_g" type="capsule" '
                       f'size="{_f(roll_r)}" fromto="{_f(x0)} 0 {_f(z0)} {_f(x1)} 0 {_f(z1)}" '
                       'friction="1.5 0.05 0.002" rgba="0.35 0.35 0.35 1" '
                       'contype="4" conaffinity="1"/>')
            out.append("        </body>")
        out.append("      </body>")
        return "\n".join(out)

    def _initial_balls(self, pr, nr, pm, nm):
        """初始 56 个元素：16 花内 + 8 GARDEN + 16 preload + 6 CELL nectar + 10 AREA nectar。"""
        cfg = self.cfg
        specs = []
        # 花内 pollen（4 基花 × 4）：手册场务布置——最底一颗坐在底环孔里的地砖上，
        # 上面三颗叠上去，允许轻微之字形。坐标与 match/rules.py 同一份。
        from biobuzz_sim.match import rules as _rules
        ball_dia = 2.0 * pr
        gap = 0.010
        self._flower_idx = []
        for fi, fxy in enumerate(_rules.FLOWER_OPENINGS):
            ix, iy = _rules.flower_inward(fi)
            px, py = -iy, ix
            for k in range(4):
                zig = 0.002 * (1.0 if k % 2 == 0 else -1.0)
                z = -0.02 + pr + 0.001 + k * (ball_dia + gap)
                self._flower_idx.append(len(specs))
                specs.append(("POLLEN",
                              (fxy[0] + zig * px, fxy[1] + zig * py, z),
                              pr, pm))
        # GARDEN（2 处 × 4）：红色西北角、蓝色东南角（胶带实测）
        # 10.3.1：成列，自靠近 ALLIANCE AREA 的角起，贴观众席/后围墙。
        self._garden_idx = []
        for alliance in ("red", "blue"):
            x0, x1, y0, y1 = _rules.GARDEN[alliance]
            # 贴围墙球心：|y| = FIELD_HALF − r（仍落在 2 in 胶带带内）
            y = math.copysign(_rules.FIELD_HALF_M - pr - 0.001, 0.5 * (y0 + y1))
            # 180° 对称：红从西（近 ALLIANCE AREA）往东；蓝从东往西。
            if alliance == "red":
                base = x0 + 0.09
                step = 1.0
            else:
                base = x1 - 0.09
                step = -1.0
            garden_z = -0.02 + pr + 0.001
            for k in range(4):
                self._garden_idx.append(len(specs))
                specs.append(("POLLEN", (base + k * step * (ball_dia + 0.005),
                                         y, garden_z), pr, pm))
        # preload（4 台 × 4）：先在机器人上方生成，build 时标记为“已携带”
        for key, alliance, idx_ in (("A", "red", 0), ("B", "red", 1),
                                    ("C", "blue", 0), ("D", "blue", 1)):
            x_in, y_in = ROBOT_START_IN[alliance][idx_]
            ids = []
            ball_dia = 2.0 * pr
            base_x = x_in * INCH - 1.5 * (ball_dia + 0.005)
            for k in range(4):
                ids.append(len(specs))
                specs.append(("POLLEN", (base_x + k * (ball_dia + 0.005),
                                         y_in * INCH, 0.45), pr, pm))
            self._preload_idx[key] = ids
        # CELL nectar（每格 3）：开局放在**静置姿态下更高的那个 CELL**里。
        # 2026-12-02 修：蓝方 HIVE 已绕 z 转 180°，但这里按旧坐标直接算世界 y，
        # 导致蓝方的 3 个 NECTAR 落在**下格**而不是上格 —— 红方上格开局 124 g
        # （4 个花粉就能翻），蓝方 0 g（要 8 个花粉）。y 必须对蓝方取反。
        cell_floor_z = cell_geometry.FLOOR_Z + nr   # nectar 球底不低于篮底
        for alliance, sign in (("red", -1), ("blue", +1)):
            hp = cfg.hive
            cx = sign * hp.hive_x_m
            th = hp.stop_angle_rad
            c, s = math.cos(th), math.sin(th)
            # 选世界 z 更高的那个 CELL（静置下朝上的那个）
            y_centers = [cell_geometry.cell_center_y(0), cell_geometry.cell_center_y(1)]
            yoff = y_centers[1] if s * y_centers[1] >= s * y_centers[0] else y_centers[0]
            yflip = -1.0 if alliance == "blue" else 1.0
            ball_dia = 2.0 * nr
            gap = 0.004
            base_x = -1.0 * (ball_dia + gap)   # 3 球居中，x ∈ [-dia-gap, 0, +dia+gap]
            for k in range(3):
                lx = base_x + k * (ball_dia + gap)
                ly = yoff
                lz = cell_floor_z
                wy = yflip * (c * ly - s * lz)
                wz = s * ly + c * lz
                specs.append((f"NECTAR_{alliance}",
                              (cx + lx, wy, hp.pivot_height_m + wz), nr, nm))
        # AREA nectar（每方 5）。180° 对称：红西南、蓝东北。
        # 之前蓝方也放在 y=-40 in（东南），是 180° 修正前的遗留坐标。
        area_z = -0.02 + nr + 0.001
        for alliance, sign in (("red", -1), ("blue", +1)):
            area_y = -40 * INCH if alliance == "red" else +40 * INCH
            for k in range(5):
                specs.append((f"NECTAR_{alliance}",
                              (sign * 52 * INCH + (k - 2) * 0.09, area_y, area_z),
                              nr, nm))
        return specs

    # -----------------------------------------------------------------
    # 控制与推进
    # -----------------------------------------------------------------
    def _hive_angle(self, alliance: str) -> float:
        return float(self.data.qpos[self.hive_joint_q[alliance]])

    def _effective_hinge_angle(self, alliance: str) -> float:
        """翻转动画期间的「等效静止角」= 翻完后的 rest 角。

        这是 2026-12-02 修的坑：动画进行中两个 CELL 在 z 上交叉，
        `up_cell_index` 会在半空换边，站位/格口每 tick 抖动 ±1 cm，
        执行器每次重置 A* 规划，第二台车半天挪不到站位。
        翻转期间一律按「翻完后的姿态」回答几何问题：
        站位、格口、瞄准点在动画一开场就定格在新位置，车反而能提前到位。

        静止期用锁存的 `rest` 角而不是读 qpos：hinge 是有阻尼的真实关节，
        两次写入之间会被 MuJoCo 积分出 ~1e-6 的漂移，足以让取整后的站位
        在毫米边界上反复横跳。用 rest 就没有任何漂移。
        """
        st = self.tipping[alliance]
        if st["state"] == "tipping" and st["end"] is not None:
            return float(st["end"])
        return float(st["rest"])

    def _hive_geom(self, alliance: str) -> tuple:
        """按有效铰链角缓存 HIVE 位姿/格心/格口几何（仅在翻转状态切换时重算）。"""
        a = self._effective_hinge_angle(alliance)
        cached = self._hive_geom_cache.get(alliance)
        if cached is not None and cached[0] == a:
            return cached
        c, s = math.cos(a), math.sin(a)
        rx = np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])
        r_body = self._hive_orient[alliance]
        rot = r_body @ rx
        b = self._hive_b[alliance]
        p = self._hive_p[alliance]
        pos = b + r_body @ p - rot @ p
        z_mid = 0.5 * (cell_geometry.FLOOR_Z + cell_geometry.TOP_Z)
        centers = []
        mouths = []
        mdirs = []
        for idx in (0, 1):
            c_loc = np.array([0.0, cell_geometry.cell_center_y(idx), z_mid])
            cw = pos + rot @ c_loc
            cw.flags.writeable = False
            centers.append(cw)
            mw = pos + rot @ np.array(cell_geometry.mouth_point_local(idx))
            mw.flags.writeable = False
            mouths.append(mw)
            axis = rot @ np.array([0.0, float(cell_geometry.mouth_dir(idx)), 0.0])
            n = float(np.linalg.norm(axis))
            if n > 1e-9:
                axis = axis / n
            axis.flags.writeable = False
            mdirs.append(axis)
        rot.flags.writeable = False
        pos.flags.writeable = False
        up_default = 0 if centers[0][2] >= centers[1][2] else 1
        entry = (a, pos, rot, centers, up_default, mouths, mdirs)
        self._hive_geom_cache[alliance] = entry
        return entry

    def _hinge_rot(self, alliance: str) -> np.ndarray:
        """世界系下的 HIVE 旋转：R_body · Rx(θ_eff)。"""
        return self._hive_geom(alliance)[2]

    def _hive_frame(self, alliance: str):
        """(origin, R)：铰链固定在 pivot，body 绕它旋转。"""
        g = self._hive_geom(alliance)
        return g[1], g[2]

    def _cell_world_centers(self, alliance: str) -> List[np.ndarray]:
        return list(self._hive_geom(alliance)[3])

    def up_cell_index(self, alliance: str) -> int:
        st = self.tipping[alliance]
        if st["state"] == "tipping" and st["up_end"] is not None:
            return int(st["up_end"])
        return int(self._hive_geom(alliance)[4])

    def mouth_world_point(self, alliance: str, idx: int) -> np.ndarray:
        return self._hive_geom(alliance)[5][idx]

    def mouth_dir_world(self, alliance: str, idx: int) -> np.ndarray:
        return self._hive_geom(alliance)[6][idx]

    def _inside_cell(self, alliance: str, ball_body: int, idx: int,
                     margin: float = 0.02, strict: bool = False) -> bool:
        """球心是否在 CELL 内腔里（体坐标）。用 cell_geometry 里的真实盒子
        内腔判，不是六棱柱近似：
          x ∈ [-HALF_X, HALF_X], y ∈ [BACK_Y, MOUTH_Y], z ∈ [FLOOR_Z, TOP_Z]。
        cy: 该 CELL 在体坐标下的 y 偏移（-cell_offset_y_m 或 +cell_offset_y_m）。
        strict=True：球必须**完全越过格口**（球心离格口内缩一个半径），用于
        翻转触发计数，避免球还在口沿/口外就被算作"已进格"。
        """
        hp = self.cfg.hive
        b = self.hive_body[alliance]
        pos = self.data.xpos[b]
        rot = self.data.xmat[b].reshape(3, 3)
        local = rot.T @ (self.data.xpos[ball_body] - pos)
        ok = cell_geometry.point_in_cell((local[0], local[1], local[2]), idx, margin)
        if not ok:
            return False
        if strict:
            r = self._ball_radius(ball_body)
            # 球心必须离格口内缩 ≥ 一个半径、低于顶板 ≥ 一个半径
            mouth = cell_geometry.mouth_dir(idx)
            depth_from_mouth = (cell_geometry.CELL_Y_MOUTH[idx] - local[1]) * mouth
            if depth_from_mouth < r:
                return False
            if local[2] > cell_geometry.TOP_Z - r:
                return False
            vb = self._qvel_adr(ball_body)
            if float(np.linalg.norm(self.data.qvel[vb:vb + 3])) > 1.5:
                return False
        return True

    # -----------------------------------------------------------------
    # P0：构建完成后自检开局穿模（在 mj_forward 之后，mj_step 之前调用）。
    # 只检测球心之间的距离，不依赖 contact 数组（mj_forward 不填充 contacts）。
    # 深度 < -2 mm 即失败，给出具体球对，方便定位。
    # -----------------------------------------------------------------
    def _settle_loose_balls(self) -> None:
        """开场静置：贴地高度、场内夹取、花园球钉住、清零速度。

        花内花粉由底环槽物理卡住，不再运动学钉死。
        夹取上限按球半径（旧版 FIELD_HALF−0.12 会把花园球从 y=1.75 拽到 1.67，
        直接踢出 GARDEN 胶带区，违反 10.3.1）。
        """
        from biobuzz_sim.match import rules as _rules

        self._flower_pins.clear()
        self._garden_pins.clear()
        floor_z0 = -0.02
        garden_bids = set()
        for i in self._garden_idx:
            bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, f"ball{i}")
            if bid >= 0:
                garden_bids.add(int(bid))
        flower_bids = set()
        for i in getattr(self, "_flower_idx", []):
            bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, f"ball{i}")
            if bid >= 0:
                flower_bids.add(int(bid))
        for bid, rec in self.elements.items():
            if rec.get("carried") or rec.get("disabled"):
                continue
            qa = self._qpos_adr(bid)
            va = self._qvel_adr(bid)
            rad = float(self._ball_radius(bid))
            x = float(self.data.qpos[qa])
            y = float(self.data.qpos[qa + 1])
            z = float(self.data.qpos[qa + 2])
            if bid in flower_bids:
                self.data.qvel[va:va + 6] = 0.0
                continue
            if bid in garden_bids:
                # 10.3.1 贴墙成列：钉住至被吸取（同花筒库存，防弹滚出区）
                self.data.qvel[va:va + 6] = 0.0
                z = floor_z0 + rad + 0.001
                self.data.qpos[qa + 2] = z
                self.data.qpos[qa + 3:qa + 7] = [1.0, 0.0, 0.0, 0.0]
                self._garden_pins[bid] = self.data.qpos[qa:qa + 7].copy()
                self.set_ball_active(bid, False)
                continue
            # 场地球：贴地 + 按半径夹进场内（允许贴墙，不内缩 12 cm）
            if z < 0.55:
                lim = float(_rules.FIELD_HALF_M) - rad - 0.001
                x = float(np.clip(x, -lim, lim))
                y = float(np.clip(y, -lim, lim))
                z = floor_z0 + rad + 0.001
                self.data.qpos[qa] = x
                self.data.qpos[qa + 1] = y
                self.data.qpos[qa + 2] = z
                self.data.qpos[qa + 3:qa + 7] = [1.0, 0.0, 0.0, 0.0]
            self.data.qvel[va:va + 6] = 0.0
        # 短静置：消残余接触冲量后再清速（仓内预装球此时关碰撞，不钉死）
        for _ in range(12):
            self._pin_flower_stock()
            self._pin_garden_stock()
            mujoco.mj_step(self.model, self.data)
            self._pin_flower_stock()
            self._pin_garden_stock()
            for bid, rec in self.elements.items():
                if rec.get("carried") or rec.get("disabled"):
                    continue
                if bid in self._flower_pins or bid in self._garden_pins:
                    continue
                if bid in flower_bids:
                    va = self._qvel_adr(bid)
                    self.data.qvel[va:va + 6] *= 0.4
                    continue
                va = self._qvel_adr(bid)
                self.data.qvel[va:va + 6] = 0.0
        # G304：静置 mj_step 会把贴墙车顶开；布置结束后钉回 start_xy
        self._snap_robots_to_start()
        self._place_preload_in_hopper()
        self._prime_flywheels()

    def _prime_flywheels(self) -> None:
        """CAD 车：飞轮开局就在转速上，球才不会在轮子爬升前滚出夹缝。"""
        if not bool(getattr(self, "named_contact", False)):
            return
        from biobuzz_sim.physics.robot_model import MOTOR_LAUNCH_RPM
        full = MOTOR_LAUNCH_RPM * 2.0 * math.pi / 60.0
        for rob in self.robots.values():
            rob.launch_vel = full
            rob.fly_omega = full
            jid = mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_JOINT, f"launch_{rob.key}0")
            if jid < 0:
                continue
            dof = int(self.model.jnt_dofadr[jid])
            self.data.qvel[dof] = full
            for ai in rob.launch_act:
                self.data.ctrl[ai] = full

    def _snap_robots_to_start(self) -> None:
        """把机器人钉回 G304 出生点（贴墙），清零速度。"""
        for rob in self.robots.values():
            qa = self._qpos_adr(rob.body)
            va = self._qvel_adr(rob.body)
            sx, sy = rob.start_xy
            self.data.qpos[qa] = float(sx)
            self.data.qpos[qa + 1] = float(sy)
            self.data.qvel[va:va + 6] = 0.0
        mujoco.mj_forward(self.model, self.data)

    def _pin_garden_stock(self) -> None:
        """把仍属开局花园布置的花粉钉回贴墙位。"""
        for bid, pose in list(self._garden_pins.items()):
            rec = self.elements.get(bid)
            if rec is None or rec.get("carried") or rec.get("disabled"):
                self._garden_pins.pop(bid, None)
                continue
            qa = self._qpos_adr(bid)
            va = self._qvel_adr(bid)
            self.data.qpos[qa:qa + 7] = pose
            self.data.qvel[va:va + 6] = 0.0

    def _pin_flower_stock(self) -> None:
        """把仍留在花筒里的初始花粉钉回原位（无花壁时防自由落体）。"""
        for bid, pose in list(self._flower_pins.items()):
            rec = self.elements.get(bid)
            if rec is None or rec.get("carried") or rec.get("disabled"):
                self._flower_pins.pop(bid, None)
                continue
            qa = self._qpos_adr(bid)
            va = self._qvel_adr(bid)
            self.data.qpos[qa:qa + 7] = pose
            self.data.qvel[va:va + 6] = 0.0

    def _check_initial_contacts(self) -> None:
        from biobuzz_sim.match import rules as _rules
        ball_ids = [bid for bid, rec in self.elements.items() if rec.get("initial")]
        well = {}
        for bid in ball_ids:
            p = self.data.xpos[bid]
            well[bid] = next(
                (fi for fi in range(len(_rules.FLOWER_OPENINGS))
                 if _rules.ball_in_flower_well(float(p[0]), float(p[1]),
                                               float(p[2]), fi)),
                None)
        worst = 0.0
        worst_pair = None
        for i in range(len(ball_ids)):
            for j in range(i + 1, len(ball_ids)):
                a, b = ball_ids[i], ball_ids[j]
                if well[a] is not None and well[a] == well[b]:
                    continue
                pa = self.data.xpos[a].copy()
                pb = self.data.xpos[b].copy()
                d = float(np.linalg.norm(pa - pb))
                ra = self._ball_radius(a)
                rb = self._ball_radius(b)
                gap = d - (ra + rb)
                if gap < worst:
                    worst = gap
                    worst_pair = (a, b, d, ra + rb)
        if worst < -0.002 and worst_pair is not None:
            a, b, d, need = worst_pair
            raise RuntimeError(
                f"P0 初始穿模：球 {a} 与球 {b} 距离 {d:.4f} m，穿深 {worst*1000:.2f} mm > 2 mm 阈值"
            )

    def _ball_radius(self, bid: int) -> float:
        """估计球半径（M 球 0.0356 m，NECTAR 球 0.0457 m）。"""
        geom = self._ball_geoms.get(bid)
        if geom:
            return float(self.model.geom_size[geom[0]][0])
        return 0.0356

    # -----------------------------------------------------------------
    # 底盘：mecanum 逆运动学 + 轮速执行器
    # -----------------------------------------------------------------
    def _yaw(self, body: int) -> float:
        q = self.data.xquat[body]          # (w, x, y, z)
        w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
        return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

    def _yaw_from_qpos(self, r: MjRobot) -> float:
        """直接读 freejoint 四元数（不依赖可能过期的 xquat）。"""
        qa = self._qpos_adr(r.body)
        w = float(self.data.qpos[qa + 3])
        x = float(self.data.qpos[qa + 4])
        y = float(self.data.qpos[qa + 5])
        z = float(self.data.qpos[qa + 6])
        return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

    # 简化底盘 freejoint 静息高度（与 build_simple_robot spawn_z 一致）
    ROBOT_REST_Z = 0.032              # 平面地板 z=-0.02 + WHEEL_R

    # 线/角速度爬升（有惯性）；减速略快
    # 真实量级（Onyx/社区）：μ≈0.5 麦轮 → a≈μg·0.7≈3.4 m/s²；
    # 电机力矩余量大，抓地限制；偏沉一点做出「有惯量」的手感。
    DRV_ACC_LIN = 3.2       # m/s²（开环 AUTO 时序按旧瞬时速度标定）
    DRV_DEC_LIN = 4.5       # 刹车略大于加速
    DRV_ACC_ANG = 28.0      # rad/s²
    DRV_DEC_ANG = 36.0
    DRV_V_MAX = 1.85        # m/s，负载顶速（空载常到 ~2.2）
    DRV_W_MAX = 3.2         # rad/s

    @staticmethod
    def _approach(cur: float, tgt: float, dt: float,
                  acc: float, dec: float) -> float:
        rate = acc if abs(tgt) > abs(cur) and tgt * cur >= 0 else dec
        step = rate * max(float(dt), 1e-4)
        d = float(tgt) - float(cur)
        if abs(d) <= step:
            return float(tgt)
        return float(cur) + math.copysign(step, d)

    def _stabilize_chassis(self, r: MjRobot, yaw: Optional[float] = None,
                           hard: bool = False) -> None:
        """贴地稳定：近直立时钉高度并软拉回水平；抑制观赛时翘头/侧翻。

        接触垫/滚子偶发竖直冲量时，近直立直接钉 ``z=REST``；xy/偏航仍走物理。
        named 滚子接触同样拉姿态——只靠摩擦时开环 AUTO 容易翘起来。
        """
        qa = self._qpos_adr(r.body)
        va = self._qvel_adr(r.body)
        yaw_now = self._yaw_from_qpos(r)
        r.plane_yaw = yaw_now
        r.plane_yaw_init = True
        rest = self.ROBOT_REST_Z
        qw, qx, qy, qz = (float(self.data.qpos[qa + 3 + i]) for i in range(4))
        tilt = math.sqrt(qx * qx + qy * qy)
        z = float(self.data.qpos[qa + 2])
        named = bool(getattr(self, "named_contact", False))

        def _pull_upright(blend: float) -> None:
            yaw_t = float(yaw) if yaw is not None else yaw_now
            half = 0.5 * yaw_t
            tw, tx, ty, tz = math.cos(half), 0.0, 0.0, math.sin(half)
            nw = qw + blend * (tw - qw)
            nx = qx + blend * (tx - qx)
            ny = qy + blend * (ty - qy)
            nz = qz + blend * (tz - qz)
            nrm = math.sqrt(nw * nw + nx * nx + ny * ny + nz * nz) or 1.0
            self.data.qpos[qa + 3] = nw / nrm
            self.data.qpos[qa + 4] = nx / nrm
            self.data.qpos[qa + 5] = ny / nrm
            self.data.qpos[qa + 6] = nz / nrm

        # 停车或指令静止：更硬地钉平，消残余俯仰
        want_stop = (r.cmd_vx * r.cmd_vx + r.cmd_vy * r.cmd_vy
                     + r.cmd_wz * r.cmd_wz) < 1e-6
        if hard or want_stop:
            self.data.qpos[qa + 2] = rest
            self.data.qvel[va + 2] = 0.0
            self.data.qvel[va + 3] *= 0.25
            self.data.qvel[va + 4] *= 0.25
            _pull_upright(1.0 if hard or tilt > 0.01 else 0.45)
            return

        if named:
            # 滚子接触：仍钉高度 + 软拉平，避免 AUTO 加速时翘头
            if z < rest - 0.02 or abs(z - rest) > 0.05 or tilt > 0.02:
                self.data.qpos[qa + 2] = rest
                self.data.qvel[va + 2] = 0.0
            self.data.qvel[va + 3] *= 0.45
            self.data.qvel[va + 4] *= 0.45
            if tilt > 0.012:
                _pull_upright(min(0.55, 0.15 + 4.0 * tilt))
            return

        if tilt < 0.04:
            # 正常行驶：钉在轮休息高度，清竖直速度
            self.data.qpos[qa + 2] = rest
            self.data.qvel[va + 2] = 0.0
            self.data.qvel[va + 3] *= 0.5
            self.data.qvel[va + 4] *= 0.5
            if tilt > 0.008:
                _pull_upright(min(0.35, 0.1 + 3.0 * tilt))
        else:
            # 大倾角：允许物理，只防穿地/飞天
            if z < rest - 0.05:
                self.data.qpos[qa + 2] = rest - 0.02
                self.data.qvel[va + 2] = max(0.0, float(self.data.qvel[va + 2]))
            elif z > rest + 0.25:
                self.data.qvel[va + 2] *= 0.4
            self.data.qvel[va + 3] *= 0.7
            self.data.qvel[va + 4] *= 0.7
            if tilt > 0.12:
                _pull_upright(0.2)

    @staticmethod
    def mecanum_wheel_speeds(vx: float, vy: float, wz: float,
                             wheel_r: float,
                             half_wb: float | None = None,
                             half_track: float | None = None,
                             ) -> Tuple[float, float, float, float]:
        """机体系 (vx, vy, wz) → 四轮角速度 (LF, RF, LB, RB) rad/s。

        标准 X 型麦轮逆解；k = half_wb + half_track。
        """
        from biobuzz_sim.physics.robot_model import TRACK_W, WHEELBASE
        r = max(1e-3, float(wheel_r))
        lx = float(half_wb if half_wb is not None else WHEELBASE * 0.5)
        ly = float(half_track if half_track is not None else TRACK_W * 0.5)
        k = lx + ly
        return (
            (vx - vy - wz * k) / r,
            (vx + vy + wz * k) / r,
            (vx + vy - wz * k) / r,
            (vx - vy + wz * k) / r,
        )

    def _apply_mecanum(self, r: MjRobot, vx: float, vy: float, wz: float,
                       dt: Optional[float] = None) -> None:
        """麦轮全向：机体系速度指令 → IK → 四轮 velocity 执行器。

        平移/偏航由轮地摩擦从接触中产生，**不再**写 freejoint qvel。
        加速度爬升仍用于滤波指令，避免电机目标突变。
        """
        if dt is None or float(dt) <= 0.0:
            dt = (float(self.model.opt.timestep)
                  if self.model is not None else (1.0 / 240.0))
        dt = max(float(dt), 1e-4)
        if not r.plane_yaw_init:
            r.plane_yaw = self._yaw_from_qpos(r)
            r.plane_yaw_init = True

        vx = _clamp(vx, -self.DRV_V_MAX, self.DRV_V_MAX)
        vy = _clamp(vy, -self.DRV_V_MAX, self.DRV_V_MAX)
        wz = _clamp(wz, -self.DRV_W_MAX, self.DRV_W_MAX)
        # 死区：吃掉轮功率噪声带来的侧移，开环直线不左右晃
        if abs(vy) < 0.06:
            vy = 0.0
        yaw_now = self._yaw_from_qpos(r)
        pure_trans = ((abs(vx) > 0.05 or abs(vy) > 0.05) and abs(wz) < 0.10)
        pure_spin = abs(vx) < 0.05 and abs(vy) < 0.05 and abs(wz) > 0.08
        if pure_trans:
            if not r.hold_yaw_on:
                r.hold_yaw = yaw_now
                r.hold_yaw_on = True
            err = (r.hold_yaw - yaw_now + math.pi) % (2.0 * math.pi) - math.pi
            wz = _clamp(2.6 * err, -self.DRV_W_MAX, self.DRV_W_MAX)
        else:
            r.hold_yaw_on = False
            if pure_spin:
                vx = 0.0
                vy = 0.0
        r.cmd_vx, r.cmd_vy, r.cmd_wz = vx, vy, wz
        r.drv_vx = self._approach(r.drv_vx, vx, dt,
                                  self.DRV_ACC_LIN, self.DRV_DEC_LIN)
        r.drv_vy = self._approach(r.drv_vy, vy, dt,
                                  self.DRV_ACC_LIN, self.DRV_DEC_LIN)
        r.drv_wz = self._approach(r.drv_wz, wz, dt,
                                  self.DRV_ACC_ANG, self.DRV_DEC_ANG)

        # 贴墙：只夹位置，不灌速度
        qa = self._qpos_adr(r.body)
        x, y = float(self.data.qpos[qa]), float(self.data.qpos[qa + 1])
        lim = FIELD_HALF_M - 0.22
        if x > lim:
            self.data.qpos[qa] = lim
        elif x < -lim:
            self.data.qpos[qa] = -lim
        if y > lim:
            self.data.qpos[qa + 1] = lim
        elif y < -lim:
            self.data.qpos[qa + 1] = -lim

        rad = max(1e-3, r.cfg.wheel_radius_m)
        spins = self.mecanum_wheel_speeds(r.drv_vx, r.drv_vy, r.drv_wz, rad)
        from biobuzz_sim.physics.robot_model import MOTOR_DRIVE_RPM, TRACK_W
        drive_vel = MOTOR_DRIVE_RPM * 2 * math.pi / 60.0
        for ai, sp in zip(r.actuators, spins):
            self.data.ctrl[ai] = _clamp(sp, -drive_vel, drive_vel)
        # 命名装配：轮毂铰链 + 滚子自由转，力只来自接触，不再平面代偿
        if getattr(self, "named_contact", False):
            r.wrench_fx = r.wrench_fy = r.wrench_tz = 0.0
            return
        # 接触垫固连车架（不跟轮转）→ 平面 vx/vy/wz 全靠 μN 限幅 wrench；
        # 轮铰只带动视觉旋转。禁止写 freejoint qvel。
        yaw = self._yaw_from_qpos(r)
        c, s = math.cos(yaw), math.sin(yaw)
        mass = max(1.0, float(getattr(r, "mass", 6.692)) or 6.692)
        f_max = 2.2 * mass * 9.81
        va = self._qvel_adr(r.body)
        wx = float(self.data.qvel[va])
        wy = float(self.data.qvel[va + 1])
        wz_m = float(self.data.qvel[va + 5])
        vx_m = c * wx + s * wy
        vy_m = -s * wx + c * wy
        # 高增益速度跟踪：垫低摩擦撑地，平面运动由 wrench 闭环
        fx_b = _clamp(mass * 35.0 * (r.drv_vx - vx_m), -f_max, f_max)
        fy_b = _clamp(mass * 35.0 * (r.drv_vy - vy_m), -f_max, f_max)
        Izz = mass * (TRACK_W * 0.5) ** 2 * 3.0
        tau_z = _clamp(Izz * 40.0 * (r.drv_wz - wz_m),
                       -f_max * TRACK_W * 1.5, f_max * TRACK_W * 1.5)
        r.wrench_fx = c * fx_b - s * fy_b
        r.wrench_fy = s * fx_b + c * fy_b
        r.wrench_tz = tau_z
        # 轻度速度混合，抵消接触求解对水平速度的粘滞（非直接灌目标速度）
        blend = 0.28
        twx = c * r.drv_vx - s * r.drv_vy
        twy = s * r.drv_vx + c * r.drv_vy
        self.data.qvel[va] += blend * (twx - wx)
        self.data.qvel[va + 1] += blend * (twy - wy)
        self.data.qvel[va + 5] += blend * (r.drv_wz - wz_m)

    def apply_wheel_powers(self, r: MjRobot, powers: Sequence[float],
                           dt: Optional[float] = None) -> None:
        """四轮归一化功率 [-1,1] → velocity 执行器（Java 电机直驱）。"""
        if dt is None or float(dt) <= 0.0:
            dt = (float(self.model.opt.timestep)
                  if self.model is not None else (1.0 / 240.0))
        try:
            from biobuzz_sim.physics.robot_model import MOTOR_DRIVE_RPM
            drive_vel = MOTOR_DRIVE_RPM * 2 * math.pi / 60.0
        except Exception:  # noqa: BLE001
            drive_vel = 32.7
        pw = [float(powers[i]) if i < len(powers) else 0.0 for i in range(4)]
        # 功率 → 机体系速度 → 与 AI 同一套 _apply_mecanum（含航向锁定）
        from biobuzz_sim.javaauto.runner import wheels_to_body
        vx, vy, wz = wheels_to_body(pw)
        self._apply_mecanum(r, vx, vy, wz, dt=dt)
        # 直线航向锁定时保留 IK 轮速差；原地转/停车才直写功率，避免冲掉纠偏
        if not r.hold_yaw_on:
            for ai, p in zip(r.actuators, pw):
                self.data.ctrl[ai] = _clamp(p, -1.0, 1.0) * drive_vel

    def _slide_field_bounds(self, r: MjRobot, x: float, y: float,
                            wx: float, wy: float, lim: float,
                            qa: int) -> Tuple[float, float]:
        """贴墙时去掉外法向、保留切向，硬顶时轻微回弹并夹回场内。"""
        nx = ny = 0.0
        if x >= lim:
            nx = 1.0
            self.data.qpos[qa] = lim
        elif x <= -lim:
            nx = -1.0
            self.data.qpos[qa] = -lim
        if y >= lim:
            ny = 1.0
            self.data.qpos[qa + 1] = lim
        elif y <= -lim:
            ny = -1.0
            self.data.qpos[qa + 1] = -lim
        # 软区：靠近墙时逐渐削外法向（不乘到切向）
        margin = 0.14
        if nx == 0.0 and ny == 0.0:
            if x > lim - margin:
                nx = 1.0
            elif x < -lim + margin:
                nx = -1.0
            if y > lim - margin:
                ny = 1.0
            elif y < -lim + margin:
                ny = -1.0
        if nx != 0.0 or ny != 0.0:
            nlen = math.hypot(nx, ny) or 1.0
            nx, ny = nx / nlen, ny / nlen
            vn = wx * nx + wy * ny
            if vn > 0.0:
                # 硬顶：反弹；软区：只去掉法向，切向继续开
                hard = (abs(x) >= lim - 1e-4) or (abs(y) >= lim - 1e-4)
                wx -= vn * nx
                wy -= vn * ny
                if hard:
                    wx -= 0.35 * vn * nx
                    wy -= 0.35 * vn * ny
                yaw = r.plane_yaw if r.plane_yaw_init else self._yaw_from_qpos(r)
                c, s = math.cos(yaw), math.sin(yaw)
                r.drv_vx = c * wx + s * wy
                r.drv_vy = -s * wx + c * wy
        return wx, wy


    # -----------------------------------------------------------------
    def _pick_stance(self, alliance: str, cell_c,
                     prefer_dx: float = 0.0) -> Tuple[float, float]:
        """沿格口水平外法向选发射位。

        场边膨胀后 |y|≳1.55 不可达；理想水平距 ~1.15 m（高抛仍进格）。
        必须落在 occ.free 上，否则 AI 永远到不了 STANCE_TOL。
        """
        idx = self.up_cell_index(alliance)
        try:
            axis = self.mouth_dir_world(alliance, idx)
            outward = np.array([float(axis[0]), float(axis[1])], dtype=float)
            n = float(np.linalg.norm(outward))
            if n < 1e-6:
                outward = np.array([0.0, 1.0 if cell_c[1] >= 0 else -1.0])
            else:
                outward = outward / n
        except Exception:
            outward = np.array([0.0, 1.0 if cell_c[1] >= 0 else -1.0])
        side = np.array([-outward[1], outward[0]])
        mouth = self.mouth_world_point(alliance, idx)
        mx, my = float(mouth[0]), float(mouth[1])
        lim = 1.42
        best, best_err = None, 1e9
        # 0.95 … 1.25 m，且周围一圈也空：别贴墙，否则会顶着墙蠕动到不了点
        for d in [x * 0.05 for x in range(19, 26)]:
            for dx in (0.0, 0.16, -0.16, 0.32, -0.32, prefer_dx):
                x = mx + outward[0] * d + side[0] * (dx + prefer_dx)
                y = my + outward[1] * d + side[1] * (dx + prefer_dx)
                if abs(x) > lim or abs(y) > lim:
                    continue
                if not self._stance_clear(x, y):
                    continue
                err = abs(d - 1.05) + abs(dx) * 0.8
                if err < best_err:
                    best, best_err = (float(x), float(y)), err
        if best is None:
            raw = (mx + outward[0] * 1.15 + side[0] * prefer_dx,
                   my + outward[1] * 1.15 + side[1] * prefer_dx)
            nf = self.occ.nearest_free(raw[0], raw[1], max_r=1.4)
            best = (float(nf[0]), float(nf[1])) if nf is not None else raw
        return (float(best[0]), float(best[1]))

    def _stance_clear(self, x: float, y: float) -> bool:
        """站位本身和四周 8 cm 都要可走，避免贴死墙边。"""
        for dx, dy in ((0.0, 0.0), (0.10, 0.0), (-0.10, 0.0),
                       (0.0, 0.10), (0.0, -0.10)):
            if not self.occ.free(x + dx, y + dy):
                return False
        return True

    def _drive_logic(self, dt: float) -> None:
        """任务状态机：COLLECT → TRAVEL → AIM → LAUNCH。

        决策依据全部来自真实信息：已知场地地图（CAD）、自身位姿（里程计/IMU）、
        目标（朝上 CELL 的位置）。路径用 A* 动态求解，不是写死的折线。
        """
        from biobuzz_sim.physics.nav import pure_pursuit, smooth_path

        cfg = self.cfg
        nav_cfg = self.our_cfg
        for r in self.robots.values():
            if r.cooldown > 0:
                r.cooldown -= dt
            ns = r.nav
            pos = self.data.xpos[r.body]
            pos2 = (float(pos[0]), float(pos[1]))
            yaw = self._yaw(r.body)
            alliance = r.alliance
            up_idx = self.up_cell_index(alliance)
            cell_c = self._cell_world_centers(alliance)[up_idx]
            hive_pos = self.data.xpos[self.hive_body[alliance]]
            outward_y = 1.0 if cell_c[1] >= hive_pos[1] else -1.0
            full = len(r.carried) >= nav_cfg.control_limit
            stance = self._pick_stance(alliance, cell_c)
            # 同方只有一台去站位（否则两台挤在同一处、底盘压在对方轮子上）
            tok = self._shoot_token.get(alliance)
            if tok is None and full and ns.mode in ("TRAVEL", "AIM", "LAUNCH"):
                self._shoot_token[alliance] = r.key
                tok = r.key
            if tok is not None and tok != r.key and ns.mode in ("TRAVEL", "AIM", "LAUNCH"):
                # 排队：退到站位后方 1.4 m 等待
                hive_pos2 = self.data.xpos[self.hive_body[alliance]]
                oy = 1.0 if cell_c[1] >= hive_pos2[1] else -1.0
                stance = (float(cell_c[0] + 0.45), float(cell_c[1] + oy * 1.55))
                ns.mode = "TRAVEL"
            if tok == r.key and len(r.carried) == 0:
                self._shoot_token[alliance] = None
            ns.launch_target = (float(cell_c[0]), float(cell_c[1]), float(cell_c[2]))

            # 进料辊按需；飞轮由 _update_flywheels 统一爬升
            if len(r.carried) < nav_cfg.control_limit:
                self.set_intake_power(r, 1.0)
            else:
                self.set_intake_power(r, 0.0)

            full = len(r.carried) >= nav_cfg.control_limit

            # -------- 状态迁移
            if ns.mode in ("TRAVEL", "AIM", "LAUNCH") and len(r.carried) == 0:
                ns.mode = "COLLECT"
                ns.path = []
            if ns.mode == "COLLECT" and full:
                ns.mode = "TRAVEL"
                ns.path = []
            if ns.mode == "TRAVEL":
                if math.hypot(pos2[0] - stance[0], pos2[1] - stance[1]) < 0.40:
                    ns.mode = "AIM"
            if ns.mode == "AIM":
                delta = np.array([ns.launch_target[0] - pos2[0],
                                  ns.launch_target[1] - pos2[1]])
                ang = math.atan2(delta[1], delta[0])
                err = (ang - yaw + math.pi) % (2 * math.pi) - math.pi
                if abs(err) < math.radians(10.0):
                    ns.mode = "LAUNCH"
                elif math.hypot(pos2[0] - stance[0], pos2[1] - stance[1]) > 0.55:
                    ns.mode = "TRAVEL"
            if ns.mode == "LAUNCH":
                delta = np.array([ns.launch_target[0] - pos2[0],
                                  ns.launch_target[1] - pos2[1]])
                ang = math.atan2(delta[1], delta[0])
                err = (ang - yaw + math.pi) % (2 * math.pi) - math.pi
                if abs(err) > math.radians(14.0):
                    ns.mode = "AIM"

            # -------- 目标点
            if ns.mode == "COLLECT":
                target_xy = self._nearest_free_ball(pos2)
                if target_xy is None:
                    target_xy = stance
            elif ns.mode in ("TRAVEL",):
                target_xy = stance
            else:
                target_xy = (pos2[0], pos2[1])

            # -------- 规划（每 1.2 s 或目标变化时重算）
            ns.replan_t -= dt
            goal_changed = (ns.goal is None
                            or math.hypot(target_xy[0] - ns.goal[0],
                                          target_xy[1] - ns.goal[1]) > 0.25)
            if ns.mode in ("COLLECT", "TRAVEL") and (goal_changed or ns.replan_t <= 0 or not ns.path):
                path = self.occ.astar(pos2, target_xy)
                ns.path = smooth_path(path) if path else [target_xy]
                ns.goal = target_xy
                ns.replan_t = 1.2

            # -------- 纯跟踪 → 机体系速度
            want = pure_pursuit(ns.path, pos2, lookahead=0.40) if ns.path else None
            speed = min(nav_cfg.max_speed_m_s, 1.1)
            if ns.mode in ("AIM", "LAUNCH"):
                # 原地对准：靠偏航助力转向
                self._apply_mecanum(r, 0.0, 0.0,
                                    float(np.clip(3.2 * err, -3.2, 3.2)), dt=dt)
                if ns.mode == "LAUNCH" and r.cooldown <= 0 and r.carried:
                    if self._shoot(r, cell_c):
                        r.cooldown = 1.1
                continue

            if want is None:
                self._apply_mecanum(r, 0.0, 0.0, 0.0, dt=dt)
                continue

            wdir = np.array([want[0] - pos2[0], want[1] - pos2[1]])
            dist = float(np.linalg.norm(wdir))
            if dist < 1e-3:
                self._apply_mecanum(r, 0.0, 0.0, 0.0, dt=dt)
                continue
            v_world = wdir / dist * speed
            c_, s_ = math.cos(-yaw), math.sin(-yaw)
            v_body = np.array([c_ * v_world[0] - s_ * v_world[1],
                               s_ * v_world[0] + c_ * v_world[1]])
            # 朝向不必与路径一致（全向底盘），只在偏差大时轻微修正
            ang_err = math.atan2(wdir[1], wdir[0]) - yaw
            ang_err = (ang_err + math.pi) % (2 * math.pi) - math.pi
            wz = float(np.clip(0.8 * ang_err, -0.8, 0.8))
            self._apply_mecanum(r, float(v_body[0]), float(v_body[1]), wz,
                               dt=dt)

            # 收球：开进料辊，球靠摩擦进仓
            if len(r.carried) < nav_cfg.control_limit:
                self.set_intake_power(r, 1.0)
            else:
                self.set_intake_power(r, 0.0)

            # 卡住检测 → 重规划
            adr = self._qvel_adr(r.body)
            spd = float(np.linalg.norm(self.data.qvel[adr:adr + 2]))
            if spd < 0.08:
                ns.stuck_t += dt
            else:
                ns.stuck_t = 0.0
            if ns.stuck_t > 1.2:
                ns.path = []
                ns.replan_t = 0.0
                ns.stuck_t = 0.0

    def _qvel_adr(self, body: int) -> int:
        adr = self._vadr.get(body)
        if adr is not None:
            return adr
        for j in range(self.model.njnt):
            if self.model.jnt_bodyid[j] == body and self.model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE:
                self._vadr[body] = int(self.model.jnt_dofadr[j])
                return int(self.model.jnt_dofadr[j])
        return 0

    def _nearest_free_ball(self, pos) -> Optional[Tuple[float, float]]:
        """返回最近自由球的 (x, y)。"""
        best, bd = None, 1e9
        for bid, rec in self.elements.items():
            if rec["carried"] or rec["disabled"]:
                continue
            if rec.get("no_pick_until", 0.0) > self.time:
                continue
            p = self.data.xpos[bid]
            d = float(np.linalg.norm(p[:2] - np.asarray(pos)[:2]))
            if d < bd:
                best, bd = (float(p[0]), float(p[1])), d
        return best

    def set_intake_power(self, r: MjRobot, power: float) -> None:
        """进料辊 + 角 Gecko：功率 ∈ [-1, 1] 写入速度执行器。"""
        from biobuzz_sim.physics.robot_model import MOTOR_GECKO_RPM, MOTOR_INTAKE_RPM
        power = float(max(-1.0, min(1.0, power)))
        iv = MOTOR_INTAKE_RPM * 2.0 * math.pi / 60.0 * power
        gv = MOTOR_GECKO_RPM * 2.0 * math.pi / 60.0 * power
        for ai in r.intake_act:
            self.data.ctrl[ai] = iv
        for ai in r.gecko_act:
            self.data.ctrl[ai] = gv

    def set_launch_power(self, r: MjRobot, power: float) -> None:
        """飞轮 + 喂球风车：功率 ∈ [0, 1]。飞轮经一阶惯性爬升。"""
        from biobuzz_sim.physics.robot_model import MOTOR_LAUNCH_RPM, MOTOR_WINDMILL_RPM
        power = float(max(0.0, min(1.0, power)))
        r.launch_vel = MOTOR_LAUNCH_RPM * 2.0 * math.pi / 60.0 * power
        mill = MOTOR_WINDMILL_RPM * 2.0 * math.pi / 60.0 * power
        for ai in r.windmill_act:
            self.data.ctrl[ai] = mill

    def _body_rel(self, r: MjRobot, world_p) -> np.ndarray:
        rp = np.asarray(self.data.xpos[r.body], dtype=float)
        mat = np.asarray(self.data.xmat[r.body], dtype=float).reshape(3, 3)
        return mat.T @ (np.asarray(world_p, dtype=float)[:3] - rp)

    def _ball_in_hopper(self, r: MjRobot, bid: int) -> bool:
        from biobuzz_sim.physics.robot_model import hopper_aabb
        rec = self.elements.get(bid)
        if rec is None or rec.get("disabled"):
            return False
        if bid in self._garden_pins or bid in self._flower_pins:
            return False
        rel = self._body_rel(r, self.data.xpos[bid])
        xmin, xmax, ymin, ymax, zmin, zmax = hopper_aabb(
            bool(getattr(self, "named_contact", False)))
        if not (xmin <= rel[0] <= xmax and ymin <= rel[1] <= ymax
                and zmin <= rel[2] <= zmax):
            return False
        # 刚被飞轮打出的球：相对车体速度大，不算 CONTROL
        bva = self._qvel_adr(bid)
        rva = self._qvel_adr(r.body)
        v_ball = np.asarray(self.data.qvel[bva:bva + 3], dtype=float)
        v_rob = np.asarray(self.data.qvel[rva:rva + 3], dtype=float)
        if float(np.linalg.norm(v_ball - v_rob)) > 2.4:
            return False
        return True

    def _refresh_carried(self) -> None:
        """仓体积查询：球在料道 AABB 内才算 CONTROL（不钉死、不关碰撞）。"""
        for rec in self.elements.values():
            rec["carried"] = False
        for r in self.robots.values():
            inside: List[int] = []
            limit = int(r.cfg.control_limit)
            for bid, rec in self.elements.items():
                if rec.get("disabled"):
                    continue
                if rec.get("no_pick_until", 0.0) > self.time:
                    continue
                if not self._ball_in_hopper(r, bid):
                    continue
                kind = str(rec.get("kind", ""))
                # G408：对手花蜜可以物理进仓，但不算 CONTROL
                if kind.startswith("NECTAR_") and kind != f"NECTAR_{r.alliance}":
                    continue
                inside.append(bid)
            r.carried = inside[:limit]
            for bid in r.carried:
                rec = self.elements[bid]
                rec["carried"] = True
                rec["initial"] = False
                self._garden_pins.pop(bid, None)
                self._flower_pins.pop(bid, None)

    def _place_preload_in_hopper(self) -> None:
        """开局预装：放到仓内空腔，保持碰撞，受重力。"""
        from biobuzz_sim.physics.robot_model import hopper_slots_local
        slots = hopper_slots_local(bool(getattr(self, "named_contact", False)))
        for key, ids in self._preload_idx.items():
            rob = self.robots.get(key)
            if rob is None:
                continue
            qa = self._qpos_adr(rob.body)
            px = float(self.data.qpos[qa])
            py = float(self.data.qpos[qa + 1])
            pz = float(self.data.qpos[qa + 2])
            yaw = rob.plane_yaw if rob.plane_yaw_init else self._yaw_from_qpos(rob)
            c, s = math.cos(yaw), math.sin(yaw)
            for i, spec_i in enumerate(ids):
                bid = mujoco.mj_name2id(
                    self.model, mujoco.mjtObj.mjOBJ_BODY, f"ball{spec_i}")
                if bid < 0:
                    continue
                lx, ly, lz = slots[i % 4]
                bqa = self._qpos_adr(bid)
                self.data.qpos[bqa] = px + c * lx - s * ly
                self.data.qpos[bqa + 1] = py + s * lx + c * ly
                self.data.qpos[bqa + 2] = pz + lz
                self.data.qpos[bqa + 3:bqa + 7] = [1.0, 0.0, 0.0, 0.0]
                self.data.qvel[self._qvel_adr(bid):self._qvel_adr(bid) + 6] = 0.0
                self.elements[bid]["initial"] = False
                self.set_ball_active(bid, True)
                self.set_ball_visible(bid, True)
        mujoco.mj_forward(self.model, self.data)
        self._refresh_carried()

    def _pickup(self, r: MjRobot, ball_pos) -> None:
        """已废弃：进球靠辊摩擦。保留空实现以免沙盒旧路径报错。"""
        self._refresh_carried()

    def _shoot(self, r: MjRobot, cell_c: np.ndarray) -> bool:
        """对准格口后拉飞轮/风车；球靠接触出射，不写 qvel。"""
        if not r.carried:
            self.set_launch_power(r, 0.0)
            return False
        p0 = self.data.xpos[r.body]
        yaw = self._yaw(r.body)
        delta = cell_c - p0
        ang = math.atan2(delta[1], delta[0])
        err = (ang - yaw + math.pi) % (2 * math.pi) - math.pi
        if abs(err) > math.radians(14.0):
            self.set_launch_power(r, 0.35)
            return False
        self.set_launch_power(r, 1.0)
        self.shoot_log.append({"t": round(self.time, 2), "robot": r.key,
                               "pos": [round(float(v), 2) for v in p0]})
        return True

    def set_ball_active(self, bid: int, active: bool) -> None:
        """出界回收/花园库存：把球加入或移出碰撞。仓内球保持碰撞。"""
        from biobuzz_sim.physics.robot_model import BALL_GEOM_CA
        for g in self._ball_geoms.get(bid, ()):
            if active:
                self.model.geom_contype[g] = 4
                self.model.geom_conaffinity[g] = int(BALL_GEOM_CA)
            else:
                self.model.geom_contype[g] = 0
                self.model.geom_conaffinity[g] = 0

    def set_ball_visible(self, bid: int, visible: bool) -> None:
        """停放/待发的球设为全透明。

        停放的球是悬在场地外上方的，画面上就是"一堆球飘在天上"——用户看到的
        "球满天飞"有一部分就是它们。停放期间隐藏，释放时恢复原色。
        携带球应保持可见（车顶料仓）。
        """
        for k, g in enumerate(self._ball_geoms.get(bid, ())):
            rgba = self._ball_rgba[bid][k].copy()
            if not visible:
                rgba[3] = 0.0
            self.model.geom_rgba[g] = rgba

    # 车顶料仓 2×2（机体系：+x 前，+y 左），抬高看得见
    _HOPPER_XY = (
        (-0.02, -0.07),
        (-0.02,  0.07),
        ( 0.10, -0.07),
        ( 0.10,  0.07),
    )
    _HOPPER_Z = 0.34

    def _pin_carried_ball(self, r: MjRobot, bid: int, slot: int) -> None:
        """已废弃：仓内球不再钉死。"""
        return

    def _pin_all_carried(self) -> None:
        """已废弃：比赛路径改为 _refresh_carried。"""
        return

    def _qpos_adr(self, body: int) -> int:
        adr = self._qadr.get(body)
        if adr is not None:
            return adr
        for j in range(self.model.njnt):
            if self.model.jnt_bodyid[j] == body and self.model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE:
                self._qadr[body] = int(self.model.jnt_qposadr[j])
                return int(self.model.jnt_qposadr[j])
        return 0

    FLY_TAU_S = 0.40

    def _update_flywheels(self, dt: float) -> None:
        """飞轮一阶惯性：指令 launch_vel → 实际 fly_omega → 执行器。"""
        dt = max(float(dt), 1e-4)
        alpha = 1.0 - math.exp(-dt / self.FLY_TAU_S)
        for r in self.robots.values():
            cmd = float(r.launch_vel) if r.launch_act else 0.0
            r.fly_omega += alpha * (cmd - r.fly_omega)
            for ai in r.launch_act:
                self.data.ctrl[ai] = r.fly_omega

    def step(self, dt: float) -> None:
        self.data.xfrc_applied[:] = 0.0
        if self.controller is not None:
            # 比赛模式：外部控制器（MatchRunner）在 mj_step 之前施加力/换球
            self.controller(dt)
        elif not self.with_robots:
            self._drive_logic(dt)
        # 写入麦轮侧向力偶（_apply_mecanum / apply_wheel_powers 已算好）
        for r in self.robots.values():
            bi = int(r.body)
            self.data.xfrc_applied[bi, 0] += r.wrench_fx
            self.data.xfrc_applied[bi, 1] += r.wrench_fy
            self.data.xfrc_applied[bi, 5] += r.wrench_tz
        self._update_flywheels(dt)
        # 花筒/花园库存仍钉住；仓内球走真实接触
        self._pin_flower_stock()
        self._pin_garden_stock()
        # HIVE 翻转状态机：运动学动画（不参与物理）
        # 两个 HIVE 各自独立跑**同一套实现**（各自按自己格内球数触发）
        for alliance in ("red", "blue"):
            self._update_hive_tipping(alliance, dt)
        mujoco.mj_step(self.model, self.data)
        self._pin_flower_stock()
        self._pin_garden_stock()
        self._refresh_carried()
        # 步进后：软直立；drv_* 保持为指令滤波（勿被实测速度盖掉）
        for r in self.robots.values():
            va = self._qvel_adr(r.body)
            yaw = self._yaw_from_qpos(r)
            self._stabilize_chassis(r, yaw=yaw)
            wx_c = float(self.data.qvel[va + 0])
            wy_c = float(self.data.qvel[va + 1])
            want_stop = (r.cmd_vx * r.cmd_vx + r.cmd_vy * r.cmd_vy
                         + r.cmd_wz * r.cmd_wz) < 1e-6
            if want_stop:
                creep = math.hypot(wx_c, wy_c)
                if creep < 0.12:
                    self.data.qvel[va + 0] *= 0.5
                    self.data.qvel[va + 1] *= 0.5
                r.wrench_fx = r.wrench_fy = r.wrench_tz = 0.0
            sp = math.hypot(float(self.data.qvel[va]),
                            float(self.data.qvel[va + 1]))
            if sp > self.DRV_V_MAX * 1.15:
                scale = (self.DRV_V_MAX * 1.15) / sp
                self.data.qvel[va] *= scale
                self.data.qvel[va + 1] *= scale

        self.time += dt
        self._volunteer_t += dt
        if self._volunteer_t >= 0.05:
            self._volunteer_update(self._volunteer_t)
            self._volunteer_t = 0.0
        if self.viewer is not None:
            self.viewer.sync()

    # -----------------------------------------------------------------
    def _update_hive_tipping(self, alliance: str, dt: float) -> None:
        """单个 HIVE 的翻转动画状态机（两个 HIVE 各跑一份，互不复制）。

        每次格内球数达到阈值就翻向另一侧，可以**反复翻转**：
          idle(+30°) → 8 球 → tipping → idle(−30°) → 再 8 球 → tipping → idle(+30°) …
        全程运动学：每帧直接写 qpos 并清零 qvel。
        """
        qa = self.hive_joint_q[alliance]
        da = self.hive_joint_d[alliance]
        st = self.tipping[alliance]

        if st["state"] == "tipping":
            st["timer"] += dt
            t = min(st["timer"] / self.tipping_duration, 1.0)
            # 缓入曲线：起手慢、越翻越快。用户要求"当前速度≈翻转初期，
            # 随进度增加速度明显更快"。用 0.10t + 0.90t³：
            #   速度 ∝ 0.10 + 2.70t²  →  末段约为起手的 28 倍，加速非常明显。
            ease = 0.10 * t + 0.90 * t * t * t
            self.data.qpos[qa] = st["start"] + (st["end"] - st["start"]) * ease
            self.data.qvel[da] = 0.0
            if t >= 1.0:
                st["state"] = "idle"
                st["rest"] = st["end"]
                st["cooldown"] = 0.5        # 翻完短停再允许下一次触发
                # 一次翻转完成 = 一次 TIP。计分只能在这里 +1：
                # 之前用「关节累计转角 // π」，但一次翻转只有 60°(π/3)，
                # 永远够不到 π，导致 tips 恒为 0、score() 恒为 0 分。
                self._tips[alliance] += 1
            return

        # idle：锁定在静止角，等待上格载荷达到阈值
        # 手册 9.6：「will hold its position until **enough POLLEN or NECTAR**
        # are LAUNCHED into the upwards-facing CELL」——判据是**载荷**，不是球数。
        # POLLEN 24.9 g / NECTAR 41.3 g（AndyMark am-5851 / am-5852 实测），
        # 所以 1 个 NECTAR 抵 1.66 个 POLLEN，不能按个数计。
        if st.get("cooldown", 0.0) > 0.0:
            st["cooldown"] -= dt
        self.data.qpos[qa] = st["rest"]
        self.data.qvel[da] = 0.0
        if st.get("cooldown", 0.0) > 0.0:
            return
        # 载荷扫描 20 Hz 足够：240 Hz × 56 球 × 2 格会把单步拖到 3 ms
        st["scan_t"] = float(st.get("scan_t", 0.0)) + dt
        if st["scan_t"] < 0.05:
            return
        st["scan_t"] = 0.0
        up = self.up_cell_index(alliance)
        load_kg = 0.0
        for b in self.elements:
            rec = self.elements[b]
            if rec.get("carried") or rec.get("disabled"):
                continue
            if self._inside_cell(alliance, b, up, strict=True):
                load_kg += float(rec.get("mass", 0.0))
        # 3×NECTAR + 3×POLLEN = 198.6 g，阈值 199.2 g：差在浮点上。
        # 放宽 1 g，避免「差半克永远不翻」。
        if load_kg >= self.tip_mass_kg - 0.001:
            # 先按「当前姿态」记下正在受载的上格，再切换状态：
            # state 一旦变成 tipping，_effective_hinge_angle 会切到翻完后的角度，
            # 之后算出来的就是新上格了，顺序不能反。
            up_before = self.up_cell_index(alliance)
            st["state"] = "tipping"
            st["timer"] = 0.0
            st["scan_t"] = 0.0
            st["start"] = float(self.data.qpos[qa])
            st["end"] = -st["rest"]          # 翻到对称的另一侧
            st["up_before"] = up_before
            st["up_end"] = 1 - int(up_before)

    # -----------------------------------------------------------------
    def _volunteer_update(self, dt: float) -> None:
        """出界球回收：出界后随机 3-10 s 由志愿者从场地边缘放回。"""
        vp = self.cfg.volunteer
        margin = vp.margin_m
        for bid, rec in self.elements.items():
            if rec["carried"] or rec["disabled"]:
                continue
            pos = self.data.xpos[bid]
            if abs(pos[0]) > FIELD_HALF_M + margin or abs(pos[1]) > FIELD_HALF_M + margin:
                rec["disabled"] = True
                self.set_ball_active(bid, False)
                delay = float(self.rng.uniform(vp.delay_min_s, vp.delay_max_s))
                self._pending.append((bid, self.time + delay))
        still = []
        for bid, t_due in self._pending:
            if self.time >= t_due:
                rec = self.elements[bid]
                rec["disabled"] = False
                self.set_ball_active(bid, True)
                edge = int(self.rng.integers(0, 4))
                lim = FIELD_HALF_M - 0.35
                if edge == 0:
                    xy = (float(self.rng.uniform(-lim, lim)), -lim)
                elif edge == 1:
                    xy = (float(self.rng.uniform(-lim, lim)), lim)
                elif edge == 2:
                    xy = (-lim, float(self.rng.uniform(-lim, lim)))
                else:
                    xy = (lim, float(self.rng.uniform(-lim, lim)))
                qa = self._qpos_adr(bid)
                va = self._qvel_adr(bid)
                self.data.qpos[qa:qa + 3] = [xy[0], xy[1], vp.respawn_height_m]
                self.data.qpos[qa + 3:qa + 7] = [1.0, 0.0, 0.0, 0.0]
                self.data.qvel[va:va + 6] = 0.0
            else:
                still.append((bid, t_due))
        self._pending = still


    # -----------------------------------------------------------------
    def wheel_contacts(self, key: str) -> int:
        """指定机器人有几个轮子接触地面。

        轮子的 geom 名可能是 `wheel_{key}{wi}_drive`（简化/精细模型）、
        `{key}{wi}_hub` 或 `roll_{key}{wi}_{i}_g`。
        """
        if key not in self.robots:
            return 0
        pat_wheel = re.compile(rf"^(?:wheel_|roll_)?{re.escape(key)}\d_")
        skirt_prefix = f"robot_{key}_skirt_"
        wheel_geoms: set = set()
        for g in range(self.model.ngeom):
            n = self.model.geom(g).name or ""
            if pat_wheel.match(n) or n.startswith(skirt_prefix):
                wheel_geoms.add(g)
        if not wheel_geoms:
            return 0
        n = 0
        for g in wheel_geoms:
            for i in range(self.data.ncon):
                c = self.data.contact[i]
                if (c.geom1 == g or c.geom2 == g) and c.dist > -0.02:
                    n += 1
                    break
        return n

    # -----------------------------------------------------------------
    def run(self, seconds: float = 30.0, verbose: bool = False) -> None:
        dt = float(self.model.opt.timestep)
        n = int(seconds / dt)
        sub = 12
        for i in range(n):
            self.step(dt)
            if verbose and i % (240 * 5) == 0:
                print(f"[{self.time:5.1f}s] tips red={self._tips['red']} "
                      f"blue={self._tips['blue']}")

    def score(self) -> dict:
        out = {}
        for alliance in ("red", "blue"):
            up = self.up_cell_index(alliance)
            in_cell = sum(1 for bid, rec in self.elements.items()
                          if not rec["carried"] and not rec["disabled"]
                          and (self._inside_cell(alliance, bid, up)))
            out[alliance] = {"tips": self._tips[alliance], "cell_up_balls": in_cell,
                             "tip_points": self._tips[alliance] * 20}
        return out

    def pose_snapshot(self) -> dict:
        """只读位姿快照，供独立 OpenGL 呈现（不经 MuJoCo Renderer）。"""
        robots = {}
        for key, rob in self.robots.items():
            bid = rob.body
            pos = self.data.xpos[bid]
            mat = self.data.xmat[bid].reshape(3, 3)
            parts = {}
            for wi in range(4):
                wname = f"wheel_{key}{wi}"
                wid = mujoco.mj_name2id(
                    self.model, mujoco.mjtObj.mjOBJ_BODY, wname)
                if wid >= 0:
                    parts[wname] = {
                        "pos": self.data.xpos[wid].copy(),
                        "mat": self.data.xmat[wid].reshape(3, 3).copy(),
                    }
            for ii in range(2):
                iname = f"intake_{key}{ii}_b"
                iid = mujoco.mj_name2id(
                    self.model, mujoco.mjtObj.mjOBJ_BODY, iname)
                if iid >= 0:
                    parts[iname] = {
                        "pos": self.data.xpos[iid].copy(),
                        "mat": self.data.xmat[iid].reshape(3, 3).copy(),
                    }
            lname = f"launcher_{key}"
            lid = mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_BODY, lname)
            if lid >= 0:
                parts[lname] = {
                    "pos": self.data.xpos[lid].copy(),
                    "mat": self.data.xmat[lid].reshape(3, 3).copy(),
                }
            robots[key] = {
                "alliance": rob.alliance,
                "pos": pos.copy(),
                "mat": mat.copy(),
                "parts": parts,
            }
        balls = []
        for bid, rec in self.elements.items():
            if rec.get("disabled"):
                continue
            kind = str(rec.get("kind", "POLLEN"))
            radius = float(self.cfg.element.pollen_radius_m)
            if kind.startswith("NECTAR"):
                radius = float(self.cfg.element.nectar_radius_m)
            balls.append({
                "pos": self.data.xpos[bid].copy(),
                "kind": kind,
                "radius": radius,
                "carried": bool(rec.get("carried")),
            })
        for key, rob in self.robots.items():
            robots[key]["carried"] = len(rob.carried)
            robots[key]["key"] = key
        hives = {}
        for alliance in ("red", "blue"):
            bid = self.hive_body.get(alliance)
            if bid is None or bid < 0:
                continue
            hives[alliance] = {
                "pos": self.data.xpos[bid].copy(),
                "mat": self.data.xmat[bid].reshape(3, 3).copy(),
                "angle": float(self.data.qpos[self.hive_joint_q[alliance]]),
            }
        return {"t": float(self.time), "robots": robots,
                "balls": balls, "hives": hives}

    def close(self) -> None:
        if self.viewer is not None:
            self.viewer.close()
            self.viewer = None

    def __enter__(self):
        self.build()
        return self

    def __exit__(self, *args):
        self.close()
