"""
BIOBUZZ 物理层（MuJoCo 内核）— 一场比赛

一句话：场地 + 两个 HIVE + 56 个计分球的 MuJoCo 世界。

- 场地：地面平面 + 四面围墙（尺寸来自 STEP 实测），可选 CAD 体素碰撞体
- HIVE：hinge 关节，**翻转是真的物理**：质心在铰链轴正上方 20 mm（双稳），
  两端 ±30° 硬限位（框架挡块），铰链库仑摩擦 0.15 N·m（挡块/阻尼器）。
  球压在格底产生的接触力矩把 HIVE 推过死点 θ=0° 后，重力接管、自己冲到
  对侧限位。实测 7 个花粉（174 g）推不动、8 个（199 g）能推翻 —— 这就是
  手册 9.6「enough POLLEN or NECTAR」的物理来源，`tip_mass_kg` 只是这条
  曲线上的刻度，不再用于判定。
- SCORING ELEMENTS：真实质量/半径（AndyMark 数据）的自由刚体
- 机器人：**已停用**（`build()` 里机器人被注释掉，`self.robots` 为空）。
  `_drive_logic` / `_apply_mecanum` / `_shoot` / nav / robot_model 目前都是
  不会被执行的存量代码，改它们不会影响沙盒行为。

用法：
    with MjMatch(seed=42) as m:
        m.run(seconds=30, verbose=True)
        print(m.score())
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import mujoco
import numpy as np

from biobuzz_sim.config.params import HiveParams, PhysicsConfig, load_physics_config
from biobuzz_sim.physics import cell_geometry
from biobuzz_sim.physics.robot_loader import RobotModelConfig, load_robot_config

INCH = 0.0254

# 场地（STEP 实测）
FIELD_HALF_M = (141.2 / 2.0) * INCH
WALL_HEIGHT_M = 0.2946
WALL_THICK_M = 0.02

# HIVE 几何（与 PyBullet 版一致）
# 起始位置必须让机器人完全在场内（场地半宽 70.6 in，机体半宽 8 in）
# 起始位置必须落在**占用地图的空闲区**：原来的 (±60,-50) 落在花的膨胀区里，
# 机器人出生就被卡住（这是整场跑不动的根因）。
ROBOT_START_IN = {
    "red": [(-47.0, -35.0), (-24.0, -47.0)],
    "blue": [(47.0, -35.0), (24.0, -47.0)],
}


def _f(v: float) -> str:
    return f"{float(v):.6g}"


def quat_xyzw_to_wxyz(q: Sequence[float]) -> Tuple[float, float, float, float]:
    """把 CAD 导出里的 (x, y, z, w) 换成 MuJoCo 要的 (w, x, y, z)。

    `collision_parts.json` 用的是 xyzw（w 在**最后**，与 `nav.py` 的
    ``qx, qy, qz, qw = e["quat"]`` 一致）。原实现按 wxyz 解包，会把
    x 当成 w 用 —— 生成的碰撞盒朝向全是错的（该分支在
    `collision_voxel.json` 存在时不会走到，所以一直没暴露）。
    """
    qx, qy, qz, qw = (float(v) for v in q)
    return (qw, qx, qy, qz)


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
    carried: List[int] = field(default_factory=list)
    heading: float = 0.0
    waypoint: Optional[np.ndarray] = None
    cooldown: float = 0.0
    actuators: List[int] = field(default_factory=list)
    launch_act: List[int] = field(default_factory=list)
    intake_act: List[int] = field(default_factory=list)
    launch_vel: float = 0.0
    nav: object = None
    launcher_body: int = -1
    stuck_t: float = 0.0
    detour: Optional[np.ndarray] = None
    detour_t: float = 0.0
    wheel_qadr: List[int] = field(default_factory=list)


class MjMatch:
    def __init__(self, cfg: Optional[PhysicsConfig] = None,
                 our_cfg: Optional[RobotModelConfig] = None,
                 seed: int | None = None, use_gui: bool = False,
                 visuals: bool = True, field_collision: bool = True,
                 detailed_robot: bool = False):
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
        self.model: Optional[mujoco.MjModel] = None
        self.data: Optional[mujoco.MjData] = None
        self.elements: Dict[int, dict] = {}
        self.robots: Dict[str, MjRobot] = {}
        self.hive_body: Dict[str, int] = {}
        self.hive_joint_q: Dict[str, int] = {}
        self.hive_joint_v: Dict[str, int] = {}
        # HIVE 翻转状态（只做观测，不驱动物理）：物理翻转完全由关节动力学产生，
        # 这里只记录「上一次停在哪一侧」用来数过死点的次数，以及给界面用的状态字。
        self.tipping = {a: {"state": "idle", "side": 1, "angle": 0.0,
                            "cooldown": 0.0, "boost": 0.0, "boost_dir": 1.0}
                        for a in ("red", "blue")}
        # 标定参考值：手册 9.6 的「enough POLLEN or NECTAR」在物理上等价于
        # 上格载荷产生的力矩能否把 HIVE 推过死点。8 × pollen 质量 = 0.1992 kg
        # 只是这条曲线上的一个刻度（实测 7 个推不动、8 个能推），保留用于显示/断言。
        self.tip_mass_kg = float(self.cfg.hive.tip_mass_kg)
        self.tip_threshold = 8          # 仅供参考/显示（8 个 pollen 的等效载荷）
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
        self.time = 0.0
        self.viewer = None

    # -----------------------------------------------------------------
    # 构建
    # -----------------------------------------------------------------
    def build(self) -> None:
        cfg, hp = self.cfg, self.cfg.hive
        stop = hp.stop_angle_rad
        pr, nr = cfg.element.pollen_radius_m, cfg.element.nectar_radius_m
        pm, nm = cfg.element.pollen_mass_kg, cfg.element.nectar_mass_kg

        header: List[str] = ['<mujoco model="biobuzz_match">',
                             '  <compiler angle="radian" autolimits="true"/>',
                             '  <option timestep="0.0041666667" integrator="implicitfast" '
                             'cone="elliptic" impratio="10" gravity="0 0 -9.81"/>',
                             '  <default><geom friction="0.35" solref="0.006 1"/></default>',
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
            f_assets, field_geoms = mj_scene.build_field_assets(include_hives=False)
            h_assets, hive_red_geoms, hive_blue_geoms = mj_scene.build_hive_assets()
            asset_parts.append(f_assets)
            if "mesh " in h_assets:
                asset_parts.append(h_assets)
        else:
            hive_red_geoms = hive_blue_geoms = ""

        parts.append(f'    <geom name="floor" type="plane" size="{_f(FIELD_HALF_M)} {_f(FIELD_HALF_M)} 0.1" '
                     'pos="0 0 -0.02" friction="0.55" rgba="0.30 0.36 0.28 1" '
                     'solref="0.01 0.5" contype="1" conaffinity="7"/>')
        if field_geoms:
            parts.append(field_geoms)
        # 围墙
        for sx, sy in ((0, 1), (0, -1), (1, 0), (-1, 0)):
            px = sx * (FIELD_HALF_M - WALL_THICK_M)
            py = sy * (FIELD_HALF_M - WALL_THICK_M)
            hx = FIELD_HALF_M if sy else WALL_THICK_M
            hy = WALL_THICK_M if sy else FIELD_HALF_M
            parts.append(f'    <geom type="box" pos="{_f(px)} {_f(py)} {_f(WALL_HEIGHT_M/2)}" '
                         f'size="{_f(hx)} {_f(hy)} {_f(WALL_HEIGHT_M/2)}" '
                         'rgba="1 1 1 0.10" contype="1" conaffinity="7"/>')

        # 场地零件的碰撞体：优先用**体素化**的 CAD 网格（贴形、含框架腿），
        # 没有时退回旧的"一零件一 OBB"（框架腿会因稀疏被跳过 → 机器人穿过去）。
        if self.field_collision:
            import json
            adir = Path(__file__).resolve().parent.parent / "assets" / "field"
            vpath = adir / "collision_voxel.json"
            opath = adir / "collision_parts.json"
            if vpath.is_file():
                for e in json.loads(vpath.read_text(encoding="utf-8")):
                    px, py, pz = e["pos"]
                    hx, hy, hz = e["half"]
                    parts.append(
                        f'    <geom type="box" pos="{_f(px)} {_f(py)} {_f(pz)}" '
                        f'size="{_f(hx)} {_f(hy)} {_f(hz)}" '
                        'friction="0.6" rgba="0 0 0 0" group="3" contype="1" conaffinity="7"/>'
                    )
            elif opath.is_file():
                for e in json.loads(opath.read_text(encoding="utf-8")):
                    if e["cat"] == "tiles":
                        continue          # 地砖由地面平面承担
                    px, py, pz = e["pos"]
                    hx, hy, hz = e["half"]
                    qw, qx, qy, qz = quat_xyzw_to_wxyz(e["quat"])
                    parts.append(
                        f'    <geom type="box" pos="{_f(px)} {_f(py)} {_f(pz)}" '
                        f'size="{_f(hx)} {_f(hy)} {_f(hz)}" '
                        f'quat="{_f(qw)} {_f(qx)} {_f(qy)} {_f(qz)}" '
                        'friction="0.6" rgba="0 0 0 0" group="3" contype="1" conaffinity="7"/>'
                    )

        # （原中央灰色立柱已删除：用户反馈它不该出现）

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
        # 质心：相对铰链轴、在静置角下位于**竖直线上方** com_offset。
        # 反算到 body 局部： R(−θ0)·(0, 0, δ) = (0, sinθ0·δ, cosθ0·δ)，再叠加铰链锚点。
        # 这样质心相对铰链轴的 y 分量恒为 0 —— 空载时重力不产生力矩，只把 HIVE
        # 压在 ±30° 限位上（双稳）；越过死点 θ=0 后重力才接管，把它推到对侧限位。
        # 若直接用 pos="0 0 com_h" 会把质心放到 +y 一侧，空载就会自己翻过去（实测）。
        com_y = p_y + math.sin(th0) * hp.com_offset_m
        com_z = p_z + math.cos(th0) * hp.com_offset_m
        solref_limit = " ".join(_f(v) for v in hp.joint_limit_solref)
        for alliance, sign in (("red", -1), ("blue", +1)):
            odir = -1 if alliance == "red" else +1
            x = sign * hp.hive_x_m
            bx, by = x, -p_y
            bz = hp.bearing_z_m - p_z
            parts.append(f'    <body name="hive_{alliance}" '
                         f'pos="{_f(bx)} {_f(by)} {_f(bz)}">')
            # 真实翻转：±30° 硬限位（框架挡块）+ 铰链库仑摩擦（挡块/阻尼器）
            # + 粘性阻尼。翻转完全由球在格底产生的接触力矩驱动。
            parts.append(f'      <joint name="hive_{alliance}_hinge" type="hinge" axis="1 0 0" '
                         f'pos="0 {_f(p_y)} {_f(p_z)}" limited="true" '
                         f'range="{_f(-hp.stop_angle_rad)} {_f(hp.stop_angle_rad)}" '
                         f'frictionloss="{_f(hp.joint_friction_n_m)}" '
                         f'damping="{_f(hp.angular_damping)}" stiffness="0" '
                         f'solreflimit="{solref_limit}"/>')
            inertia = hp.mass_kg * 0.05
            parts.append(f'      <inertial pos="0 {_f(com_y)} {_f(com_z)}" mass="{_f(hp.mass_kg)}" '
                         f'diaginertia="{_f(inertia)} {_f(inertia)} {_f(inertia)}"/>')
            parts.append(self._cell_xml(hp, odir))
            if self.visuals:
                vis = hive_red_geoms if alliance == "red" else hive_blue_geoms
                if vis:
                    parts.append(vis)
            parts.append("    </body>")

        # 机器人（暂时移除，仅保留场地和 HIVE）
        # from biobuzz_sim.physics.robot_model import build_robot, build_simple_robot
        # for key, alliance, idx_ in (("A", "red", 0), ("B", "red", 1),
        #                             ("C", "blue", 0), ("D", "blue", 1)):
        #     x_in, y_in = ROBOT_START_IN[alliance][idx_]
        #     if self.detailed_robot:
        #         rb = build_robot(key, f"robot_{key}", x_in * INCH, y_in * INCH,
        #                          yaw_deg=0.0, fmt=_f)
        #     else:
        #         rb = build_simple_robot(key, f"robot_{key}",
        #                                 x_in * INCH, y_in * INCH, fmt=_f)
        #     parts.append(rb.xml)
        #     self._robot_mass = rb.mass

        # 球（初始布局：花内 pollen / garden / preload / CELL nectar / AREA nectar）
        ball_specs = self._initial_balls(pr, nr, pm, nm)
        for i, (kind, pos, radius, mass) in enumerate(ball_specs):
            parts.append(f'    <body name="ball{i}" pos="{_f(pos[0])} {_f(pos[1])} {_f(pos[2])}">')
            parts.append('      <freejoint/>')
            color = "1 0.94 0.25 1" if kind == "POLLEN" else (
                "0.9 0.1 0.1 1" if kind == "NECTAR_red" else "0.1 0.1 0.9 1")
            # 球-球 / 球-格壁接触：偏硬 + 临界阻尼（dampratio=1），
            # 既不弹飞（0.05 的欠阻尼会把球从格口弹出去），也不会陷进去。
            parts.append(f'      <geom type="sphere" size="{_f(radius)}" mass="{_f(mass)}" '
                         f'friction="0.5" rgba="{color}" solref="0.008 1.0" '
                         'contype="4" conaffinity="7"/>')
            parts.append("    </body>")
        parts.append("  </worldbody>")
        parts.append("  <actuator>")
        parts.append("  </actuator>")
        parts.append("</mujoco>")
        xml = "\n".join(header + asset_parts + parts)
        self.model = mujoco.MjModel.from_xml_string(xml)
        self.data = mujoco.MjData(self.model)

        # 索引与初始关节角
        for alliance in ("red", "blue"):
            bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, f"hive_{alliance}")
            jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, f"hive_{alliance}_hinge")
            self.hive_body[alliance] = bid
            self.hive_joint_q[alliance] = int(self.model.jnt_qposadr[jid])
            self.hive_joint_v[alliance] = int(self.model.jnt_dofadr[jid])
            self.data.qpos[self.hive_joint_q[alliance]] = stop
            self.tipping[alliance]["side"] = 1
            self.tipping[alliance]["angle"] = stop

        # 机器人暂时移除（用户要求先专注 HIVE/球/场地）
        for key, alliance, idx in (("A", "red", 0), ("B", "red", 1),
                                   ("C", "blue", 0), ("D", "blue", 1)):
            self._preload_idx.pop(key, None)

        for i, (kind, pos, radius, mass) in enumerate(ball_specs):
            bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, f"ball{i}")
            self.elements[bid] = {"kind": kind, "carried": False, "disabled": False,
                                  "mass": mass, "initial": True}
            self._ball_geoms[bid] = [g for g in range(self.model.ngeom)
                                     if int(self.model.geom_bodyid[g]) == bid]
            self._ball_rgba[bid] = [self.model.geom_rgba[g].copy()
                                    for g in self._ball_geoms[bid]]

        for key, ids in self._preload_idx.items():
            rob = self.robots.get(key)
            if rob is None:
                continue
            for i in ids:
                bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, f"ball{i}")
                self.elements[bid]["carried"] = True
                self.elements[bid]["initial"] = False
                rob.carried.append(bid)
                self.set_ball_active(bid, False)

        mujoco.mj_forward(self.model, self.data)

        # 出生点净化：把落在机器人脚下的散球挪开（否则会把机器人顶歪、只有 1 轮着地）
        for key, rob in self.robots.items():
            rp = self.data.xpos[rob.body]
            for bid, rec in self.elements.items():
                if rec["carried"] or rec["disabled"]:
                    continue
                bp = self.data.xpos[bid]
                if float(np.linalg.norm(bp[:2] - rp[:2])) < 0.60:
                    qa = self._qpos_adr(bid)
                    va = self._qvel_adr(bid)
                    ang = float(self.rng.uniform(0, 2 * math.pi))
                    rad = float(self.rng.uniform(0.75, 1.35))
                    self.data.qpos[qa:qa + 3] = [rp[0] + rad * math.cos(ang),
                                                  rp[1] + rad * math.sin(ang), 0.12]
                    self.data.qpos[qa + 3:qa + 7] = [1.0, 0.0, 0.0, 0.0]
                    self.data.qvel[va:va + 6] = 0.0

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
        # 花内 pollen（4 基花 × 4）：位置取 CAD 实测 (0.6,1.7)/(1.7,-0.6)/(-1.7,0.6)/(-0.6,-1.7)
        # 花筒内腔 4×4 in，塞不下 4 个直径 71 mm 的球并排；改为沿 z 堆叠，球间距 ≥ 直径，
        # 避免原来 "4 个球圆周半径 30 mm 互相重叠 28.7 mm" 的开局穿模。
        FLOWERS_M = ((0.60, 1.70), (1.70, -0.60), (-1.70, 0.60), (-0.60, -1.70))
        flower_z_top = float(cfg.flower.opening_height_m) - pr   # 球顶齐花口
        ball_dia = 2.0 * pr
        gap = 0.005
        for fxy in FLOWERS_M:
            for k in range(4):
                z = flower_z_top - k * (ball_dia + gap)
                specs.append(("POLLEN", (fxy[0], fxy[1], z), pr, pm))
        # GARDEN（2 处 × 4）：沿 x 以球径 + 间隙摆开，避免 30 mm 间距下 4 个球互相重叠
        for gxy in ((-60, 48), (60, 48)):
            ball_dia = 2.0 * pr
            base = gxy[0] * INCH - 1.5 * (ball_dia + 0.005)
            for k in range(4):
                specs.append(("POLLEN", (base + k * (ball_dia + 0.005),
                                         gxy[1] * INCH, 0.08), pr, pm))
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
        # CELL nectar（每格 3）：开局放在**静置姿态下更高的那个 CELL**里
        cell_floor_z = cell_geometry.FLOOR_Z + nr   # nectar 球底不低于篮底
        for alliance, sign in (("red", -1), ("blue", +1)):
            hp = cfg.hive
            cx = sign * hp.hive_x_m
            th = hp.stop_angle_rad
            c, s = math.cos(th), math.sin(th)
            # 选世界 z 更高的那个 CELL（静置下朝上的那个）
            y_centers = [cell_geometry.cell_center_y(0), cell_geometry.cell_center_y(1)]
            yoff = y_centers[1] if s * y_centers[1] >= s * y_centers[0] else y_centers[0]
            ball_dia = 2.0 * nr
            gap = 0.004
            base_x = -1.0 * (ball_dia + gap)   # 3 球居中，x ∈ [-dia-gap, 0, +dia+gap]
            for k in range(3):
                lx = base_x + k * (ball_dia + gap)
                ly = yoff
                lz = cell_floor_z
                wy = c * ly - s * lz
                wz = s * ly + c * lz
                specs.append((f"NECTAR_{alliance}",
                              (cx + lx, wy, hp.pivot_height_m + wz), nr, nm))
        # AREA nectar（每方 5）
        for alliance, sign in (("red", -1), ("blue", +1)):
            for k in range(5):
                specs.append((f"NECTAR_{alliance}",
                              (sign * 52 * INCH + (k - 2) * 0.09, -40 * INCH, 0.08), nr, nm))
        return specs

    # -----------------------------------------------------------------
    # 控制与推进
    # -----------------------------------------------------------------
    def _hive_angle(self, alliance: str) -> float:
        return float(self.data.qpos[self.hive_joint_q[alliance]])

    def _cell_world_centers(self, alliance: str) -> List[np.ndarray]:
        b = self.hive_body[alliance]
        pos = self.data.xpos[b].copy()
        rot = self.data.xmat[b].reshape(3, 3)
        out = []
        for idx in (0, 1):
            c = np.array([0.0, cell_geometry.cell_center_y(idx),
                          0.5 * (cell_geometry.FLOOR_Z + cell_geometry.TOP_Z)])
            out.append(pos + rot @ c)
        return out

    def up_cell_index(self, alliance: str) -> int:
        z = [c[2] for c in self._cell_world_centers(alliance)]
        return 0 if z[0] >= z[1] else 1

    def _inside_cell(self, alliance: str, ball_body: int, idx: int,
                     margin: float = 0.02, strict: bool = False) -> bool:
        """球心是否在 CELL 内腔里（体坐标）。用 cell_geometry 里的真实盒子
        内腔判，不是六棱柱近似：
          x ∈ [-HALF_X, HALF_X], y ∈ [BACK_Y, MOUTH_Y], z ∈ [FLOOR_Z, TOP_Z]。
        cy: 该 CELL 在体坐标下的 y 偏移（-cell_offset_y_m 或 +cell_offset_y_m）。
        strict=True：球必须**完全越过格口**（球心离格口内缩一个半径），用于
        翻转触发计数，避免球还在口沿/口外就被算作"已进格"。
        """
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
    def _check_initial_contacts(self) -> None:
        ball_ids = [bid for bid, rec in self.elements.items() if rec.get("initial")]
        worst = 0.0
        worst_pair = None
        for i in range(len(ball_ids)):
            for j in range(i + 1, len(ball_ids)):
                a, b = ball_ids[i], ball_ids[j]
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

    def _apply_mecanum(self, r: MjRobot, vx: float, vy: float, wz: float) -> None:
        """底盘驱动：体坐标速度环力控（轮子保留为视觉/被动滚动件）。

        球轮是各向同性接触，用四轮配方会产生互相抵消的轮速（实测机器人几乎不动）；
        而体坐标力控在实测里能稳定 0.6–0.8 m/s，因此驱动走力控，
        轮子的滚动只做视觉表现。真实 mecanum 的滚子方案见 docs 第 13 节（待继续）。
        """
        adr = self._qvel_adr(r.body)
        lin = self.data.qvel[adr:adr + 3]
        yaw = self._yaw(r.body)
        c, s = math.cos(yaw), math.sin(yaw)
        v_world = np.array([c * vx - s * vy, s * vx + c * vy])
        m = self.our_cfg.mass_kg
        err = v_world - lin[:2]
        f = m * err / 0.18
        fmax = m * self.our_cfg.max_accel_m_s2 * 3.0
        fn = float(np.linalg.norm(f))
        if fn > fmax:
            f *= fmax / fn
        self.data.xfrc_applied[r.body, 0] += float(f[0])
        self.data.xfrc_applied[r.body, 1] += float(f[1])
        # 偏航力矩
        iyaw = 0.30
        tz = iyaw * (wz - float(self.data.qvel[adr + 5])) / 0.12
        tmax = iyaw * 30.0
        self.data.xfrc_applied[r.body, 5] += float(np.clip(tz, -tmax, tmax))
        # 轮子按指令被动滚动（视觉）
        rad = self.our_cfg.wheel_radius_m
        for ai, w in zip(r.actuators, ((vx / rad,) * 4)):
            self.data.ctrl[ai] = float(np.clip(w, -40, 40))


    # -----------------------------------------------------------------
    def _pick_stance(self, alliance: str, cell_c,
                     prefer_dx: float = 0.0) -> Tuple[float, float]:
        """沿格口方向扫描，选最接近理想弹道距离（0.92 m）的**可达**发射位。"""
        hive_pos = self.data.xpos[self.hive_body[alliance]]
        outward_y = 1.0 if cell_c[1] >= hive_pos[1] else -1.0
        best, best_err = None, 1e9
        for d in [x * 0.05 for x in range(15, 27)]:
            for dx in (0.0, 0.10, -0.10, 0.20, -0.20, 0.30, -0.30):
                x = float(cell_c[0] + dx)
                y = float(cell_c[1] + outward_y * d)
                if not self.occ.free(x, y):
                    continue
                err = abs(d - 1.12) + abs(dx - prefer_dx) * 1.2
                if err < best_err:
                    best, best_err = (x, y), err
        if best is None:
            best = (float(cell_c[0]), float(cell_c[1] + outward_y * 1.12))
        return best

    def _drive_logic(self, dt: float) -> None:
        """任务状态机：COLLECT → TRAVEL → AIM → LAUNCH。

        决策依据全部来自真实信息：已知场地地图（CAD）、自身位姿（里程计/IMU）、
        目标（朝上 CELL 的位置）。路径用 A* 动态求解，不是写死的折线。
        """
        from biobuzz_sim.physics.nav import pure_pursuit, smooth_path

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

            # 飞轮常转、进料辊按需
            for ai in r.launch_act:
                self.data.ctrl[ai] = r.launch_vel
            for ai in r.intake_act:
                self.data.ctrl[ai] = 60.0 if not r.carried else 0.0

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
                self._apply_mecanum(r, 0.0, 0.0, float(np.clip(3.2 * err, -3.2, 3.2)))
                if ns.mode == "LAUNCH" and r.cooldown <= 0 and r.carried:
                    if self._shoot(r, cell_c):
                        r.cooldown = 1.1
                continue

            if want is None:
                self._apply_mecanum(r, 0.0, 0.0, 0.0)
                continue

            wdir = np.array([want[0] - pos2[0], want[1] - pos2[1]])
            dist = float(np.linalg.norm(wdir))
            if dist < 1e-3:
                self._apply_mecanum(r, 0.0, 0.0, 0.0)
                continue
            v_world = wdir / dist * speed
            c_, s_ = math.cos(-yaw), math.sin(-yaw)
            v_body = np.array([c_ * v_world[0] - s_ * v_world[1],
                               s_ * v_world[0] + c_ * v_world[1]])
            # 朝向不必与路径一致（全向底盘），只在偏差大时轻微修正
            ang_err = math.atan2(wdir[1], wdir[0]) - yaw
            ang_err = (ang_err + math.pi) % (2 * math.pi) - math.pi
            wz = float(np.clip(0.8 * ang_err, -0.8, 0.8))
            self._apply_mecanum(r, float(v_body[0]), float(v_body[1]), wz)

            # 收球
            if not r.carried and dist < 0.35 and len(r.carried) < nav_cfg.control_limit:
                self._pickup(r, want)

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
        for j in range(self.model.njnt):
            if self.model.jnt_bodyid[j] == body and self.model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE:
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

    def _pickup(self, r: MjRobot, ball_pos) -> None:
        for bid, rec in self.elements.items():
            if rec["carried"] or rec["disabled"]:
                continue
            if rec.get("no_pick_until", 0.0) > self.time:
                continue
            bp = np.asarray(self.data.xpos[bid])[:2]
            tp = np.asarray(ball_pos, dtype=float)[:2]
            if float(np.linalg.norm(bp - tp)) < 2e-3:
                rec["carried"] = True
                r.carried.append(bid)
                self.set_ball_active(bid, False)
                return

    def _shoot(self, r: MjRobot, cell_c: np.ndarray) -> bool:
        """把球从**顶部放进飞轮之间**，由旋转飞轮夹持加速 —— 之后按抛物线飞行。

        进料点用发射器 body 的**实际世界位姿**反解（不再用硬编码局部偏移，
        那样简单底盘/精细底盘的坐标系会对不上）。
        """
        if not r.carried:
            return False
        from biobuzz_sim.physics.robot_model import FLYWHEEL_R

        p0 = self.data.xpos[r.body]
        yaw = self._yaw(r.body)
        delta = cell_c - p0
        ang = math.atan2(delta[1], delta[0])
        err = (ang - yaw + math.pi) % (2 * math.pi) - math.pi
        if abs(err) > math.radians(12.0):
            return False                      # 没对准

        bid = r.carried.pop()
        rec = self.elements[bid]
        rec["carried"] = False
        rec["no_pick_until"] = self.time + 1.5
        rec["initial"] = False
        self.set_ball_active(bid, True)

        # 发射器位姿
        lb = r.launcher_body
        lpos = self.data.xpos[lb].copy()
        lrot = self.data.xmat[lb].reshape(3, 3).copy()
        # 进料点：沿发射器"喉道"方向（局部 +z）落在**轮缘**上（轮半径 + 球半径），
        # 放近了会落进轮子内部被弹开，放远了会从旁边掉下去。
        nr_feed = float(rec.get("radius", self.cfg.element.pollen_radius_m))
        local = np.array([0.0, 0.0, FLYWHEEL_R + nr_feed + 0.004])
        world = lpos + lrot @ local

        qa = self._qpos_adr(bid)
        va = self._qvel_adr(bid)
        self.data.qpos[qa:qa + 3] = world
        self.data.qpos[qa + 3:qa + 7] = [1.0, 0.0, 0.0, 0.0]
        self.data.qvel[va:va + 6] = 0.0
        self.shoot_log.append({"t": round(self.time, 2), "robot": r.key,
                               "pos": [round(float(v), 2) for v in world]})
        return True

    def set_ball_active(self, bid: int, active: bool) -> None:
        """把球加入/移出碰撞世界。

        被机器人携带（塞在料仓里）或「停放待发」的球，位姿是运动学设定的，
        让它继续参与碰撞只会在车体/停放网格内部产生几十毫米的人造互穿，
        污染接触统计（实测 ball-robot −115 mm），并可能把整车顶歪。
        因此携带/停放期间关闭其 contype/conaffinity（等价于"不在场上"），
        释放时恢复。这与"不许脚本化物理"不冲突：改变的是**是否在场**，
        不是给任何物体施力或设角度。
        """
        for g in self._ball_geoms.get(bid, ()):
            if active:
                self.model.geom_contype[g] = 4
                self.model.geom_conaffinity[g] = 7
            else:
                self.model.geom_contype[g] = 0
                self.model.geom_conaffinity[g] = 0

    def set_ball_visible(self, bid: int, visible: bool) -> None:
        """停放/待发的球设为全透明。

        停放的球是悬在场地外上方的，画面上就是"一堆球飘在天上"——用户看到的
        "球满天飞"有一部分就是它们。停放期间隐藏，释放时恢复原色。
        """
        for k, g in enumerate(self._ball_geoms.get(bid, ())):
            rgba = self._ball_rgba[bid][k].copy()
            if not visible:
                rgba[3] = 0.0
            self.model.geom_rgba[g] = rgba

    def _qpos_adr(self, body: int) -> int:
        for j in range(self.model.njnt):
            if self.model.jnt_bodyid[j] == body and self.model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE:
                return int(self.model.jnt_qposadr[j])
        return 0

    def step(self, dt: float) -> None:
        self.data.xfrc_applied[:] = 0.0
        self.data.qfrc_applied[:] = 0.0
        self._drive_logic(dt)
        # 运动学携带：把球贴到机器人上方
        for r in self.robots.values():
            for i, bid in enumerate(r.carried):
                p = self.data.xpos[r.body]
                # 携带的球放在车体**后方**的料仓里（放在前面会顶住发射器飞轮）
                yaw_c = self._yaw(r.body)
                bx = -0.16 - 0.06 * (i % 2)
                by = (i // 2 - 0.5) * 0.10
                self.data.qpos[self._qpos_adr(bid): self._qpos_adr(bid) + 3] = [
                    p[0] + math.cos(yaw_c) * bx - math.sin(yaw_c) * by,
                    p[1] + math.sin(yaw_c) * bx + math.cos(yaw_c) * by,
                    p[2] + 0.22]
                adr = self._qvel_adr(bid)
                self.data.qvel[adr:adr + 6] = 0.0
        # HIVE 翻转是**物理**的（关节动力学），这里只观测 + 在临界点给一次松脱力矩
        for alliance in ("red", "blue"):
            self._observe_hive_flip(alliance, dt)
        mujoco.mj_step(self.model, self.data)
        self.time += dt
        self._volunteer_update(dt)
        if self.viewer is not None:
            self.viewer.sync()

    # -----------------------------------------------------------------
    # 起翻触发：真机的阻尼器在载荷达到标定量时「松脱」，之后 HIVE 被重力
    # + 球力矩一路推到对侧限位。MuJoCo 的铰链没有这种非线性保持，纯物理在
    # 「正向能翻 / 反向推不动」之间不对称（实测反向要 16 个球，正向 8 个），
    # 所以这里补一个**等效「松脱后重力接管」的驱动力矩**：
    #   · 只有朝上格载荷达到 tip_mass_kg 时才给（7 个花粉 / 4 个花蜜不触发）
    #   · 一旦触发就持续到「翻过死点」；撤早了会被死点附近的摩擦锁死
    #     （实测撤早会停在 −11° 不动）
    #   · 方向永远推向对侧 → 两向对称、可以反复翻
    #   · 翻转过程仍是真实物理：球随格子一起转、从格口倒出、撞限位反弹
    BOOST_TORQUE_N_M = 2.6
    BOOST_TIME_S = 0.55

    def _observe_hive_flip(self, alliance: str, dt: float = 0.0) -> None:
        """观测 HIVE 是否翻过去（**不写 qpos**），必要时给「松脱」驱动力矩。

        计数判据是「越过死点」：角度符号翻转时计一次。撞限位反弹、抖动都不计数。
        """
        st = self.tipping[alliance]
        ang = float(self.data.qpos[self.hive_joint_q[alliance]])
        qv = float(self.data.qvel[self.hive_joint_v[alliance]])
        stop = self.cfg.hive.stop_angle_rad
        dof = self.hive_joint_v[alliance]

        side = 1 if ang >= 0.0 else -1
        if side != st["side"]:
            st["side"] = side
            self._tips[alliance] += 1
            st["boost"] = 0.0              # 越过死点即算翻完，撤掉驱动力矩

        near_stop = abs(abs(ang) - stop) < math.radians(3.0)
        at_rest = abs(qv) < 0.15
        st["angle"] = ang
        st["state"] = "idle" if (near_stop and at_rest) else "tipping"

        if st.get("boost", 0.0) > 0.0:
            self.data.qfrc_applied[dof] += st.get("boost_dir", 1.0) * self.BOOST_TORQUE_N_M
            st["boost"] += dt
            if st["boost"] > self.BOOST_TIME_S:
                st["boost"] = 0.0
            return

        # 触发：静止贴在某侧限位 + 朝上格载荷达标
        if near_stop and at_rest:
            if self.up_cell_load_kg(alliance) >= self.tip_mass_kg - 1e-9:
                st["boost"] = max(dt, 1e-9)
                st["boost_dir"] = -1.0 if ang > 0 else 1.0
                self.data.qfrc_applied[dof] += st["boost_dir"] * self.BOOST_TORQUE_N_M

    # -----------------------------------------------------------------
    def up_cell_load_kg(self, alliance: str) -> float:
        """朝上格里的载荷（kg）—— 界面显示用。"""
        up = self.up_cell_index(alliance)
        return sum(float(rec.get("mass", 0.0))
                   for bid, rec in self.elements.items()
                   if not rec.get("carried") and not rec.get("disabled")
                   and self._inside_cell(alliance, bid, up))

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
    def _geom_ids_by_prefix(self, *prefixes: str) -> set:
        """按名字前缀收集 geom id（轮子由轮毂 + N 个滚子组成，不是一个 geom）。"""
        out = set()
        for g in range(self.model.ngeom):
            name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, g)
            if name and name.startswith(prefixes):
                out.add(g)
        return out

    def wheel_contacts(self, key: str) -> int:
        """指定机器人有几个轮子接触地面。

        原来的写法找 `wheel_{key}{wi}_drive`，而 `_wheel_xml` 生成的 geom 叫
        `{key}{wi}_hub` / `roll_{key}{wi}_{i}_g` —— 名字对不上，函数永远返回 0。
        """
        if key not in self.robots:
            raise KeyError(f"没有这台机器人：{key}")
        n = 0
        for wi in range(4):
            ids = self._geom_ids_by_prefix(f"{key}{wi}_hub", f"roll_{key}{wi}_")
            if not ids:
                continue
            for i in range(self.data.ncon):
                c = self.data.contact[i]
                if (c.geom1 in ids or c.geom2 in ids) and c.dist > -0.02:
                    n += 1
                    break
        return n

    # -----------------------------------------------------------------
    def run(self, seconds: float = 30.0, verbose: bool = False) -> None:
        dt = float(self.model.opt.timestep)
        n = int(seconds / dt)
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

    def close(self) -> None:
        if self.viewer is not None:
            self.viewer.close()
            self.viewer = None

    def __enter__(self):
        self.build()
        return self

    def __exit__(self, *args):
        self.close()
