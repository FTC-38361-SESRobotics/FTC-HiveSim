"""按零件名装配的 StarterBot（meshes/named/manifest.json）。

视觉网格来自各实体自己的三角化。碰撞是每个结构件的凸包。
麦轮滚子是独立铰链 + 橡胶胶囊，接触力由求解器算，不靠脚本灌速度。

visual_lod:
  full — 结构/电气/紧固件全画（机构台）
  ops  — 跳过紧固件与电气视觉，少加载 mesh（比赛大屏物理世界）
"""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Iterable, Optional, Set

from biobuzz_sim.physics.robot_mass import named_mass_split

_DIR = (Path(__file__).resolve().parents[1]
        / "assets" / "robots" / "gobilda_starterbot_mecanum" / "meshes" / "named")
_WHEEL_DIR = _DIR.parent / "parts"
# 俯视 X 型：左前/右后同一斜向，右前/左后相反
_SLANT = (1.0, -1.0, -1.0, 1.0)
_GRIP = ("wheel_LF.obj", "wheel_RF.obj", "wheel_LB.obj", "wheel_RB.obj")
_WHEEL_R = 0.052
_ROLLER_R = 0.010
_N_ROLLERS = 12
_OPS_SKIP_CLASS = frozenset({"fastener", "electrical"})
# 接触偏软：硬 solref 会把 A 架冲量弹成飞车；橡胶/场砖不该像刚体
_ROLLER_SOLREF = 'solref="0.014 1" solimp="0.9 0.95 0.001"'
_STRUCT_SOLREF = 'solref="0.012 1" solimp="0.9 0.95 0.001"'


def manifest_path() -> Path:
    return _DIR / "manifest.json"


def ready() -> bool:
    """清单 + 至少一枚网格才启用。公开仓 gitignore *.obj，无网格时回退简单底盘。"""
    if not manifest_path().is_file():
        return False
    return any(_DIR.glob("*.obj"))


def load() -> Optional[dict]:
    if not ready():
        return None
    return json.loads(manifest_path().read_text(encoding="utf-8"))


def _visual_files(man: dict, visual_lod: str) -> Iterable[dict]:
    for v in man.get("visuals") or []:
        cls = v.get("class")
        if cls == "wheel":
            continue
        if visual_lod == "ops" and cls in _OPS_SKIP_CLASS:
            continue
        yield v


def asset_xml(visual_lod: str = "full") -> str:
    man = load()
    if not man:
        return ""
    files: list[str] = []
    for v in _visual_files(man, visual_lod):
        files.append(v["file"])
    for c in man.get("collisions") or []:
        files.append(c["file"])
    fly = man.get("flywheel")
    if fly and fly.get("file"):
        files.append(fly["file"])
    # intake 运行时用圆柱，不必注册 CAD intake mesh
    lines = ["  <asset>"]
    seen: Set[str] = set()
    for fn in files:
        if fn in seen:
            continue
        seen.add(fn)
        path = (_DIR / fn).resolve()
        if not path.is_file():
            continue
        # legacy：不要按惯性主轴扭转网格，否则辊子一转就会画圆摇摆
        lines.append(
            f'    <mesh name="nm_{fn}" inertia="legacy" file="{path.as_posix()}"/>')
    for i, fn in enumerate(_GRIP):
        path = (_WHEEL_DIR / fn).resolve()
        if path.is_file():
            lines.append(
                f'    <mesh name="nm_grip{i}" inertia="legacy" file="{path.as_posix()}"/>')
    lines.append("  </asset>")
    return "\n".join(lines) if len(lines) > 2 else ""


def _roller_pose(i: int, n: int, slant: float):
    """轮平面内第 i 个滚子：轴相对轮轴成 45°。返回 (pos, axis)。"""
    th = 2.0 * math.pi * i / n
    rad = _WHEEL_R - _ROLLER_R
    pos = (rad * math.cos(th), 0.0, rad * math.sin(th))
    tx, tz = -math.sin(th), math.cos(th)
    c45 = math.cos(math.pi / 4)
    s45 = math.sin(math.pi / 4)
    axis = (c45 * tx, slant * s45, c45 * tz)
    return pos, axis


def body_xml(key: str, name: str, x: float, y: float,
             color, fmt, visual_lod: str = "full", yaw_deg: float = 0.0) -> str:
    man = load()
    if not man:
        raise RuntimeError("named assembly manifest missing")
    f = fmt
    # 网格最低点在 z=0；地板在 z=-0.02
    spawn_z = -0.02
    cr, cg, cb = color[0], color[1], color[2]
    intakes = list(man.get("intakes") or [])
    if not intakes and man.get("intake"):
        intakes = [man["intake"]]
    n_int = max(1, len(intakes))
    ms = named_mass_split(n_rollers_per_wheel=_N_ROLLERS, n_wheels=4,
                          n_intakes=n_int)
    vis = 'contype="0" conaffinity="0" group="0" mass="0"'
    # 接触位（MuJoCo 规则是 (ct1&ca2)|(ct2&ca1)）：
    #   bit1=2  结构 mesh ↔ 场地(墙/A架 bit3=8)
    #   bit4=16 保险杠 ↔ 保险杠（车-车）；场地 ca 含 16 时也可蹭墙
    # 碎 mesh 互碰会「黏连」，故 mesh 的 ca 不含 2/16。
    struct_col = (
        f'contype="2" conaffinity="8" group="3" mass="0" '
        f'friction="0.45" {_STRUCT_SOLREF}')
    bumper = (
        f'contype="16" conaffinity="16" group="3" mass="0" '
        f'friction="0.35 0.05 0.001" {_STRUCT_SOLREF}')
    half = math.radians(float(yaw_deg)) * 0.5
    qw, qz = math.cos(half), math.sin(half)
    lines = [
        f'    <body name="{name}" pos="{f(x)} {f(y)} {f(spawn_z)}" '
        f'quat="{f(qw)} 0 0 {f(qz)}">',
        "      <freejoint/>",
        f'      <inertial pos="0 0 {f(ms.com_z_m)}" mass="{f(ms.chassis_kg)}" '
        f'diaginertia="{f(ms.ix)} {f(ms.iy)} {f(ms.iz)}"/>',
    ]
    for v in _visual_files(man, visual_lod):
        rgba = {
            "structure": f"{f(cr)} {f(cg)} {f(cb)} 1",
            "electrical": "0.12 0.12 0.14 1",
            "fastener": "0.55 0.55 0.58 1",
        }.get(v.get("class"), "0.7 0.7 0.72 1")
        lines.append(
            f'      <geom type="mesh" mesh="nm_{v["file"]}" rgba="{rgba}" {vis}/>')
    for c in man.get("collisions") or []:
        lines.append(
            f'      <geom type="mesh" mesh="nm_{c["file"]}" rgba="0 0 0 0" {struct_col}/>')
    # 外包络 ≈0.452；底边抬高，不铲地
    sh, st, hz, cz = 0.220, 0.012, 0.055, 0.078
    for sy in (+1.0, -1.0):
        lines.append(
            f'      <geom name="{name}_bump_y{sy:+.0f}" type="box" '
            f'pos="0 {f(sy * (sh - st))} {f(cz)}" '
            f'size="{f(sh)} {f(st)} {f(hz)}" rgba="0 0 0 0" {bumper}/>')
    for sx in (+1.0, -1.0):
        lines.append(
            f'      <geom name="{name}_bump_x{sx:+.0f}" type="box" '
            f'pos="{f(sx * (sh - st))} 0 {f(cz)}" '
            f'size="{f(st)} {f(sh)} {f(hz)}" rgba="0 0 0 0" {bumper}/>')

    centers = man.get("wheel_centers") or []
    half = 0.014
    hub_i = ms.wheel_hub_kg * 0.002
    roll_i = ms.roller_kg * 3e-4
    for wi, cen in enumerate(centers[:4]):
        wn = f"wheel_{key}{wi}"
        slant = _SLANT[wi]
        lines.append(
            f'      <body name="{wn}" pos="{f(cen[0])} {f(cen[1])} {f(cen[2])}">')
        lines.append(
            f'        <joint name="{wn}_j" type="hinge" axis="0 1 0" '
            'damping="0.02" armature="0.002"/>')
        lines.append(
            f'        <inertial pos="0 0 0" mass="{f(ms.wheel_hub_kg)}" '
            f'diaginertia="{f(hub_i*2)} {f(hub_i)} {f(hub_i*2)}"/>')
        # 总装碎片轮毂不再使用。GripForce 网格只做外观，接触是下面这一圈 45° 滚子。
        if (_WHEEL_DIR / _GRIP[wi]).is_file():
            lines.append(
                f'        <geom type="mesh" mesh="nm_grip{wi}" '
                f'rgba="0.18 0.18 0.2 1" {vis}/>')
        for ri in range(_N_ROLLERS):
            (px, py, pz), (ax, ay, az) = _roller_pose(ri, _N_ROLLERS, slant)
            lines.append(
                f'        <body name="{wn}_r{ri}" pos="{f(px)} {f(py)} {f(pz)}">')
            lines.append(
                f'          <joint name="{wn}_r{ri}_j" type="hinge" '
                f'axis="{f(ax)} {f(ay)} {f(az)}" damping="0.0004" armature="1e-5"/>')
            lines.append(
                f'          <inertial pos="0 0 0" mass="{f(ms.roller_kg)}" '
                f'diaginertia="{f(roll_i)} {f(roll_i)} {f(roll_i)}"/>')
            lines.append(
                f'          <geom name="{wn}_r{ri}_g" type="capsule" size="{f(_ROLLER_R)}" '
                f'fromto="{f(-half*ax)} {f(-half*ay)} {f(-half*az)} '
                f'{f(half*ax)} {f(half*ay)} {f(half*az)}" '
                f'friction="1.05 0.02 0.001" {_ROLLER_SOLREF} '
                'rgba="0.22 0.22 0.24 1" '
                'contype="4" conaffinity="1"/>')
            lines.append("        </body>")
        lines.append("      </body>")

    for ii, intake in enumerate(intakes):
        c = intake["center"]
        ax = intake["axis"]
        lines.append(
            f'      <body name="intake_{key}{ii}_b" pos="{f(c[0])} {f(c[1])} {f(c[2])}">')
        lines.append(
            f'        <joint name="intake_{key}{ii}" type="hinge" '
            f'axis="{f(ax[0])} {f(ax[1])} {f(ax[2])}" damping="0.02" '
            'armature="0.003"/>')
        ii_m = ms.intake_kg
        lines.append(
            f'        <inertial pos="0 0 0" mass="{f(ii_m)}" '
            f'diaginertia="{f(ii_m*0.0015)} {f(ii_m*0.0006)} {f(ii_m*0.0015)}"/>')
        # 网格两侧轮心不共线，转起来轮廓会左右晃。改成绕轴的圆柱，再用四条对称色条显示转动。
        half_y = 0.0507 if intake.get("side") == "R" else 0.0367
        lines.append(
            f'        <geom name="intake_{key}{ii}_g" type="cylinder" '
            f'size="{f(0.024)} {f(half_y)}" euler="1.5707963 0 0" '
            f'rgba="0.95 0.45 0.12 1" {vis}/>')
        for sx, sz in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            lines.append(
                f'        <geom type="box" pos="{f(0.02*sx)} 0 {f(0.02*sz)}" '
                f'size="0.0025 {f(half_y)} 0.0025" rgba="0.15 0.12 0.1 1" {vis}/>')
        lines.append("      </body>")

    fly = man.get("flywheel")
    if fly:
        c = fly["center"]
        ax = fly["axis"]
        fm = ms.flywheel_kg
        lines.append(
            f'      <body name="launcher_{key}" pos="{f(c[0])} {f(c[1])} {f(c[2])}">')
        lines.append(
            f'        <joint name="launch_{key}0" type="hinge" '
            f'axis="{f(ax[0])} {f(ax[1])} {f(ax[2])}" damping="0.001"/>')
        lines.append(
            f'        <inertial pos="0 0 0" mass="{f(fm)}" '
            f'diaginertia="{f(fm*0.0015)} {f(fm*0.0008)} {f(fm*0.0015)}"/>')
        lines.append(
            f'        <geom name="launch_{key}0_g" type="mesh" mesh="nm_{fly["file"]}" '
            f'rgba="0.85 0.2 0.15 1" {vis}/>')
        lines.append("      </body>")

    lines.append("    </body>")
    return "\n".join(lines)
