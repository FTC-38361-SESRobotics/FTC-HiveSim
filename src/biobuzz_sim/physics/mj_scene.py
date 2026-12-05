"""
BIOBUZZ 渲染资产装配（MuJoCo 视觉层）

把 `tools/build_step_meshes.py` 产出的分类网格（地砖 / 标线 / 围墙 / A 型框架 /
花）和 `tools/build_hive_visuals.py` 产出的 HIVE 网格装进 MJCF：

- 所有网格都是**纯视觉**（`contype=0 conaffinity=0`），不参与碰撞，
  因此不影响物理速度
- 颜色取 CAD 的 COLOUR_RGB（manifest 里记录），不额外配色
- HIVE 网格已相对枢轴居中，直接挂在 HIVE body 下，跟着铰链一起转
"""
from __future__ import annotations

import json
from pathlib import Path
from typing import Dict, List, Tuple

FIELD_DIR = Path(__file__).resolve().parent.parent / "assets" / "field"
HIVE_DIR = FIELD_DIR / "hive_lo"

# 场地里要画的组件（HIVE 由 HIVE body 自己画，避免重复）
FIELD_COMPONENTS = {"tiles", "lines", "perimeter", "frame", "flowers"}
HIVE_COMPONENTS = {"red_hive", "blue_hive"}


def _f(v: float) -> str:
    return f"{float(v):.6g}"


def load_manifest(path: Path) -> List[dict]:
    data = json.loads(path.read_text(encoding="utf-8"))
    return data.get("meshes", [])


def _mesh_block(name: str, file: Path, color, scale: Tuple[float, float, float] = (1, 1, 1)) -> str:
    return (f'    <mesh name="{name}" file="{file.as_posix()}" '
            f'scale="{_f(scale[0])} {_f(scale[1])} {_f(scale[2])}"/>')


def _material_block(name: str, color, hive: bool = False) -> str:
    """生成 MuJoCo material 定义。

    `hive=True` 只对**透明的框**生效（见下）。其余 HIVE 部件必须是实心的，
    否则轴承、杆子、螺栓会一起变半透明、三角面糊成一片。
    """
    r, g, b, a = color
    if hive:
        # CAD 里 HIVE 有三个颜色组，用途不同：
        #   · 灰 0.902（~20k 三角面）—— 就是那 4 个**外壳框**，要半透明；
        #   · 红/蓝主体（~443k 三角面）—— 轴承、转轴、螺栓等精细结构，**必须实心**；
        #   · 白（568 三角面）—— 小垫片，实心。
        # 2026-12-05 修：原来整个 hive 一律 a=0.12，导致轴承等部件
        # 一起变透明、三角面显示异常（用户反馈）。
        is_frame = abs(r - 0.902) < 1e-3 and abs(g - 0.902) < 1e-3 \
            and abs(b - 0.902) < 1e-3
        if is_frame:
            a = 0.12          # 与 biobuzz_model（sandbox）完全一致
            specular = "0.05"  # 低镜面，哑光/磨砂
            shininess = "0.10"
        else:
            a = 1.0            # 实心：轴承/杆子/螺栓
            specular = "0.15"
            shininess = "0.25"
    else:
        specular = "0.15"
        shininess = "0.25"
    return (f'    <material name="{name}" rgba="{_f(r)} {_f(g)} {_f(b)} {_f(a)}" '
            f'specular="{specular}" shininess="{shininess}"/>')


def build_field_assets(include_hives: bool = False) -> Tuple[str, str]:
    """返回 (asset 段, geom 段)。"""
    meshes = load_manifest(FIELD_DIR / "manifest.json")
    if include_hives:
        allow = FIELD_COMPONENTS | HIVE_COMPONENTS
    else:
        allow = FIELD_COMPONENTS

    mesh_lines: List[str] = []
    mat_lines: List[str] = []
    geom_lines: List[str] = []
    seen_mat: Dict[str, str] = {}

    for i, m in enumerate(meshes):
        comp = m.get("component", "")
        if comp not in allow:
            continue
        obj = FIELD_DIR / m["obj"]
        if not obj.is_file():
            continue
        color = m.get("color", [0.7, 0.7, 0.7, 1.0])
        key = ",".join(f"{c:.3f}" for c in color)
        if key not in seen_mat:
            mat_name = f"mat_field_{len(seen_mat)}"
            seen_mat[key] = mat_name
            mat_lines.append(_material_block(mat_name, color))
        mat_name = seen_mat[key]
        mname = f"mesh_field_{i}"
        mesh_lines.append(_mesh_block(mname, obj, color))
        geom_lines.append(
            f'    <geom type="mesh" mesh="{mname}" material="{mat_name}" '
            'contype="0" conaffinity="0" group="1"/>'
        )

    assets = "  <asset>\n" + "\n".join(mat_lines + mesh_lines) + "\n  </asset>"
    geoms = "\n".join(geom_lines)
    return assets, geoms


def build_hive_assets() -> Tuple[str, str, str]:
    """返回 HIVE 的 (asset 段, red geom 段, blue geom 段)。"""
    mesh_path = HIVE_DIR / "manifest_hive.json"
    if not mesh_path.is_file():
        return "  <asset></asset>", "", ""
    meshes = load_manifest(mesh_path)

    mesh_lines: List[str] = []
    mat_lines: List[str] = []
    by_comp: Dict[str, List[str]] = {"red_hive": [], "blue_hive": []}
    seen_mat: Dict[str, str] = {}

    for i, m in enumerate(meshes):
        comp = m.get("component", "")
        if comp not in by_comp:
            continue
        obj = HIVE_DIR / m["obj"]
        if not obj.is_file():
            continue
        color = m.get("color", [0.7, 0.7, 0.7, 1.0])
        key = ",".join(f"{c:.3f}" for c in color)
        if key not in seen_mat:
            mat_name = f"mat_hive_{len(seen_mat)}"
            seen_mat[key] = mat_name
            mat_lines.append(_material_block(mat_name, color, hive=True))
        mat_name = seen_mat[key]
        mname = f"mesh_hive_{i}"
        mesh_lines.append(_mesh_block(mname, obj, color))
        # 蓝色 HIVE 的机身已经绕 z 转了 π（CAD 实测：两侧是 180° 旋转对称），
        # 网格必须反向补偿朝向，否则视觉会跟着转 180°。
        # Rz(π)·Rx(60°) 的四元数 = (w,x,y,z) = (0, 0, 0.5, 0.8660254)。
        #
        # 2026-12-05 修：这里原来还有一个 pos="0 0.076 0" 的平移补偿，
        # 那是**修正蓝方机身尚未旋转时代**的历史遗留。机身转 π 之后，
        # 该补偿把视觉网格整体推偏（实测 Δy=-6.5cm、Δz=+3.8cm），
        # 导致「蓝色 HIVE 的旋转轴不在杆子上」。
        # 用迭代求解验证：去掉平移后，蓝色 bbox 与红色的 180° 镜像
        # 误差 < 0.1 mm —— 也就是说**根本不需要任何平移**。
        if comp == "red_hive":
            rot, off = '', ''
        else:
            rot = ' quat="0 0 0.5 0.8660254"'
            off = ''
        by_comp[comp].append(
            f'      <geom type="mesh" mesh="{mname}" material="{mat_name}"{rot}{off} '
            'contype="0" conaffinity="0" group="1" castshadow="false"/>'
        )

    assets = "  <asset>\n" + "\n".join(mat_lines + mesh_lines) + "\n  </asset>"
    return assets, "\n".join(by_comp["red_hive"]), "\n".join(by_comp["blue_hive"])
