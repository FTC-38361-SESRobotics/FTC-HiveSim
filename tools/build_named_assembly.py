"""按 STEP 零件名分类，生成可进 MuJoCo 的装配（不做整包碎面减面）。

零件角色（goBILDA SKU / 装配名）：
  结构：型材、板、间隔柱、轴承座 —— 凸包碰撞，固定在车架
  紧固件：螺钉螺母扎带 —— 只显示，不参与接触（螺纹不是比赛里的自由度）
  电气：电机、舵机、标签 —— 固定视觉 + 质量，不参与轮地接触
  麦轮：3625 及滚子 —— 轮毂铰链 + 每个滚子一根自由转轴，橡胶胶囊接触
  进料轮 / 飞轮：3613 / 3626 —— 自己的铰链

网格仍是各实体自己的三角化；只在单件面数过高时做保边简化，并检查包围盒。
"""
from __future__ import annotations

import json
import re
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
GLB = Path(r"C:\Temp\cascadio\assembly_parts.glb")
OUT = (ROOT / "src/biobuzz_sim/assets/robots/gobilda_starterbot_mecanum"
       / "meshes" / "named")

_TRAIL = re.compile(r"_\d+$")


def base_name(name: str) -> str:
    return _TRAIL.sub("", name)


def classify(name: str) -> str:
    b = base_name(name)
    bl = b.lower()
    if b.startswith("3626") or "hogback" in bl:
        return "flywheel"
    if b.startswith("3613") or "gecko" in bl:
        return "intake"
    if b.startswith("3625") or b in {
        "ROLLER", "ROLLERS", "Roller", "RollerTire", "RollerCore",
        "Plate", "PLATE", "Core", "SOLID", "PAINT", "HARDWARE", "Shim",
        "Pin", "OD", "ID",
    }:
        return "wheelish"
    if b.startswith(("2800", "2812", "2822", "2824")) or bl in {
        "screw", "zip ties", "patch",
    }:
        return "fastener"
    if b.startswith(("5203", "5103", "5000", "2000")) or b in {
        "Labels", "JST-XH-4POS-VERT (1)", "Plastic (1)", "Wire Seal",
        "Topcase", "Midcase", "Botcase", "endcap", "base",
        "H25T Spline", "2000 Series Servo",
    } or "label" in bl or "motor" in bl or "gearbox" in bl:
        return "electrical"
    if b.startswith((
        "1120", "1121", "1143", "1201", "1205", "1222", "1309", "1310",
        "1501", "1502", "1516", "1522", "1611", "1805", "1910", "2106",
        "2110", "2302", "2303", "2806", "2807", "2920", "3100",
    )):
        return "structure"
    return "structure"


def _pca_axis(vertices: np.ndarray) -> np.ndarray:
    c = vertices.mean(axis=0)
    x = vertices - c
    cov = np.cov(x.T)
    w, v = np.linalg.eigh(cov)
    axis = v[:, int(np.argmin(w))]
    if axis[2] < 0:
        axis = -axis
    n = np.linalg.norm(axis) or 1.0
    return axis / n


def _quat_from_z(axis: np.ndarray) -> np.ndarray:
    """Quaternion wxyz rotating local +Z onto axis."""
    a = np.asarray(axis, dtype=float)
    a = a / (np.linalg.norm(a) or 1.0)
    z = np.array([0.0, 0.0, 1.0])
    c = float(np.dot(z, a))
    if c > 0.999999:
        return np.array([1.0, 0.0, 0.0, 0.0])
    if c < -0.999999:
        return np.array([0.0, 1.0, 0.0, 0.0])
    v = np.cross(z, a)
    q = np.array([1.0 + c, v[0], v[1], v[2]])
    return q / np.linalg.norm(q)


def _simplify(mesh, target: int):
    if len(mesh.faces) <= target:
        return mesh
    import pyfqmr
    import trimesh
    simp = pyfqmr.Simplify()
    simp.setMesh(np.asarray(mesh.vertices, dtype=np.float64),
                 np.asarray(mesh.faces, dtype=np.uint32))
    simp.simplify_mesh(target_count=int(target), aggressiveness=5,
                       preserve_border=True, verbose=False)
    v, f, _n = simp.getMesh()
    out = trimesh.Trimesh(vertices=v, faces=f, process=False)
    # 包围盒对角变化超过 4% 就放弃简化，保住外形
    d0 = float(np.linalg.norm(mesh.extents))
    d1 = float(np.linalg.norm(out.extents)) or 1.0
    if abs(d0 - d1) / d0 > 0.04:
        return mesh
    return out


def _export_obj(mesh, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    mesh.export(path)


def main() -> None:
    import trimesh

    if not GLB.is_file():
        raise SystemExit(f"missing {GLB}")
    print("load glb", flush=True)
    scene = trimesh.load(GLB, force="scene")
    parts = []
    for node in scene.graph.nodes_geometry:
        transform, geom_name = scene.graph.get(node)
        mesh = scene.geometry[geom_name].copy()
        mesh.apply_transform(transform)
        if len(mesh.faces) < 8:
            continue
        ext = np.asarray(mesh.extents, dtype=float)
        if float(np.max(ext)) < 0.004:
            continue
        c = mesh.vertices.mean(axis=0)
        parts.append({
            "name": geom_name,
            "kind": classify(geom_name),
            "mesh": mesh,
            "center": c,
            "ext": ext,
        })
    print(f"parts {len(parts)}", flush=True)
    from collections import Counter
    print(Counter(p["kind"] for p in parts), flush=True)

    wheels = [p for p in parts if p["kind"] == "wheelish"
              and base_name(p["name"]).startswith("3625")]
    if len(wheels) < 4:
        # 用大尺寸轮毂件聚类
        wheels = [p for p in parts if p["kind"] == "wheelish"
                  and float(np.max(p["ext"])) > 0.06]
    centers = np.stack([p["center"] for p in wheels]) if wheels else np.zeros((0, 3))
    # 4 个轮心：按 xy 分四簇
    wheel_centers = []
    if len(centers):
        # 取 xy 极值附近的代表点
        xy = centers[:, :2]
        seeds = [
            xy[np.argmax(xy[:, 0] + xy[:, 1])],
            xy[np.argmax(xy[:, 0] - xy[:, 1])],
            xy[np.argmax(-xy[:, 0] + xy[:, 1])],
            xy[np.argmax(-xy[:, 0] - xy[:, 1])],
        ]
        for s in seeds:
            d = np.linalg.norm(xy - s, axis=1)
            wheel_centers.append(centers[int(np.argmin(d))])
    wheel_centers = np.asarray(wheel_centers, dtype=float) if wheel_centers else np.zeros((0, 3))
    print("wheel centers", wheel_centers, flush=True)

    def nearest_wheel(c):
        if len(wheel_centers) == 0:
            return -1
        d = np.linalg.norm(wheel_centers[:, :2] - c[:2], axis=1)
        i = int(np.argmin(d))
        return i if d[i] < 0.09 else -1

    # 车头 = intake 质心方向
    intakes = [p for p in parts if p["kind"] == "intake"]
    if intakes:
        front = np.mean([p["center"] for p in intakes], axis=0)
    else:
        front = np.array([1.0, 0.0, 0.0])
    origin_xy = np.mean(wheel_centers[:, :2], axis=0) if len(wheel_centers) else np.zeros(2)
    fwd = front[:2] - origin_xy
    yaw = float(np.arctan2(fwd[1], fwd[0]))
    c, s = np.cos(-yaw), np.sin(-yaw)
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], dtype=float)

    def to_chassis(v):
        return (v - np.array([origin_xy[0], origin_xy[1], 0.0])) @ R.T

    for p in parts:
        p["mesh"].vertices = to_chassis(p["mesh"].vertices)
        p["center"] = to_chassis(p["center"])
    if len(wheel_centers):
        wheel_centers = to_chassis(wheel_centers)

    # 地面：轮最低点对齐 z=0 为轮底，车架原点放在地面高度 0 处的几何中心
    all_z = np.concatenate([p["mesh"].vertices[:, 2] for p in parts])
    z0 = float(np.min(all_z))
    for p in parts:
        p["mesh"].vertices[:, 2] -= z0
        p["center"][2] -= z0
    if len(wheel_centers):
        wheel_centers[:, 2] -= z0

    slot_of = {(1, 1): 0, (1, -1): 1, (-1, 1): 2, (-1, -1): 3}
    OUT.mkdir(parents=True, exist_ok=True)
    visuals = []
    collisions = []
    rollers = [[] for _ in range(4)]
    fly = None
    intake = None

    for i, p in enumerate(parts):
        kind = p["kind"]
        wi = nearest_wheel(p["center"]) if kind == "wheelish" else -1
        mesh = p["mesh"]
        if kind == "fastener":
            mesh = _simplify(mesh, 350)
            rel = f"fast_{i}.obj"
            _export_obj(mesh, OUT / rel)
            visuals.append({"file": rel, "class": "fastener"})
            continue
        if kind == "electrical":
            mesh = _simplify(mesh, 2500)
            rel = f"elec_{i}.obj"
            _export_obj(mesh, OUT / rel)
            visuals.append({"file": rel, "class": "electrical"})
            continue
        if kind == "flywheel":
            mesh = _simplify(mesh, 4000)
            axis = _pca_axis(mesh.vertices)
            c0 = mesh.vertices.mean(axis=0)
            mesh.vertices -= c0
            rel = f"fly_{i}.obj"
            _export_obj(mesh, OUT / rel)
            fly = {"file": rel, "center": c0.tolist(), "axis": axis.tolist()}
            continue
        if kind == "intake":
            mesh = _simplify(mesh, 4000)
            axis = _pca_axis(mesh.vertices)
            c0 = mesh.vertices.mean(axis=0)
            mesh.vertices -= c0
            rel = f"intake_{i}.obj"
            _export_obj(mesh, OUT / rel)
            intake = {"file": rel, "center": c0.tolist(), "axis": axis.tolist()}
            continue
        if kind == "wheelish" and wi >= 0 and base_name(p["name"]) in {
            "ROLLER", "Roller", "RollerTire", "RollerCore", "ROLLERS",
        }:
            axis = _pca_axis(mesh.vertices)
            # 半径：垂直于轴的均方根
            c0 = mesh.vertices.mean(axis=0)
            d = mesh.vertices - c0
            along = d @ axis
            radial = np.linalg.norm(d - np.outer(along, axis), axis=1)
            radius = float(np.percentile(radial, 90))
            length = float(np.percentile(np.abs(along), 95) * 2)
            if radius < 0.004 or radius > 0.03:
                continue
            rollers[wi].append({
                "center": c0.tolist(),
                "axis": axis.tolist(),
                "radius": radius,
                "length": max(length, 0.01),
            })
            continue
        if kind == "wheelish":
            mesh = _simplify(mesh, 3000)
            if 0 <= wi < len(wheel_centers):
                mesh.vertices -= wheel_centers[wi]
            rel = f"whub_{wi}_{i}.obj"
            _export_obj(mesh, OUT / rel)
            slot = None
            if 0 <= wi < len(wheel_centers):
                c = wheel_centers[wi]
                slot = slot_of[(1 if c[0] >= 0 else -1, 1 if c[1] >= 0 else -1)]
            visuals.append({"file": rel, "class": "wheel", "wheel": slot})
            continue
        # structure
        mesh = _simplify(mesh, 3500)
        rel = f"struct_{i}.obj"
        _export_obj(mesh, OUT / rel)
        visuals.append({"file": rel, "class": "structure"})
        try:
            hull = mesh.convex_hull
            if len(hull.faces) >= 4 and float(hull.volume) > 1e-7:
                hrel = f"col_{i}.obj"
                _export_obj(hull, OUT / hrel)
                collisions.append({"file": hrel})
        except Exception:
            pass

    # 轮序：0 LF(+X+Y) 1 RF(+X-Y) 2 LB(-X+Y) 3 RB(-X-Y)
    wcent = [None] * 4
    rollers_ord = [[] for _ in range(4)]
    for i, c in enumerate(wheel_centers[:4]):
        key = (1 if c[0] >= 0 else -1, 1 if c[1] >= 0 else -1)
        slot = slot_of[key]
        wcent[slot] = c.tolist()
        if i < len(rollers):
            rollers_ord[slot] = rollers[i]
    wcent = [c for c in wcent if c is not None]
    rollers = rollers_ord

    manifest = {
        "source": "3200-2627-0004 per-part tessellation",
        "yaw_align_rad": yaw,
        "z_shift": z0,
        "wheel_centers": wcent,
        "rollers": rollers,
        "visuals": visuals,
        "collisions": collisions,
        "flywheel": fly,
        "intake": intake,
        "notes": (
            "Per-part solids. Fasteners visual-only. "
            "Rollers are free hinges with rubber capsules. "
            "Structure collision is the convex hull of each solid, "
            "not a voxel blob and not a whole-assembly QEM."
        ),
    }
    (OUT / "manifest.json").write_text(
        json.dumps(manifest, indent=2), encoding="utf-8")
    print("wrote", OUT, "visuals", len(visuals), "cols", len(collisions),
          "rollers", [len(r) for r in rollers], flush=True)


if __name__ == "__main__":
    main()
