"""把总装里的 Gecko 进料轮收成左右两根可转的辊。"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import trimesh

from tools.build_named_assembly import classify

ROOT = Path(__file__).resolve().parents[1]
GLB = Path(r"C:\Temp\cascadio\assembly_parts.glb")
NAMED = (ROOT / "src/biobuzz_sim/assets/robots/gobilda_starterbot_mecanum"
         / "meshes" / "named")
MANIFEST = NAMED / "manifest.json"


def _simplify(mesh, target: int):
    import pyfqmr
    if len(mesh.faces) <= target:
        return mesh
    simp = pyfqmr.Simplify()
    simp.setMesh(np.asarray(mesh.vertices, dtype=np.float64),
                 np.asarray(mesh.faces, dtype=np.uint32))
    simp.simplify_mesh(target_count=int(target), aggressiveness=6,
                       preserve_border=True, verbose=False)
    v, f, _n = simp.getMesh()
    return trimesh.Trimesh(vertices=v, faces=f, process=False)


def main() -> None:
    man = json.loads(MANIFEST.read_text(encoding="utf-8"))
    scene = trimesh.load(GLB, force="scene")
    wheels, intakes = [], []
    for node in scene.graph.nodes_geometry:
        transform, name = scene.graph.get(node)
        kind = classify(name)
        geom = scene.geometry[name]
        if kind == "wheelish" and float(np.max(geom.extents)) >= 0.06:
            v = trimesh.transform_points(geom.vertices, transform)
            wheels.append(v.mean(0))
        elif kind == "intake" and len(geom.faces) > 20000:
            v = trimesh.transform_points(geom.vertices, transform)
            mesh = geom.copy()
            mesh.apply_transform(transform)
            intakes.append((name, mesh))
    wc = np.stack(wheels)
    xy = wc[:, :2]
    seeds = [
        xy[np.argmax(xy[:, 0] + xy[:, 1])],
        xy[np.argmax(xy[:, 0] - xy[:, 1])],
        xy[np.argmax(-xy[:, 0] + xy[:, 1])],
        xy[np.argmax(-xy[:, 0] - xy[:, 1])],
    ]
    centers = [wc[int(np.argmin(np.linalg.norm(xy - s, axis=1)))] for s in seeds]
    origin = np.mean(centers, axis=0)[:2]
    front = np.mean([m.vertices.mean(0) for _n, m in intakes], axis=0)
    yaw = float(np.arctan2(front[1] - origin[1], front[0] - origin[0]))
    c, s = np.cos(-yaw), np.sin(-yaw)
    rot = np.eye(4)
    rot[:3, :3] = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    shift = np.eye(4)
    shift[:3, 3] = [-origin[0], -origin[1], -float(man["z_shift"])]
    # 先旋转再减 z：与 build_named_assembly 的 (v-origin)@R.T 再减 z0 一致
    xform = shift @ rot
    # rot is R, (v-o)@R.T = R@(v-o). shift then subtracts origin in world before rot?
    # Correct: p = R @ (v - origin_xy) ; p.z -= z0
    # Matrix on column vectors: T = Tz @ R @ To
    to = np.eye(4)
    to[:3, 3] = [-origin[0], -origin[1], 0.0]
    tz = np.eye(4)
    tz[2, 3] = -float(man["z_shift"])
    xform = tz @ rot @ to

    groups = {"L": [], "R": []}
    for name, mesh in intakes:
        if not name.startswith("3613-4008"):
            continue
        mesh.apply_transform(xform)
        y = float(mesh.vertices.mean(0)[1])
        groups["L" if y >= 0 else "R"].append(mesh)

    intakes_out = []
    for side, meshes in groups.items():
        if not meshes:
            continue
        # 各片轮心原先不共线，绕 Y 转就会画圈。拉到同一根与 Y 平行的轴上。
        centers = np.stack([m.vertices.mean(0) for m in meshes])
        axis_x = float(np.median(centers[:, 0]))
        axis_z = float(np.median(centers[:, 2]))
        aligned = []
        for m, c in zip(meshes, centers):
            m = m.copy()
            m.vertices[:, 0] += axis_x - c[0]
            m.vertices[:, 2] += axis_z - c[2]
            aligned.append(_simplify(m, 2800))
        merged = trimesh.util.concatenate(aligned)
        center = merged.vertices.mean(0)
        merged.vertices -= center
        fn = f"intake_{side}.obj"
        merged.export(NAMED / fn)
        intakes_out.append({
            "file": fn,
            "center": center.tolist(),
            "axis": [0.0, 1.0, 0.0],
            "side": side,
        })
        print(side, "faces", len(merged.faces), "center", np.round(center, 3))
    man["intakes"] = intakes_out
    MANIFEST.write_text(json.dumps(man), encoding="utf-8")
    print("wrote", len(intakes_out), "rollers")


if __name__ == "__main__":
    main()
