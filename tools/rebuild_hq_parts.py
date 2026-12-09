"""重做高精度车架/麦轮：边保持 QEM，禁止体素糊块。

车架：装配体 STEP 缓存 → 挖轮/进料/发射 → pyfqmr QEM ~20k
麦轮：独立 GripForce STEP 高分 tess → pyfqmr QEM ~10k（保滚子轮廓）
"""
from __future__ import annotations

import json
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
ASSET = ROOT / "src" / "biobuzz_sim" / "assets" / "robots" / "gobilda_starterbot_mecanum"
PARTS = ASSET / "meshes" / "parts"
PREVIEW = ASSET / "preview"

WHEEL_R = 0.052
WHEEL_TARGETS = {
    "wheel_LF": np.array([0.105, 0.2075, 0.0]),
    "wheel_RF": np.array([0.105, -0.2075, 0.0]),
    "wheel_LB": np.array([-0.153, 0.2075, 0.0]),
    "wheel_RB": np.array([-0.153, -0.2075, 0.0]),
}
INTAKE_TARGET = np.array([0.185, -0.009, 0.088])
LAUNCH_TARGET = np.array([-0.040, -0.005, 0.172])
WHEEL_ORIGINS = {
    "wheel_LF": [0.105, 0.2075, 0.052],
    "wheel_RF": [0.105, -0.2075, 0.052],
    "wheel_LB": [-0.153, 0.2075, 0.052],
    "wheel_RB": [-0.153, -0.2075, 0.052],
}


def _log(msg: str) -> None:
    print(msg, flush=True)


def qem_pyfqmr(vertices: np.ndarray, faces: np.ndarray, target: int,
               aggressiveness: int = 7):
    import pyfqmr

    simp = pyfqmr.Simplify()
    simp.setMesh(np.asarray(vertices, dtype=np.float64),
                 np.asarray(faces, dtype=np.uint32))
    simp.simplify_mesh(target_count=int(target),
                       aggressiveness=int(aggressiveness),
                       preserve_border=True, verbose=False)
    v, f, _n = simp.getMesh()
    return np.asarray(v), np.asarray(f)


def qem_mesh(mesh, target: int, aggressiveness: int = 7):
    import trimesh

    before = len(mesh.faces)
    if before <= target:
        return mesh
    # 大网格先 fast_simplification 粗降，再 pyfqmr 精修
    cur = mesh
    if before > 250_000:
        mid = max(target * 4, 80_000)
        try:
            import fast_simplification as fs
            v, f = fs.simplify(
                np.asarray(cur.vertices, dtype=np.float64),
                np.asarray(cur.faces, dtype=np.int64),
                target_count=int(mid))
            cur = trimesh.Trimesh(vertices=v, faces=f, process=False)
            _log(f"  fast_simp {before}→{len(cur.faces)}")
        except Exception as exc:  # noqa: BLE001
            _log(f"  fast_simp skip: {exc}")
    v, f = qem_pyfqmr(cur.vertices, cur.faces, target, aggressiveness)
    out = trimesh.Trimesh(vertices=v, faces=f, process=False)
    try:
        out.remove_unreferenced_vertices()
    except Exception:  # noqa: BLE001
        pass
    _log(f"  pyfqmr {len(cur.faces)}→{len(out.faces)} ext={out.extents}")
    return out


def load_assembly_meters():
    import trimesh

    cache = PREVIEW / "_step_tol5_meters.npz"
    if not cache.is_file():
        raise FileNotFoundError(cache)
    data = np.load(cache)
    return trimesh.Trimesh(vertices=data["v"], faces=data["f"], process=False)


def carve_frame(mesh):
    fc = mesh.triangles_center
    keep = np.ones(len(mesh.faces), dtype=bool)
    for tgt in WHEEL_TARGETS.values():
        dy = np.abs(fc[:, 1] - tgt[1])
        rxz = np.sqrt((fc[:, 0] - tgt[0]) ** 2 + (fc[:, 2] - WHEEL_R) ** 2)
        keep &= ~((dy < 0.055) & (rxz < 0.078))
    ix, iy, iz = INTAKE_TARGET
    rxz_i = np.sqrt((fc[:, 0] - ix) ** 2 + (fc[:, 2] - iz) ** 2)
    keep &= ~((rxz_i < 0.055) & (np.abs(fc[:, 1] - iy) < 0.11) & (fc[:, 0] > 0.11))
    dl = np.linalg.norm(fc - LAUNCH_TARGET, axis=1)
    keep &= ~((dl < 0.095) & (fc[:, 2] > 0.095) & (fc[:, 0] < 0.08))
    idx = np.nonzero(keep)[0]
    _log(f"frame carve keep {len(idx)}/{len(mesh.faces)}")
    sub = mesh.submesh([idx], append=True, repair=False)
    sub.remove_unreferenced_vertices()
    return sub


def load_wheel_raw(stem: str):
    import trimesh

    raw = PREVIEW / f"_wheel_{stem}.obj"
    m = trimesh.load_mesh(str(raw), force="mesh", process=False)
    if isinstance(m, trimesh.Scene):
        m = trimesh.util.concatenate(
            [g for g in m.dump() if isinstance(g, trimesh.Trimesh)])
    if float(np.max(m.extents)) > 2.0:
        m.apply_scale(0.001)
    c = 0.5 * (m.bounds[0] + m.bounds[1])
    m.apply_translation(-c)
    # 轴已是 Y（薄方向）
    return m


def preview(manifest: dict) -> None:
    import mujoco
    from PIL import Image

    want = set()
    if manifest.get("use_cad_frame"):
        want.add("frame")
    if manifest.get("use_cad_wheels"):
        want.update(WHEEL_TARGETS)
    lines = [
        "<mujoco>",
        '  <compiler angle="radian"/>',
        '  <option gravity="0 0 0"/>',
        '  <visual><global offwidth="1280" offheight="800"/>',
        '    <headlight ambient="0.55 0.55 0.55" diffuse="0.5 0.5 0.5"/>',
        "  </visual><asset>",
    ]
    items = []
    for name, info in (manifest.get("parts") or {}).items():
        if name not in want:
            continue
        p = PARTS / info["file"]
        if p.is_file():
            items.append((name, info, p))
            lines.append(
                f'    <mesh name="{name}" file="{p.resolve().as_posix()}"/>')
    lines.append("</asset><worldbody>")
    lines.append(
        '  <light pos="1 0.7 1.4" dir="-0.4 -0.3 -1" diffuse="0.9 0.9 0.85" '
        'castshadow="false"/>')
    rgba = {
        "frame": "0.72 0.72 0.75 1",
        "wheel_LF": "0.12 0.12 0.12 1",
        "wheel_RF": "0.12 0.12 0.12 1",
        "wheel_LB": "0.12 0.12 0.12 1",
        "wheel_RB": "0.12 0.12 0.12 1",
    }
    for name, info, _p in items:
        o = info["origin_in_robot_m"]
        col = rgba.get(name, "0.7 0.7 0.7 1")
        lines.append(
            f'  <geom type="mesh" mesh="{name}" '
            f'pos="{o[0]} {o[1]} {o[2]}" rgba="{col}"/>')
    lines.append("</worldbody></mujoco>")
    model = mujoco.MjModel.from_xml_string("\n".join(lines))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    rend = mujoco.Renderer(model, height=720, width=1080)
    try:
        rend.scene.flags[mujoco.mjtRndFlag.mjRND_CULL_FACE] = 0
    except Exception:  # noqa: BLE001
        pass
    cam = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(cam)
    cam.lookat[:] = [0, 0, 0.08]
    cam.distance = 0.95
    cam.azimuth = 135
    cam.elevation = -28
    rend.update_scene(data, camera=cam)
    PREVIEW.mkdir(parents=True, exist_ok=True)
    path = PREVIEW / "07_parts_assembled.png"
    Image.fromarray(rend.render()).save(path)
    _log(f"preview {path}")


def main() -> int:
    import trimesh

    PARTS.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    mesh = load_assembly_meters()
    _log(f"assembly faces={len(mesh.faces)} ext={mesh.extents}")
    frame = carve_frame(mesh)
    frame = qem_mesh(frame, target=20000, aggressiveness=7)
    origin = np.array([0.0, 0.0, WHEEL_R])
    frame.apply_translation(-origin)
    frame.export(str(PARTS / "frame.obj"))

    # 轮：左右斜独立 STEP 高分网格
    stems = ["3625-0001-0104", "3625-0100-0104"]
    lods = []
    for stem in stems:
        w = load_wheel_raw(stem)
        _log(f"wheel {stem} faces={len(w.faces)} ext={w.extents}")
        # 稍软 aggressiveness 保滚子沟槽
        lods.append(qem_mesh(w, target=10000, aggressiveness=5))
    a, b = lods[0], lods[1]
    assign = {
        "wheel_LF": a, "wheel_RF": b,
        "wheel_LB": b, "wheel_RB": a,
    }

    man = {
        "parts": {
            "frame": {
                "file": "frame.obj",
                "faces": int(len(frame.faces)),
                "verts": int(len(frame.vertices)),
                "extents_m": [float(x) for x in frame.extents],
                "origin_in_robot_m": [0.0, 0.0, float(WHEEL_R)],
                "lod": "pyfqmr_qem:20000",
            }
        },
        "notes": (
            "HQ rebuild: edge-preserving QEM only (no voxel). "
            "Frame from 3200-2627-0004 carve; wheels from 3625-0202-0104."
        ),
        "frame_voxel_pitch_m": None,
        "use_cad_frame": True,
        "use_cad_wheels": True,
        "use_cad_intake_launcher": False,
    }
    for name, src in assign.items():
        m = src.copy()
        if name.endswith(("RF", "RB")):
            m.apply_scale([1.0, -1.0, 1.0])
            try:
                m.fix_normals()
            except Exception:  # noqa: BLE001
                pass
        m.export(str(PARTS / f"{name}.obj"))
        man["parts"][name] = {
            "file": f"{name}.obj",
            "faces": int(len(m.faces)),
            "verts": int(len(m.vertices)),
            "extents_m": [float(x) for x in m.extents],
            "origin_in_robot_m": WHEEL_ORIGINS[name],
            "lod": "pyfqmr_qem:10000",
            "source_sku": "3625-0202-0104",
        }
        _log(f"wrote {name}: {len(m.faces)} faces ext={m.extents}")

    (PARTS / "manifest.json").write_text(
        json.dumps(man, indent=2), encoding="utf-8")
    preview(man)
    _log(f"done in {time.time() - t0:.0f}s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
