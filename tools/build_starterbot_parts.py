"""从 goBILDA StarterBot 装配体 STEP 提取车架等可视网格。

不做整车 split（太慢/易碎）。按三角面中心空间归类：
  wheel_LF/RF/LB/RB / intake / launcher / frame
并丢掉过小三角面（螺丝级）。

麦轮请用独立 STEP 管线（装配体里轮壳是碎面，区域裁切不可用）::
    python tools/build_mecanum_wheels.py --download

用法（local/）::
    python tools/build_starterbot_parts.py
    python tools/build_starterbot_parts.py --reuse-raw preview/_step_tol5.obj
"""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
ASSET = ROOT / "src" / "biobuzz_sim" / "assets" / "robots" / "gobilda_starterbot_mecanum"
STEP = ASSET / "cad_src" / "3200-2627-0004.step"
PARTS = ASSET / "meshes" / "parts"
PREVIEW = ASSET / "preview"

WHEEL_TARGETS = {
    "wheel_LF": np.array([0.105, 0.2075, 0.0]),
    "wheel_RF": np.array([0.105, -0.2075, 0.0]),
    "wheel_LB": np.array([-0.153, 0.2075, 0.0]),
    "wheel_RB": np.array([-0.153, -0.2075, 0.0]),
}
INTAKE_TARGET = np.array([0.185, -0.009, 0.088])
LAUNCH_TARGET = np.array([-0.040, -0.005, 0.172])
WHEEL_R = 0.052
PART_NAMES = ("frame", "intake", "launcher", *WHEEL_TARGETS)


def _log(msg: str) -> None:
    print(msg, flush=True)


def tessellate(step: Path, raw_obj: Path, tol: float) -> Path:
    import cascadio

    raw_obj.parent.mkdir(parents=True, exist_ok=True)
    _log(f"tessellate tol_linear={tol} mm …")
    t0 = time.time()
    cascadio.step_to_obj(
        str(step), str(raw_obj),
        tol_linear=float(tol), tol_angular=0.7,
        use_colors=False, use_parallel=True,
    )
    _log(f"  {raw_obj.stat().st_size / 1e6:.1f} MB in {time.time() - t0:.0f}s")
    return raw_obj


def _mesh_cache_path(raw_obj: Path) -> Path:
    return PREVIEW / f"{raw_obj.stem}_meters.npz"


def load_meters(raw_obj: Path, use_cache: bool = True):
    import trimesh

    cache = _mesh_cache_path(raw_obj)
    if use_cache and cache.is_file():
        _log(f"load cache {cache.name} …")
        t0 = time.time()
        data = np.load(cache)
        mesh = trimesh.Trimesh(
            vertices=data["v"], faces=data["f"], process=False)
        _log(f"  faces={len(mesh.faces)} extents={mesh.extents} "
             f"({time.time() - t0:.1f}s)")
        return mesh

    _log(f"load {raw_obj} …")
    t0 = time.time()
    mesh = trimesh.load_mesh(str(raw_obj), force="mesh", process=False)
    if isinstance(mesh, trimesh.Scene):
        mesh = trimesh.util.concatenate(
            [g for g in mesh.dump() if isinstance(g, trimesh.Trimesh)])
    if float(np.max(mesh.extents)) > 2.0:
        mesh.apply_scale(0.001)
        _log("  scaled mm → m")
    mesh.apply_translation(-mesh.bounds[0])
    cx = 0.5 * (mesh.bounds[0][0] + mesh.bounds[1][0])
    cy = 0.5 * (mesh.bounds[0][1] + mesh.bounds[1][1])
    mesh.apply_translation([-cx, -cy, 0.0])
    _log(f"  faces={len(mesh.faces)} extents={mesh.extents} "
         f"({time.time() - t0:.1f}s)")
    PREVIEW.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(cache, v=np.asarray(mesh.vertices),
                        f=np.asarray(mesh.faces))
    _log(f"  wrote {cache.name} ({cache.stat().st_size / 1e6:.1f} MB)")
    return mesh


def _faces_all_verts(mask_v: np.ndarray, faces: np.ndarray) -> np.ndarray:
    """True for faces whose three vertices all pass mask_v."""
    return mask_v[faces[:, 0]] & mask_v[faces[:, 1]] & mask_v[faces[:, 2]]


def classify_faces(mesh, min_area: float) -> dict[str, np.ndarray]:
    """Return dict name → face index array.

    Wheels / intake / launcher use *all-vertices-in-region* so large
    straddling triangles cannot bleed side-rails into moving parts.
    """
    v = mesh.vertices
    f = mesh.faces
    areas = mesh.area_faces
    # movers: ignore dust/screws; frame keeps ALL leftover faces (then decimate)
    solid = areas >= min_area
    _log(f"tiny faces (movers skip): {int((~solid).sum())} / {len(f)} "
         f"(area < {min_area})")

    labels = np.full(len(f), -1, dtype=np.int32)
    name_list = list(PART_NAMES)
    name_to_i = {n: i for i, n in enumerate(name_list)}

    # wheels — short cylinder about axle (Y)
    for wn, tgt in WHEEL_TARGETS.items():
        dy = np.abs(v[:, 1] - tgt[1])
        rxz = np.sqrt((v[:, 0] - tgt[0]) ** 2 + (v[:, 2] - WHEEL_R) ** 2)
        v_ok = (dy < 0.040) & (rxz < 0.056)
        mask = solid & _faces_all_verts(v_ok, f)
        labels[mask] = name_to_i[wn]

    # intake — gecko roller tube along Y
    unset = labels < 0
    ix, iy, iz = INTAKE_TARGET
    rxz_i = np.sqrt((v[:, 0] - ix) ** 2 + (v[:, 2] - iz) ** 2)
    v_ok = (rxz_i < 0.048) & (np.abs(v[:, 1] - iy) < 0.100) & (v[:, 0] > 0.120)
    mask = solid & unset & _faces_all_verts(v_ok, f)
    labels[mask] = name_to_i["intake"]

    # launcher — Hogback + hood neighborhood
    unset = labels < 0
    dl = np.linalg.norm(v - LAUNCH_TARGET, axis=1)
    v_ok = (dl < 0.090) & (v[:, 2] > 0.100) & (v[:, 0] < 0.075)
    mask = solid & unset & _faces_all_verts(v_ok, f)
    labels[mask] = name_to_i["launcher"]

    # frame: solid leftovers only (tiny dust stays dropped — avoids 3M-face soup)
    unset = labels < 0
    labels[solid & unset] = name_to_i["frame"]

    out = {}
    for n, i in name_to_i.items():
        idx = np.nonzero(labels == i)[0]
        out[n] = idx
        _log(f"  {n}: {len(idx)} faces")
    return out


def _weld(sub) -> None:
    import trimesh

    try:
        trimesh.grouping.merge_vertices(sub, digits_vertex=4)
    except Exception:  # noqa: BLE001
        try:
            sub.merge_vertices()
        except Exception:  # noqa: BLE001
            pass


def _voxel_lod(sub, pitch: float, max_faces: int):
    """Fill CAD face islands into a solid visual shell (frame only)."""
    import trimesh

    t0 = time.time()
    src = sub
    if len(src.faces) > 120_000:
        src = src.simplify_quadric_decimation(face_count=100_000)
    vox = src.voxelized(pitch=float(pitch))
    mc = vox.marching_cubes
    if getattr(vox, "transform", None) is not None:
        mc.apply_transform(vox.transform)
    # drop dust shells
    parts = mc.split(only_watertight=False)
    keep = [p for p in parts if len(p.faces) >= 40]
    if keep:
        mc = (trimesh.util.concatenate(keep) if len(keep) > 1 else keep[0])
    _log(f"  frame voxel pitch={pitch} → {len(mc.faces)} faces "
         f"({len(keep)} shells, {time.time() - t0:.0f}s)")
    # light reduce only — aggressive quadric re-shatters the shell
    if len(mc.faces) > max_faces:
        target = max(int(max_faces), int(len(mc.faces) * 0.65))
        target = min(target, len(mc.faces) - 1)
        mc = mc.simplify_quadric_decimation(face_count=int(target))
        _weld(mc)
        shells = mc.split(only_watertight=False)
        big = [s for s in shells if len(s.faces) >= 80]
        if big:
            mc = (trimesh.util.concatenate(big) if len(big) > 1 else big[0])
        _log(f"  frame lod → {len(mc.faces)} faces / {len(big)} shells")
    return mc


def export_parts(mesh, face_map: dict[str, np.ndarray], out_dir: Path,
                 max_faces: int, frame_pitch: float | None = 0.0035) -> dict:
    import trimesh

    out_dir.mkdir(parents=True, exist_ok=True)
    manifest: dict = {
        "parts": {},
        "notes": (
            "Spatial face clustering from goBILDA STEP; "
            "frame uses QEM edge-preserving LOD (voxel optional)."
        ),
        "frame_voxel_pitch_m": frame_pitch,
        "use_cad_frame": True,
        "use_cad_intake_launcher": False,
        "use_cad_wheels": True,
    }
    for name, idx in face_map.items():
        if len(idx) < 20:
            _log(f"  WARN skip {name}: only {len(idx)} faces")
            continue
        if name.startswith("wheel_"):
            tgt = WHEEL_TARGETS[name]
            origin = np.array([tgt[0], tgt[1], WHEEL_R], dtype=float)
        elif name == "intake":
            origin = np.asarray(INTAKE_TARGET, dtype=float)
        elif name == "launcher":
            origin = np.asarray(LAUNCH_TARGET, dtype=float)
        else:
            origin = np.array([0.0, 0.0, WHEEL_R], dtype=float)

        sub = mesh.submesh([idx], append=True, repair=False)
        if not isinstance(sub, trimesh.Trimesh):
            continue
        sub.remove_unreferenced_vertices()
        _weld(sub)
        before = len(sub.faces)
        lod_note = "raw"
        # 默认 QEM 保边减面（清晰且便宜）；仅 --frame-pitch>0 才走 voxel 糊合
        if name == "frame" and frame_pitch and frame_pitch > 0:
            try:
                sub = _voxel_lod(sub, frame_pitch, max_faces)
                lod_note = f"voxel:{frame_pitch}"
            except Exception as exc:  # noqa: BLE001
                _log(f"  frame voxel skip: {exc}")
        face_budget = int(max_faces if name != "frame" else min(max_faces, 20000))
        if len(sub.faces) > face_budget:
            try:
                sub = sub.simplify_quadric_decimation(
                    face_count=face_budget, aggression=5)
                lod_note = f"qem:{face_budget}" if name == "frame" else lod_note
                _log(f"  {name} QEM {before}→{len(sub.faces)}")
            except Exception as exc:  # noqa: BLE001
                _log(f"  {name} decimate skip: {exc}")
                if len(sub.faces) > face_budget * 3:
                    rng = np.random.default_rng(0)
                    pick = rng.choice(len(sub.faces), size=face_budget,
                                      replace=False)
                    sub = sub.submesh([pick], append=True, repair=False)
                    sub.remove_unreferenced_vertices()
        # movers: drop micro shells that survive classify bleed
        if name != "frame" and len(sub.faces) > 200:
            shells = sub.split(only_watertight=False)
            big = [s for s in shells if len(s.faces) >= 30]
            if big and len(big) < len(shells):
                sub = (trimesh.util.concatenate(big)
                       if len(big) > 1 else big[0])
                _log(f"  {name} drop micro-shells "
                     f"{len(shells)}→{len(big)}")
        sub.apply_translation(-origin)
        path = out_dir / f"{name}.obj"
        sub.export(str(path))
        info = {
            "file": path.name,
            "faces": int(len(sub.faces)),
            "verts": int(len(sub.vertices)),
            "extents_m": [float(x) for x in sub.extents],
            "origin_in_robot_m": [float(x) for x in origin],
            "faces_before_decimate": before,
            "lod": lod_note,
        }
        manifest["parts"][name] = info
        _log(f"  export {name}: {before}→{info['faces']} "
             f"origin={info['origin_in_robot_m']} ext={info['extents_m']}")

    (out_dir / "manifest.json").write_text(
        json.dumps(manifest, indent=2), encoding="utf-8")
    return manifest


def preview_png(manifest: dict, out_dir: Path) -> None:
    import mujoco
    from PIL import Image

    want = set()
    if manifest.get("use_cad_frame"):
        want.add("frame")
    if manifest.get("use_cad_intake_launcher"):
        want.update(("intake", "launcher"))
    if manifest.get("use_cad_wheels"):
        want.update(WHEEL_TARGETS)
    meshes = []
    for name, info in manifest["parts"].items():
        if want and name not in want:
            continue
        p = out_dir / info["file"]
        if p.exists():
            meshes.append((name, info, p))
    if not meshes:
        return
    lines = [
        "<mujoco>",
        '  <compiler angle="radian"/>',
        '  <option gravity="0 0 0"/>',
        '  <visual><global offwidth="1280" offheight="800"/>',
        '    <headlight ambient="0.55 0.55 0.55" diffuse="0.5 0.5 0.5"/>',
        "  </visual>",
        "  <asset>",
    ]
    for name, _info, p in meshes:
        lines.append(f'    <mesh name="{name}" file="{p.resolve().as_posix()}"/>')
    lines.append("  </asset><worldbody>")
    lines.append(
        '    <light pos="1 0.7 1.4" dir="-0.4 -0.3 -1" diffuse="0.9 0.9 0.85" '
        'castshadow="false"/>')
    rgba = {
        "frame": "0.72 0.72 0.75 1",
        "intake": "0.95 0.55 0.15 1",
        "launcher": "0.85 0.22 0.18 1",
        "wheel_LF": "0.12 0.12 0.12 1",
        "wheel_RF": "0.12 0.12 0.12 1",
        "wheel_LB": "0.12 0.12 0.12 1",
        "wheel_RB": "0.12 0.12 0.12 1",
    }
    for name, info, _p in meshes:
        o = info["origin_in_robot_m"]
        col = rgba.get(name, "0.7 0.7 0.7 1")
        lines.append(
            f'    <geom type="mesh" mesh="{name}" '
            f'pos="{o[0]} {o[1]} {o[2]}" rgba="{col}"/>')
    lines.append("  </worldbody></mujoco>")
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


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--tol", type=float, default=5.0)
    ap.add_argument("--min-area", type=float, default=2.5e-6,
                    help="drop faces smaller than this (m^2), ~1.6mm edge")
    ap.add_argument("--max-faces", type=int, default=45000)
    ap.add_argument("--reuse-raw", type=Path, default=None)
    ap.add_argument("--no-cache", action="store_true")
    ap.add_argument("--frame-pitch", type=float, default=0.0,
                    help="frame voxel LOD pitch in meters; 0 = QEM only (default)")
    args = ap.parse_args(argv)

    raw = args.reuse_raw
    if raw is None:
        cand = PREVIEW / "_step_tol5.obj"
        if cand.exists():
            raw = cand
        else:
            if not STEP.exists():
                _log(f"missing {STEP}")
                return 2
            raw = PREVIEW / f"_step_tol{int(args.tol)}.obj"
            tessellate(STEP, raw, args.tol)
    elif not raw.is_absolute():
        # resolve relative to ASSET/preview or CWD
        for base in (PREVIEW, Path.cwd(), ASSET / "preview"):
            cand = (base / raw).resolve()
            if cand.is_file():
                raw = cand
                break
        else:
            raw = raw.resolve()

    mesh = load_meters(raw, use_cache=not args.no_cache)
    face_map = classify_faces(mesh, args.min_area)
    pitch = None if args.frame_pitch <= 0 else float(args.frame_pitch)
    manifest = export_parts(
        mesh, face_map, PARTS, args.max_faces, frame_pitch=pitch)
    try:
        preview_png(manifest, PARTS)
    except Exception as exc:  # noqa: BLE001
        _log(f"preview skip: {exc}")
    _log("done")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
