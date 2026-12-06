"""goBILDA StarterBot STEP → MuJoCo 可视网格（OBJ）。

用法（在 local/ 下）::

    python tools/convert_starterbot_step.py

依赖：cascadio + trimesh（pip install cascadio trimesh）。
输出：assets/robots/gobilda_starterbot_mecanum/meshes/body_vis.obj

碰撞仍用简化盒；此网格仅 visual（contype=0）。
"""
from __future__ import annotations

import argparse
import json
import zipfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
ASSET = ROOT / "src" / "biobuzz_sim" / "assets" / "robots" / "gobilda_starterbot_mecanum"
CAD = ASSET / "cad_src"
MESH = ASSET / "meshes"
ZIP_NAME = "3200-2627-0004.zip"
DOWNLOAD = "https://www.gobilda.com/content/step_files/3200-2627-0004.zip"


def _find_step(folder: Path) -> Path:
    cands = []
    for pat in ("*.step", "*.stp", "*.STEP", "*.STP"):
        cands.extend(folder.rglob(pat))
    if not cands:
        raise FileNotFoundError(f"no STEP in {folder}")
    return max(cands, key=lambda p: p.stat().st_size)


def _ensure_unzipped(zip_path: Path) -> Path:
    CAD.mkdir(parents=True, exist_ok=True)
    step = None
    try:
        step = _find_step(CAD)
    except FileNotFoundError:
        pass
    if step is not None and step.stat().st_size > 1_000_000:
        return CAD
    print(f"extract {zip_path} → {CAD}")
    with zipfile.ZipFile(zip_path, "r") as zf:
        zf.extractall(CAD)
    return CAD


def convert(step_path: Path, out_obj: Path, target_faces: int = 18000,
            tol_linear: float = 1.5) -> dict:
    """STEP → coarse OBJ (cascadio) → scale/center/decimate → body_vis.obj."""
    import cascadio
    import trimesh

    MESH.mkdir(parents=True, exist_ok=True)
    raw_obj = MESH / "_raw_tess.obj"
    print(f"tessellate STEP ({step_path.stat().st_size / 1e6:.0f} MB), "
          f"tol_linear={tol_linear} …")
    cascadio.step_to_obj(
        str(step_path), str(raw_obj),
        tol_linear=float(tol_linear),
        tol_angular=0.8,
        tol_relative=False,
        use_parallel=True,
        use_colors=False,
    )
    print(f"raw OBJ {raw_obj.stat().st_size / 1e6:.1f} MB — postprocess …")

    mesh = trimesh.load_mesh(str(raw_obj), force="mesh", process=False)
    if isinstance(mesh, trimesh.Scene):
        geoms = [g for g in mesh.dump() if isinstance(g, trimesh.Trimesh)]
        mesh = trimesh.util.concatenate(geoms)
    if not isinstance(mesh, trimesh.Trimesh):
        raise TypeError(f"unexpected mesh type: {type(mesh)}")

    extents = mesh.extents.copy()
    if float(np.max(extents)) > 2.0:
        mesh.apply_scale(0.001)
        print("scaled mm → m")

    # Put underside at z=0; center XY
    mesh.apply_translation(-mesh.bounds[0])
    cx = 0.5 * (mesh.bounds[0][0] + mesh.bounds[1][0])
    cy = 0.5 * (mesh.bounds[0][1] + mesh.bounds[1][1])
    mesh.apply_translation([-cx, -cy, 0.0])

    before = len(mesh.faces)
    print(f"faces before voxelize: {before}  extents={mesh.extents}")
    # CAD 细节网格对 MuJoCo 太重；体素化轮廓再 marching-cubes（需 scikit-image）
    pitch = 0.008
    vox = mesh.voxelized(pitch=pitch)
    hull = vox.marching_cubes
    if hasattr(vox, "transform"):
        hull.apply_transform(vox.transform)
    print(f"voxel faces: {len(hull.faces)}  extents={hull.extents}")
    if len(hull.faces) > target_faces:
        try:
            hull = hull.simplify_quadric_decimation(
                face_count=int(target_faces), aggression=8)
            print(f"faces after decimate: {len(hull.faces)}")
        except Exception as exc:  # noqa: BLE001
            print(f"decimate skipped ({exc})")
    hull.apply_translation(-hull.bounds[0])
    cx = 0.5 * (hull.bounds[0][0] + hull.bounds[1][0])
    cy = 0.5 * (hull.bounds[0][1] + hull.bounds[1][1])
    hull.apply_translation([-cx, -cy, 0.0])
    hull.remove_unreferenced_vertices()

    out_obj.parent.mkdir(parents=True, exist_ok=True)
    hull.export(str(out_obj))
    try:
        raw_obj.unlink()
        mtl = MESH / "_raw_tess.mtl"
        if mtl.exists():
            mtl.unlink()
    except OSError:
        pass

    info = {
        "faces": int(len(hull.faces)),
        "verts": int(len(hull.vertices)),
        "extents_m": [float(x) for x in hull.extents],
        "bounds": hull.bounds.tolist(),
        "tol_linear": tol_linear,
        "method": f"voxel_mc_{int(pitch*1000)}mm",
        "source_step": step_path.name,
        "out": str(out_obj),
    }
    print(f"wrote {out_obj}  faces={info['faces']}  extents={info['extents_m']}")
    return info


def write_meta(info: dict) -> None:
    (ASSET / "SOURCE.txt").write_text(
        "Source: goBILDA FTC StarterBot with Mecanum Wheels (BIOBUZZ 2026-2027)\n"
        f"CAD ZIP: {DOWNLOAD}\n"
        "Product page: https://www.gobilda.com/"
        "ftc-starterbot-with-mecanum-wheels-resource-guide-2026-2027/\n"
        "License: goBILDA / Base 10 Assets CAD for FTC team use; "
        "redistribute only under their terms. This repo ships a "
        "decimated visual OBJ derived for simulation.\n",
        encoding="utf-8",
    )
    (MESH / "body_vis.json").write_text(
        json.dumps(info, indent=2), encoding="utf-8")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--zip", type=Path, default=ASSET / ZIP_NAME)
    ap.add_argument("--step", type=Path, default=None)
    ap.add_argument("--faces", type=int, default=18000)
    ap.add_argument("--tol", type=float, default=1.5,
                    help="cascadio linear deflection (mm if CAD is mm)")
    ap.add_argument("--out", type=Path, default=MESH / "body_vis.obj")
    args = ap.parse_args(argv)

    if args.step is None:
        if not args.zip.exists():
            print(f"missing {args.zip}; download:\n  curl -L -o {args.zip} {DOWNLOAD}")
            return 2
        if args.zip.stat().st_size < 50_000_000:
            print(f"zip incomplete ({args.zip.stat().st_size} bytes); expect ~70 MB")
            return 3
        folder = _ensure_unzipped(args.zip)
        step = _find_step(folder)
    else:
        step = args.step

    info = convert(step, args.out, target_faces=args.faces, tol_linear=args.tol)
    write_meta(info)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
