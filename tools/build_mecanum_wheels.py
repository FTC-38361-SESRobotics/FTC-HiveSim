"""从 goBILDA 独立麦轮 STEP（3625-0202-0104）生成 4 轮可视 OBJ。

装配体 STEP 里的轮子是碎面壳，QEM/区域裁切都得不到可用网格；
官方轮组 ZIP 含左斜/右斜各一，体素 LOD 后挂到真铰。

用法（local/）::
    python tools/build_mecanum_wheels.py
    python tools/build_mecanum_wheels.py --download
"""
from __future__ import annotations

import argparse
import json
import time
import zipfile
from pathlib import Path
from urllib.request import urlretrieve

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
ASSET = ROOT / "src" / "biobuzz_sim" / "assets" / "robots" / "gobilda_starterbot_mecanum"
CAD = ASSET / "cad_src"
PARTS = ASSET / "meshes" / "parts"
PREVIEW = ASSET / "preview"
SKU = "3625-0202-0104"
DOWNLOAD = f"https://www.gobilda.com/content/step_files/{SKU}.zip"

WHEEL_ORIGINS = {
    "wheel_LF": [0.105, 0.2075, 0.052],
    "wheel_RF": [0.105, -0.2075, 0.052],
    "wheel_LB": [-0.153, 0.2075, 0.052],
    "wheel_RB": [-0.153, -0.2075, 0.052],
}


def _log(msg: str) -> None:
    print(msg, flush=True)


def ensure_steps(download: bool) -> list[Path]:
    zip_path = CAD / f"{SKU}.zip"
    folder = CAD / SKU
    if download or not zip_path.is_file() or zip_path.stat().st_size < 1_000_000:
        CAD.mkdir(parents=True, exist_ok=True)
        _log(f"download {DOWNLOAD}")
        urlretrieve(DOWNLOAD, zip_path)
    folder.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(zip_path, "r") as zf:
        zf.extractall(folder)
    steps = sorted(folder.rglob("*.step")) + sorted(folder.rglob("*.stp"))
    if len(steps) < 2:
        raise FileNotFoundError(f"need left+right slant STEP in {folder}")
    return steps[:2]


def tessellate(step: Path, raw: Path, tol: float) -> None:
    import cascadio

    t0 = time.time()
    _log(f"tessellate {step.name} tol={tol} …")
    cascadio.step_to_obj(
        str(step), str(raw),
        tol_linear=float(tol), tol_angular=0.6,
        use_colors=False, use_parallel=True,
    )
    _log(f"  {raw.stat().st_size / 1e6:.1f} MB in {time.time() - t0:.0f}s")


def load_centered_m(raw: Path):
    import trimesh

    m = trimesh.load_mesh(str(raw), force="mesh", process=False)
    if isinstance(m, trimesh.Scene):
        m = trimesh.util.concatenate(
            [g for g in m.dump() if isinstance(g, trimesh.Trimesh)])
    if float(np.max(m.extents)) > 2.0:
        m.apply_scale(0.001)
    c = 0.5 * (m.bounds[0] + m.bounds[1])
    m.apply_translation(-c)
    return m


def voxel_lod(mesh, pitch: float, faces: int):
    import trimesh

    src = mesh
    if len(src.faces) > 150_000:
        rng = np.random.default_rng(0)
        pick = rng.choice(len(src.faces), size=120_000, replace=False)
        src = src.submesh([pick], append=True, repair=False)
        src.remove_unreferenced_vertices()
    vox = src.voxelized(pitch=float(pitch))
    mc = vox.marching_cubes
    if getattr(vox, "transform", None) is not None:
        mc.apply_transform(vox.transform)
    if len(mc.faces) > faces:
        mc = mc.simplify_quadric_decimation(face_count=int(faces))
    c = 0.5 * (mc.bounds[0] + mc.bounds[1])
    mc.apply_translation(-c)
    return mc


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--download", action="store_true")
    ap.add_argument("--tol", type=float, default=0.5)
    ap.add_argument("--pitch", type=float, default=0.0022)
    ap.add_argument("--faces", type=int, default=4500)
    args = ap.parse_args(argv)

    steps = ensure_steps(args.download)
    PREVIEW.mkdir(parents=True, exist_ok=True)
    PARTS.mkdir(parents=True, exist_ok=True)

    lods = []
    for step in steps:
        raw = PREVIEW / f"_wheel_{step.stem}.obj"
        if not raw.is_file() or raw.stat().st_size < 1000:
            tessellate(step, raw, args.tol)
        m = load_centered_m(raw)
        _log(f"  {step.stem}: faces={len(m.faces)} ext={m.extents}")
        lods.append(voxel_lod(m, args.pitch, args.faces))
        _log(f"  lod → {len(lods[-1].faces)} ext={lods[-1].extents}")

    a, b = lods[0], lods[1]
    assign = {
        "wheel_LF": a, "wheel_RF": b,
        "wheel_LB": b, "wheel_RB": a,
    }
    man_path = PARTS / "manifest.json"
    man = (json.loads(man_path.read_text(encoding="utf-8"))
           if man_path.is_file() else {"parts": {}})
    for name, mesh in assign.items():
        m = mesh.copy()
        if name.endswith(("RF", "RB")):
            m.apply_scale([1.0, -1.0, 1.0])
            try:
                m.fix_normals()
            except Exception:  # noqa: BLE001
                pass
        m.export(str(PARTS / f"{name}.obj"))
        man.setdefault("parts", {})[name] = {
            "file": f"{name}.obj",
            "faces": int(len(m.faces)),
            "verts": int(len(m.vertices)),
            "extents_m": [float(x) for x in m.extents],
            "origin_in_robot_m": WHEEL_ORIGINS[name],
            "lod": f"standalone_step_voxel:{args.pitch}",
            "source_sku": SKU,
        }
        _log(f"wrote {name}: {len(m.faces)} faces")

    man["use_cad_wheels"] = True
    man.setdefault("use_cad_frame", True)
    man.setdefault("use_cad_intake_launcher", False)
    notes = man.get("notes") or ""
    if SKU not in notes:
        man["notes"] = (
            (notes + " " if notes else "")
            + f"Wheels from standalone GripForce STEP {SKU}."
        ).strip()
    man_path.write_text(json.dumps(man, indent=2), encoding="utf-8")
    _log("done")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
