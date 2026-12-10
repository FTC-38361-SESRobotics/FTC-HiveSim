"""轻量 OBJ 加载（无需 trimesh）：返回 float32 三角顶点。"""
from __future__ import annotations

from pathlib import Path
from typing import List, Tuple

import numpy as np


def load_obj_triangles(path: Path,
                       max_tris: int = 200_000) -> np.ndarray:
    """返回 (N, 3) float32 展开三角顶点；失败返回空 (0,3)。"""
    path = Path(path)
    if not path.is_file():
        return np.zeros((0, 3), dtype=np.float32)
    verts: List[Tuple[float, float, float]] = []
    faces: List[Tuple[int, int, int]] = []
    try:
        text = path.read_text(encoding="utf-8", errors="ignore")
    except OSError:
        return np.zeros((0, 3), dtype=np.float32)
    for line in text.splitlines():
        if not line or line[0] not in "vf":
            continue
        if line.startswith("v "):
            parts = line.split()
            if len(parts) >= 4:
                verts.append((float(parts[1]), float(parts[2]), float(parts[3])))
        elif line.startswith("f "):
            parts = line.split()[1:]
            idxs = []
            for p in parts:
                idxs.append(int(p.split("/")[0]) - 1)
            if len(idxs) < 3:
                continue
            for i in range(1, len(idxs) - 1):
                faces.append((idxs[0], idxs[i], idxs[i + 1]))
                if len(faces) >= max_tris:
                    break
        if len(faces) >= max_tris:
            break
    if not verts or not faces:
        return np.zeros((0, 3), dtype=np.float32)
    v = np.asarray(verts, dtype=np.float32)
    out = np.empty((len(faces) * 3, 3), dtype=np.float32)
    for i, (a, b, c) in enumerate(faces):
        out[i * 3] = v[a]
        out[i * 3 + 1] = v[b]
        out[i * 3 + 2] = v[c]
    return out


def concat_meshes(parts: List[np.ndarray]) -> np.ndarray:
    good = [p for p in parts if p is not None and len(p)]
    if not good:
        return np.zeros((0, 3), dtype=np.float32)
    return np.concatenate(good, axis=0)
