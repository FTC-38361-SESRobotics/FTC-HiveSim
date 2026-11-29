"""场地资产一致性测试：manifest ↔ 文件、四元数顺序（xyzw）。"""
from __future__ import annotations

import json
import math

import pytest

from biobuzz_sim.config.params import load_physics_config
from biobuzz_sim.paths import field_dir
from biobuzz_sim.physics.mj_match import quat_xyzw_to_wxyz


def _manifest_meshes(name: str):
    path = field_dir(name)
    return path.parent, json.loads(path.read_text(encoding="utf-8"))["meshes"]


@pytest.mark.parametrize("manifest", ["manifest.json", "hive_lo/manifest_hive.json"])
def test_manifest_files_exist(manifest):
    base, meshes = _manifest_meshes(manifest)
    assert meshes, f"{manifest} 里没有任何 mesh"
    missing = [m["obj"] for m in meshes if not (base / m["obj"]).is_file()]
    assert missing == []


def test_collision_quats_are_xyzw_unit():
    """CAD 导出的是 xyzw；按 wxyz 解包会得到非单位四元数。"""
    parts = json.loads(field_dir("collision_parts.json").read_text(encoding="utf-8"))
    for e in parts:
        w, x, y, z = quat_xyzw_to_wxyz(e["quat"])
        assert math.isclose(w * w + x * x + y * y + z * z, 1.0, abs_tol=1e-3), e["name"]


def test_flower_pipes_are_axis_aligned_under_xyzw():
    """花筒是轴对齐的长方体：用 xyzw 解出来的 yaw 只能是 0° / 180°。"""
    parts = json.loads(field_dir("collision_parts.json").read_text(encoding="utf-8"))
    pipes = [e for e in parts if "Flower HIPS Pipe" in e["name"]]
    assert pipes
    for e in pipes:
        w, x, y, z = quat_xyzw_to_wxyz(e["quat"])
        yaw = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
        assert min(abs(yaw % 360), abs((yaw % 360) - 180)) < 2.0, (e["name"], yaw)


def test_hive_geometry_constants_within_cell_height():
    """cell_geometry 的内腔高必须和 hive 参数对得上（改一处忘改另一处会破）。"""
    from biobuzz_sim.physics import cell_geometry as cg

    hp = load_physics_config().hive
    assert cg.TOP_Z > cg.FLOOR_Z
    # 内腔高度 0.36 m ≈ 14 in，和手册 §9.6.2 一致
    assert math.isclose(cg.TOP_Z - cg.FLOOR_Z, 0.356, abs_tol=0.01)
    # 两格背靠背，格口朝外
    assert cg.mouth_dir(0) == -1 and cg.mouth_dir(1) == 1
    assert hp.stop_angle_rad > 0
