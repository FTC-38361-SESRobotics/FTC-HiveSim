"""CELL 碰撞几何回归测试。"""
from __future__ import annotations

from biobuzz_sim.config.params import load_physics_config
from biobuzz_sim.physics import cell_geometry as cg


def test_boxes_count():
    assert len(cg.cell_boxes(load_physics_config().hive)) == 10   # 两格 × 5 盒


def test_boxes_schema():
    b = cg.cell_boxes(load_physics_config().hive)[0]
    assert set(b) == {"pos", "half", "quat"}
    assert len(b["pos"]) == 3 and len(b["half"]) == 3 and len(b["quat"]) == 4
    assert b["quat"] == [1.0, 0.0, 0.0, 0.0]


def test_cavity_matches_cad():
    """内腔尺寸应与手册 §9.6.2 一致：20 × 14 × 12 in。"""
    boxes = cg.cell_boxes(load_physics_config().hive)
    zs = [b["pos"][2] for b in boxes]
    assert min(zs) <= cg.FLOOR_Z
    assert max(zs) >= cg.TOP_Z
    assert abs((cg.TOP_Z - cg.FLOOR_Z) - 0.356) < 0.01      # 14 in 高


def test_cells_open_outwards():
    """两格背靠背：cell0 开口 -y，cell1 开口 +y。"""
    assert cg.mouth_dir(0) == -1
    assert cg.mouth_dir(1) == +1
    assert cg.CELL_Y_MOUTH[0] < cg.CELL_Y_BACK[0]
    assert cg.CELL_Y_MOUTH[1] > cg.CELL_Y_BACK[1]


def test_point_in_cell():
    lo0 = min(cg.CELL_Y_BACK[0], cg.CELL_Y_MOUTH[0])
    hi0 = max(cg.CELL_Y_BACK[0], cg.CELL_Y_MOUTH[0])
    mid0 = 0.5 * (lo0 + hi0)
    assert cg.point_in_cell((0.0, mid0, 0.0), 0)
    assert not cg.point_in_cell((0.0, mid0, 0.0), 1)
    assert not cg.point_in_cell((0.9, mid0, 0.0), 0)
