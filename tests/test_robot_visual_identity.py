"""美化①：联盟防撞杠 / 车顶辨识块；CAD 网格为 opt-in。"""
from __future__ import annotations

from biobuzz_sim.physics.robot_model import (
    build_simple_robot,
    starterbot_mesh_path,
)


def test_bumper_and_tag_geoms_present():
    rb = build_simple_robot("A", "robot_A", 0.0, 0.0,
                            color=(0.86, 0.16, 0.16, 1.0))
    assert "robot_A_bump_" in rb.xml or "robot_A_rail_" in rb.xml
    assert "robot_A_tag0" in rb.xml
    assert "robot_A_tag1" in rb.xml
    assert "intake_A0" in rb.xml
    assert "launch_A0" in rb.xml
    rb_b = build_simple_robot("B", "robot_B", 0.0, 0.0)
    assert "robot_B_tag2" in rb_b.xml


def test_cad_wheel_order_and_no_voxel_blob():
    """轮序 LF/RF/LB/RB；默认程序化滚子，不挂体素糊块。"""
    from biobuzz_sim.physics.robot_model import _wheel_xy, TRACK_W, WHEELBASE
    lf, rf, lb, rb = (_wheel_xy(i) for i in range(4))
    assert lf[0] == rf[0] and lf[0] > 0
    assert lb[0] == rb[0] and lb[0] < 0
    assert abs(lf[1] - TRACK_W * 0.5) < 1e-6
    assert abs(lf[0] - rf[0]) < 1e-9
    assert abs((lf[0] - lb[0]) - WHEELBASE) < 1e-6
    rb_xml = build_simple_robot("C", "robot_C", 0.0, 0.0, cad_mesh=True)
    assert "starterbot_body" not in rb_xml.xml
    assert starterbot_mesh_path() is None
    assert "wheel_C0_hub" in rb_xml.xml
    assert "wheel_C0_cad" not in rb_xml.xml
