"""ops LOD / A 架横梁 / 位姿快照（headless，不依赖 OpenGL 窗）。"""
from __future__ import annotations

from biobuzz_sim.physics.field_collision import aframe_leg_boxes
from biobuzz_sim.physics.robot_named import asset_xml, ready


def test_aframe_has_mid_beams():
    boxes = aframe_leg_boxes()
    mid = [p for p, _h in boxes if 0.25 <= p[2] <= 0.45]
    assert len(mid) >= 4


def test_ops_lod_loads_fewer_meshes():
    if not ready():
        return
    full = asset_xml("full").count("<mesh")
    ops = asset_xml("ops").count("<mesh")
    assert ops < full
    assert ops > 10


def test_pose_snapshot_keys():
    from biobuzz_sim.match.runner import MatchRunner

    r = MatchRunner(seed=3, visuals=True, field_collision=True)
    snap = r.world.pose_snapshot()
    assert set(snap["robots"]) == {"A", "B", "C", "D"}
    assert "red" in snap["hives"] and "blue" in snap["hives"]
    assert isinstance(snap["balls"], list)
    assert any(b.get("carried") for b in snap["balls"])
    assert snap["robots"]["A"].get("carried", 0) >= 0
    r.close()


def test_session_snapshot_has_hud():
    from biobuzz_sim.ops.session import MatchSession

    s = MatchSession(seed=1, prefer_gl_present=True)
    s.enable_gl_present(True)
    snap = s.pose_snapshot()
    assert snap is not None
    hud = snap.get("hud") or {}
    assert "score" in hud and "tip_pct" in hud and "phase" in hud
    s.close()
