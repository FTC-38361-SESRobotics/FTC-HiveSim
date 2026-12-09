"""AIM MAP 折线叠加不崩溃。"""
from __future__ import annotations

from biobuzz_sim.gui.aim_map import build_aim_map_polylines, make_overlay
from biobuzz_sim.match import MatchRunner


def test_aim_map_polylines_on_match_world():
    m = MatchRunner(seed=3, visuals=False, field_collision=False)
    try:
        lines = build_aim_map_polylines(m.world, "red", ("A", "B"))
        assert isinstance(lines, list)
        overlay = make_overlay(m.world, "red", ("A",))
        assert callable(overlay)
        for poly in lines:
            assert len(poly) >= 2
            assert len(poly[0]) == 3
    finally:
        m.close()