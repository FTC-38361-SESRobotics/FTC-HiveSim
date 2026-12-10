"""TU09 §10.3 / G304 开局布置自检：花园在区内、机器人贴墙且不在 LZ。"""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from biobuzz_sim.match import rules
from biobuzz_sim.match.runner import MatchRunner


def test_garden_pollen_staged_in_zone_and_against_wall():
    r = MatchRunner(seed=0, visuals=False, field_collision=True)
    w = r.world
    counts = {"red": 0, "blue": 0}
    for bid, rec in w.elements.items():
        if rec.get("carried") or rec.get("disabled"):
            continue
        if rec.get("kind") != "POLLEN":
            continue
        qa = w._qpos_adr(bid)
        x = float(w.data.qpos[qa])
        y = float(w.data.qpos[qa + 1])
        z = float(w.data.qpos[qa + 2])
        if z > 0.2:
            continue
        for alliance in ("red", "blue"):
            if rules.ball_in_garden(x, y, alliance):
                counts[alliance] += 1
                # 贴围墙：|y| 接近 FIELD_HALF − r
                assert abs(abs(y) - (rules.FIELD_HALF_M - rules.POLLEN_R)) < 0.04
    assert counts["red"] == 4
    assert counts["blue"] == 4


def test_robots_start_g304_wall_not_loading():
    r = MatchRunner(seed=0, visuals=False, field_collision=True)
    w = r.world
    for key, rob in w.robots.items():
        xy = (float(w.robot_pos(key)[0]), float(w.robot_pos(key)[1]))
        assert rules.robot_touching_wall(xy), f"{key} not on wall: {xy}"
        assert not rules.in_rect(
            xy[0], xy[1], rules.LOADING_ZONE[rob.alliance], 0.0
        ), f"{key} center in LOADING ZONE: {xy}"
        if rob.alliance == "red":
            assert xy[0] < 0.0
        else:
            assert xy[0] > 0.0


def test_scoring_element_totals_40_16():
    r = MatchRunner(seed=0, visuals=False, field_collision=True)
    pollen = nectar = 0
    for rec in r.world.elements.values():
        kind = rec.get("kind", "")
        if kind == "POLLEN":
            pollen += 1
        elif kind.startswith("NECTAR"):
            nectar += 1
    assert pollen == rules.POLLEN_TOTAL
    assert nectar == 2 * rules.NECTAR_PER_COLOR
