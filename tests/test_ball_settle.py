"""开场球不得自行在场上滚动。"""
from __future__ import annotations

import numpy as np

from biobuzz_sim.match.runner import MatchRunner


def test_field_balls_stay_still_after_start():
    from biobuzz_sim.match import rules

    r = MatchRunner(seed=3, visuals=True, field_collision=True)
    w = r.world
    assert len(getattr(w, "_flower_idx", [])) == 16
    assert len(w._garden_pins) == 8
    for _ in range(45):
        for rob in w.robots.values():
            rob.drv_vx = rob.drv_vy = rob.drv_w = 0.0
        r.step(1 / 60)

    field_movers = 0
    in_well = 0
    for bid, rec in w.elements.items():
        if rec.get("carried") or rec.get("disabled"):
            continue
        qa = w._qpos_adr(bid)
        x = float(w.data.qpos[qa])
        y = float(w.data.qpos[qa + 1])
        z = float(w.data.qpos[qa + 2])
        if any(rules.ball_in_flower_well(x, y, z, fi) for fi in range(4)):
            in_well += 1
            continue
        if bid in w._garden_pins:
            continue
        if z > 0.55:  # CELL / 空中，不算场地球
            continue
        v = float(np.linalg.norm(w.data.qvel[w._qvel_adr(bid): w._qvel_adr(bid) + 3]))
        if v > 0.08:
            field_movers += 1
    assert field_movers == 0
    assert in_well == 16
    assert len(w._garden_pins) == 8
