"""花底环槽卡住开局花粉；StarterBot 没有取粉斜板，前口吸不走槽里的球。"""
from __future__ import annotations

import math

from biobuzz_sim.match import rules
from biobuzz_sim.match.executor import Action
from biobuzz_sim.match.runner import MatchRunner


def _empty_hopper(w, key: str) -> None:
    rob = w.robots[key]
    while rob.carried:
        bid = rob.carried.pop()
        rec = w.elements[bid]
        rec["carried"] = False
        rec["disabled"] = True
        w.set_ball_active(bid, False)


def _flower_pollen(w):
    out = []
    for bid, rec in w.elements.items():
        if rec.get("carried") or rec.get("disabled") or rec.get("kind") != "POLLEN":
            continue
        p = w.data.xpos[bid]
        if any(rules.ball_in_flower_well(float(p[0]), float(p[1]), float(p[2]), fi)
               for fi in range(4)):
            out.append(bid)
    return out


def test_flower_pollen_stay_in_bottom_ring():
    r = MatchRunner(seed=0, visuals=True, field_collision=True)
    try:
        w = r.world
        assert len(_flower_pollen(w)) == 16
        for _ in range(180):
            r.step(1 / 60)
        left = _flower_pollen(w)
        assert len(left) == 16
        for bid in left:
            z = float(w.data.xpos[bid][2])
            assert z < 0.32
    finally:
        r.close()


def test_starterbot_cannot_take_flower_pollen():
    r = MatchRunner(seed=0, visuals=True, field_collision=True)
    try:
        w = r.world
        rob = w.robots["A"]
        _empty_hopper(w, "A")
        ox, oy = rules.FLOWER_OPENINGS[2]
        ix, iy = rules.flower_inward(2)
        qa = w._qpos_adr(rob.body)
        w.data.qpos[qa] = ox + 0.34 * ix
        w.data.qpos[qa + 1] = oy + 0.34 * iy
        heading = math.atan2(-iy, -ix)
        w.data.qpos[qa + 3:qa + 7] = [math.cos(heading / 2), 0, 0, math.sin(heading / 2)]
        ex = r.executors["A"]
        before = len(rob.carried)
        for _ in range(90):
            ex.set_action(Action("idle"))
            r.step(1 / 60)
        assert len(rob.carried) == before
        assert len(_flower_pollen(w)) == 16
    finally:
        r.close()
