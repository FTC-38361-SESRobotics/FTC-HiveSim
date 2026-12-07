"""GARDEN 动作必须在墙边夹紧后仍可达。"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from biobuzz_sim.match import rules  # noqa: E402
from biobuzz_sim.match.executor import RobotExecutor  # noqa: E402
from biobuzz_sim.match.policies import ScriptedPolicy  # noqa: E402


def test_garden_approach_within_arrival_radius():
    lim = rules.FIELD_HALF_M - rules.ROBOT_HALF_M - 0.12
    pol = ScriptedPolicy("red", np.random.default_rng(0))
    ax, ay = pol._garden_center()
    assert abs(ay) <= lim + 1e-9
    gx0, gx1, gy0, gy1 = rules.GARDEN["red"]
    gcx, gcy = 0.5 * (gx0 + gx1), 0.5 * (gy0 + gy1)
    assert math.hypot(ax - gcx, ay - gcy) < 0.45


def test_garden_action_places_when_near_approach():
    from biobuzz_sim.match.runner import MatchRunner

    rng = MatchRunner(seed=0, visuals=False, field_collision=True)
    w = rng.world
    r = w.robots["A"]
    ex = RobotExecutor(w, "A", np.random.default_rng(0),
                       shot_gate={"red": 0.0, "blue": 0.0})
    for old in list(r.carried):
        w.elements[old]["carried"] = False
        w.set_ball_active(old, True)
    r.carried.clear()

    bid = next(i for i, e in w.elements.items() if e["kind"] == "POLLEN"
               and not e["carried"] and not e["disabled"])
    r.carried.append(bid)
    w.elements[bid]["carried"] = True
    w.set_ball_active(bid, False)

    pol = ScriptedPolicy("red", np.random.default_rng(0))
    target = pol._garden_center()
    qa = w._qpos_adr(r.body)
    w.data.qpos[qa] = target[0]
    w.data.qpos[qa + 1] = target[1]
    w.data.qpos[qa + 3:qa + 7] = [1.0, 0.0, 0.0, 0.0]
    mujoco.mj_forward(w.model, w.data)

    assert ex._maybe_place_garden(target)
    assert bid not in r.carried
    pos = w.data.qpos[w._qpos_adr(bid): w._qpos_adr(bid) + 2]
    assert rules.ball_in_garden(float(pos[0]), float(pos[1]), "red")
    w.close()
