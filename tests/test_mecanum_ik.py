"""麦轮逆解：四轮独立转速符号与侧移一致性。"""
from __future__ import annotations

import math

import pytest

from biobuzz_sim.physics.mj_match import MjMatch
from biobuzz_sim.physics.robot_model import WHEEL_R


def test_strafe_left_wheel_signs():
    lf, rf, lb, rb = MjMatch.mecanum_wheel_speeds(0.0, 1.0, 0.0, WHEEL_R)
    assert lf < 0 and rb < 0
    assert rf > 0 and lb > 0
    assert abs(abs(lf) - abs(rf)) < 1e-9


def test_forward_all_same_sign():
    lf, rf, lb, rb = MjMatch.mecanum_wheel_speeds(1.0, 0.0, 0.0, WHEEL_R)
    assert lf > 0 and rf > 0 and lb > 0 and rb > 0
    assert max(abs(lf - rf), abs(lf - lb), abs(lf - rb)) < 1e-9


def test_spin_ccw_opposes_sides():
    lf, rf, lb, rb = MjMatch.mecanum_wheel_speeds(0.0, 0.0, 1.0, WHEEL_R)
    assert lf < 0 and lb < 0
    assert rf > 0 and rb > 0


def test_apply_mecanum_sets_distinct_ctrls_on_strafe():
    from biobuzz_sim.match.runner import MatchRunner

    rng = MatchRunner(seed=1, visuals=False, field_collision=False,
                      human_alliance="red")
    w = rng.world
    rob = w.robots["A"]
    assert len(rob.actuators) >= 4
    w._apply_mecanum(rob, 0.0, 1.2, 0.0, dt=0.05)
    ctrls = [float(w.data.ctrl[ai]) for ai in rob.actuators[:4]]
    assert ctrls[0] < 0 and ctrls[1] > 0 and ctrls[2] > 0 and ctrls[3] < 0
    assert abs(ctrls[0] + ctrls[1]) < 1e-6
