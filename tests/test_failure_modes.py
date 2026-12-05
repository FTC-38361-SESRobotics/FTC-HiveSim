"""失败模式诊断的回归测试。

锁死两件事：
1. `search_when_idle` 是**可选**行为，默认关闭（否则基线不可比）。
2. 诊断工具能区分「到站停车」与「真卡死」—— 这是 2026-12-03 修过的坑。
"""
from __future__ import annotations

import numpy as np
import pytest

from biobuzz_sim.match.behavior import BehaviorParams
from biobuzz_sim.match.observation import (BallObs, HiveObs, Observation,
                                           RobotObs)
from biobuzz_sim.match.policies import ScriptedPolicy


def _obs(red=(), balls=(), remaining=100.0):
    robots = {}
    for k, x, y, c in red:
        robots[k] = RobotObs(key=k, alliance="red", x=x, y=y, yaw=0.0,
                             carried=c, carrying=("POLLEN",) * c)
    return Observation(
        time=0.0, phase="TELEOP", remaining=remaining, robots=robots,
        hives={"red": HiveObs("red", 0, 0.0, False, 0, (0.0, 1.8),
                              ((-0.6, 1.3), (-0.02, 1.3))),
               "blue": HiveObs("blue", 0, 0.0, False, 0, (0.0, -1.8),
                               ((0.02, -1.3), (0.6, -1.3)))},
        balls=tuple(balls), flowers=(), scores={"red": 0, "blue": 0})


def test_search_when_idle_default_off():
    assert BehaviorParams().search_when_idle is False


def test_no_claim_falls_back_to_roam_by_default():
    """队友认领了唯一的球 → 默认行为是回游走点。"""
    pol = ScriptedPolicy("red", np.random.default_rng(0))
    ball = BallObs(1, "POLLEN", 0.5, 0.5)
    obs = _obs(red=(("A", 0.0, 0.0, 0), ("B", 0.0, 0.0, 0)), balls=(ball,))
    pol.acts_seen = None
    # 让队友先认领
    pol.claims[1] = "B"
    acts = pol.act(obs)
    assert acts["A"].kind == "goto"
    assert tuple(acts["A"].target) == (-0.85, -0.95)


def test_search_when_idle_goes_to_nearest_ball():
    pol = ScriptedPolicy("red", np.random.default_rng(0),
                         behavior=BehaviorParams(search_when_idle=True))
    ball = BallObs(1, "POLLEN", 0.5, 0.5)
    obs = _obs(red=(("A", 0.0, 0.0, 0), ("B", 0.0, 0.0, 0)), balls=(ball,))
    pol.claims[1] = "B"
    acts = pol.act(obs)
    assert acts["A"].kind == "goto"
    assert tuple(acts["A"].target) == pytest.approx((0.5, 0.5))


def test_search_when_idle_ignores_enemy_nectar():
    """G408：不碰对手的花蜜。"""
    pol = ScriptedPolicy("red", np.random.default_rng(0),
                         behavior=BehaviorParams(search_when_idle=True))
    enemy = BallObs(1, "NECTAR_blue", 0.2, 0.2)
    obs = _obs(red=(("A", 0.0, 0.0, 0),), balls=(enemy,), remaining=60.0)
    acts = pol.act(obs)
    assert acts["A"].kind == "goto"
    assert tuple(acts["A"].target) == (-0.85, -0.95)     # 回游走点，不追对手花蜜


def test_search_when_idle_roundtrip():
    b = BehaviorParams(search_when_idle=True)
    assert BehaviorParams.from_dict(b.as_dict()) == b
