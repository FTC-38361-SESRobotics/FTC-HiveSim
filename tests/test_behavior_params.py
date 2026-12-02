"""行为层参数（`BehaviorParams`）与其在 `ScriptedPolicy` 里的接线。

核心断言：**默认行为参数必须完全等于 v0.2.0/v0.3.x 的既有行为**。
这条一旦破了，v022 基线就不可比，所有 A/B 数字都失效。
"""
from __future__ import annotations

import json

import numpy as np
import pytest

from biobuzz_sim.match.behavior import (BehaviorParams, PICK_MODES, ROLES,
                                        SHOOT_MODES)
from biobuzz_sim.match.observation import (BallObs, HiveObs, Observation,
                                           RobotObs)
from biobuzz_sim.match.policies import ScriptedPolicy
from biobuzz_sim.match.search import (BEHAVIOR_SPACE, behavior_from_key,
                                      enumerate_behaviors)


def _obs(red=(), blue=(), balls=(), remaining=100.0, hive_g=0.0):
    robots = {}
    for keys, alliance in ((red, "red"), (blue, "blue")):
        for k, x, y, c in keys:
            robots[k] = RobotObs(key=k, alliance=alliance, x=x, y=y, yaw=0.0,
                                 carried=c, carrying=("POLLEN",) * c)
    return Observation(
        time=0.0, phase="TELEOP", remaining=remaining, robots=robots,
        hives={"red": HiveObs("red", 0, hive_g, False, 0, (0.0, 1.8),
                              ((-0.6, 1.3), (-0.02, 1.3))),
               "blue": HiveObs("blue", 0, hive_g, False, 0, (0.0, -1.8),
                               ((0.02, -1.3), (0.6, -1.3)))},
        balls=tuple(balls), flowers=(), scores={"red": 0, "blue": 0})


# ---------------------------------------------------------------- 默认值
def test_defaults_are_the_legacy_behavior():
    b = BehaviorParams()
    assert b.roles == ("any", "any")       # 两台车都能攒球也能射
    assert b.shoot_mode == "any"           # 进攻模式 + 有球就射
    assert b.pick_mode == "nearest"        # 捡最近的
    assert b.flower_before_tip is False


def test_defaults_equal_explicit_baseline():
    """显式写成基线值，结果必须与默认构造相同。"""
    explicit = BehaviorParams.from_dict({
        "role0": "any", "role1": "any", "shoot_mode": "any",
        "pick_mode": "nearest", "flower_before_tip": False,
        "wait_for_partner": False})
    assert explicit == BehaviorParams()


def test_scripted_policy_default_behavior():
    pol = ScriptedPolicy("red", np.random.default_rng(0))
    assert pol.behavior == BehaviorParams()


# ---------------------------------------------------------------- 校验
def test_roundtrip():
    b = BehaviorParams(role0="feeder", role1="finisher",
                       shoot_mode="pair", pick_mode="hive_side")
    assert BehaviorParams.from_dict(b.as_dict()) == b


def test_unknown_field_rejected():
    with pytest.raises(ValueError, match="未知字段"):
        BehaviorParams.from_dict({"nope": 1})


def test_bad_role_rejected():
    with pytest.raises(ValueError, match="不在"):
        BehaviorParams.from_dict({"role0": "goalkeeper"})


def test_bad_shoot_mode_rejected():
    with pytest.raises(ValueError, match="不在"):
        BehaviorParams.from_dict({"shoot_mode": "always"})


def test_bad_pick_mode_rejected():
    with pytest.raises(ValueError, match="不在"):
        BehaviorParams.from_dict({"pick_mode": "farthest"})


def test_bool_fields_require_bool():
    with pytest.raises(ValueError, match="true/false"):
        BehaviorParams.from_dict({"flower_before_tip": "yes"})


def test_non_dict_rejected():
    with pytest.raises(ValueError, match="必须是对象"):
        BehaviorParams.from_dict([1, 2])


def test_save_load(tmp_path):
    b = BehaviorParams(role0="feeder", shoot_mode="pair")
    p = tmp_path / "b.json"
    b.save(p)
    assert BehaviorParams.load(p) == b


# ---------------------------------------------------------------- 搜索空间
def test_behavior_space_sizes():
    assert [len(v) for v in BEHAVIOR_SPACE.values()] == [4, 3, 3]
    assert len(enumerate_behaviors()) == 36


def test_behavior_key_roundtrip():
    for key in enumerate_behaviors():
        b = BehaviorParams.from_dict(behavior_from_key(key))
        assert b.role0 in ROLES and b.shoot_mode in SHOOT_MODES
        assert b.pick_mode in PICK_MODES


def test_baseline_key_present():
    assert "any_any|any|nearest" in enumerate_behaviors()


# ---------------------------------------------------------------- 行为差异
def test_feeder_does_not_shoot_in_farm_mode():
    pol = ScriptedPolicy("red", np.random.default_rng(0),
                         behavior=BehaviorParams(role0="feeder", role1="any"))
    obs = _obs(red=(("A", -1.0, 1.0, 1), ("B", 0.0, 0.0, 1)),
               balls=(BallObs(1, "POLLEN", 0.5, 0.5),))
    acts = pol.act(obs)
    # farm 模式下 feeder 不投篮
    assert acts["A"].kind != "shoot"


def test_finisher_does_not_collect():
    pol = ScriptedPolicy("red", np.random.default_rng(0),
                         behavior=BehaviorParams(role0="finisher", role1="any"))
    obs = _obs(red=(("A", 0.0, 0.0, 0), ("B", 0.0, 0.0, 0)),
               balls=(BallObs(1, "POLLEN", 0.5, 0.5),))
    acts = pol.act(obs)
    assert acts["A"].kind != "collect"


def test_pick_enemy_first_prefers_contested_ball():
    """对手附近的球优先，即使稍远一点。"""
    balls = (BallObs(1, "POLLEN", 0.6, 0.0),    # 近，无人争
             BallObs(2, "POLLEN", 0.0, 0.9))     # 稍远，但对手就在旁边
    base = ScriptedPolicy("red", np.random.default_rng(0))
    hunter = ScriptedPolicy("red", np.random.default_rng(0),
                            behavior=BehaviorParams(pick_mode="enemy_first"))
    obs = _obs(red=(("A", 0.0, 0.0, 0),), blue=(("C", 0.1, 1.0, 0),),
               balls=balls)
    assert base.act(obs)["A"].ball == 1
    assert hunter.act(obs)["A"].ball == 2


def test_shoot_pair_mode_waits_when_short():
    pol = ScriptedPolicy("red", np.random.default_rng(0),
                         behavior=BehaviorParams(shoot_mode="pair"))
    pol.mode = "attack"
    obs = _obs(red=(("A", -0.6, 1.3, 2), ("B", 0.0, 0.0, 2)))
    acts = pol.act(obs)
    assert acts["A"].kind != "shoot"
