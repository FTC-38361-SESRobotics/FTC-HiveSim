"""反应式对手：威胁建模 + 三种角色（纯逻辑，毫秒级）。"""
from __future__ import annotations

import numpy as np
import pytest

from biobuzz_sim.match.actions import Action
from biobuzz_sim.match.observation import (BallObs, HiveObs, Observation,
                                           RobotObs)
from biobuzz_sim.match.opponent import (TIP_MASS_G, ball_mass_g, block_target,
                                        estimate_threat, grams_in_hand,
                                        poach_ball)
from biobuzz_sim.match.opponents import OPPONENTS, CounterPolicy, make_opponent

RED_ST = ((-0.5, 1.0), (0.5, 1.0))
BLUE_ST = ((0.5, -1.0), (-0.5, -1.0))


def _robots(spec, alliance):
    out = {}
    for key, x, y, carried in spec:
        out[key] = RobotObs(key=key, alliance=alliance, x=x, y=y, yaw=0.0,
                            carried=carried,
                            carrying=("POLLEN",) * carried)
    return out


def make_obs(red=(), blue=(), balls=(), red_g=0.0, blue_g=0.0,
             t=0.0, remaining=100.0):
    robots = {}
    robots.update(_robots(red, "red"))
    robots.update(_robots(blue, "blue"))
    return Observation(
        time=t, phase="TELEOP", remaining=remaining, robots=robots,
        hives={
            "red": HiveObs("red", 0, red_g, False, 0, (0.0, 1.8), RED_ST),
            "blue": HiveObs("blue", 0, blue_g, False, 0, (0.0, -1.8), BLUE_ST),
        },
        balls=tuple(balls), flowers=(), scores={"red": 0, "blue": 0})


# ---------------------------------------------------------------- 质量
def test_tip_mass_is_eight_pollen():
    assert TIP_MASS_G == pytest.approx(199.2, abs=0.05)


def test_ball_mass_by_kind():
    assert ball_mass_g("POLLEN") == pytest.approx(24.9)
    assert ball_mass_g("NECTAR_red") == pytest.approx(41.3)
    assert grams_in_hand(("POLLEN", "POLLEN")) == pytest.approx(49.8)


# ---------------------------------------------------------------- 威胁等级
def test_threat_level_low_when_nothing():
    t = estimate_threat(make_obs(red=(("A", 0, 0, 0), ("B", 0, 0, 0))), "red")
    assert t.grams_to_tip == pytest.approx(TIP_MASS_G)
    assert t.balls_to_tip == 8
    assert t.level == 0


def test_threat_level_three_when_one_robot_away():
    # 上格 124.5 g（5 个）+ 手里 3 个 74.7 g → 还差 0 g
    t = estimate_threat(make_obs(red=(("A", 0, 0, 3), ("B", 0, 0, 0)),
                                 red_g=124.5), "red")
    assert t.grams_to_tip == 0.0
    assert t.level == 3


def test_threat_accounts_for_hand_and_cell():
    # 上格 99.6 g（4 个）+ 手里共 2 个（49.8）→ 还差 49.8 g = 2 个
    t = estimate_threat(make_obs(red=(("A", 0, 0, 1), ("B", 0, 0, 1)),
                                 red_g=99.6), "red")
    assert t.grams_to_tip == pytest.approx(49.8, abs=0.1)
    assert t.balls_to_tip == 2
    assert t.level == 3         # 一台车装满（4 个）就能翻


def test_threat_level_two():
    # 上格 2 个 + 手里 1 个 → 还差 5 个：一台车装满也不够
    t = estimate_threat(make_obs(red=(("A", 0, 0, 1), ("B", 0, 0, 0)),
                                 red_g=49.8), "red")
    assert t.balls_to_tip == 5
    assert t.level == 2


def test_loaded_key_is_fullest_robot():
    t = estimate_threat(make_obs(red=(("A", 0, 0, 1), ("B", 0, 0, 4))), "red")
    assert t.loaded_key == "B"


def test_target_balls_only_near_enemy():
    balls = (BallObs(1, "POLLEN", 0.0, 0.5),      # 靠近红车
             BallObs(2, "POLLEN", 1.6, -1.6))     # 远处
    t = estimate_threat(make_obs(red=(("A", 0.0, 0.0, 0), ("B", 0, 0, 0)),
                                 balls=balls), "red")
    assert t.target_balls == (1,)


def test_stances_taken_detected():
    t = estimate_threat(make_obs(red=(("A", -0.5, 1.0, 0), ("B", 0, 0, 0))), "red")
    assert 0 in t.stances_taken


# ---------------------------------------------------------------- 封站位
def test_block_target_is_stance_of_loaded_enemy():
    obs = make_obs(red=(("A", -0.5, 1.0, 4), ("B", 0.0, 0.0, 0)))
    # A 已经站在 0 号位 → 防守方去 1 号位逼它换边
    assert block_target(obs, "red") == RED_ST[1]


def test_block_target_free_stance_when_none_taken():
    # 离 0 号位 0.54 m > 0.45 m，不算占用
    obs = make_obs(red=(("A", -0.3, 1.5, 4), ("B", 0.0, 0.0, 0)))
    assert block_target(obs, "red") == RED_ST[0]


def test_block_target_none_without_hive():
    obs = make_obs(red=(("A", 0, 0, 0),))
    obs.hives.pop("red")
    assert block_target(obs, "red") is None


# ---------------------------------------------------------------- 抢球
def test_poach_picks_ball_we_reach_first():
    balls = (BallObs(1, "POLLEN", 0.0, 0.0),)     # 我方 0.5 m，对方 1.0 m
    obs = make_obs(red=(("A", 1.0, 0.0, 0),), blue=(("C", 0.5, 0.0, 0),),
                   balls=balls)
    mine = [r for r in obs.robots.values() if r.alliance == "blue"]
    assert poach_ball(obs, "red", mine, 1.5).id == 1


def test_poach_skips_ball_we_cannot_win():
    balls = (BallObs(1, "POLLEN", 0.0, 0.0),)     # 对方 0.2 m，我方 1.2 m
    obs = make_obs(red=(("A", 0.2, 0.0, 0),), blue=(("C", 1.2, 0.0, 0),),
                   balls=balls)
    mine = [r for r in obs.robots.values() if r.alliance == "blue"]
    assert poach_ball(obs, "red", mine, 1.5) is None


def test_poach_ignores_balls_enemy_not_watching():
    balls = (BallObs(1, "POLLEN", -1.6, 0.0),)
    obs = make_obs(red=(("A", 1.4, 0.0, 0),), blue=(("C", -1.4, 0.0, 0),),
                   balls=balls)
    mine = [r for r in obs.robots.values() if r.alliance == "blue"]
    assert poach_ball(obs, "red", mine, 1.5) is None


# ---------------------------------------------------------------- 对手策略
def test_registry_names():
    assert set(OPPONENTS) == {"scripted_v020", "counter_blocker",
                              "counter_poacher", "counter_mix"}


def test_make_opponent_baseline_is_scripted():
    from biobuzz_sim.match.policies import ScriptedPolicy
    pol = make_opponent("scripted_v020", "blue", np.random.default_rng(0))
    assert isinstance(pol, ScriptedPolicy)


def test_make_opponent_unknown_raises():
    with pytest.raises(KeyError, match="未知对手"):
        make_opponent("nope", "blue", np.random.default_rng(0))


def test_unknown_role_raises():
    with pytest.raises(ValueError, match="未知角色"):
        CounterPolicy("blue", np.random.default_rng(0), roles=("nope", "rusher"))


def test_blocker_takes_enemy_stance_when_threat_high():
    pol = CounterPolicy("blue", np.random.default_rng(0),
                        roles=("blocker", "rusher"), defend_from_level=2)
    obs = make_obs(red=(("A", -0.5, 1.0, 4), ("B", 0.0, 0.0, 0)),
                   blue=(("C", 0.0, -1.4, 0), ("D", 0.0, -1.6, 0)),
                   red_g=99.6)
    acts = pol.act(obs)
    assert acts["C"].kind == "goto"
    assert acts["C"].target in (RED_ST[0], RED_ST[1])
    assert pol.blocks >= 1
    assert any(e["kind"] == "block" for e in pol.events)


def test_blocker_does_not_act_when_threat_low():
    pol = CounterPolicy("blue", np.random.default_rng(0),
                        roles=("blocker", "rusher"), defend_from_level=2)
    obs = make_obs(red=(("A", 0, 0, 0), ("B", 0, 0, 0)),
                   blue=(("C", 0.0, -1.4, 0), ("D", 0.0, -1.6, 0)))
    acts = pol.act(obs)
    assert acts["C"].kind != "goto" or acts["C"].target not in (RED_ST[0], RED_ST[1])
    assert pol.blocks == 0


def test_blocker_does_not_interrupt_shooting():
    """车已经满载 → 让它去射，不要拉去防守。"""
    pol = CounterPolicy("blue", np.random.default_rng(0),
                        roles=("blocker", "rusher"), defend_from_level=2)
    obs = make_obs(red=(("A", -0.5, 1.0, 4), ("B", 0.0, 0.0, 0)),
                   blue=(("C", 0.0, -1.4, 4), ("D", 0.0, -1.6, 0)),
                   red_g=99.6)
    acts = pol.act(obs)
    assert acts["C"].kind in ("hold", "shoot")     # 保持原意图，不被拉走
    assert pol.blocks == 0


def test_poacher_collects_contested_ball():
    balls = (BallObs(1, "POLLEN", 0.0, -1.0),)
    pol = CounterPolicy("blue", np.random.default_rng(0),
                        roles=("poacher", "rusher"))
    obs = make_obs(red=(("A", 0.6, -1.0, 0), ("B", 1.4, 0.0, 0)),
                   blue=(("C", 0.5, -1.0, 0), ("D", -1.0, -0.5, 0)),
                   balls=balls)
    acts = pol.act(obs)
    assert acts["C"].kind == "collect" and acts["C"].ball == 1
    assert pol.poaches >= 1


def test_no_defence_in_endgame():
    """最后几秒该停车，不该去防守。"""
    pol = CounterPolicy("blue", np.random.default_rng(0),
                        roles=("blocker", "rusher"), defend_from_level=2)
    obs = make_obs(red=(("A", -0.5, 1.0, 4), ("B", 0, 0, 0)),
                   blue=(("C", 0.0, -1.4, 0), ("D", 0.0, -1.6, 0)),
                   red_g=99.6, remaining=5.0)
    pol.act(obs)
    assert pol.blocks == 0


def test_snapshot_shape():
    pol = CounterPolicy("blue", np.random.default_rng(0), roles=("blocker", "rusher"))
    pol.act(make_obs(red=(("A", 0, 0, 0),), blue=(("C", 0, -1, 0),)))
    snap = pol.snapshot()
    assert snap["alliance"] == "blue"
    assert snap["roles"] == ["blocker", "rusher"]
    assert set(snap) >= {"blocks", "poaches", "threat", "events"}
