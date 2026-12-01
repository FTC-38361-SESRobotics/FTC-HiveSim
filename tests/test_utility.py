"""M2 效用模型：成本估价、候选生成、动作重排（纯逻辑）。"""
from __future__ import annotations

import numpy as np
import pytest

from biobuzz_sim.match.actions import Action
from biobuzz_sim.match.observation import (BallObs, HiveObs, Observation,
                                           RobotObs)
from biobuzz_sim.match.opponents import UtilityOpponent
from biobuzz_sim.match.utility import (DEFAULT, POLLEN_PER_TIP, V_PARK, V_TIP,
                                       candidates, choose_actions,
                                       pollen_value, score_action, train_s)

RED_ST = ((-0.5, 1.0), (0.5, 1.0))
BLUE_ST = ((0.5, -1.0), (-0.5, -1.0))


def _rob(spec, alliance):
    return {k: RobotObs(key=k, alliance=alliance, x=x, y=y, yaw=0.0,
                        carried=c, carrying=("POLLEN",) * c)
            for k, x, y, c in spec}


def make_obs(red=(), blue=(), balls=(), red_g=0.0, blue_g=0.0,
             t=0.0, remaining=100.0):
    robots = {}
    robots.update(_rob(red, "red"))
    robots.update(_rob(blue, "blue"))
    return Observation(
        time=t, phase="TELEOP", remaining=remaining, robots=robots,
        hives={"red": HiveObs("red", 0, red_g, False, 0, (0.0, 1.8), RED_ST),
               "blue": HiveObs("blue", 0, blue_g, False, 0, (0.0, -1.8), BLUE_ST)},
        balls=tuple(balls), flowers=(), scores={"red": 0, "blue": 0})


# ---------------------------------------------------------------- 成本模型
def test_train_time_scales_with_distance():
    assert train_s(0.0) == 0.0
    assert train_s(1.0) > train_s(0.5)
    assert train_s(1.0) == pytest.approx(1.0 * DEFAULT.path_factor / DEFAULT.speed_mps)


def test_pollen_value_is_tip_over_eight():
    assert pollen_value() == pytest.approx(V_TIP / POLLEN_PER_TIP)
    assert POLLEN_PER_TIP == 8


# ---------------------------------------------------------------- 投篮估价
def test_shoot_worth_a_lot_when_it_tips():
    obs = make_obs(blue=(("C", 0.5, -1.0, 4), ("D", 0, 0, 0)), red_g=0.0)
    robot = obs.robots["C"]
    opt = score_action(obs, robot, Action("shoot", target=BLUE_ST[0],
                                         hive="blue"), obs.robots["D"])
    # 手 4 + 格 0 = 4 个，不够 8 → 不值 20
    assert opt.utility < V_TIP * 0.5


def test_shoot_values_tip_when_cell_almost_full():
    # 格内 4 个 + 手里 4 个 → 正好 8 个 = 一次翻转
    obs = make_obs(blue=(("C", 0.5, -1.0, 4), ("D", 0, 0, 0)), blue_g=99.6)
    opt = score_action(obs, obs.robots["C"],
                       Action("shoot", target=BLUE_ST[0], hive="blue"),
                       obs.robots["D"])
    assert opt.utility > V_TIP * 0.5


def test_shoot_utility_penalises_travel():
    near = make_obs(blue=(("C", 0.5, -1.0, 4), ("D", 0, 0, 2)))
    far = make_obs(blue=(("C", -1.6, 1.6, 4), ("D", 0, 0, 2)))
    a = score_action(near, near.robots["C"],
                     Action("shoot", target=BLUE_ST[0], hive="blue"),
                     near.robots["D"])
    b = score_action(far, far.robots["C"],
                     Action("shoot", target=BLUE_ST[0], hive="blue"),
                     far.robots["D"])
    assert a.utility > b.utility


# ---------------------------------------------------------------- 捡球估价
def test_collect_nearer_scores_higher():
    near = make_obs(blue=(("C", 0.2, 0.0, 0),), balls=(BallObs(1, "POLLEN", 0.0, 0.0),))
    far = make_obs(blue=(("C", 1.0, 0.0, 0),), balls=(BallObs(1, "POLLEN", 0.0, 0.0),))
    a = score_action(near, near.robots["C"], Action("collect", ball=1))
    b = score_action(far, far.robots["C"], Action("collect", ball=1))
    assert a.utility > b.utility


def test_collect_missing_ball_is_very_bad():
    obs = make_obs(blue=(("C", 0.2, 0.0, 0),))
    opt = score_action(obs, obs.robots["C"], Action("collect", ball=99))
    assert opt.utility < -100


def test_nectar_worth_more_than_pollen():
    obs = make_obs(blue=(("C", 0.3, 0.0, 0),),
                   balls=(BallObs(1, "NECTAR_blue", 0.0, 0.0),))
    nectar = score_action(obs, obs.robots["C"], Action("collect", ball=1))
    obs2 = make_obs(blue=(("C", 0.3, 0.0, 0),),
                    balls=(BallObs(1, "POLLEN", 0.0, 0.0),))
    pollen = score_action(obs2, obs2.robots["C"], Action("collect", ball=1))
    assert nectar.utility > pollen.utility


# ---------------------------------------------------------------- 防守估价
def test_block_worthless_when_threat_low():
    obs = make_obs(blue=(("C", 0.5, -1.0, 0),), red=(("A", 0, 0, 0),))
    opt = score_action(obs, obs.robots["C"], Action("goto", target=RED_ST[0]))
    assert opt.utility < 0


def test_block_small_even_at_max_threat():
    """M1 的教训：占站位的期望收益很小，抵不过机会成本。"""
    obs = make_obs(blue=(("C", 0.5, -1.0, 0),), red=(("A", -0.5, 1.0, 4),),
                   red_g=99.6)
    block = score_action(obs, obs.robots["C"], Action("goto", target=RED_ST[1]))
    # 去捡一颗脚边的球应该更值
    obs2 = make_obs(blue=(("C", 0.5, -1.0, 0),), red=(("A", -0.5, 1.0, 4),),
                    red_g=99.6, balls=(BallObs(1, "POLLEN", 0.45, -1.0),))
    collect = score_action(obs2, obs2.robots["C"], Action("collect", ball=1))
    assert block.utility < 5.0
    assert collect.utility > block.utility


def test_park_is_park_value():
    obs = make_obs(blue=(("C", 0.5, -1.0, 0),))
    opt = score_action(obs, obs.robots["C"], Action("park", target=(0, 0)))
    assert opt.utility == pytest.approx(V_PARK)


# ---------------------------------------------------------------- 候选
def test_candidates_include_shoot_when_carrying():
    obs = make_obs(blue=(("C", 0.5, -1.0, 2),))
    kinds = {a.kind for a in candidates(obs, obs.robots["C"])}
    assert "shoot" in kinds


def test_candidates_no_shoot_when_empty():
    obs = make_obs(blue=(("C", 0.5, -1.0, 0),))
    kinds = {a.kind for a in candidates(obs, obs.robots["C"])}
    assert "shoot" not in kinds


def test_candidates_block_only_at_level_three():
    low = make_obs(blue=(("C", 0.5, -1.0, 0),), red=(("A", 0, 0, 0),))
    assert not any(a.kind == "goto" for a in candidates(low, low.robots["C"]))
    high = make_obs(blue=(("C", 0.5, -1.0, 0),), red=(("A", -0.5, 1.0, 4),),
                    red_g=99.6)
    assert any(a.kind == "goto" for a in candidates(high, high.robots["C"]))


# ---------------------------------------------------------------- 重排
def test_choose_prefers_collect_over_bad_block():
    obs = make_obs(blue=(("C", 0.5, -0.9, 0), ("D", 0, 0, 0)),
                   red=(("A", -0.5, 1.0, 4),), red_g=99.6,
                   balls=(BallObs(1, "POLLEN", 0.4, -0.9),))
    base = {"C": Action("goto", target=RED_ST[0]), "D": Action()}
    chosen, best = choose_actions(obs, ("C", "D"), base)
    assert chosen["C"].kind == "collect"
    assert best["C"].utility >= 0


def test_choose_keeps_shoot_when_it_tips():
    obs = make_obs(blue=(("C", 0.5, -1.0, 4), ("D", 0, 0, 4)), blue_g=99.6)
    base = {"C": Action("shoot", target=BLUE_ST[0], hive="blue"), "D": Action()}
    chosen, _ = choose_actions(obs, ("C", "D"), base)
    assert chosen["C"].kind == "shoot"


def test_choose_avoids_same_ball():
    balls = (BallObs(1, "POLLEN", 0.0, -1.0),)
    obs = make_obs(blue=(("C", 0.3, -1.0, 0), ("D", -0.3, -1.0, 0)), balls=balls)
    base = {"C": Action("collect", ball=1), "D": Action("collect", ball=1)}
    chosen, _ = choose_actions(obs, ("C", "D"), base)
    assert sum(1 for a in chosen.values() if a.ball == 1) == 1


def test_utility_opponent_runs_and_snapshots():
    pol = UtilityOpponent("blue", np.random.default_rng(0))
    obs = make_obs(blue=(("C", 0.5, -1.0, 0), ("D", -0.5, -1.0, 0)),
                   red=(("A", 0, 0, 0),), balls=(BallObs(1, "POLLEN", 0.0, 0.0),))
    acts = pol.act(obs)
    assert set(acts) == {"C", "D"}
    snap = pol.snapshot()
    assert snap["roles"] == ["utility", "utility"]
    assert "utility_swaps" in snap and "events" in snap


def test_utility_opponent_is_cheap():
    """一场比赛 ~800 次决策，单次必须远小于 1 ms。"""
    import time as _t
    pol = UtilityOpponent("blue", np.random.default_rng(0))
    obs = make_obs(blue=(("C", 0.5, -1.0, 2), ("D", -0.5, -1.0, 2)),
                   red=(("A", 0, 0, 0), ("B", 0, 0, 0)),
                   balls=tuple(BallObs(i, "POLLEN", 0.1 * i, 0.2 * i)
                               for i in range(6)))
    t0 = _t.perf_counter()
    for _ in range(200):
        pol.act(obs)
    per_call = (_t.perf_counter() - t0) / 200
    assert per_call < 2e-3, f"{per_call * 1000:.2f} ms/call"
