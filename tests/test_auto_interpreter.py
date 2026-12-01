"""AUTO 解释器的用例：用假观测驱动，不启动 MuJoCo（毫秒级）。

覆盖：顺序推进、条件判断、超时策略、共享认领表、G408 过滤、站位锁定。
"""
from __future__ import annotations

import json

from biobuzz_sim.auto import AutoInterpreter, load_auto_from_text
from biobuzz_sim.match import rules
from biobuzz_sim.match.observation import (BallObs, HiveObs, Observation,
                                           RobotObs)

STANCES = ((-0.5, 1.0), (0.5, 1.0))


def make_obs(t=0.0, carried=None, balls=(), up_cell=0, stances=STANCES,
             robots_xy=None, phase="AUTO"):
    carried = carried or {}
    xy = robots_xy or {}
    robots = {}
    for key in ("A", "B"):
        x, y = xy.get(key, (0.0, 0.0))
        n = carried.get(key, 0)
        robots[key] = RobotObs(key=key, alliance="red", x=x, y=y, yaw=0.0,
                               carried=n, carrying=("POLLEN",) * n)
    return Observation(
        time=t, phase=phase, remaining=30.0 - t, robots=robots,
        hives={"red": HiveObs("red", up_cell, 0.0, False, 0, (0.0, 2.0),
                              stances)},
        balls=tuple(balls), flowers=(), scores={"red": 0, "blue": 0})


def prog(steps_a, steps_b=None, on_timeout="next"):
    robots = {"A": {"steps": steps_a}}
    if steps_b is not None:
        robots["B"] = {"steps": steps_b}
    return load_auto_from_text(json.dumps({
        "schema": "biobuzz.auto/1", "name": "t", "alliance": "red",
        "on_timeout": on_timeout, "robots": robots}))


# ---------------------------------------------------------------- 顺序推进
def test_drive_to_completes_on_arrive():
    p = AutoInterpreter(prog([{"do": "drive_to", "x": 0.0, "y": 0.0,
                               "until": "arrived", "timeout": 5}]))
    act = p.act(make_obs(robots_xy={"A": (0.0, 0.0)}))
    assert act["A"].kind == "idle" or act["A"].kind == "goto"
    # 已经在目标点 → 条件成立，直接进下一步
    assert p.states["A"].step == 1


def test_drive_to_moves_when_far():
    p = AutoInterpreter(prog([{"do": "drive_to", "x": 1.0, "y": 1.0,
                               "until": "arrived", "timeout": 5}]))
    act = p.act(make_obs(robots_xy={"A": (0.0, 0.0)}))
    assert act["A"].kind == "goto"
    assert act["A"].target == (1.0, 1.0)
    assert p.states["A"].step == 0


def test_carried_condition_advances():
    p = AutoInterpreter(prog([
        {"do": "collect", "until": "carried>=4", "timeout": 5},
        {"do": "stop"}]))
    act = p.act(make_obs(carried={"A": 4}))
    # collect 条件已满足 → 立刻进入 stop → 程序终结
    assert p.states["A"].finished
    assert act["A"].kind == "idle"


def test_wait_uses_elapsed():
    p = AutoInterpreter(prog([{"do": "wait", "seconds": 2.0, "timeout": 5}]))
    act = p.act(make_obs(t=0.0))
    assert act["A"].kind == "idle"
    assert p.states["A"].step == 0
    act = p.act(make_obs(t=2.1))
    assert p.states["A"].finished          # 只有 1 步，走完即完成


# ---------------------------------------------------------------- 超时
def test_timeout_next_advances():
    p = AutoInterpreter(prog([
        {"do": "wait", "seconds": 2.0, "until": "never", "timeout": 1.0},
        {"do": "stop"}], on_timeout="next"))
    p.act(make_obs(t=0.0))
    act = p.act(make_obs(t=1.1))
    assert p.states["A"].step >= 2
    assert act["A"].kind == "idle"
    assert any(e["kind"] == "timeout" for e in p.events)


def test_timeout_fail_records_error():
    p = AutoInterpreter(prog([{"do": "wait", "seconds": 5.0, "until": "never",
                               "timeout": 1.0}], on_timeout="fail"))
    p.act(make_obs(t=0.0))
    act = p.act(make_obs(t=1.2))
    assert p.states["A"].failed
    assert p.failed
    assert act["A"].kind == "idle"
    snap = p.snapshot()
    assert snap["robots"]["A"]["error"]
    assert snap["failed"] is True


# ---------------------------------------------------------------- 认领
def test_two_robots_claim_different_balls():
    balls = (BallObs(1, "POLLEN", 1.0, 0.0), BallObs(2, "POLLEN", -1.0, 0.0))
    p = AutoInterpreter(prog(
        [{"do": "collect", "until": "carried>=4", "timeout": 5}],
        [{"do": "collect", "until": "carried>=4", "timeout": 5}]))
    act = p.act(make_obs(balls=balls, robots_xy={"A": (0.9, 0.0),
                                                 "B": (-0.9, 0.0)}))
    assert {act["A"].ball, act["B"].ball} == {1, 2}
    assert set(p.claims.values()) == {"A", "B"}


def test_robot_does_not_steal_teammate_ball():
    balls = (BallObs(1, "POLLEN", 0.1, 0.0),)
    p = AutoInterpreter(prog(
        [{"do": "collect", "until": "carried>=4", "timeout": 5}],
        [{"do": "collect", "until": "carried>=4", "timeout": 5}]))
    p.claims[1] = "B"
    act = p.act(make_obs(balls=balls))
    assert act["A"].kind == "idle"
    assert act["B"].ball == 1


def test_opponent_nectar_never_claimed():
    """G408：对手 NECTAR 一律不碰。"""
    balls = (BallObs(1, "NECTAR_blue", 0.1, 0.0),)
    p = AutoInterpreter(prog([{"do": "collect", "kind": "any",
                               "until": "never", "timeout": 5}]))
    act = p.act(make_obs(balls=balls))
    assert act["A"].kind == "idle"


def test_own_nectar_claimed():
    balls = (BallObs(1, "NECTAR_red", 0.1, 0.0),)
    p = AutoInterpreter(prog([{"do": "collect", "kind": "own_nectar",
                               "until": "never", "timeout": 5}]))
    act = p.act(make_obs(balls=balls))
    assert act["A"].ball == 1


def test_pollen_kind_filter():
    balls = (BallObs(1, "NECTAR_red", 0.1, 0.0),
             BallObs(2, "POLLEN", 0.2, 0.0))
    p = AutoInterpreter(prog([{"do": "collect", "kind": "pollen",
                               "until": "never", "timeout": 5}]))
    act = p.act(make_obs(balls=balls))
    assert act["A"].ball == 2


def test_claims_dropped_when_ball_gone():
    balls = (BallObs(1, "POLLEN", 0.1, 0.0),)
    p = AutoInterpreter(prog([{"do": "collect", "until": "never",
                               "timeout": 5}]))
    p.act(make_obs(balls=balls))
    assert 1 in p.claims
    p.act(make_obs(balls=()))
    assert 1 not in p.claims


# ---------------------------------------------------------------- 站位
def test_shoot_hive_uses_own_stance():
    p = AutoInterpreter(prog([{"do": "shoot_hive", "until": "never",
                               "timeout": 5}],
                             [{"do": "shoot_hive", "until": "never",
                               "timeout": 5}]))
    act = p.act(make_obs(carried={"A": 4, "B": 4}))
    assert act["A"].target == STANCES[0]
    assert act["B"].target == STANCES[1]
    kinds = {act["A"].kind, act["B"].kind}
    assert kinds == {"shoot"}


def test_shoot_hive_stance_latched_across_tip():
    """HIVE 翻转后 up_cell 换边、站位跳到对面 —— 步骤中途不能跟着跳。"""
    p = AutoInterpreter(prog([{"do": "shoot_hive", "until": "carried==0",
                               "timeout": 20}]))
    act0 = p.act(make_obs(t=0.0, carried={"A": 4}, up_cell=0))
    first = act0["A"].target
    # 翻转：up_cell 换边，站位整体挪到场地另一侧
    flipped = ((0.5, -1.0), (-0.5, -1.0))
    act1 = p.act(make_obs(t=1.0, carried={"A": 3}, up_cell=1,
                          stances=flipped))
    assert act1["A"].target == first


def test_park_target_is_loading_zone_center():
    p = AutoInterpreter(prog([{"do": "park", "until": "never",
                               "timeout": 5}]))
    act = p.act(make_obs())
    x0, x1, y0, y1 = rules.LOADING_ZONE["red"]
    assert act["A"].target == (0.5 * (x0 + x1), 0.5 * (y0 + y1))


# ---------------------------------------------------------------- 其它
def test_stop_finishes_program():
    p = AutoInterpreter(prog([{"do": "stop"}]))
    act = p.act(make_obs())
    assert p.states["A"].finished
    assert act["A"].kind == "idle"


def test_program_without_b_still_idles_b():
    p = AutoInterpreter(prog([{"do": "stop"}]))
    act = p.act(make_obs())
    assert "B" in act and act["B"].kind == "idle"


def test_never_until_never_advances():
    p = AutoInterpreter(prog([{"do": "collect", "until": "never",
                               "timeout": 30}]))
    p.act(make_obs(t=0.0))
    p.act(make_obs(t=29.0))
    assert p.states["A"].step == 0


def test_snapshot_shape():
    p = AutoInterpreter(prog([{"do": "stop"}]))
    p.act(make_obs())
    snap = p.snapshot()
    assert set(snap) >= {"program", "fingerprint", "on_timeout", "failed",
                         "robots", "events"}
    assert snap["robots"]["A"]["total_steps"] == 1
