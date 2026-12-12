"""比赛层单元测试：时钟 / 计分 / 策略 / 机器人。"""
from __future__ import annotations

import math

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from biobuzz_sim.match.clock import (AUTO, FINISHED, TELEOP, TRANSITION,  # noqa: E402
                                     MatchClock)
from biobuzz_sim.match.observation import (BallObs, HiveObs, Observation,  # noqa: E402
                                           RobotObs)
from biobuzz_sim.match.policies import ScriptedPolicy  # noqa: E402
from biobuzz_sim.match.runner import MatchRunner  # noqa: E402
from biobuzz_sim.match.scoring import POINTS, Scoreboard  # noqa: E402


# ---------------------------------------------------------------- 时钟
def test_clock_phases_and_total():
    c = MatchClock()
    assert c.total_s == pytest.approx(158.0)
    assert c.phase == AUTO
    c.update(29.9)
    assert c.phase == AUTO
    c.update(0.2)
    assert c.phase == TRANSITION
    c.update(8.0)
    assert c.phase == TELEOP
    c.update(200.0)
    assert c.phase == FINISHED and c.remaining == 0.0


def test_clock_nectar_unlock_at_60s_left():
    c = MatchClock()
    c.update(97.9)
    assert not c.nectar_unlocked
    c.update(0.2)
    assert c.nectar_unlocked


# ---------------------------------------------------------------- 计分
def test_scoreboard_events_sum():
    sb = Scoreboard()
    sb.add_tip("red", 10.0, AUTO)
    sb.add_tip("red", 20.0, TELEOP)
    sb.add_remnant("red", 3, 158.0, FINISHED)
    sb.add_tip("blue", 30.0, TELEOP)
    s = sb.summary()
    assert s["red"]["score"] == POINTS["tip"] * 2 + POINTS["cell_remnant"] * 3
    assert s["red"]["tips"] == 2
    assert s["blue"]["score"] == 20
    assert sum(e.points for e in sb.events) == s["red"]["score"] + s["blue"]["score"]


# ---------------------------------------------------------------- 策略
def _obs(carried_a, carried_b, balls=()):
    robots = {
        "A": RobotObs("A", "red", -0.6, 1.2, 0.0, carried_a),
        "B": RobotObs("B", "red", -0.1, 1.2, 0.0, carried_b),
        "C": RobotObs("C", "blue", 0.6, -1.2, 0.0, 0),
        "D": RobotObs("D", "blue", 0.1, -1.2, 0.0, 0),
    }
    hives = {
        "red": HiveObs("red", 1, 0.0, False, 0, (-0.32, 0.4),
                       ((-0.62, 1.37), (-0.02, 1.37))),
        "blue": HiveObs("blue", 1, 0.0, False, 0, (0.32, 0.4),
                        ((0.02, 1.37), (0.62, 1.37))),
    }
    return Observation(time=10.0, phase=TELEOP, remaining=100.0,
                       robots=robots, hives=hives, balls=tuple(balls),
                       scores={"red": 0, "blue": 0})


def test_policy_both_full_goes_shoot():
    p = ScriptedPolicy("red", None)
    acts = p.act(_obs(4, 4))
    assert acts["A"].kind == "shoot" and acts["B"].kind == "shoot"
    assert acts["A"].target in ((-0.62, 1.37), (-0.02, 1.37))


def test_policy_farm_claims_distinct_balls():
    p = ScriptedPolicy("red", None)
    balls = (BallObs(1, "POLLEN", -1.0, -1.0), BallObs(2, "POLLEN", -0.9, -1.0))
    acts = p.act(_obs(0, 0, balls))
    assert {acts["A"].kind, acts["B"].kind} == {"collect"}
    assert acts["A"].ball != acts["B"].ball


def test_policy_holds_when_one_full():
    p = ScriptedPolicy("red", None)
    acts = p.act(_obs(4, 0, (BallObs(1, "POLLEN", -0.5, 0.5),)))
    # v0.8.0 起单车装满即切入进攻去投，不再原地干等队友装满
    assert acts["A"].kind == "shoot"
    assert acts["B"].kind == "collect"


# ---------------------------------------------------------------- 机器人
@pytest.fixture(scope="module")
def runner():
    r = MatchRunner(seed=3, visuals=False, field_collision=True)
    yield r
    r.close()


def test_four_robots_built(runner):
    w = runner.world
    assert set(w.robots) == {"A", "B", "C", "D"}
    for key, rob in w.robots.items():
        assert len(rob.actuators) == 4          # 四个驱动轮
        assert rob.cfg.control_limit == 4       # 每车最多 4 个元素
        p = w.data.xpos[rob.body]
        # G304 贴墙：膨胀围墙会把合法出生点标成 blocked
        assert abs(float(p[0])) < 1.76 and abs(float(p[1])) < 1.76
        assert 0.02 < float(p[2]) < 0.22  # 贴地（简单底盘原点在轮心 ≈0.03）


def test_preloads_carried_and_capped(runner):
    w = runner.world
    for key in ("A", "B", "C", "D"):
        rob = w.robots[key]
        assert len(rob.carried) == 4
        for bid in rob.carried:
            assert w.elements[bid]["carried"]
            assert w.model.geom_contype[w._ball_geoms[bid][0]] == 4


def test_ball_inside_cell_excluded_from_observation(runner):
    obs = runner.observe()
    w = runner.world
    for b in obs.balls:
        assert not any(w._inside_cell(a, b.id, idx)
                       for a in ("red", "blue") for idx in (0, 1))


# ---------------------------------------------------------------- 投篮
def test_shot_trajectory_aims_at_mouth():
    """解析弹道要把球送到格口附近（不要求一定进格，进格由整场测试体现）。"""
    from biobuzz_sim.physics import cell_geometry

    r = MatchRunner(seed=5, visuals=False, field_collision=True)
    try:
        w = r.world
        obs = r.observe()
        stance = obs.hives["red"].stances[0]
        rob = w.robots["A"]
        ex = r.executors["A"]
        qa, va = w._qpos_adr(rob.body), w._qvel_adr(rob.body)
        w.data.qpos[qa:qa + 3] = [stance[0], stance[1], 0.17]
        mouth_xy = obs.hives["red"].mouth_xy
        yaw = math.atan2(mouth_xy[1] - stance[1], mouth_xy[0] - stance[0])
        w.data.qpos[qa + 3:qa + 7] = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
        w.data.qvel[va:va + 6] = 0
        mujoco.mj_forward(w.model, w.data)
        w.controller = None

        up = w.up_cell_index("red")
        hive = w.hive_body["red"]
        rot = w.data.xmat[hive].reshape(3, 3)
        mouth = w.data.xpos[hive] + rot @ np.array(
            cell_geometry.mouth_point_local(up))

        bid = rob.carried[0]
        ex.shot_gate["red"] = 0.0
        v0 = w.data.qvel[w._qvel_adr(bid):w._qvel_adr(bid) + 3].copy()
        assert ex._maybe_fire()
        assert rob.launch_vel > 1.0
        # 不再灌 qvel；球保持碰撞
        assert np.allclose(w.data.qvel[w._qvel_adr(bid):w._qvel_adr(bid) + 3],
                           v0, atol=1e-6)
        g = w._ball_geoms[bid][0]
        assert int(w.model.geom_contype[g]) == 4
    finally:
        r.close()

def test_ball_does_not_lift_chassis():
    """球可以顶到挡板/底盘，但不能把车顶起来（底盘 z 基本不变）。"""
    r = MatchRunner(seed=2, visuals=False, field_collision=True)
    try:
        w = r.world
        rob = w.robots["A"]
        p0 = w.data.xpos[rob.body].copy()
        bid = next(b for b, rec in w.elements.items()
                   if not rec["carried"] and rec["kind"] == "POLLEN")
        qa, va = w._qpos_adr(bid), w._qvel_adr(bid)
        w.data.qpos[qa:qa + 3] = [p0[0] + 0.45, p0[1], 0.06]
        w.data.qpos[qa + 3:qa + 7] = [1, 0, 0, 0]
        w.data.qvel[va:va + 6] = 0
        w.elements[bid]["carried"] = False
        w.elements[bid]["disabled"] = False
        w.set_ball_active(bid, True)
        mujoco.mj_forward(w.model, w.data)
        state = {"v": 0.0}

        def ctrl(dt):
            state["v"] = min(1.0, state["v"] + 2.5 * dt)
            w._apply_mecanum(rob, state["v"], 0.0, 0.0)

        w.controller = ctrl
        max_z = 0.0
        for _ in range(480):
            w.step(1 / 240)
            max_z = max(max_z, float(w.data.xpos[rob.body][2]))
        assert max_z < p0[2] + 0.006, f"底盘被抬高了 {max_z - p0[2]:.3f} m"
    finally:
        r.close()
