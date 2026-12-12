"""真碰撞吸球：开 intake 电机，靠辊摩擦进仓；侧碰/花槽不能吸。"""
from __future__ import annotations

import math

import mujoco
import numpy as np
import pytest

from biobuzz_sim.match.runner import MatchRunner
from biobuzz_sim.match import rules
from biobuzz_sim.physics.robot_model import BALL_GEOM_CA, hopper_aabb


def _dump_hopper(w, r) -> None:
    for bid in list(r.carried):
        rec = w.elements[bid]
        rec["carried"] = False
        w.set_ball_active(bid, True)
        bqa = w._qpos_adr(bid)
        w.data.qpos[bqa:bqa + 3] = [1.35, 1.35, 0.08]
        w.data.qvel[w._qvel_adr(bid):w._qvel_adr(bid) + 6] = 0.0
    r.carried.clear()


def _free_pollen(w):
    for bid, rec in w.elements.items():
        if rec["kind"] == "POLLEN" and not rec["carried"] and not rec["disabled"]:
            if bid in w._garden_pins or bid in w._flower_pins:
                continue
            return bid
    return None


def _park(w, r, x, y, yaw=0.0):
    qa = w._qpos_adr(r.body)
    w.data.qpos[qa] = x
    w.data.qpos[qa + 1] = y
    w.data.qpos[qa + 3:qa + 7] = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
    w.data.qvel[w._qvel_adr(r.body):w._qvel_adr(r.body) + 6] = 0.0
    r.plane_yaw = yaw
    r.plane_yaw_init = True


def test_front_roller_feeds_hopper():
    rng = MatchRunner(seed=4, visuals=False, field_collision=False)
    try:
        w = rng.world
        r = w.robots["A"]
        for bid in list(r.carried):
            w.elements[bid]["carried"] = False
            w.set_ball_active(bid, True)
            qa_b = w._qpos_adr(bid)
            w.data.qpos[qa_b:qa_b + 3] = [1.4, 1.4, 0.08]
        r.carried.clear()
        ball = _free_pollen(w)
        assert ball is not None
        qa = w._qpos_adr(r.body)
        w.data.qpos[qa] = 0.0
        w.data.qpos[qa + 1] = 0.0
        w.data.qpos[qa + 3:qa + 7] = [1.0, 0.0, 0.0, 0.0]
        r.plane_yaw = 0.0
        r.plane_yaw_init = True
        bqa = w._qpos_adr(ball)
        w.data.qpos[bqa:bqa + 3] = [0.26, 0.0, -0.02 + rules.POLLEN_R + 0.001]
        w.data.qpos[bqa + 3:bqa + 7] = [1.0, 0.0, 0.0, 0.0]
        w.data.qvel[w._qvel_adr(ball):w._qvel_adr(ball) + 6] = 0.0
        mujoco.mj_forward(w.model, w.data)
        g = w._ball_geoms[ball][0]
        assert int(w.model.geom_contype[g]) == 4
        assert int(w.model.geom_conaffinity[g]) == int(BALL_GEOM_CA)

        def ctrl(dt):
            w.set_intake_power(r, 1.0)
            w._apply_mecanum(r, 0.12, 0.0, 0.0, dt=dt)

        w.controller = ctrl
        ts = float(w.model.opt.timestep)
        got = False
        for _ in range(int(4.0 / ts)):
            w.step(ts)
            if ball in r.carried:
                got = True
                break
        assert got, "车头辊应把球送进仓"
        # 仓内保持碰撞、受重力（急刹后不会悬浮钉死）
        assert int(w.model.geom_contype[g]) == 4
        z0 = float(w.data.xpos[ball][2])
        w.controller = lambda dt: w.set_intake_power(r, 0.0)
        for _ in range(int(0.25 / ts)):
            w.step(ts)
        assert abs(float(w.data.xpos[ball][2]) - z0) < 0.12
        xmin, xmax, ymin, ymax, zmin, zmax = hopper_aabb(
            bool(getattr(w, "named_contact", False)))
        rel = w._body_rel(r, w.data.xpos[ball])
        assert xmin - 0.04 <= rel[0] <= xmax + 0.04
    finally:
        rng.close()


def test_side_and_tail_do_not_count_control():
    rng = MatchRunner(seed=4, visuals=False, field_collision=False)
    try:
        w = rng.world
        r = w.robots["A"]
        _dump_hopper(w, r)
        ball = _free_pollen(w)
        assert ball is not None
        _park(w, r, 0.0, 0.0, 0.0)
        bqa = w._qpos_adr(ball)
        # 左侧
        w.data.qpos[bqa:bqa + 3] = [0.02, 0.28, -0.02 + rules.POLLEN_R + 0.002]
        mujoco.mj_forward(w.model, w.data)
        w.controller = lambda dt: w.set_intake_power(r, 1.0)
        ts = float(w.model.opt.timestep)
        for _ in range(int(0.8 / ts)):
            w.step(ts)
        assert ball not in r.carried
        # 尾部
        w.data.qpos[bqa:bqa + 3] = [-0.28, 0.0, -0.02 + rules.POLLEN_R + 0.002]
        w.data.qvel[w._qvel_adr(ball):w._qvel_adr(ball) + 6] = 0.0
        mujoco.mj_forward(w.model, w.data)
        for _ in range(int(0.8 / ts)):
            w.step(ts)
        assert ball not in r.carried
    finally:
        rng.close()


def test_starterbot_cannot_extract_flower_well():
    rng = MatchRunner(seed=4, visuals=False, field_collision=True)
    try:
        w = rng.world
        r = w.robots["A"]
        _dump_hopper(w, r)
        ox, oy = rules.FLOWER_OPENINGS[0]
        well = None
        for bid, rec in w.elements.items():
            if rec["kind"] != "POLLEN" or rec["disabled"]:
                continue
            p = w.data.xpos[bid]
            if rules.ball_in_flower_well(float(p[0]), float(p[1]), float(p[2]), 0,
                                         radius=rules.POLLEN_R):
                well = bid
                break
        if well is None:
            pytest.skip("开局花槽内没有花粉")
        _park(w, r, ox + 0.32, oy, math.pi)
        w.controller = lambda dt: w.set_intake_power(r, 1.0)
        ts = float(w.model.opt.timestep)
        for _ in range(int(1.5 / ts)):
            w.step(ts)
        assert well not in r.carried
    finally:
        rng.close()


def test_mech_contact_bits_and_named_xml():
    from biobuzz_sim.physics.mj_match import MjMatch
    from biobuzz_sim.physics.robot_model import MECH_CA, MECH_CT
    from biobuzz_sim.physics.robot_named import ready as named_ready
    w = MjMatch(seed=0, visuals=bool(named_ready()), field_collision=True,
                with_robots=True)
    w.build()
    try:
        import mujoco as mj
        names = []
        for g in range(w.model.ngeom):
            n = mj.mj_id2name(w.model, mj.mjtObj.mjOBJ_GEOM, g) or ""
            if int(w.model.geom_contype[g]) == MECH_CT:
                assert int(w.model.geom_conaffinity[g]) == MECH_CA
                names.append(n)
        blob = " ".join(names)
        assert any("intake" in n for n in names)
        for key in ("A", "B", "C", "D"):
            rob = w.robots[key]
            assert rob.intake_act
            assert rob.launch_act
            if bool(getattr(w, "named_contact", False)):
                assert rob.launch_vel > 1.0
            else:
                assert rob.launch_vel == 0.0
        assert "intake" in blob
    finally:
        w.close()
