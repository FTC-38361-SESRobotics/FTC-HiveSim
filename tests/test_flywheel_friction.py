"""飞轮摩擦出球：转速决定出射速度，不写球 qvel。"""
from __future__ import annotations

import math

import mujoco
import numpy as np

from biobuzz_sim.match.runner import MatchRunner


def _exit_speed(power: float) -> float:
    from biobuzz_sim.match import rules
    from biobuzz_sim.physics.robot_model import FLYWHEEL_R, hopper_z_off

    rng = MatchRunner(seed=6, visuals=False, field_collision=True)
    try:
        w = rng.world
        r = w.robots["A"]
        qa = w._qpos_adr(r.body)
        w.data.qpos[qa] = 0.55
        w.data.qpos[qa + 1] = 0.0
        w.data.qpos[qa + 3:qa + 7] = [1.0, 0.0, 0.0, 0.0]
        r.plane_yaw = 0.0
        r.plane_yaw_init = True
        extra = list(r.carried)
        bid = extra[0] if extra else next(
            b for b, rec in w.elements.items()
            if rec["kind"] == "POLLEN" and not rec["disabled"])
        for b in extra:
            if b == bid:
                continue
            w.elements[b]["carried"] = False
            bqa = w._qpos_adr(b)
            w.data.qpos[bqa:bqa + 3] = [1.4, 1.4, 0.08]
            w.data.qvel[w._qvel_adr(b):w._qvel_adr(b) + 6] = 0.0
        # 先把球放远处，拉飞轮
        bqa = w._qpos_adr(bid)
        w.data.qpos[bqa:bqa + 3] = [1.2, 0.8, 0.08]
        w.data.qvel[w._qvel_adr(bid):w._qvel_adr(bid) + 6] = 0.0
        w.set_ball_active(bid, True)
        mujoco.mj_forward(w.model, w.data)

        def ctrl(dt):
            w.set_launch_power(r, power)
            w.set_intake_power(r, 0.0)

        w.controller = ctrl
        ts = float(w.model.opt.timestep)
        for _ in range(int(0.9 / ts)):
            w.step(ts)
        omega = float(r.fly_omega)
        # 放到飞轮顶缘，不写速度
        named = bool(getattr(w, "named_contact", False))
        dz = hopper_z_off(named)
        fx, fy, fz = -0.040, 0.0, 0.172 + dz
        mujoco.mj_forward(w.model, w.data)
        px, py, pz = (float(w.data.qpos[qa]), float(w.data.qpos[qa + 1]),
                      float(w.data.qpos[qa + 2]))
        w.data.qpos[bqa] = px + fx
        w.data.qpos[bqa + 1] = py + fy
        w.data.qpos[bqa + 2] = pz + fz + FLYWHEEL_R + rules.POLLEN_R + 0.003
        w.data.qpos[bqa + 3:bqa + 7] = [1.0, 0.0, 0.0, 0.0]
        w.data.qvel[w._qvel_adr(bid):w._qvel_adr(bid) + 6] = 0.0
        v0 = w.data.qvel[w._qvel_adr(bid):w._qvel_adr(bid) + 3].copy()
        assert np.allclose(v0, 0.0, atol=1e-9)
        best = 0.0
        best_vx = 0.0
        left = False
        for _ in range(int(1.2 / ts)):
            w.step(ts)
            va = w._qvel_adr(bid)
            vx = abs(float(w.data.qvel[va]))
            sp = float(np.linalg.norm(w.data.qvel[va:va + 3]))
            best = max(best, sp)
            best_vx = max(best_vx, vx)
            if bid not in r.carried and sp > 0.35:
                left = True
                break
        return best_vx, left, omega
    finally:
        rng.close()


def test_flywheel_imparts_tangential_speed():
    fast, left_f, w_f = _exit_speed(1.0)
    slow, left_s, w_s = _exit_speed(0.45)
    assert w_f > w_s
    assert fast > 0.10, f"满功率切向速度过低 {fast:.3f}"
    # ω 必须随功率变；切向速度随 ω 增大（允许接触噪声）
    if slow > 0.05:
        assert fast >= slow * 0.98, (fast, slow, w_f, w_s)
    # 至少一种功率下球应离开仓体积
    assert left_f or left_s


def _place_in_hopper(w, r, bid, slot=0):
    from biobuzz_sim.physics.robot_model import hopper_slots_local

    named = bool(getattr(w, "named_contact", False))
    lx, ly, lz = hopper_slots_local(named)[slot]
    qa = w._qpos_adr(r.body)
    px, py, pz = (float(w.data.qpos[qa]), float(w.data.qpos[qa + 1]),
                  float(w.data.qpos[qa + 2]))
    yaw = float(r.plane_yaw)
    c, s = math.cos(yaw), math.sin(yaw)
    bqa = w._qpos_adr(bid)
    w.data.qpos[bqa] = px + c * lx - s * ly
    w.data.qpos[bqa + 1] = py + s * lx + c * ly
    w.data.qpos[bqa + 2] = pz + lz
    w.data.qpos[bqa + 3:bqa + 7] = [1.0, 0.0, 0.0, 0.0]
    w.data.qvel[w._qvel_adr(bid):w._qvel_adr(bid) + 6] = 0.0
    w.set_ball_active(bid, True)
    mujoco.mj_forward(w.model, w.data)
    w._refresh_carried()


def test_hopper_windmill_launches_forward():
    """仓内预装球：只开飞轮/风车，应被抬上轮顶并获得 +X 速度（不写 qvel）。"""
    rng = MatchRunner(seed=6, visuals=True, field_collision=False)
    try:
        w = rng.world
        r = w.robots["A"]
        qa = w._qpos_adr(r.body)
        w.data.qpos[qa] = 0.40
        w.data.qpos[qa + 1] = 0.0
        w.data.qpos[qa + 3:qa + 7] = [1.0, 0.0, 0.0, 0.0]
        r.plane_yaw = 0.0
        r.plane_yaw_init = True
        extra = list(r.carried) or [
            b for b, rec in w.elements.items()
            if rec["kind"] == "POLLEN" and not rec["disabled"]]
        assert extra, "开局应有花粉"
        bid = extra[0]
        for b in extra:
            if b == bid:
                continue
            w.elements[b]["carried"] = False
            bqa = w._qpos_adr(b)
            w.data.qpos[bqa:bqa + 3] = [1.4, 1.4, 0.08]
            w.data.qvel[w._qvel_adr(b):w._qvel_adr(b) + 6] = 0.0
        from biobuzz_sim.physics.robot_model import FLYWHEEL_R, hopper_z_off
        named = bool(getattr(w, "named_contact", False))
        dz = hopper_z_off(named)
        qa = w._qpos_adr(r.body)
        px, py, pz = (float(w.data.qpos[qa]), float(w.data.qpos[qa + 1]),
                      float(w.data.qpos[qa + 2]))
        bqa = w._qpos_adr(bid)
        w.data.qpos[bqa] = px - 0.040
        w.data.qpos[bqa + 1] = py
        w.data.qpos[bqa + 2] = pz + 0.172 + dz + FLYWHEEL_R + 0.0356 + 0.003
        w.data.qpos[bqa + 3:bqa + 7] = [1.0, 0.0, 0.0, 0.0]
        w.data.qvel[w._qvel_adr(bid):w._qvel_adr(bid) + 6] = 0.0
        w.set_ball_active(bid, True)
        mujoco.mj_forward(w.model, w.data)
        w._refresh_carried()
        assert bid in r.carried, "球应先放进仓体积"
        v0 = w.data.qvel[w._qvel_adr(bid):w._qvel_adr(bid) + 3].copy()
        assert float(np.linalg.norm(v0)) < 1.5

        def ctrl(dt):
            w.set_launch_power(r, 1.0)
            w.set_intake_power(r, 1.0)

        w.controller = ctrl
        ts = float(w.model.opt.timestep)
        best_vx = 0.0
        left = False
        for _ in range(int(2.6 / ts)):
            w.step(ts)
            assert math.isfinite(float(w.data.xpos[r.body][2]))
            va = w._qvel_adr(bid)
            vx = float(w.data.qvel[va])
            sp = float(np.linalg.norm(w.data.qvel[va:va + 3]))
            best_vx = max(best_vx, vx)
            rel = w._body_rel(r, w.data.xpos[bid])
            if (float(rel[2]) > 0.16 and vx > 0.80) or (
                    bid not in r.carried and vx > 1.2 and float(rel[2]) > 0.12):
                left = True
                break
        assert left, (
            f"仓内球未被飞轮打出 vx={best_vx:.3f} n={len(r.carried)}")
    finally:
        rng.close()


def test_hopper_balls_stay_colliding():
    rng = MatchRunner(seed=6, visuals=False, field_collision=False)
    try:
        w = rng.world
        r = w.robots["A"]
        assert r.carried
        bid = r.carried[0]
        g = w._ball_geoms[bid][0]
        assert int(w.model.geom_contype[g]) == 4
        ts = float(w.model.opt.timestep)
        z0 = float(w.data.xpos[bid][2])
        w.controller = lambda dt: None
        for _ in range(int(0.4 / ts)):
            w.step(ts)
        z1 = float(w.data.xpos[bid][2])
        # 受重力/接触，不会钉在车顶 0.34 m
        assert z1 < 0.30
        assert abs(z1 - z0) < 0.15
    finally:
        rng.close()


def test_four_robot_auto_survives():
    rng = MatchRunner(seed=8, visuals=False, field_collision=True,
                      auto_only=True)
    try:
        res = rng.run(seconds=30.0)
        for key, rob in res["robots"].items():
            x, y, z = rob["pos"]
            assert all(math.isfinite(float(v)) for v in (x, y, z)), key
            assert abs(x) < 1.85 and abs(y) < 1.85, (key, x, y)
            assert 0.0 < z < 1.2, (key, z)
        w = rng.world
        assert w.data.ncon < w.model.nconmax
        assert not np.isnan(w.data.qpos).any()
    finally:
        rng.close()
