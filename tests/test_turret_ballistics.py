"""自动炮台弹道：可达校验、站位可走、拒投不可能位置、人手零散布。"""
from __future__ import annotations

import math

import mujoco
import numpy as np

from biobuzz_sim.match.executor import (
    fly_rpm_to_speed,
    flywheel_exit_speed,
    solve_shot,
    speed_to_fly_rpm,
)
from biobuzz_sim.match.runner import MatchRunner
from biobuzz_sim.physics.robot_model import FLYWHEEL_R, MOTOR_LAUNCH_RPM


def test_solve_shot_rejects_impossible():
    assert solve_shot(dh=0.20, h=1.40) is None
    assert solve_shot(dh=0.50, h=0.90) is None  # 低于 SHOT_DH_MIN


def test_solve_shot_reachable():
    pitch, speed = solve_shot(dh=1.35, h=0.90)
    assert 54.0 <= math.degrees(pitch) <= 70.0
    assert 3.2 <= speed <= 11.0
    assert 90.0 <= speed_to_fly_rpm(speed) <= 450.0
    assert abs(fly_rpm_to_speed(speed_to_fly_rpm(speed)) - speed) < 1e-6


def test_flywheel_exit_speed_at_full_rpm():
    omega = MOTOR_LAUNCH_RPM * 2 * math.pi / 60.0
    v = flywheel_exit_speed(omega, FLYWHEEL_R)
    assert 5.0 <= v <= 11.0
    assert flywheel_exit_speed(0.0) == 0.0


def test_flywheel_spins_up_first_order():
    rng = MatchRunner(seed=1, visuals=False, field_collision=False)
    try:
        w = rng.world
        r = w.robots["A"]
        w.controller = lambda dt: w.set_launch_power(r, 1.0)
        w.set_launch_power(r, 1.0)
        assert r.launch_vel > 1.0
        assert r.fly_omega < 0.1 * r.launch_vel
        ts = float(w.model.opt.timestep)
        for _ in range(int(1.2 / ts)):
            w.step(ts)
        assert r.fly_omega > 0.85 * r.launch_vel
    finally:
        rng.close()


def test_solve_shot_from_various_ranges():
    for dh in (0.85, 1.1, 1.4, 2.0, 2.5):
        sol = solve_shot(dh=dh, h=0.90)
        assert sol is not None, dh
        assert math.degrees(sol[0]) >= 54.0, (dh, math.degrees(sol[0]))


def test_stance_reachable_and_free():
    rng = MatchRunner(seed=5, visuals=False, field_collision=True)
    try:
        obs = rng.observe()
        for al in ("red", "blue"):
            mouth = obs.hives[al].mouth_xy
            for st in obs.hives[al].stances:
                d = math.hypot(st[0] - mouth[0], st[1] - mouth[1])
                assert 0.85 <= d <= 1.45, (al, st, mouth, d)
                assert rng.world.occ.free(st[0], st[1]), (al, st)
    finally:
        rng.close()


def test_ai_actually_fires_in_auto():
    rng = MatchRunner(seed=1, visuals=False, field_collision=True)
    try:
        ts = float(rng.world.model.opt.timestep)
        peak = 0.0
        for _ in range(int(18.0 / ts)):
            rng.step(ts)
            peak = max(peak, max(float(getattr(r, "fly_omega", 0.0))
                                 for r in rng.world.robots.values()))
        for rob in rng.world.robots.values():
            p = rng.world.data.xpos[rob.body]
            assert all(math.isfinite(float(v)) for v in p)
            assert abs(float(p[0])) < 1.85 and abs(float(p[1])) < 1.85
        assert peak > 1.0, f"AUTO 未拉飞轮 peak={peak}"
    finally:
        rng.close()


def test_turret_rejects_bad_side_angle():
    """侧后方不可能进格的位置：ok 必须为 0，禁止出手。"""
    rng = MatchRunner(seed=5, visuals=False, field_collision=False,
                      human_alliance="red")
    try:
        w = rng.world
        r = w.robots["A"]
        ex = rng.executors["A"]
        aim = ex._aim_point()
        qa = w._qpos_adr(r.body)
        w.data.qpos[qa] = float(aim[0]) + 1.2
        w.data.qpos[qa + 1] = float(aim[1]) + 0.15
        w.data.qpos[qa + 2] = 0.16
        r.plane_yaw = 0.0
        r.plane_yaw_init = True
        mujoco.mj_forward(w.model, w.data)
        sol = ex.compute_turret()
        assert sol["ok"] < 0.5
        assert ex.force_fire(loose_deg=10.0) is False
    finally:
        rng.close()


def test_turret_arc_reaches_near_aim():
    rng = MatchRunner(seed=5, visuals=False, field_collision=False,
                      human_alliance="red")
    try:
        w = rng.world
        r = w.robots["A"]
        ex = rng.executors["A"]
        assert r.carried
        st = rng.observe().hives["red"].stances[0]
        aim = ex._aim_point()
        qa = w._qpos_adr(r.body)
        w.data.qpos[qa] = st[0]
        w.data.qpos[qa + 1] = st[1]
        w.data.qpos[qa + 2] = 0.16
        yaw = math.atan2(aim[1] - st[1], aim[0] - st[0])
        half = 0.5 * yaw
        w.data.qpos[qa + 3:qa + 7] = [math.cos(half), 0.0, 0.0, math.sin(half)]
        r.plane_yaw = yaw
        r.plane_yaw_init = True
        r.fly_omega = r.launch_vel
        mujoco.mj_forward(w.model, w.data)
        sol = ex.compute_turret()
        assert sol["ok"] > 0.5, sol
        assert abs(sol["err_deg"]) < 5.0
        assert float(sol.get("miss", 99)) < 0.16
        near = min(math.hypot(p[0] - aim[0], p[1] - aim[1])
                   + abs(p[2] - aim[2]) * 0.5 for p in ex.turret_arc)
        assert near < 0.22, near
    finally:
        rng.close()


def test_human_fire_zero_scatter_stable():
    rng = MatchRunner(seed=5, visuals=False, field_collision=False,
                      human_alliance="red")
    try:
        w = rng.world
        r = w.robots["A"]
        ex = rng.executors["A"]
        ex.human_locked = True
        st = rng.observe().hives["red"].stances[0]
        aim = ex._aim_point()
        qa = w._qpos_adr(r.body)
        w.data.qpos[qa] = st[0]
        w.data.qpos[qa + 1] = st[1]
        w.data.qpos[qa + 2] = 0.16
        yaw = math.atan2(aim[1] - st[1], aim[0] - st[0])
        half = 0.5 * yaw
        w.data.qpos[qa + 3:qa + 7] = [math.cos(half), 0.0, 0.0, math.sin(half)]
        r.plane_yaw = yaw
        r.plane_yaw_init = True
        r.fly_omega = max(float(r.launch_vel), 1.0)
        mujoco.mj_forward(w.model, w.data)
        vels = []
        for _ in range(5):
            assert r.carried
            fired = r.carried[0]
            va = w._qvel_adr(fired)
            before = w.data.qvel[va:va + 3].copy()
            assert ex.force_fire(loose_deg=40.0)
            # 不再灌 qvel：当帧线速度应几乎不变
            vels.append(w.data.qvel[va:va + 3].copy())
            assert np.allclose(before, vels[-1], atol=1e-6)
        for i in range(1, len(vels)):
            assert np.allclose(vels[0], vels[i], atol=1e-6)
    finally:
        rng.close()


def test_fire_blocked_when_flywheel_cold():
    rng = MatchRunner(seed=5, visuals=False, field_collision=False,
                      human_alliance="red")
    try:
        w = rng.world
        r = w.robots["A"]
        ex = rng.executors["A"]
        ex.human_locked = True
        st = rng.observe().hives["red"].stances[0]
        aim = ex._aim_point()
        qa = w._qpos_adr(r.body)
        w.data.qpos[qa] = st[0]
        w.data.qpos[qa + 1] = st[1]
        w.data.qpos[qa + 2] = 0.16
        yaw = math.atan2(aim[1] - st[1], aim[0] - st[0])
        half = 0.5 * yaw
        w.data.qpos[qa + 3:qa + 7] = [math.cos(half), 0.0, 0.0, math.sin(half)]
        r.plane_yaw = yaw
        r.plane_yaw_init = True
        r.fly_omega = 0.0
        mujoco.mj_forward(w.model, w.data)
        assert ex.compute_turret()["ok"] > 0.5
        bid = r.carried[0]
        va = w._qvel_adr(bid)
        v0 = w.data.qvel[va:va + 3].copy()
        assert ex._fire_one() is True
        assert r.launch_vel > 1.0
        assert np.allclose(w.data.qvel[va:va + 3], v0, atol=1e-6)
    finally:
        rng.close()
