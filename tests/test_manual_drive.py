"""玩家机体系速度指令（drive Action）+ 麦轮侧移 + 队友 AI。"""
from __future__ import annotations

import math

import pytest

from biobuzz_sim.match.actions import Action, KINDS
from biobuzz_sim.match.policies import ManualPolicy, ScriptedPolicy
from biobuzz_sim.match.runner import MatchRunner


def test_drive_kind_accepted():
    a = Action("drive", vx=0.5, vy=-0.3, wz=-0.2)
    assert a.kind == "drive" and a.vy == -0.3
    assert "drive" in KINDS


def test_manual_policy_only_player_key():
    m = ManualPolicy(("A",))
    m.set_axes(vx=ManualPolicy.MAX_VX, vy=0.4, wz=-0.5)
    acts = m.act(obs=None)  # type: ignore[arg-type]
    assert set(acts) == {"A"}
    assert acts["A"].kind == "drive"
    assert acts["A"].vx == pytest.approx(ManualPolicy.MAX_VX)
    assert acts["A"].vy == pytest.approx(0.4)


def test_manual_always_drive_not_auto_assist():
    """100% 人手：即使 set 了 shoot，act 也只输出 drive。"""
    m = ManualPolicy(("A",))
    m.set("A", Action("shoot", target=(0.0, 1.0), hive="red"))
    assert m.act(None)["A"].kind == "drive"  # type: ignore[arg-type]
    m.set_axes(vx=0.4)
    assert m.act(None)["A"].kind == "drive"  # type: ignore[arg-type]
    assert m.act(None)["A"].vx == pytest.approx(0.4)  # type: ignore[arg-type]


def test_teammate_still_gets_ai_actions():
    rng = MatchRunner(seed=3, visuals=False, field_collision=False,
                      human_alliance="red")
    assert rng.manual is not None
    assert isinstance(rng.policies["red"], ScriptedPolicy)
    rng.manual.set_axes(0.0, 0.0, 0.0)
    ts = float(rng.world.model.opt.timestep)
    for _ in range(int(1.5 / ts)):
        rng.step(ts)
    assert "B" not in rng.manual.keys
    b_act = rng.executors["B"].action
    assert b_act.kind in ("idle", "collect", "goto", "shoot", "hold",
                          "flower", "garden", "park", "drive")


def test_auto_phase_ignores_manual_axes():
    """AUTO 阶段即使勾了手动，A 也应走联盟 AI，不被 drive 占住。"""
    rng = MatchRunner(seed=3, visuals=False, field_collision=False,
                      human_alliance="red")
    assert rng.clock.phase == "AUTO"
    # 模拟 GUI：勾选人机后 human_locked=True
    rng.executors["A"].human_locked = True
    rng.manual.set_axes(vx=ManualPolicy.MAX_VX, vy=0.0, wz=0.0)
    ts = float(rng.world.model.opt.timestep)
    for _ in range(int(1.0 / ts)):
        rng.step(ts)
    # AUTO 清掉 human_locked，写入 AI 动作
    assert rng.executors["A"].human_locked is False
    assert rng.executors["A"].action.kind != "drive"


def test_transition_freezes_all_robots():
    rng = MatchRunner(seed=3, visuals=False, field_collision=False,
                      human_alliance="red")
    ts = float(rng.world.model.opt.timestep)
    for _ in range(int(2.0 / ts)):
        rng.step(ts)
    # 跳进换场
    rng.clock.t = 30.0
    for _ in range(int(0.6 / ts)):
        rng.step(ts)
    assert rng.clock.phase == "TRANSITION"
    for key, rob in rng.world.robots.items():
        va = rng.world._qvel_adr(rob.body)
        spd = abs(float(rng.world.data.qvel[va])) + abs(
            float(rng.world.data.qvel[va + 1]))
        assert spd < 0.05, (key, spd)
        assert abs(rob.drv_vx) + abs(rob.drv_vy) + abs(rob.drv_wz) < 1e-6


def test_drive_moves_robot_forward():
    rng = MatchRunner(seed=3, visuals=False, field_collision=False,
                      human_alliance="red")
    m = rng.manual
    assert m is not None
    w = rng.world
    yaw0 = w.robot_yaw("A")
    p0 = w.data.xpos[w.robots["A"].body].copy()
    # 跳到 TELEOP 才能手动（AUTO 30 + 换场 8）
    rng.clock.t = 38.0
    m.set_axes(vx=ManualPolicy.MAX_VX, vy=0.0, wz=0.0)
    ts = float(w.model.opt.timestep)
    for _ in range(int(1.6 / ts)):
        rng.step(ts)
    p1 = w.data.xpos[w.robots["A"].body]
    dx = float(p1[0] - p0[0])
    dy = float(p1[1] - p0[1])
    forward = dx * math.cos(yaw0) + dy * math.sin(yaw0)
    assert forward > 0.35, (forward, dx, dy, yaw0)


def test_drive_strafe_moves_sideways():
    rng = MatchRunner(seed=4, visuals=False, field_collision=False,
                      human_alliance="red")
    m = rng.manual
    assert m is not None
    w = rng.world
    rng.clock.t = 38.0
    yaw0 = w.robot_yaw("A")
    p0 = w.data.xpos[w.robots["A"].body].copy()
    m.set_axes(vx=0.0, vy=ManualPolicy.MAX_VY, wz=0.0)
    ts = float(w.model.opt.timestep)
    for _ in range(int(1.4 / ts)):
        rng.step(ts)
    p1 = w.data.xpos[w.robots["A"].body]
    dx = float(p1[0] - p0[0])
    dy = float(p1[1] - p0[1])
    left = -dx * math.sin(yaw0) + dy * math.cos(yaw0)
    assert left > 0.25, (left, dx, dy, yaw0)


def test_manual_can_drive_under_hive():
    """人手从偏心位置也能开进 HIVE 正下方，不被斜撑空气墙挡住。"""
    import mujoco
    rng = MatchRunner(seed=2, visuals=False, field_collision=True,
                      human_alliance="red")
    try:
        w = rng.world
        rng.clock.t = 40.0
        rng.executors["A"].human_locked = True
        # 把另外三台挪开，避免互挡
        for key, xy in (("B", (1.2, 1.2)), ("C", (-1.2, -1.2)), ("D", (1.2, -1.2))):
            rob = w.robots[key]
            qa = w._qpos_adr(rob.body)
            w.data.qpos[qa:qa + 3] = [xy[0], xy[1], 0.16]
        rob = w.robots["A"]
        qa = w._qpos_adr(rob.body)
        # 落在轮休息高度；姿态四元数必须与 plane_yaw 一致（真驱动读物理朝向）
        rest_z = float(getattr(w, "ROBOT_REST_Z", 0.032))
        yaw = -math.pi / 2
        half = 0.5 * yaw
        w.data.qpos[qa:qa + 7] = [
            0.22, 0.85, rest_z, math.cos(half), 0, 0, math.sin(half)]
        rob.plane_yaw = yaw
        rob.plane_yaw_init = True
        mujoco.mj_forward(w.model, w.data)
        rng.manual.set_axes(vx=1.4, vy=0.0, wz=0.0)
        ts = float(w.model.opt.timestep)
        crossed = False
        for _ in range(int(5.0 / ts)):
            rng.step(ts)
            p = w.data.xpos[rob.body]
            if abs(float(p[0])) < 0.50 and abs(float(p[1])) < 0.35:
                crossed = True
                break
        assert crossed, (float(p[0]), float(p[1]))
    finally:
        rng.close()


def test_drive_yaw_changes_heading():
    rng = MatchRunner(seed=5, visuals=False, field_collision=False,
                      human_alliance="red")
    m = rng.manual
    assert m is not None
    rng.clock.t = 38.0
    yaw0 = rng.world.robot_yaw("A")
    m.set_axes(vx=0.0, wz=ManualPolicy.MAX_WZ)
    ts = float(rng.world.model.opt.timestep)
    for _ in range(int(1.0 / ts)):
        rng.step(ts)
    yaw1 = rng.world._yaw_from_qpos(rng.world.robots["A"])
    err = (yaw1 - yaw0 + math.pi) % (2 * math.pi) - math.pi
    assert err > 0.35, (yaw0, yaw1, err)
