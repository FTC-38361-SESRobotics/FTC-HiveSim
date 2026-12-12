"""车头吸球 + HIVE 下方不应被长条矮盒堵死。"""
from __future__ import annotations

import math

import numpy as np

from biobuzz_sim.match.executor import (
    INTAKE_HALF_Y, INTAKE_X0, INTAKE_X1, RobotExecutor,
)
from biobuzz_sim.match.runner import MatchRunner
from biobuzz_sim.physics.field_collision import voxel_blocks_robot
from biobuzz_sim.physics.nav import OccupancyMap


def test_slab_voxels_filtered():
    # 模拟 HIVE 下那条 hy≈0.45 的假墙
    bad = {"cat": "frame", "pos": [-0.6, 0.015, 0.06],
           "half": [0.013, 0.449, 0.013]}
    assert voxel_blocks_robot(bad) is False
    # 真腿 stub
    leg = {"cat": "frame", "pos": [-0.51, -0.33, 0.3],
           "half": [0.013, 0.013, 0.013]}
    assert voxel_blocks_robot(leg) is True


def test_aframe_has_diagonal_collision():
    """灰色斜腿应有碰撞盒，不能整段被掏空。"""
    from biobuzz_sim.physics.field_collision import aframe_leg_boxes
    boxes = aframe_leg_boxes()
    assert len(boxes) >= 20
    # 斜腿中段应出现在场心外侧、半空高度
    mid = [b for b in boxes
           if 0.25 < b[0][2] < 0.75 and 0.20 < abs(b[0][0]) < 0.55]
    assert len(mid) >= 4


def test_under_hive_driveable():
    occ = OccupancyMap()
    hx = 0.32385
    # 正下方地板通道应可走
    assert occ.free(0.0, 0.0)
    assert occ.free(hx, 0.0)
    assert occ.free(-hx, 0.0)
    assert occ.free(0.15, 0.0)
    assert occ.free(-0.15, 0.0)
    assert occ.free(0.25, 0.10)
    assert occ.free(-0.25, -0.10)
    assert occ.free(0.0, 0.15)
    assert occ.free(0.0, -0.15)
    # 物理层也不该再有「中央」低矮长条假墙（脚边 aframe 横撑除外）
    from biobuzz_sim.physics.mj_match import MjMatch
    import mujoco
    w = MjMatch(seed=0, visuals=False, field_collision=True, with_robots=True)
    w.build()
    try:
        slabs = 0
        for g in range(w.model.ngeom):
            if int(w.model.geom_type[g]) != 6:  # mjGEOM_BOX
                continue
            if int(w.model.geom_contype[g]) == 0:
                continue
            name = mujoco.mj_id2name(w.model, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
            if name.startswith("aframe_col_"):
                continue
            hx_, hy_, hz_ = [float(v) for v in w.model.geom_size[g]]
            pos = w.data.geom_xpos[g]
            hi = float(pos[2]) + hz_
            span = 2.0 * max(hx_, hy_)
            # 假墙特征：跨场心、又矮又长
            if (span > 0.22 and hi < 0.18 and abs(float(pos[0])) < 0.9
                    and abs(float(pos[1])) < 0.25):
                slabs += 1
        assert slabs == 0
    finally:
        w.close()


def test_side_touch_does_not_pickup():
    rng = MatchRunner(seed=3, visuals=False, field_collision=False,
                      human_alliance="red")
    w = rng.world
    r = w.robots["A"]
    # 清空预装（放到场外）
    for bid in list(r.carried):
        w.elements[bid]["carried"] = False
        w.set_ball_active(bid, True)
        bqa = w._qpos_adr(bid)
        w.data.qpos[bqa:bqa + 3] = [1.2, 1.2, 0.08]
    r.carried.clear()
    ball = None
    for bid, rec in w.elements.items():
        if rec["kind"] == "POLLEN" and not rec["carried"] and not rec["disabled"]:
            ball = bid
            break
    assert ball is not None
    qa = w._qpos_adr(r.body)
    bqa = w._qpos_adr(ball)
    w.data.qpos[qa] = 0.0
    w.data.qpos[qa + 1] = 0.0
    w.data.qpos[qa + 2] = 0.16
    r.plane_yaw = 0.0
    r.plane_yaw_init = True
    w.data.qpos[bqa] = 0.05
    w.data.qpos[bqa + 1] = 0.22
    w.data.qpos[bqa + 2] = 0.08
    import mujoco
    mujoco.mj_forward(w.model, w.data)
    w.controller = lambda dt: w.set_intake_power(r, 1.0)
    ts = float(w.model.opt.timestep)
    for _ in range(int(0.6 / ts)):
        w.step(ts)
    w._refresh_carried()
    assert ball not in r.carried


def test_human_intake_gate_requires_j():
    rng = MatchRunner(seed=3, visuals=False, field_collision=False,
                      human_alliance="red")
    w = rng.world
    r = w.robots["A"]
    ex = rng.executors["A"]
    for bid in list(r.carried):
        w.elements[bid]["carried"] = False
        w.set_ball_active(bid, True)
    r.carried.clear()
    ball = None
    for bid, rec in w.elements.items():
        if rec["kind"] == "POLLEN" and not rec["carried"] and not rec["disabled"]:
            ball = bid
            break
    assert ball is not None
    qa = w._qpos_adr(r.body)
    bqa = w._qpos_adr(ball)
    w.data.qpos[qa:qa + 3] = [0.0, 0.0, 0.16]
    r.plane_yaw = 0.0
    r.plane_yaw_init = True
    mid = 0.5 * (INTAKE_X0 + INTAKE_X1)
    w.data.qpos[bqa:bqa + 3] = [mid, 0.0, 0.08]
    import mujoco
    from biobuzz_sim.match.actions import Action
    mujoco.mj_forward(w.model, w.data)
    ex.set_action(Action("drive", vx=0.0, vy=0.0, wz=0.0))
    ex.human_locked = True
    ex.manual_intake = False
    ex.update(0.01)
    iv = 0.0
    if r.intake_act:
        iv = abs(float(w.data.ctrl[r.intake_act[0]]))
    assert iv < 1e-6
    assert ball not in r.carried
    w.data.qpos[bqa:bqa + 3] = [mid, 0.0, 0.08]
    mujoco.mj_forward(w.model, w.data)
    ex.manual_intake = True
    ex.update(0.01)
    assert abs(float(w.data.ctrl[r.intake_act[0]])) > 1.0


def test_front_intake_picks_up():
    rng = MatchRunner(seed=3, visuals=False, field_collision=False,
                      human_alliance="red")
    w = rng.world
    r = w.robots["A"]
    ex = rng.executors["A"]
    ex.manual_intake = None
    for bid in list(r.carried):
        w.elements[bid]["carried"] = False
        w.set_ball_active(bid, True)
    r.carried.clear()
    ball = None
    for bid, rec in w.elements.items():
        if rec["kind"] == "POLLEN" and not rec["carried"] and not rec["disabled"]:
            ball = bid
            break
    assert ball is not None
    qa = w._qpos_adr(r.body)
    bqa = w._qpos_adr(ball)
    w.data.qpos[qa] = 0.0
    w.data.qpos[qa + 1] = 0.0
    w.data.qpos[qa + 2] = 0.16
    r.plane_yaw = 0.0
    r.plane_yaw_init = True
    # 球在车头口内
    mid = 0.5 * (INTAKE_X0 + INTAKE_X1)
    w.data.qpos[bqa] = mid
    w.data.qpos[bqa + 1] = 0.0
    w.data.qpos[bqa + 2] = 0.08
    import mujoco
    mujoco.mj_forward(w.model, w.data)
    assert ex._in_front_intake(w.data.xpos[ball])
    # 运动学吸附已删除：开辊不等于瞬间进仓
    ex._try_pickup()
    assert ball not in r.carried
