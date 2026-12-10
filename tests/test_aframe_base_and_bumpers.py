"""A 架底座横连真实存在；同阵营车-车不再靠碎 mesh 黏连。"""
from __future__ import annotations

import mujoco
import pytest

from biobuzz_sim.match.runner import MatchRunner
from biobuzz_sim.physics.field_collision import aframe_base_rails, aframe_leg_boxes
from biobuzz_sim.physics.robot_named import ready as named_ready


@pytest.mark.skipif(not named_ready(), reason="named assembly missing")
def test_aframe_base_rails_in_leg_boxes_and_model():
    rails = aframe_base_rails()
    assert len(rails) == 4
    # 全部高出地砖、落在车架会撞到的高度
    for (px, py, pz), (hx, hy, hz) in rails:
        assert pz - hz > -0.01
        assert pz + hz < 0.12
        assert max(2 * hx, 2 * hy) > 0.5  # 长杆
    boxes = aframe_leg_boxes()
    rail_pos = {(round(p[0], 3), round(p[1], 3), round(p[2], 3)) for p, _ in rails}
    got = {(round(p[0], 3), round(p[1], 3), round(p[2], 3)) for p, _ in boxes}
    assert rail_pos <= got

    w = MatchRunner(seed=1, visuals=True, field_collision=True).world
    names = []
    for i in range(w.model.ngeom):
        n = mujoco.mj_id2name(w.model, mujoco.mjtObj.mjOBJ_GEOM, i) or ""
        if n.startswith("aframe_col_"):
            pos = w.model.geom_pos[i]
            if abs(float(pos[2]) - 0.04) < 0.01 and float(w.model.geom_contype[i]) == 8:
                names.append(n)
    assert len(names) >= 4


@pytest.mark.skipif(not named_ready(), reason="named assembly missing")
def test_same_alliance_robots_use_bumpers_not_mesh_glue():
    w = MatchRunner(seed=2, visuals=True, field_collision=True).world

    def set_xy(key: str, x: float, y: float) -> None:
        rob = w.robots[key]
        j = int(w.model.body_jntadr[rob.body])
        qa = int(w.model.jnt_qposadr[j])
        va = int(w.model.jnt_dofadr[j])
        w.data.qpos[qa: qa + 3] = [x, y, -0.02]
        w.data.qvel[va: va + 6] = 0.0

    # 同阵营红 A/B 强重叠
    set_xy("A", 0.0, 0.0)
    set_xy("B", 0.08, 0.0)
    mujoco.mj_forward(w.model, w.data)
    mujoco.mj_collision(w.model, w.data)

    mesh_ab = 0
    bump_ab = 0
    for ci in range(w.data.ncon):
        con = w.data.contact[ci]
        b1 = mujoco.mj_id2name(
            w.model, mujoco.mjtObj.mjOBJ_BODY, int(w.model.geom_bodyid[con.geom1])) or ""
        b2 = mujoco.mj_id2name(
            w.model, mujoco.mjtObj.mjOBJ_BODY, int(w.model.geom_bodyid[con.geom2])) or ""

        def of(k: str, n: str) -> bool:
            return n == f"robot_{k}" or n.startswith(f"wheel_{k}") or n.startswith(f"intake_{k}")

        if not ((of("A", b1) and of("B", b2)) or (of("A", b2) and of("B", b1))):
            continue
        g1 = mujoco.mj_id2name(w.model, mujoco.mjtObj.mjOBJ_GEOM, con.geom1) or ""
        g2 = mujoco.mj_id2name(w.model, mujoco.mjtObj.mjOBJ_GEOM, con.geom2) or ""
        if "bump" in g1 or "bump" in g2:
            bump_ab += 1
        else:
            mesh_ab += 1

    assert bump_ab > 0
    assert mesh_ab == 0
    assert bump_ab < 80  # 仅保险杠盒；原先碎 mesh 互碰可达数百～上千
