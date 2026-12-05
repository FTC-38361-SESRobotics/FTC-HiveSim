"""Java 开火站位/朝向门禁。"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from biobuzz_sim.javaauto.runner import JavaMatch  # noqa: E402
from biobuzz_sim.match.actions import Action  # noqa: E402
from biobuzz_sim.match.policies import ScriptedPolicy  # noqa: E402
from biobuzz_sim.match.runner import MatchRunner  # noqa: E402


class _Null:
    def act(self, obs):
        return {k: Action() for k in ("A", "B")}


@pytest.fixture
def world_and_ex():
    m = MatchRunner(
        seed=0, visuals=False,
        policies={"red": _Null(),
                  "blue": ScriptedPolicy("blue", np.random.default_rng(0))})
    jm = JavaMatch({"motors": {"lf": {"sim": "m_A0", "kind": "drive"}}},
                   0, "X", ROOT / "logs", ROOT)
    ex = jm._make_executor(m.world, "A")
    assert ex is not None
    yield m, jm, ex
    m.world.close()


def test_shot_denied_at_spawn(world_and_ex):
    m, jm, ex = world_and_ex
    assert jm._java_shot_allowed(m.world, "A", ex) is False


def test_shot_allowed_near_stance_facing_mouth(world_and_ex):
    m, jm, ex = world_and_ex
    w = m.world
    up = w.up_cell_index("red")
    cell = w._cell_world_centers("red")[up]
    stance = w._pick_stance("red", cell, prefer_dx=-0.32)
    rob = w.robots["A"]
    # 放到站位
    qa = w._qpos_adr(rob.body)
    w.data.qpos[qa] = stance[0]
    w.data.qpos[qa + 1] = stance[1]
    # 朝向格口
    mouth = w.mouth_world_point("red", up)
    yaw = math.atan2(mouth[1] - stance[1], mouth[0] - stance[0])
    # 自由体四元数：绕 z
    w.data.qpos[qa + 3] = math.cos(yaw / 2)
    w.data.qpos[qa + 4] = 0.0
    w.data.qpos[qa + 5] = 0.0
    w.data.qpos[qa + 6] = math.sin(yaw / 2)
    import mujoco
    mujoco.mj_forward(w.model, w.data)
    assert jm._java_shot_allowed(w, "A", ex) is True
