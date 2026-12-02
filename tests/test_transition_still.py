"""换场 8 s：机器人静止（2026-12-02 修复）。

手册 §10：AUTO 30 s → 换场 8 s → TELEOP 120 s。换场期间机器人应当静止，
之前 AI 继续跑位，等于白拿 8 s 免费移动 —— 这会让对比失真。
"""
from __future__ import annotations

import numpy as np
import pytest

from biobuzz_sim.match.actions import Action
from biobuzz_sim.match.observation import Observation
from biobuzz_sim.match.runner import MatchRunner


class CountingPolicy:
    """只回 idle，顺带记录每个阶段被调用了多少次。"""

    def __init__(self, keys):
        self.keys = tuple(keys)
        self.calls = {"AUTO": 0, "TRANSITION": 0, "TELEOP": 0, "FINISHED": 0}

    def act(self, obs: Observation):
        self.calls[obs.phase] += 1
        return {k: Action() for k in self.keys}


def test_transition_robots_static():
    r = MatchRunner(seed=1, visuals=False, field_collision=True,
                    policies={"red": CountingPolicy(("A", "B")),
                              "blue": CountingPolicy(("C", "D"))})
    try:
        ts = float(r.world.model.opt.timestep)
        # 跑到换场结束之后一点（39 s）
        while r.world.time < 39.0:
            r.step(ts)
            # 换场期间：策略没有被调用，驱动力恒为零
            if r.clock.phase == "TRANSITION":
                for pol in r.policies.values():
                    assert pol.calls["TRANSITION"] == 0
                assert float(np.abs(r.world.data.xfrc_applied).max()) == 0.0

        for pol in r.policies.values():
            assert pol.calls["AUTO"] > 0
            assert pol.calls["TRANSITION"] == 0
            assert pol.calls["TELEOP"] > 0
    finally:
        r.close()
