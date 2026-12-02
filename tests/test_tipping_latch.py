"""翻转动画期间的 up_cell / 站位锁存（2026-12-02 修复）。

坑：动画进行中两个 CELL 在 z 上交叉，`up_cell_index` 半空换边，
站位每 tick 抖动 ±1 cm，执行器每次重置 A* 规划，第二台车半天到不了站位。
修复后：翻转期间按「翻完后的姿态」回答几何，站位/格口全程恒定。
"""
from __future__ import annotations

import numpy as np

import mujoco
import pytest

from biobuzz_sim.physics.mj_match import MjMatch


def _put_eight_pollen_in_up_cell(w: MjMatch, alliance: str) -> int:
    up = w.up_cell_index(alliance)
    cell = w._cell_world_centers(alliance)[up]
    pollen = [bid for bid, rec in w.elements.items()
              if not rec["carried"] and not rec["disabled"]
              and rec["kind"] == "POLLEN"][:8]
    assert len(pollen) == 8
    for i, bid in enumerate(pollen):
        qa = w._qpos_adr(bid)
        va = w._qvel_adr(bid)
        off = np.array([0.05 * ((i % 4) - 1.5), 0.05 * ((i // 4) - 0.5), 0.0])
        w.data.qpos[qa:qa + 3] = cell + off
        w.data.qpos[qa + 3:qa + 7] = [1.0, 0.0, 0.0, 0.0]
        w.data.qvel[va:va + 6] = 0.0
        rec = w.elements[bid]
        rec["carried"] = False
        rec["disabled"] = False
        w.set_ball_active(bid, True)
        w.set_ball_visible(bid, True)
    mujoco.mj_forward(w.model, w.data)
    return up


def test_up_cell_latched_during_tipping():
    w = MjMatch(seed=3, visuals=False, field_collision=True,
                with_robots=True)
    w.build()
    try:
        alliance = "red"
        up_before = _put_eight_pollen_in_up_cell(w, alliance)
        dt = float(w.model.opt.timestep)

        # 推进到翻转开始
        for _ in range(int(3.0 / dt)):
            w.step(dt)
            if w.tipping[alliance]["state"] == "tipping":
                break
        st = w.tipping[alliance]
        assert st["state"] == "tipping"
        assert st["up_before"] == up_before
        assert st["up_end"] == 1 - up_before

        # 动画期间：up_cell 与站位必须恒定（不抖、不换边）
        # 站位按 observe() 的口径取整到毫米，与策略实际看到的一致
        seen_up = set()
        stances = set()
        while st["state"] == "tipping":
            w.step(dt)
            seen_up.add(w.up_cell_index(alliance))
            cell = w._cell_world_centers(alliance)[w.up_cell_index(alliance)]
            stances.add(tuple(round(float(v), 3) for v in
                              w._pick_stance(alliance, cell, -0.32)))
        assert seen_up == {1 - up_before}
        assert len(stances) == 1

        # 翻完之后：up_cell 与动画期间一致
        assert w.up_cell_index(alliance) == 1 - up_before
    finally:
        w.close()


def test_blue_flip_also_latches():
    w = MjMatch(seed=5, visuals=False, field_collision=True,
                with_robots=True)
    w.build()
    try:
        alliance = "blue"
        up_before = _put_eight_pollen_in_up_cell(w, alliance)
        dt = float(w.model.opt.timestep)
        for _ in range(int(3.0 / dt)):
            w.step(dt)
            if w.tipping[alliance]["state"] == "tipping":
                break
        assert w.tipping[alliance]["state"] == "tipping"
        assert w.up_cell_index(alliance) == 1 - up_before
    finally:
        w.close()


def test_idle_up_cell_unchanged_by_latch():
    """没有翻转时，up_cell 仍由世界几何实时计算。"""
    w = MjMatch(seed=7, visuals=False, field_collision=True,
                with_robots=True)
    w.build()
    try:
        for alliance in ("red", "blue"):
            st = w.tipping[alliance]
            assert st["state"] == "idle"
            assert st["up_end"] is None
            z = [c[2] for c in w._cell_world_centers(alliance)]
            expect = 0 if z[0] >= z[1] else 1
            assert w.up_cell_index(alliance) == expect
    finally:
        w.close()
