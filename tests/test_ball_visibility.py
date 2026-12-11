"""球可见性判据的回归测试（2026-12-03 的球经济修复）。

坑：`observe()` 原来用 `occ.free`（格子必须本身空闲）过滤球，
把贴着 HIVE 倒下、或落在花园边上的球整批过滤掉。
实测开局 40 个自由球只有 1–2 个可见，整场有 25–35 个球长期不可见，
策略 78% 的时间看不到任何可捡球 —— 球经济因此崩塌。

修法：判据从「格子空闲」改成「吸球半径内有没有空闲格」（`occ.reach`）。
修复后单场两侧各 +34 分、总翻转 +3.1 次。
"""
from __future__ import annotations

import numpy as np
import pytest

from biobuzz_sim.physics.mj_match import MjMatch
from biobuzz_sim.physics.nav import OccupancyMap as OccGrid


def test_reach_includes_cells_near_free_space():
    """一个被障碍包围、但紧邻空闲格的球，必须判为可达。"""
    occ = OccGrid(half=1.0, cell=0.05, robot_r=0.22)
    # 人为把右上角一大块标成障碍，留出左下为空闲
    occ.blocked[30:, :] = True
    # 障碍区里、离空闲区只有 1 格（0.05 m）的点
    x, y = occ.to_world(29, 10)
    assert not occ.free(x, y)              # 自身格是障碍
    assert occ.reach(x, y, 0.38)           # 但旁边就有空闲格 → 够得到


def test_reach_excludes_deep_obstacle():
    """深埋在障碍区中央的球必须判为不可达（如花筒内部）。"""
    occ = OccGrid(half=1.0, cell=0.05, robot_r=0.22)
    occ.blocked[:, :] = True
    x, y = occ.to_world(36, 36)
    assert not occ.reach(x, y, 0.38)


def test_reach_matches_free_on_open_field():
    """空旷场地上，可达与空闲应当一致（不误伤）。"""
    occ = OccGrid(half=1.0, cell=0.05, robot_r=0.22)
    occ.blocked[:, :] = False              # 清空成完全空旷
    for x, y in ((0.3, -0.2), (-0.8, 0.9), (0.0, 0.0)):
        assert occ.free(x, y) is True
        assert occ.reach(x, y, 0.38) is True


def test_reach_out_of_bounds_is_false():
    occ = OccGrid(half=1.0, cell=0.05, robot_r=0.22)
    assert occ.reach(5.0, 5.0, 0.38) is False


def test_reach_mask_is_cached():
    occ = OccGrid(half=1.0, cell=0.05, robot_r=0.22)
    a = occ._reach_mask(0.38)
    b = occ._reach_mask(0.38)
    assert a is b                          # 同一半径复用同一次计算


def test_observation_sees_more_than_strict_free():
    """真实世界里：按可达判据看到的球，必须不少于按空闲格判据。"""
    w = MjMatch(seed=0, visuals=False, field_collision=True,
                with_robots=True)
    w.build()
    try:
        strict = loose = 0
        for bid, rec in w.elements.items():
            if rec["carried"] or rec["disabled"]:
                continue
            p = w.data.xpos[bid]
            if any(w._inside_cell(a, bid, i)
                   for a in ("red", "blue") for i in (0, 1)):
                continue
            if w.occ.free(float(p[0]), float(p[1])):
                strict += 1
            if w.occ.reach(float(p[0]), float(p[1]), 0.38):
                loose += 1
        assert loose >= strict
        # 这个修复的意义就在「更多球进入视野」
        assert loose > strict
    finally:
        w.close()


def test_flower_balls_stay_hidden():
    """花筒里的球必须仍然不可见（observe() 按花筒体积过滤，不把花内球暴露给策略）。"""
    from biobuzz_sim.match.runner import MatchRunner

    r = MatchRunner(seed=0, visuals=False, field_collision=True)
    try:
        obs = r.observe()
        visible_ids = {b.id for b in obs.balls}
        from biobuzz_sim.match import rules
        flower_balls = [
            bid for bid, rec in r.world.elements.items()
            if (not rec["carried"] and not rec["disabled"]
                and rec["kind"] == "POLLEN"
                and any(rules.ball_in_flower_well(
                    float(r.world.data.xpos[bid][0]),
                    float(r.world.data.xpos[bid][1]),
                    float(r.world.data.xpos[bid][2]), fi)
                    for fi in range(len(rules.FLOWER_BASES))))
        ]
        assert len(flower_balls) > 0
        assert all(bid not in visible_ids for bid in flower_balls)
    finally:
        r.close()
