"""比赛时钟回归测试（不需要 mujoco）。"""
from __future__ import annotations

import pytest

from biobuzz_sim.config.params import load_physics_config
from biobuzz_sim.match import TIP_POINTS, MatchClock


@pytest.fixture()
def clock():
    return MatchClock(auto_s=30.0, transition_s=8.0, teleop_s=120.0)


def test_idle_before_start(clock):
    assert clock.phase == "idle"
    assert clock.label == "待开始"
    assert clock.phase_remaining == 0.0


def test_phases_advance_in_order(clock):
    seen = []
    clock.start()
    assert clock.phase == "auto"
    for _ in range(int(200 / 0.02)):
        for old, new in clock.tick(0.02):
            seen.append((old, new))
    assert seen == [("auto", "transition"), ("transition", "teleop"),
                    ("teleop", "done")]
    assert clock.phase == "done"
    assert not clock.running


def test_total_time_matches_config():
    cfg = load_physics_config().match
    c = MatchClock.from_config(cfg)
    assert c.total_s == pytest.approx(cfg.total_s)     # 158 s
    assert (c.auto_s, c.transition_s, c.teleop_s) == (30.0, 8.0, 120.0)


def test_remaining_counts_down_within_phase(clock):
    clock.start()
    clock.tick(10.0)
    assert clock.phase == "auto"
    assert clock.phase_remaining == pytest.approx(20.0)
    clock.tick(25.0)                                   # 35 s → 换场
    assert clock.phase == "transition"
    assert clock.phase_remaining == pytest.approx(3.0)
    clock.tick(10.0)                                   # 45 s → 手动
    assert clock.phase == "teleop"
    assert clock.phase_remaining == pytest.approx(113.0)


def test_time_does_not_overshoot(clock):
    clock.start()
    clock.tick(1000.0)
    assert clock.elapsed == pytest.approx(clock.total_s)
    assert clock.phase == "done"


def test_pause_freezes_time(clock):
    clock.start()
    clock.tick(5.0)
    clock.pause()
    clock.tick(5.0)
    assert clock.elapsed == pytest.approx(5.0)
    clock.start()
    clock.tick(5.0)
    assert clock.elapsed == pytest.approx(10.0)


def test_reset(clock):
    clock.start()
    clock.tick(50.0)
    clock.log("tip", alliance="red")
    clock.reset()
    assert clock.elapsed == 0.0
    assert clock.events == []
    assert clock.phase == "idle"


def test_events_carry_phase_and_time(clock):
    clock.start()
    clock.tick(31.0)
    clock.log("tip", alliance="blue", tips=1)
    ev = clock.events_of("tip")[0]
    assert ev["phase"] == "transition"
    assert ev["t"] == pytest.approx(31.0, abs=0.01)
    assert ev["alliance"] == "blue"


def test_score_from_tips():
    assert MatchClock.score({"red": 3, "blue": 1}) == {"red": 3 * TIP_POINTS,
                                                       "blue": TIP_POINTS}
    assert MatchClock.score({}) == {"red": 0, "blue": 0}
