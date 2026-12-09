"""人机座位 resolve_seat / ManualPolicy / MatchRunner 接线。"""
from __future__ import annotations

from biobuzz_sim.gui.human_seats import resolve_seat
from biobuzz_sim.match import MatchRunner
from biobuzz_sim.match.policies import ManualPolicy, ScriptedPolicy


def test_resolve_seat_modes():
    keys, drive, label = resolve_seat("red_a")
    assert keys == ("A",) and drive == "A"
    assert "红" in label

    keys, drive, _ = resolve_seat("blue_c")
    assert keys == ("C",) and drive == "C"

    keys, drive, _ = resolve_seat("red_ab")
    assert keys == ("A", "B") and drive == "A"

    keys, drive, _ = resolve_seat("unknown")
    assert keys == ("A",)


def test_manual_policy_dual_keys_independent_axes():
    m = ManualPolicy(("A", "B"), drive_key="A")
    m.set_axes(vx=1.0, vy=0.5, wz=0.2, key="A")
    m.set_axes(vx=0.0, vy=1.0, wz=-0.3, key="B")
    acts = m.act(None)
    assert acts["A"].vx == 1.0
    assert acts["A"].vy == 0.5
    assert acts["B"].vy == 1.0
    assert acts["B"].wz == -0.3


def test_match_runner_human_cars_ab():
    rng = __import__("numpy").random.default_rng(0)
    m = MatchRunner(
        seed=0, visuals=False, field_collision=False,
        policies={"red": ScriptedPolicy("red", rng),
                  "blue": ScriptedPolicy("blue", rng)},
        human_cars=("A", "B"),
    )
    assert m.manual is not None
    assert m.manual.keys == ("A", "B")
    assert m.manual.drive_key == "A"
    m.close()