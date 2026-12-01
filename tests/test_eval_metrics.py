"""评估器的统计与指标（纯函数，毫秒级，不跑仿真）。"""
from __future__ import annotations

import math

import pytest

from biobuzz_sim.match.eval import (STUCK_WINDOW_S, _stuck_events, compare,
                                    mean, paired_ci, summarize, t_critical)


# ---------------------------------------------------------------- t 临界值
def test_t_critical_table():
    assert t_critical(1) == pytest.approx(12.706)
    assert t_critical(30) == pytest.approx(2.042)
    assert t_critical(31) == pytest.approx(1.96)
    assert t_critical(0) != t_critical(0)          # nan


def test_t_critical_only_95():
    with pytest.raises(ValueError):
        t_critical(10, 0.99)


# ---------------------------------------------------------------- 均值 / CI
def test_mean_and_empty():
    assert mean([1, 2, 3]) == 2
    assert mean([]) == 0.0


def test_paired_ci_known_values():
    d = [1.0] * 5
    ci = paired_ci(d)
    assert ci["mean"] == pytest.approx(1.0)
    assert ci["lo"] == pytest.approx(1.0)          # 方差 0 → 区间退化成一点
    assert ci["hi"] == pytest.approx(1.0)
    assert ci["n"] == 5


def test_paired_ci_width_shrinks_with_n():
    base = [1.0, -1.0]
    small = paired_ci(base * 2)                    # n = 4
    large = paired_ci(base * 20)                   # n = 40
    assert (large["hi"] - large["lo"]) < (small["hi"] - small["lo"])


def test_paired_ci_contains_zero_for_noise():
    ci = paired_ci([1, -1, 1, -1, 1, -1, 1, -1, 1, -1])
    assert ci["lo"] <= 0 <= ci["hi"]


def test_paired_ci_single_sample():
    ci = paired_ci([3.0])
    assert ci["n"] == 1 and ci["lo"] is None


def test_paired_ci_empty():
    assert paired_ci([])["n"] == 0


# ---------------------------------------------------------------- 卡死代理
def _samples(robot, ts, xs, carried=0, remaining=100.0):
    return [{"key": robot, "t": t, "x": x, "y": 0.0, "carried": carried,
             "remaining": remaining} for t, x in zip(ts, xs)]


def test_stuck_detected_when_idle():
    ts = [i * 0.5 for i in range(30)]              # 15 s
    xs = [0.0] * 30
    assert _stuck_events(_samples("A", ts, xs)) >= 1


def test_no_stuck_when_moving():
    ts = [i * 0.5 for i in range(30)]
    xs = [i * 0.2 for i in range(30)]
    assert _stuck_events(_samples("A", ts, xs)) == 0


def test_stuck_detected_when_oscillating():
    """卡住的车会倒车恢复（来回摆动）—— 净位移才是判据。"""
    ts = [i * 0.5 for i in range(30)]
    xs = [0.4 if i % 2 else 0.0 for i in range(30)]
    assert _stuck_events(_samples("A", ts, xs)) >= 1


def test_no_stuck_when_picking_up():
    ts = [i * 0.5 for i in range(30)]
    out = []
    for i, t in enumerate(ts):
        out.append({"key": "A", "t": t, "x": 0.0, "y": 0.0,
                    "carried": i, "remaining": 100.0})
    assert _stuck_events(out) == 0                 # 携带数在涨 → 不算卡死


def test_no_stuck_in_last_seconds():
    """末段允许停车，不算卡死。"""
    ts = [i * 0.5 for i in range(30)]
    xs = [0.0] * 30
    rows = _samples("A", ts, xs, remaining=5.0)
    assert _stuck_events(rows) == 0


def test_stuck_window_constant():
    assert STUCK_WINDOW_S == 8.0


# ---------------------------------------------------------------- 汇总
def _row(seed, red, blue, winner="red", tips=6, stuck=0, fouls=0):
    return {
        "seed": seed, "wall_s": 30.0, "winner": winner, "tips": tips,
        "rp_total": 4, "fouls": fouls, "stuck": stuck,
        "red": {"score": red, "rp": 2, "tips": tips // 2, "auto_points": 26,
                "teleop_points": red - 26, "leave_park": 6,
                "flower_points": 10, "garden_points": 2, "remnant_points": 0,
                "fouls": 0},
        "blue": {"score": blue, "rp": 2, "tips": tips - tips // 2,
                 "auto_points": 26, "teleop_points": blue - 26,
                 "leave_park": 6, "flower_points": 8, "garden_points": 0,
                 "remnant_points": 0, "fouls": fouls},
    }


def test_summarize_shape_and_values():
    rows = [_row(0, 100, 90), _row(1, 80, 120, winner="blue")]
    s = summarize(rows)
    assert s["n"] == 2
    assert s["red_mean"] == pytest.approx(90.0)
    assert s["blue_mean"] == pytest.approx(105.0)
    assert s["win_rate"] == {"red": 0.5, "blue": 0.5, "tie": 0.0}
    assert s["tips_per_match"] == pytest.approx(6.0)
    assert s["stuck_per_match"] == 0.0
    for key in ("seeds", "rp_per_match", "fouls_per_match", "auto_points_mean",
                "flower_points_mean", "garden_points_mean", "match_wall_s_mean",
                "candidate_side", "candidate_win_rate", "cand_score_diff"):
        assert key in s


def test_summarize_candidate_side_red_by_default():
    s = summarize([_row(0, 100, 90), _row(1, 120, 80)])
    assert s["candidate_side"] == "red"
    assert s["candidate_win_rate"] == 1.0
    assert s["candidate_score_mean"] == pytest.approx(110.0)
    assert s["opponent_score_mean"] == pytest.approx(85.0)
    assert s["cand_score_diff"]["mean"] == pytest.approx(25.0)


def test_summarize_candidate_side_blue():
    row = _row(0, 90, 100, winner="blue")
    row["candidate_side"] = "blue"
    s = summarize([row])
    assert s["candidate_side"] == "blue"
    assert s["candidate_win_rate"] == 1.0
    assert s["candidate_score_mean"] == pytest.approx(100.0)
    assert s["cand_score_diff"]["mean"] == pytest.approx(10.0)


def test_summarize_empty():
    assert summarize([])["n"] == 0


# ---------------------------------------------------------------- 配对比较
def test_compare_aligns_by_seed():
    base = [_row(0, 100, 100), _row(1, 100, 100)]
    cand = [_row(0, 110, 100), _row(1, 90, 100)]
    out = compare(base, cand)
    assert out["n"] == 2
    assert out["metrics"]["red_score"]["mean"] == pytest.approx(0.0)   # +10 与 -10
    assert out["cand_better"] == {"better": 1, "worse": 1, "same": 0}
    assert out["candidate_side"] == "red"


def test_compare_head_to_head_is_within_run():
    """单边替换时，头对头分差来自候选自己的那些场次，而不是跨配置差值。"""
    cand = [_row(0, 120, 100), _row(1, 110, 100)]
    out = compare([_row(0, 100, 100), _row(1, 100, 100)], cand)
    assert out["head_to_head"]["n"] == 2
    assert out["head_to_head"]["mean"] == pytest.approx(15.0)   # (20 + 10) / 2
    assert out["candidate_win_rate"] == 1.0


def test_compare_uses_candidate_side_blue():
    base = [_row(0, 100, 100)]
    cand = []
    row = _row(0, 100, 120, winner="blue")
    row["candidate_side"] = "blue"
    cand.append(row)
    out = compare(base, cand)
    assert out["candidate_side"] == "blue"
    assert out["metrics"]["cand_score"]["mean"] == pytest.approx(20.0)
    assert out["candidate_win_rate"] == 1.0


def test_compare_ignores_unpaired_seeds():
    base = [_row(0, 100, 100), _row(1, 100, 100)]
    cand = [_row(0, 120, 100)]
    out = compare(base, cand)
    assert out["n"] == 1
    assert out["metrics"]["red_score"]["mean"] == pytest.approx(20.0)


def test_compare_without_overlap_errors():
    assert "error" in compare([_row(5, 1, 1)], [_row(9, 1, 1)])


def test_compare_reports_stuck_and_fouls():
    base = [_row(0, 100, 100, stuck=4, fouls=1)]
    cand = [_row(0, 100, 100, stuck=1, fouls=0)]
    out = compare(base, cand)
    assert out["metrics"]["stuck"]["mean"] == pytest.approx(-3.0)
    assert out["metrics"]["fouls"]["mean"] == pytest.approx(-1.0)


# ---------------------------------------------------------------- 单边替换
def test_build_policies_single_side_uses_candidate():
    from biobuzz_sim.match.eval import build_policies
    from biobuzz_sim.match.params import PolicyParams

    cand = {"farm_timeout_s": 25.0}
    red_side = build_policies(1, cand, "red")
    assert red_side["red"].params.farm_timeout_s == 25.0
    assert red_side["blue"].params == PolicyParams()          # 对手保持基线

    blue_side = build_policies(1, cand, "blue")
    assert blue_side["blue"].params.farm_timeout_s == 25.0
    assert blue_side["red"].params == PolicyParams()


def test_build_policies_both_sides():
    from biobuzz_sim.match.eval import build_policies

    both = build_policies(1, {"farm_timeout_s": 25.0}, "both")
    assert both["red"].params.farm_timeout_s == 25.0
    assert both["blue"].params.farm_timeout_s == 25.0


def test_build_policies_defaults_match_baseline():
    from biobuzz_sim.match.eval import build_policies
    from biobuzz_sim.match.params import PolicyParams

    pol = build_policies(3)
    assert pol["red"].params == PolicyParams()
    assert pol["blue"].params == PolicyParams()
    assert pol["red"].alliance == "red" and pol["blue"].alliance == "blue"
