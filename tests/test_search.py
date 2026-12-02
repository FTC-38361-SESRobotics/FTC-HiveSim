"""参数搜索的纯逻辑（采样 / 邻居 / 目标 / 验收），毫秒级。"""
from __future__ import annotations

import numpy as np
import pytest

from biobuzz_sim.match.params import PolicyParams
from biobuzz_sim.match.search import (SEARCH_SPACE, _key, _quantise, neighbours,
                                      sample_params, score_summary, valid)


# ---------------------------------------------------------------- 采样
def test_sample_within_space():
    rng = np.random.default_rng(0)
    for _ in range(50):
        p = sample_params(rng)
        assert set(p) == set(SEARCH_SPACE)
        for name, value in p.items():
            lo, hi, _step, is_int = SEARCH_SPACE[name]
            assert lo <= value <= hi, (name, value)
            if is_int:
                assert value == int(value)


def test_sample_is_reproducible():
    a = sample_params(np.random.default_rng(7))
    b = sample_params(np.random.default_rng(7))
    assert a == b


def test_sampled_params_are_valid_for_policy():
    rng = np.random.default_rng(1)
    for _ in range(30):
        p = sample_params(rng)
        assert valid(p)
        PolicyParams.from_dict(p)          # 不抛异常即可


def test_quantise_snaps_to_half_grid():
    assert _quantise("farm_timeout_s", 23.37) == 23.5
    assert _quantise("garden_max_total", 6.7) == 7.0


def test_quantise_clamps():
    assert _quantise("farm_timeout_s", 999.0) == 60.0
    assert _quantise("farm_timeout_s", -5.0) == 15.0


# ---------------------------------------------------------------- 邻居
def test_neighbours_move_one_param_at_a_time():
    base = {name: (lo + hi) / 2 for name, (lo, hi, _s, _i) in SEARCH_SPACE.items()}
    out = neighbours(base)
    assert out
    for cand in out:
        diff = [k for k in base if cand[k] != base[k]]
        assert len(diff) == 1


def test_neighbours_stay_in_range():
    base = {name: hi for name, (lo, hi, _s, _i) in SEARCH_SPACE.items()}
    for cand in neighbours(base):
        for name, value in cand.items():
            lo, hi, _s, _i = SEARCH_SPACE[name]
            assert lo <= value <= hi


def test_neighbours_are_unique():
    base = {name: (lo + hi) / 2 for name, (lo, hi, _s, _i) in SEARCH_SPACE.items()}
    keys = [_key(c) for c in neighbours(base)]
    assert len(keys) == len(set(keys))


def test_valid_rejects_out_of_range():
    assert not valid({"carry_limit": 9})
    assert valid({"farm_timeout_s": 30.0})


# ---------------------------------------------------------------- 目标
def _sum(score_diff, rp, fouls=0.0, stuck=0.0):
    return {"cand_score_diff": {"mean": score_diff},
            "candidate_rp_mean": rp,
            "fouls_per_match": fouls,
            "stuck_per_match": stuck}


def test_score_summary_zero_when_identical():
    s = _sum(0.0, 4.0, 0.0, 18.0)
    assert score_summary(s, s) == pytest.approx(0.0)


def test_score_rewards_score_diff_only():
    base = _sum(0.0, 4.0)
    better = _sum(10.0, 4.5)
    obj = score_summary(better, base)
    assert obj == pytest.approx(10.0)          # RP 不再参与打分


def test_score_ignores_rp_noise():
    """RP 是离散噪声源：候选 RP 掉 1 分、分差不变 → 目标不变。"""
    base = _sum(0.0, 4.0)
    same_diff = _sum(0.0, 2.0)
    assert score_summary(same_diff, base) == pytest.approx(0.0)


def test_score_penalises_fouls_and_stuck():
    base = _sum(0.0, 4.0, fouls=0.0, stuck=18.0)
    worse = _sum(0.0, 4.0, fouls=1.0, stuck=24.0)
    obj = score_summary(worse, base)
    assert obj < 0
    assert obj == pytest.approx(-1.0 - 0.1 * 6.0)


def test_score_weights():
    from biobuzz_sim.match.search import WEIGHTS
    assert WEIGHTS["score"] == 1.0
    assert WEIGHTS["rp"] == 0.0            # 2026-12-02：RP 噪声太大，不再参与
