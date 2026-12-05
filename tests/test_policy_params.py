"""`PolicyParams` 与 `ScriptedPolicy` 的耦合（纯逻辑，毫秒级）。

核心断言：**默认参数必须等于 v0.2.0 的硬编码值** —— 否则基线数字全部失效。
"""
from __future__ import annotations

import json

import numpy as np
import pytest

from biobuzz_sim.match import rules
from biobuzz_sim.match.params import PolicyParams
from biobuzz_sim.match.policies import ScriptedPolicy


# ---------------------------------------------------------------- 默认值 = 基线
def test_defaults_match_v020_hardcoded_values():
    p = PolicyParams()
    assert p.carry_limit == 4                      # policies.py 里的 limit = 4
    assert p.farm_timeout_s == 40.0                # self.farm_t > 40.0
    assert p.force_attack_remaining_s == 20.0      # obs.remaining < 20.0
    assert p.park_remaining_s == 10.0              # obs.remaining <= 10.0
    assert p.garden_remaining_s == 12.0            # obs.remaining <= 12.0
    assert p.garden_max_total == 8                 # sum(...) < 8
    assert p.flower_reach_m == 0.75                # 0.75 ** 2
    assert p.roam_red == (-0.85, -0.95)
    assert p.roam_blue == (0.85, 0.95)    # 180° 旋转对称，见 params.py 注释


def test_scripted_policy_default_params_are_defaults():
    pol = ScriptedPolicy("red", np.random.default_rng(0))
    assert pol.params == PolicyParams()


def test_roam_uses_params():
    p = PolicyParams(roam_red=(0.5, 0.6))
    pol = ScriptedPolicy("red", np.random.default_rng(0), params=p)
    assert pol._roam_xy() == (0.5, 0.6)
    assert ScriptedPolicy("blue", np.random.default_rng(0))._roam_xy() == (0.85, 0.95)


# ---------------------------------------------------------------- 序列化
def test_dict_roundtrip():
    p = PolicyParams(carry_limit=3, farm_timeout_s=25.0, roam_red=(0.1, 0.2))
    q = PolicyParams.from_dict(p.as_dict())
    assert q == p


def test_defaults_equal_constructor_with_dict():
    assert PolicyParams(**PolicyParams().as_dict()) == PolicyParams()


def test_list_pairs_normalised_to_tuple():
    p = PolicyParams(roam_red=[0.1, 0.2])
    assert p.roam_red == (0.1, 0.2)


def test_save_and_load_json(tmp_path):
    p = PolicyParams(carry_limit=2, flower_reach_m=1.0)
    path = tmp_path / "p.json"
    p.save(path)
    assert PolicyParams.load(path) == p


def test_load_yaml(tmp_path):
    path = tmp_path / "p.yaml"
    path.write_text("carry_limit: 3\nfarm_timeout_s: 30.0\n", encoding="utf-8")
    p = PolicyParams.load(path)
    assert p.carry_limit == 3 and p.farm_timeout_s == 30.0


# ---------------------------------------------------------------- 校验
def test_unknown_field_rejected():
    with pytest.raises(ValueError, match="未知字段"):
        PolicyParams.from_dict({"nope": 1})


def test_out_of_range_rejected():
    with pytest.raises(ValueError, match="超出"):
        PolicyParams.from_dict({"carry_limit": 9})       # G407 上限 4
    with pytest.raises(ValueError, match="超出"):
        PolicyParams.from_dict({"farm_timeout_s": 1.0})


def test_bool_rejected():
    with pytest.raises(ValueError, match="必须是数字"):
        PolicyParams.from_dict({"carry_limit": True})


def test_roam_must_be_pair():
    with pytest.raises(ValueError, match=r"\[x, y\]"):
        PolicyParams.from_dict({"roam_red": [0.1]})
    with pytest.raises(ValueError, match="超出场地"):
        PolicyParams.from_dict({"roam_red": [9.0, 0.0]})


def test_non_dict_rejected():
    with pytest.raises(ValueError, match="必须是对象"):
        PolicyParams.from_dict([1, 2, 3])


def test_as_dict_is_json_serialisable():
    text = json.dumps(PolicyParams().as_dict())
    assert "carry_limit" in text


def test_carry_limit_upper_bound_is_g407():
    assert PolicyParams(carry_limit=rules.CONTROL_LIMIT).carry_limit == 4
