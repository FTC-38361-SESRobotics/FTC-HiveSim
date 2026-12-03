"""参数化对手预设的回归测试。

设计意图（2026-12-03）：对手**只复用已有字段**，不发明新概念；
所以这里的测试就是锁死「每个预设映射到哪个字段」+「未知名字要报错」。
"""
from __future__ import annotations

import numpy as np
import pytest

from biobuzz_sim.match.behavior import BehaviorParams
from biobuzz_sim.match.opponent_presets import (DEFAULT_PRESET, PRESETS,
                                                is_preset,
                                                make_preset_opponent,
                                                preset_behavior,
                                                preset_description,
                                                preset_names)
from biobuzz_sim.match.opponents import make_opponent, opponent_names
from biobuzz_sim.match.policies import ScriptedPolicy


def test_default_preset_exists():
    assert DEFAULT_PRESET in PRESETS


def test_all_presets_build():
    for name in preset_names():
        opp = make_preset_opponent(name, "blue", np.random.default_rng(0))
        assert isinstance(opp, ScriptedPolicy)
        assert opp.alliance == "blue"


def test_all_presets_are_valid_behavior():
    """每个预设的字段都必须能通过 BehaviorParams 校验。"""
    for name in preset_names():
        BehaviorParams.from_dict(preset_behavior(name))


def test_baseline_is_exactly_default_behavior():
    """baseline 必须等于默认行为 —— 否则基线不可比。"""
    opp = make_preset_opponent("baseline", "red", np.random.default_rng(0))
    assert opp.behavior == BehaviorParams()


def test_presets_are_distinct():
    """不同预设必须真的不一样，否则等于只有一个对手。"""
    seen = {name: BehaviorParams.from_dict(preset_behavior(name))
            for name in preset_names()}
    assert len(set(seen.values())) == len(seen)


def test_preset_field_mapping():
    assert preset_behavior("feeder")["role0"] == "feeder"
    assert preset_behavior("feeder")["role1"] == "finisher"
    assert preset_behavior("greedy")["pick_mode"] == "enemy_first"
    assert preset_behavior("searcher")["search_when_idle"] is True
    assert preset_behavior("aggressive")["shoot_mode"] == "window"


def test_unknown_preset_raises():
    with pytest.raises(KeyError, match="未知对手预设"):
        preset_behavior("nope")


def test_unknown_preset_description_raises():
    with pytest.raises(KeyError):
        preset_description("nope")


def test_every_preset_has_description():
    for name in preset_names():
        assert preset_description(name)


def test_preset_behavior_is_a_copy():
    """取出来的 dict 不能是注册表里的同一个对象，防止被就地改坏。"""
    a = preset_behavior("feeder")
    a["role0"] = "any"
    assert preset_behavior("feeder")["role0"] == "feeder"


def test_is_preset():
    assert is_preset("baseline")
    assert not is_preset("scripted_v020")
    assert not is_preset("counter_blocker")


def test_make_opponent_recognises_presets():
    """统一入口：make_opponent 也要能造预设，避免两套 API。"""
    for name in preset_names():
        opp = make_opponent(name, "blue", np.random.default_rng(1))
        assert isinstance(opp, ScriptedPolicy)


def test_make_opponent_unknown_still_raises():
    with pytest.raises(KeyError):
        make_opponent("no_such_opponent", "blue", np.random.default_rng(0))


def test_opponent_names_includes_presets():
    names = opponent_names()
    for name in preset_names():
        assert name in names


def test_gui_list_matches_registry():
    """GUI 的对手列表是硬编码的（为了不依赖 mujoco），必须与注册表一致。"""
    from biobuzz_sim.gui.control_center import OPPONENT_NAMES
    assert set(OPPONENT_NAMES) == set(opponent_names())
