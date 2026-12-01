"""AUTO 程序格式校验的用例（纯逻辑，不跑 MuJoCo）。"""
from __future__ import annotations

import json
from pathlib import Path

import pytest

from biobuzz_sim.auto import AutoLoadError, load_auto, validate_text
from biobuzz_sim.auto.loader import load_auto_from_text
from biobuzz_sim.auto.schema import validate
from biobuzz_sim.match import rules

ROOT = Path(__file__).resolve().parents[1]
EXAMPLES = ROOT / "examples" / "auto"


def _prog(**over):
    base = {
        "schema": "biobuzz.auto/1",
        "name": "t",
        "alliance": "red",
        "robots": {"A": {"steps": [{"do": "stop"}]}},
    }
    base.update(over)
    return base


def _codes(raw):
    return {i.code for i in validate(raw)}


def _paths(raw):
    return {i.path for i in validate(raw)}


# ---------------------------------------------------------------- 合法
def test_example_json_loads():
    prog = load_auto(EXAMPLES / "red_2bot.json")
    assert prog.alliance == "red"
    assert set(prog.robots) == {"A", "B"}
    assert prog.total_steps() == 6
    assert prog.on_timeout == "next"
    assert len(prog.fingerprint) == 16


def test_example_blue_loads():
    prog = load_auto(EXAMPLES / "blue_2bot.json")
    assert prog.alliance == "blue"
    assert set(prog.robots) == {"C", "D"}


def test_minimal_program_valid():
    assert validate(_prog()) == []


def test_yaml_supported(tmp_path):
    p = tmp_path / "a.yaml"
    p.write_text(
        "schema: biobuzz.auto/1\n"
        "name: y\n"
        "alliance: blue\n"
        "robots:\n"
        "  C:\n"
        "    steps:\n"
        "      - do: stop\n",
        encoding="utf-8")
    prog = load_auto(p)
    assert prog.alliance == "blue"
    assert prog.robots["C"].steps[0].do == "stop"


def test_default_until_and_timeout():
    prog = load_auto_from_text(json.dumps(_prog(
        robots={"A": {"steps": [{"do": "shoot_hive"}]}})))
    step = prog.robots["A"].steps[0]
    assert step.until.as_text() == "carried==0"
    assert step.timeout == 6.0


def test_wait_default_until_is_seconds():
    prog = load_auto_from_text(json.dumps(_prog(
        robots={"A": {"steps": [{"do": "wait", "seconds": 2.5}]}})))
    step = prog.robots["A"].steps[0]
    assert step.until.as_text() == "elapsed>=2.5"


def test_until_spellings_parse():
    for text, expect in [("arrived", "arrived"), ("never", "never"),
                         ("carried>=4", "carried>=4"),
                         ("carried == 0", "carried==0"),
                         ("elapsed>=1.5", "elapsed>=1.5")]:
        prog = load_auto_from_text(json.dumps(_prog(
            robots={"A": {"steps": [{"do": "collect", "until": text}]}})))
        assert prog.robots["A"].steps[0].until.as_text() == expect


def test_fingerprint_stable_and_content_sensitive():
    a = load_auto(EXAMPLES / "red_2bot.json")
    b = load_auto(EXAMPLES / "red_2bot.json")
    assert a.fingerprint == b.fingerprint
    other = load_auto_from_text(json.dumps(_prog(name="other")))
    assert other.fingerprint != a.fingerprint


# ---------------------------------------------------------------- 非法
def test_bad_schema():
    assert "bad_schema" in _codes(_prog(schema="biobuzz.auto/2"))


def test_unknown_top_field():
    issue = [i for i in validate(_prog(foo=1)) if i.code == "unknown_field"]
    assert issue and issue[0].path == "foo"


def test_unknown_action():
    raw = _prog(robots={"A": {"steps": [{"do": "teleport"}]}})
    assert "unknown_action" in _codes(raw)


def test_unknown_step_field():
    raw = _prog(robots={"A": {"steps": [{"do": "stop", "warp": 3}]}})
    issue = [i for i in validate(raw) if i.code == "unknown_field"]
    assert issue and issue[0].path == "robots.A.steps[0].warp"


def test_missing_coordinate():
    raw = _prog(robots={"A": {"steps": [{"do": "drive_to", "x": 0.0}]}})
    assert "robots.A.steps[0].y" in _paths(raw)


def test_coordinate_out_of_range():
    raw = _prog(robots={"A": {"steps": [
        {"do": "drive_to", "x": rules.FIELD_HALF_M + 0.01, "y": 0.0}]}})
    assert "out_of_range" in _codes(raw)


def test_coordinate_bool_rejected():
    raw = _prog(robots={"A": {"steps": [{"do": "drive_to", "x": True, "y": 0}]}})
    assert "type" in _codes(raw)


def test_wrong_alliance_robot():
    raw = _prog(robots={"C": {"steps": [{"do": "stop"}]}})
    assert "wrong_alliance_robot" in _codes(raw)


def test_timeout_out_of_range():
    for bad in (0.05, 31.0):
        raw = _prog(robots={"A": {"steps": [{"do": "stop", "timeout": bad}]}})
        assert "out_of_range" in _codes(raw)


def test_bad_until():
    raw = _prog(robots={"A": {"steps": [{"do": "stop", "until": "soon"}]}})
    assert "bad_until" in _codes(raw)


def test_bad_collect_kind():
    raw = _prog(robots={"A": {"steps": [{"do": "collect", "kind": "honey"}]}})
    assert "unknown_kind" in _codes(raw)


def test_empty_steps():
    assert "empty" in _codes(_prog(robots={"A": {"steps": []}}))


def test_too_many_steps():
    steps = [{"do": "stop"}] * 101
    assert "too_many" in _codes(_prog(robots={"A": {"steps": steps}}))


def test_bad_on_timeout():
    assert "bad_value" in _codes(_prog(on_timeout="crash"))


def test_param_not_valid_for_action():
    raw = _prog(robots={"A": {"steps": [{"do": "park", "x": 0.1}]}})
    assert "unknown_param" in _codes(raw)


def test_issues_reported_all_at_once():
    raw = _prog(schema="x", alliance="green",
                robots={"Z": {"steps": [{"do": "nope"}]}})
    codes = _codes(raw)
    assert {"bad_schema", "bad_alliance"} <= codes
    assert len(validate(raw)) >= 3


def test_json_syntax_error_has_line():
    issues = validate_text('{"schema": }', "json", "x.json")
    assert issues and issues[0].code == "json_syntax"
    assert "line" in issues[0].path


def test_load_error_lists_everything(tmp_path):
    p = tmp_path / "bad.json"
    p.write_text(json.dumps(_prog(schema="x", on_timeout="x")), encoding="utf-8")
    with pytest.raises(AutoLoadError) as ei:
        load_auto(p)
    assert len(ei.value.issues) >= 2
    assert ei.value.as_dict()["ok"] is False


def test_validate_does_not_raise_on_garbage():
    assert validate_text("not json", "json")
