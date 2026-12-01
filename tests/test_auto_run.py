"""AUTO 端到端：真的在 MuJoCo 里跑。

为了不让测试时长翻倍，本文件用 module 级 fixture 只跑两次仿真：
  1. `auto_only`（30 s）；
  2. 同一 seed 的整场（158 s）—— 同时验证 AUTO 阶段与单独跑的结果一致。
"""
from __future__ import annotations

import json
from pathlib import Path

import pytest

from biobuzz_sim.auto import cli
from biobuzz_sim.match import rules
from biobuzz_sim.match.actions import Action
from biobuzz_sim.match.observation import Observation
from biobuzz_sim.match.policies import PhasePolicy

ROOT = Path(__file__).resolve().parents[1]
RED = ROOT / "examples" / "auto" / "red_2bot.json"
SEED = 7


@pytest.fixture(scope="module")
def auto_only():
    prog = cli._load(RED, "json")
    auto_report, match = cli._run(prog, SEED, "auto_only")
    return {"prog": prog, "auto": auto_report, "match": match}


@pytest.fixture(scope="module")
def full_match():
    prog = cli._load(RED, "json")
    auto_report, match = cli._run(prog, SEED, "full")
    return {"prog": prog, "auto": auto_report, "match": match}


# ---------------------------------------------------------------- auto_only
def test_auto_only_stops_at_auto_ending(auto_only):
    match = auto_only["match"]
    assert match["mode"] == "auto_only"
    assert match["time"] == pytest.approx(rules.AUTO_S, abs=0.05)
    assert match["phase"] == "TRANSITION"


def test_no_runtime_errors(auto_only):
    assert auto_only["auto"]["errors"] == []
    assert auto_only["auto"]["ok"] is True


def test_breakdown_matches_rules_table(auto_only):
    a = auto_only["auto"]
    b = a["breakdown"]
    assert b["leave_points"] == b["leave"] * rules.POINTS["leave"][0]
    assert b["park_points"] == b["park"] * rules.POINTS["park"][0]
    assert b["tip_points"] == b["tips"] * rules.POINTS["tip"][0]
    assert a["auto_points"] == (b["leave_points"] + b["park_points"]
                                + b["tip_points"])


def test_events_only_from_auto_phase(auto_only):
    for ev in auto_only["auto"]["events"]:
        assert ev["phase"] == "AUTO"


def test_canonical_program_scores_a_tip(auto_only):
    """红队两车 8 个花粉 = 199.2 g，实测能翻一次。"""
    a = auto_only["auto"]
    assert a["breakdown"]["tips"] >= 1
    assert a["auto_points"] >= 20


def test_program_advanced_past_first_step(auto_only):
    steps = auto_only["auto"]["steps"]
    assert steps["A"]["step"] >= 2, steps
    assert steps["A"]["failed"] is False


def test_auto_report_is_json_serialisable(auto_only):
    text = json.dumps(auto_only["auto"], ensure_ascii=False)
    assert "breakdown" in text and "fingerprint" in text


# ---------------------------------------------------------------- 整场
def test_full_mode_runs_whole_match(full_match):
    match = full_match["match"]
    assert match["mode"] == "full"
    assert match["time"] == pytest.approx(rules.TOTAL_S, abs=0.05)
    assert match["phase"] == "FINISHED"


def test_auto_phase_identical_in_full_match(auto_only, full_match):
    """前 30 s 用的是同一份上传程序，AUTO 分必须与单独跑一致。"""
    assert (full_match["auto"]["auto_points"]
            == auto_only["auto"]["auto_points"])
    assert (full_match["auto"]["breakdown"]["tips"]
            == auto_only["auto"]["breakdown"]["tips"])
    assert (full_match["auto"]["breakdown"]["leave"]
            == auto_only["auto"]["breakdown"]["leave"])


def test_full_match_has_teleop_points(full_match):
    red = full_match["match"]["red"]
    assert red["teleop_points"] >= 0
    assert set(red["rp"]) >= {"swarm", "pollinator_1", "pollinator_2",
                              "win", "tie", "rp"}
    # RP 上限 = 胜 3 + SWARM 1 + POLLINATOR 1 + POLLINATOR 2（见 Table 10-3）
    assert 0 <= red["rp"]["rp"] <= 6


# ---------------------------------------------------------------- 分阶段
def test_phase_policy_switches_on_phase():
    class Tag:
        def __init__(self, tag):
            self.tag = tag

        def act(self, obs):
            return {self.tag: Action()}

    pol = PhasePolicy(Tag("auto"), Tag("ai"))
    auto_obs = Observation(time=1.0, phase="AUTO", remaining=29.0)
    teleop_obs = Observation(time=40.0, phase="TELEOP", remaining=118.0)
    transition = Observation(time=32.0, phase="TRANSITION", remaining=126.0)
    assert "auto" in pol.act(auto_obs)
    assert "ai" in pol.act(teleop_obs)
    assert "ai" in pol.act(transition)


def test_phase_policy_keeps_alliance():
    class P:
        alliance = "blue"

        def act(self, obs):
            return {}

    assert PhasePolicy(P(), P()).alliance == "blue"


# ---------------------------------------------------------------- CLI
def test_cli_validate_ok():
    assert cli.main([str(RED), "--validate"]) == 0


def test_cli_validate_reports_issue(tmp_path):
    bad = tmp_path / "bad.json"
    bad.write_text(json.dumps({
        "schema": "biobuzz.auto/1", "name": "x", "alliance": "red",
        "robots": {"A": {"steps": [{"do": "teleport"}]}}}), encoding="utf-8")
    assert cli.main([str(bad), "--validate"]) == 2


def test_cli_missing_file():
    assert cli.main(["nope.json", "--validate"]) == 2


def test_cli_alliance_override(tmp_path):
    """--alliance blue 会把红队文件改到 C/D（只在内存里）。"""
    prog = cli._load(RED, "json", "blue")
    assert prog.alliance == "blue"
    assert set(prog.robots) == {"C", "D"}
