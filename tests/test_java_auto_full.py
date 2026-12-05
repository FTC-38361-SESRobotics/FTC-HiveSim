"""Java AUTO → TELEOP(AI) 整场接力（J3）。"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT))

from biobuzz_sim.match import rules  # noqa: E402


def test_java_match_rejects_bad_mode():
    from biobuzz_sim.javaauto.runner import JavaMatch
    jm = JavaMatch({"motors": {}}, 0, "X", ROOT / "logs", ROOT)
    with pytest.raises(ValueError, match="mode"):
        jm.run(mode="nope")


def test_cli_mode_flags_in_help():
    from run_java_auto import main
    # argparse 会在 -h 时 SystemExit(0)
    with pytest.raises(SystemExit) as ei:
        main(["-h"])
    assert ei.value.code == 0


@pytest.mark.slow
def test_full_mode_auto_matches_auto_only_and_finishes():
    """同一 seed：full 的 AUTO 分 = auto-only；整场走到 TOTAL_S。"""
    from run_java_auto import main

    java = str(ROOT / "examples" / "java" / "DualShoot.java")
    cfg = str(ROOT / "examples" / "java" / "robot_config_AB.yaml")
    out_a = ROOT / "logs" / "_j3_auto_only.json"
    out_f = ROOT / "logs" / "_j3_full.json"

    assert main([java, "--config", cfg, "--seed", "0",
                 "--mode", "auto-only", "--json", str(out_a)]) == 0
    assert main([java, "--config", cfg, "--seed", "0",
                 "--mode", "full", "--json", str(out_f)]) == 0

    a = json.loads(out_a.read_text(encoding="utf-8"))
    f = json.loads(out_f.read_text(encoding="utf-8"))

    assert a["mode"] == "auto_only"
    assert f["mode"] == "full"
    assert f["auto"]["auto_points"] == a["auto"]["auto_points"]
    assert f["auto"]["breakdown"]["tips"] == a["auto"]["breakdown"]["tips"]
    assert f["auto"]["breakdown"]["leave"] == a["auto"]["breakdown"]["leave"]
    assert a["auto"]["auto_points"] >= 26

    match = f["match"]
    assert match is not None
    assert match["mode"] == "full"
    assert match["time"] == pytest.approx(rules.TOTAL_S, abs=0.15)
    assert match["phase"] == "FINISHED"
    assert "teleop_points" in match["red"]
