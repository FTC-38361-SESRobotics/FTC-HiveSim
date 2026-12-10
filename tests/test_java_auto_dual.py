"""Java AUTO 双车：端口分车、独立 (vx,wz)、配置交叉检查。"""
from __future__ import annotations

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools"))

from biobuzz_sim.javaauto.runner import (  # noqa: E402
    car_key_from_sim, cars_with_drive, drive_powers_for_car,
    launch_power_for_car, wheels_to_vx_wz,
)


def test_car_key_from_sim_variants():
    assert car_key_from_sim("m_A0") == "A"
    assert car_key_from_sim("m_B_launch0") == "B"
    assert car_key_from_sim("m_C_intake") == "C"
    assert car_key_from_sim("imu_D") == "D"
    assert car_key_from_sim("sensor_A_front") == "A"
    assert car_key_from_sim("") is None


def test_cars_with_drive_lists_both():
    sims = ["m_A0", "m_A1", "m_A_launch0", "m_B0", "m_B3", "m_B_launch0"]
    assert cars_with_drive(sims) == ["A", "B"]


def test_drive_powers_split_independent():
    sims = ["m_A0", "m_A1", "m_A2", "m_A3",
            "m_B0", "m_B1", "m_B2", "m_B3"]
    # A 全前进，B 原地左转（左正右负）
    powers = [1, 1, 1, 1,  -1, 1, -1, 1]
    a = drive_powers_for_car(sims, powers, "A")
    b = drive_powers_for_car(sims, powers, "B")
    vx_a, wz_a = wheels_to_vx_wz(a)
    vx_b, wz_b = wheels_to_vx_wz(b)
    assert vx_a > 0 and abs(wz_a) < 1e-9
    assert abs(vx_b) < 1e-9 and wz_b < 0


def test_launch_power_per_car():
    sims = ["m_A_launch0", "m_B_launch0"]
    assert launch_power_for_car(sims, [0.9, 0.1], "A") == pytest.approx(0.9)
    assert launch_power_for_car(sims, [0.9, 0.1], "B") == pytest.approx(0.1)
    assert launch_power_for_car(sims, [0.9, 0.1], "C") == 0.0


def test_intake_power_per_car():
    from biobuzz_sim.javaauto.runner import intake_power_for_car
    sims = ["m_A0", "m_A_intake", "m_B_intake"]
    assert intake_power_for_car(sims, [0.2, 0.8, 0.1], "A") == pytest.approx(0.8)
    assert intake_power_for_car(sims, [0.2, 0.8, 0.1], "B") == pytest.approx(0.1)
    assert intake_power_for_car(sims, [0.2, 0.8, 0.1], "C") == 0.0


def test_ab_config_and_java_cross_check():
    from robot_config import load_and_check
    cfg = load_and_check(
        ROOT / "examples" / "java" / "robot_config_starterbot_AB.yaml",
        ROOT / "examples" / "java" / "DualStarterbotAuto.java")
    motors = cfg["motors"]
    assert "left_front_drive_A" in motors and "left_front_drive_B" in motors
    sims = {v["sim"] for v in motors.values()}
    assert "m_A0" in sims and "m_B0" in sims


def test_gui_default_example_is_dual():
    from biobuzz_sim.gui import control_center as cc
    java, cfg = cc.java_example_paths(ROOT)
    assert java is not None and java.name == "DualStarterbotAuto.java"
    assert cfg is not None and cfg.name == "robot_config_starterbot_AB.yaml"


@pytest.mark.slow
def test_dual_shoot_scores_tip():
    """端到端：DualStarterbotAuto 应打出 LEAVE + TIP（≈26）。墙钟约 1–2 分钟。"""
    from run_java_auto import main
    code = main([
        str(ROOT / "examples" / "java" / "DualStarterbotAuto.java"),
        "--config",
        str(ROOT / "examples" / "java" / "robot_config_starterbot_AB.yaml"),
        "--seed", "0",
        "--json", str(ROOT / "logs" / "_dual_shoot_test.json"),
    ])
    assert code == 0
    import json
    data = json.loads((ROOT / "logs" / "_dual_shoot_test.json").read_text(
        encoding="utf-8"))
    auto = data["auto"]
    assert auto["breakdown"]["tips"] >= 1
    assert auto["auto_points"] >= 26
