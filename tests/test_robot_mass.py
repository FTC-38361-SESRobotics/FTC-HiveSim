"""公开规格质量预算：DECODE Assembled + 电池，拆分可复现。"""
import pytest

from biobuzz_sim.physics.robot_mass import (
    DECODE_STARTERBOT_WITH_HUB_KG,
    REV_SLIM_BATTERY_KG,
    STARTERBOT_READY_KG,
    named_mass_split,
)


def test_ready_matches_published_bom():
    assert DECODE_STARTERBOT_WITH_HUB_KG == pytest.approx(6.125)
    assert REV_SLIM_BATTERY_KG == pytest.approx(0.567)
    assert STARTERBOT_READY_KG == pytest.approx(6.692)


def test_named_split_sums_to_ready():
    ms = named_mass_split(n_rollers_per_wheel=12, n_wheels=4, n_intakes=2)
    parts = (
        ms.chassis_kg
        + 4 * ms.wheel_hub_kg
        + ms.n_rollers * ms.roller_kg
        + ms.n_intakes * ms.intake_kg
        + ms.flywheel_kg
    )
    assert parts == pytest.approx(ms.ready_kg, abs=1e-9)
    assert ms.com_z_m < 0.10
