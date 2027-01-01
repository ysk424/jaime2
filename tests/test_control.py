from __future__ import annotations

import pytest

from jaime2.control import (
    AXIS_MAX_INT,
    AxisCommand,
    AxisSlewLimiter,
    probability_weighted_value,
)


def test_simconnect_axis_conversion_and_signs() -> None:
    neutral = AxisCommand(throttle=0.5, roll=0.0, pitch=0.0).to_simconnect_events(include_rudder=False)
    assert neutral == {
        "AXIS_THROTTLE_SET": 0,
        "AXIS_AILERONS_SET": 0,
        "AXIS_ELEVATOR_SET": 0,
    }

    full_pull_right = AxisCommand(throttle=1.0, roll=1.0, pitch=1.0, rudder=1.0).to_simconnect_events(include_rudder=True)
    assert full_pull_right["AXIS_THROTTLE_SET"] == AXIS_MAX_INT
    # Verified empirically in MSFS 2024 KLXV Stage 1 / OMAK Stage A:
    #   All three axis events are negative for positive roll/pitch/rudder commands.
    assert full_pull_right["AXIS_AILERONS_SET"] == -AXIS_MAX_INT
    assert full_pull_right["AXIS_ELEVATOR_SET"] == -AXIS_MAX_INT
    assert full_pull_right["AXIS_RUDDER_SET"] == -AXIS_MAX_INT

    idle_push_left = AxisCommand(throttle=0.0, roll=-1.0, pitch=-1.0, rudder=-1.0).to_simconnect_events(include_rudder=True)
    assert idle_push_left["AXIS_THROTTLE_SET"] == -AXIS_MAX_INT
    assert idle_push_left["AXIS_AILERONS_SET"] == AXIS_MAX_INT
    assert idle_push_left["AXIS_ELEVATOR_SET"] == AXIS_MAX_INT
    assert idle_push_left["AXIS_RUDDER_SET"] == AXIS_MAX_INT


def test_probability_weighted_value() -> None:
    opts = {"left": -0.2, "center": 0.0, "right": 0.2}
    val = probability_weighted_value({"left": 0.25, "center": 0.5, "right": 0.25}, opts)
    assert val == pytest.approx(0.0)

    biased = probability_weighted_value({"center": 0.4, "right": 0.6}, opts)
    assert biased == pytest.approx(0.12)

    assert probability_weighted_value({}, opts, fallback=0.5) == pytest.approx(0.5)


def test_slew_limiter_bumpless_and_rate_limit() -> None:
    lim = AxisSlewLimiter(throttle_rate_per_s=0.4, roll_rate_per_s=1.0, pitch_rate_per_s=0.5)
    lim.reset(AxisCommand(throttle=0.72, roll=0.0, pitch=0.0))
    assert lim.current.throttle == pytest.approx(0.72)

    stepped = lim.step_toward(AxisCommand(throttle=0.22, roll=0.8, pitch=-0.6), dt_s=0.5)
    assert stepped.throttle == pytest.approx(0.52)
    assert stepped.roll == pytest.approx(0.50)
    assert stepped.pitch == pytest.approx(-0.25)
