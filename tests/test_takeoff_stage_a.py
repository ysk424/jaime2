from __future__ import annotations

import pytest

from jaime2.app import (
    Jaime2StudentPilot,
    map_keypress_to_command,
    parse_stage_arg,
    should_send_image,
    signed_heading_error_deg,
)
from jaime2.config import RuntimeConfig
from jaime2.decisions import MockDecisionClient, build_questions
from jaime2.sim_io import MockSimIO
from jaime2.telemetry import FlightSnapshot


def test_parse_stage_arg_and_key_4() -> None:
    assert parse_stage_arg("takeoff") == 4
    assert parse_stage_arg("A") == 4
    assert parse_stage_arg("4") == 4
    assert parse_stage_arg("1") == 1
    assert map_keypress_to_command("4") == "stage 4"


def test_signed_heading_error_wraparound() -> None:
    assert signed_heading_error_deg(155.0, 150.0) == pytest.approx(5.0)
    assert signed_heading_error_deg(145.0, 150.0) == pytest.approx(-5.0)
    assert signed_heading_error_deg(2.0, 358.0) == pytest.approx(4.0)
    assert signed_heading_error_deg(358.0, 2.0) == pytest.approx(-4.0)


def test_stage_a_takeoff_image_policy() -> None:
    # Adaptive Stage 4 stays instruments-only so RTT remains ~200 ms on ground roll and rotation.
    assert not should_send_image(
        stage=4, image_mode="adaptive", now_t_s=0.3, last_image_t_s=0.0,
        adaptive_interval_s=2.0, last_terrain_prob=None, interrupt_reason=None,
        on_ground=True, agl_ft=0.0,
    )
    assert not should_send_image(
        stage=4, image_mode="adaptive", now_t_s=0.3, last_image_t_s=0.0,
        adaptive_interval_s=2.0, last_terrain_prob=None, interrupt_reason=None,
        on_ground=False, agl_ft=30.0,
    )
    assert not should_send_image(
        stage=4, image_mode="adaptive", now_t_s=0.5, last_image_t_s=0.0,
        adaptive_interval_s=2.0, last_terrain_prob=None, interrupt_reason=None,
        on_ground=False, agl_ft=120.0,
    )
    assert should_send_image(
        stage=4, image_mode="always", now_t_s=0.5, last_image_t_s=0.0,
        adaptive_interval_s=2.0, last_terrain_prob=None, interrupt_reason=None,
        on_ground=True, agl_ft=0.0,
    )


def test_stage_a_takeoff_questions_and_reference_capture(tmp_path) -> None:
    qs = build_questions(4)
    assert "takeoff_phase" in qs
    assert "flaps_cmd" in qs
    assert "rudder_cmd" in qs
    assert "terrain_ahead" not in qs

    cfg = RuntimeConfig(
        stage=4,
        mission="takeoff",
        log_dir=tmp_path / "logs",
        memory_dir=tmp_path / "mem",
        start_delegated=False,
        quiet=True,
    )
    sim = MockSimIO(start_alt_ft=860.0, start_agl_ft=0.0, start_ias_kt=0.0)
    sim.hdg_deg = 152.0
    sim.on_ground = True
    sim.throttle = 0.05

    now = [0.0]
    pilot = Jaime2StudentPilot(
        cfg,
        sim_io=sim,
        decision_client=MockDecisionClient(),
        clock_fn=lambda: now[0],
    )
    pilot.request_authority("jaime2", "moza_btn_25")
    _, dec = pilot.step_once()
    assert dec is not None
    assert dec.takeoff_phase == "ground_roll"
    assert pilot._takeoff_rwy_hdg == pytest.approx(152.0)
    assert pilot._takeoff_field_elev_ft == pytest.approx(860.0)
    assert dec.target_command.throttle > 0.05
    assert sim.flap_events == ["flap_1"]
    assert sim.flaps_index == 1

    # Simulate slight right drift on runway -> MockDecisionClient commands left rudder.
    now[0] = 0.5
    sim.hdg_deg = 156.0
    pilot._next_decision_t = 0.0
    _, dec_drift = pilot.step_once()
    assert dec_drift is not None
    assert dec_drift.target_command.rudder < 0.0

    # Climb safely (after flap debounce window) -> Decision 2 retracts flaps back to 0.
    now[0] = 3.0
    sim.on_ground = False
    sim.agl_ft = 280.0
    sim.ias_kt = 78.0
    pilot._next_decision_t = 0.0
    _, dec2 = pilot.step_once()
    assert dec2 is not None
    assert dec2.flaps_cmd == "up"
    assert sim.flaps_index == 0
    assert sim.flap_events == ["flap_1", "up"]
    pilot.recorder.close()
