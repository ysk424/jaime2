from __future__ import annotations

import pytest

from jaime2.app import Jaime2StudentPilot, map_keypress_to_command, parse_stage_arg, should_send_image
from jaime2.config import RuntimeConfig
from jaime2.decisions import MockDecisionClient, build_questions
from jaime2.nav import (
    OMAL_RWY01_ELEV_FT,
    OMAL_RWY01_LAT_DEG,
    OMAL_RWY01_LON_DEG,
    OMAL_RWY01_TRUE_HDG_DEG,
    compute_omal_rwy01_landing_guidance,
    offset_latlon_nm,
)
from jaime2.sim_io import MockSimIO


def test_parse_stage_landing_aliases_and_key_6() -> None:
    assert parse_stage_arg("landing") == 6
    assert parse_stage_arg("land") == 6
    assert parse_stage_arg("c") == 6
    assert parse_stage_arg("d") == 6
    assert parse_stage_arg("6") == 6
    assert map_keypress_to_command("6") == "stage 6"


def test_stage_cd_image_policy_caps_rate_below_400ft() -> None:
    # Adaptive Stage 6 stays instruments-only so RTT remains ~200 ms with zero timeout spikes.
    assert not should_send_image(
        stage=6, image_mode="adaptive", now_t_s=5.0, last_image_t_s=0.0,
        adaptive_interval_s=2.0, last_terrain_prob=None, interrupt_reason=None,
        on_ground=False, agl_ft=25.0,
    )
    assert not should_send_image(
        stage=6, image_mode="adaptive", now_t_s=5.0, last_image_t_s=0.0,
        adaptive_interval_s=2.0, last_terrain_prob=None, interrupt_reason=None,
        on_ground=False, agl_ft=120.0,
    )
    assert not should_send_image(
        stage=6, image_mode="adaptive", now_t_s=5.0, last_image_t_s=0.0,
        adaptive_interval_s=2.0, last_terrain_prob=None, interrupt_reason=None,
        on_ground=False, agl_ft=800.0,
    )
    assert should_send_image(
        stage=6, image_mode="always", now_t_s=5.0, last_image_t_s=0.0,
        adaptive_interval_s=2.0, last_terrain_prob=None, interrupt_reason=None,
        on_ground=False, agl_ft=800.0,
    )


def test_landing_guidance_phases_and_flare() -> None:
    opp = (OMAL_RWY01_TRUE_HDG_DEG + 180.0) % 360.0
    lat_4nm, lon_4nm = offset_latlon_nm(OMAL_RWY01_LAT_DEG, OMAL_RWY01_LON_DEG, opp, 4.0)
    g_far = compute_omal_rwy01_landing_guidance(
        lat_deg=lat_4nm, lon_deg=lon_4nm, hdg_true_deg=OMAL_RWY01_TRUE_HDG_DEG,
        alt_msl_ft=1800.0, on_ground=False, gs_kt=75.0,
    )
    assert g_far.phase == "final_approach"
    assert abs(g_far.cross_track_nm) < 0.05

    lat_short, lon_short = offset_latlon_nm(OMAL_RWY01_LAT_DEG, OMAL_RWY01_LON_DEG, opp, 0.2)
    g_flare = compute_omal_rwy01_landing_guidance(
        lat_deg=lat_short, lon_deg=lon_short, hdg_true_deg=OMAL_RWY01_TRUE_HDG_DEG,
        alt_msl_ft=OMAL_RWY01_ELEV_FT + 22.0, on_ground=False, gs_kt=62.0,
    )
    assert g_flare.phase == "flare"

    g_roll = compute_omal_rwy01_landing_guidance(
        lat_deg=OMAL_RWY01_LAT_DEG, lon_deg=OMAL_RWY01_LON_DEG, hdg_true_deg=OMAL_RWY01_TRUE_HDG_DEG,
        alt_msl_ft=OMAL_RWY01_ELEV_FT, on_ground=True, gs_kt=35.0,
    )
    assert g_roll.phase == "rollout"

    g_stop = compute_omal_rwy01_landing_guidance(
        lat_deg=OMAL_RWY01_LAT_DEG, lon_deg=OMAL_RWY01_LON_DEG, hdg_true_deg=OMAL_RWY01_TRUE_HDG_DEG,
        alt_msl_ft=OMAL_RWY01_ELEV_FT, on_ground=True, gs_kt=2.0,
    )
    assert g_stop.phase == "stopped"


def test_brakes_never_fire_airborne_and_fire_on_ground_rollout(tmp_path) -> None:
    qs = build_questions(6)
    assert "brake_cmd" in qs
    assert "flaps_cmd" in qs
    assert "landing_phase" in qs
    assert "rudder_cmd" in qs

    now = [0.0]
    cfg = RuntimeConfig(
        stage=6,
        mission="omal_rwy01_landing",
        log_dir=tmp_path / "logs",
        memory_dir=tmp_path / "mem",
        start_delegated=True,
        quiet=True,
    )
    sim = MockSimIO(
        start_lat_deg=OMAL_RWY01_LAT_DEG,
        start_lon_deg=OMAL_RWY01_LON_DEG,
        start_alt_ft=OMAL_RWY01_ELEV_FT + 200.0,
        start_agl_ft=200.0,
        start_ias_kt=72.0,
    )
    pilot = Jaime2StudentPilot(cfg, sim_io=sim, decision_client=MockDecisionClient(), clock_fn=lambda: now[0])

    # Airborne -> brakes MUST NOT fire, flaps deploy explicitly to flap_1 first.
    _, dec_air = pilot.step_once()
    assert dec_air is not None
    assert sim.brake_events == []
    assert sim.flap_events == ["flap_1"]
    assert sim.flaps_index == 1

    # Touchdown -> logs touchdown and applies brakes on ground rollout.
    sim.on_ground = True
    sim.agl_ft = 0.0
    sim.alt_msl_ft = OMAL_RWY01_ELEV_FT
    sim.ias_kt = 42.0
    pilot._next_decision_t = 0.0
    now[0] = 0.5
    _, dec_gnd = pilot.step_once()
    assert dec_gnd is not None
    assert dec_gnd.landing_phase == "rollout"
    assert sim.brake_events == ["firm"]
    assert pilot._touchdown_logged is True
    pilot.recorder.close()


def test_wheel_agl_minus_cg_and_skim_idle_flap_retract_hint(tmp_path) -> None:
    from jaime2.telemetry import FlightSnapshot

    # PLANE ALT ABOVE GROUND MINUS CG takes priority over CG AGL - 4.0 ft fallback.
    g_skim = compute_omal_rwy01_landing_guidance(
        lat_deg=OMAL_RWY01_LAT_DEG,
        lon_deg=OMAL_RWY01_LON_DEG,
        hdg_true_deg=OMAL_RWY01_TRUE_HDG_DEG,
        alt_msl_ft=OMAL_RWY01_ELEV_FT,
        on_ground=False,
        gs_kt=58.0,
        agl_ft=8.5,
        alt_agl_minus_cg_ft=1.2,
    )
    assert g_skim.wheel_agl_ft == pytest.approx(1.2)
    assert g_skim.phase == "flare"
    txt = g_skim.format_compact()
    assert "wheelAGL=1.2ft" in txt
    assert "SKIM_IDLE" in txt
    assert "OVER_RUNWAY_LAND_NOW" not in txt

    # Skimming over runway at idle for >= 4.5s with flaps down triggers RETRACT_FLAPS_TO_SETTLE!
    cfg = RuntimeConfig(stage=6, log_dir=tmp_path / "logs", memory_dir=tmp_path / "mem", quiet=True)
    pilot = Jaime2StudentPilot(cfg, sim_io=MockSimIO(), decision_client=MockDecisionClient())
    base = dict(
        lat_deg=OMAL_RWY01_LAT_DEG,
        lon_deg=OMAL_RWY01_LON_DEG,
        hdg_true_deg=OMAL_RWY01_TRUE_HDG_DEG,
        alt_msl_ft=OMAL_RWY01_ELEV_FT,
        agl_ft=5.2,
        alt_agl_minus_cg_ft=1.2,
        on_ground=False,
        gs_kt=55.0,
        throttle_pct=0.0,
        flaps_index=3,
    )
    ctx0, _, _, _ = pilot._build_stage_context(FlightSnapshot(t_s=10.0, **base))
    assert "IDLE_SKIM=0.0s" in ctx0
    assert "RETRACT_FLAPS_TO_SETTLE!" not in ctx0
    ctx1, _, _, _ = pilot._build_stage_context(FlightSnapshot(t_s=15.0, **base))
    assert "IDLE_SKIM=5.0s" in ctx1
    assert "RETRACT_FLAPS_TO_SETTLE!" in ctx1
    pilot.recorder.close()


def test_centerline_intercept_stays_forward_past_aim_point() -> None:
    # 0.50 NM past threshold and ~122 ft LEFT of centerline must give a small gentle RIGHT turn, NEVER +177 deg backwards!
    lat_down, lon_down = offset_latlon_nm(
        OMAL_RWY01_LAT_DEG, OMAL_RWY01_LON_DEG, OMAL_RWY01_TRUE_HDG_DEG, 0.50
    )
    left_brg = (OMAL_RWY01_TRUE_HDG_DEG - 90.0) % 360.0
    lat_left, lon_left = offset_latlon_nm(lat_down, lon_down, left_brg, 0.020)
    g = compute_omal_rwy01_landing_guidance(
        lat_deg=lat_left,
        lon_deg=lon_left,
        hdg_true_deg=OMAL_RWY01_TRUE_HDG_DEG,
        alt_msl_ft=OMAL_RWY01_ELEV_FT + 50.0,
        on_ground=False,
        gs_kt=59.0,
        alt_agl_minus_cg_ft=50.0,
    )
    assert g.cross_track_nm < -0.015
    assert 0.5 < g.intercept_turn_deg < 10.0
    assert "ft)" in g.format_compact()
