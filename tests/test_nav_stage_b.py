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
    compute_omal_rwy01_guidance,
    offset_latlon_nm,
    runway_cross_track_nm,
)
from jaime2.sim_io import MockSimIO


def test_parse_stage_b_aliases_and_key_5() -> None:
    assert parse_stage_arg("gate") == 5
    assert parse_stage_arg("nav") == 5
    assert parse_stage_arg("b") == 5
    assert parse_stage_arg("approach_gate") == 5
    assert parse_stage_arg("5") == 5
    assert map_keypress_to_command("5") == "stage 5"


def test_stage_b_nav_uses_no_image_in_adaptive_mode() -> None:
    assert not should_send_image(
        stage=5, image_mode="adaptive", now_t_s=10.0, last_image_t_s=-10.0,
        adaptive_interval_s=2.0, last_terrain_prob=None, interrupt_reason=None,
    )
    qs = build_questions(5)
    assert set(qs.keys()) == {"roll_cmd", "pitch_cmd", "throttle_delta", "next_check_in"}


def test_omal_rwy01_geometry_and_gate_ready() -> None:
    opp = (OMAL_RWY01_TRUE_HDG_DEG + 180.0) % 360.0
    lat_4nm, lon_4nm = offset_latlon_nm(OMAL_RWY01_LAT_DEG, OMAL_RWY01_LON_DEG, opp, 4.0)
    along, cross = runway_cross_track_nm(
        lat_4nm, lon_4nm, OMAL_RWY01_LAT_DEG, OMAL_RWY01_LON_DEG, OMAL_RWY01_TRUE_HDG_DEG
    )
    assert along == pytest.approx(-4.0, abs=0.05)
    assert cross == pytest.approx(0.0, abs=0.05)

    nav_ready = compute_omal_rwy01_guidance(
        lat_deg=lat_4nm,
        lon_deg=lon_4nm,
        hdg_true_deg=OMAL_RWY01_TRUE_HDG_DEG,
        alt_msl_ft=OMAL_RWY01_ELEV_FT + 4.0 * 318.0,
    )
    assert nav_ready.phase == "gate_ready"
    assert nav_ready.gate_ready is True

    # Well off to the northwest (near OMAK) should be enroute_to_gate and request a turn.
    nav_far = compute_omal_rwy01_guidance(
        lat_deg=24.38,
        lon_deg=55.48,
        hdg_true_deg=155.0,
        alt_msl_ft=1500.0,
    )
    assert nav_far.phase == "enroute_to_gate"
    assert nav_far.gate_ready is False
    assert nav_far.dist_to_gate_nm > 8.0

    # Entering align_final at 5.8 NM out must NOT jump target altitude above gate_alt_ft (2141 ft).
    lat_58, lon_58 = offset_latlon_nm(OMAL_RWY01_LAT_DEG, OMAL_RWY01_LON_DEG, opp, 5.8)
    nav_align = compute_omal_rwy01_guidance(
        lat_deg=lat_58,
        lon_deg=lon_58,
        hdg_true_deg=OMAL_RWY01_TRUE_HDG_DEG,
        alt_msl_ft=2140.0,
    )
    assert nav_align.phase == "align_final"
    assert nav_align.target_alt_msl_ft == pytest.approx(OMAL_RWY01_ELEV_FT + 4.0 * 318.0, abs=1.0)


def test_stage_b_pilot_step_records_nav_without_rudder(tmp_path) -> None:
    cfg = RuntimeConfig(
        stage=5,
        mission="omal_rwy01",
        log_dir=tmp_path / "logs",
        memory_dir=tmp_path / "mem",
        start_delegated=True,
        quiet=True,
    )
    sim = MockSimIO(start_lat_deg=24.35, start_lon_deg=55.52, start_alt_ft=1500.0, start_agl_ft=700.0)
    sim.hdg_deg = 155.0
    pilot = Jaime2StudentPilot(cfg, sim_io=sim, decision_client=MockDecisionClient(), clock_fn=lambda: 0.0)
    _, dec = pilot.step_once()
    assert dec is not None
    assert dec.used_image is False
    assert sim.rudder_in == 0.0
    pilot.recorder.close()
