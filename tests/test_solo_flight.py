from __future__ import annotations

import wave

from jaime2.app import Jaime2StudentPilot, parse_stage_arg
from jaime2.commentary import (
    SOLO_VOICE_SCRIPTS,
    SoloCommentaryDirector,
    SoloVoicePlayer,
)
from jaime2.config import RuntimeConfig
from jaime2.decisions import MockDecisionClient
from jaime2.nav import OMAL_RWY01_ELEV_FT, OMAL_RWY01_LAT_DEG, OMAL_RWY01_LON_DEG, OMAL_RWY01_TRUE_HDG_DEG, offset_latlon_nm
from jaime2.sim_io import MockSimIO


def test_parse_solo_stage_aliases() -> None:
    assert parse_stage_arg("solo") == 4
    assert parse_stage_arg("e") == 4


def test_all_solo_scripts_are_english_and_address_captain() -> None:
    assert len(SOLO_VOICE_SCRIPTS) >= 30
    for key, line in SOLO_VOICE_SCRIPTS.items():
        assert line.isascii() or all(ord(c) < 0x3000 for c in line), f"Non-English text in {key}: {line}"
        assert "captain" in line.lower(), f"Missing 'Captain' in {key}: {line}"


def test_solo_auto_transition_4_to_5_to_6_with_voice_cues(tmp_path) -> None:
    voices_dir = tmp_path / "voices"
    voices_dir.mkdir()
    # Create tiny valid dummy WAV files for expected transition cues.
    for key in ("nav_start", "landing_start", "takeoff_positive"):
        with wave.open(str(voices_dir / f"{key}.wav"), "wb") as wf:
            wf.setnchannels(1)
            wf.setsampwidth(2)
            wf.setframerate(8000)
            wf.writeframes(b"\x00\x00" * 16)

    played: list[str] = []
    player = SoloVoicePlayer(voices_dir, enabled=True, play_fn=lambda p: played.append(p.stem))
    now = [0.0]
    cfg = RuntimeConfig(
        stage=4,
        solo_mode=True,
        voice_enabled=True,
        voices_dir=voices_dir,
        start_delegated=True,
        log_dir=tmp_path / "logs",
        memory_dir=tmp_path / "mem",
        quiet=True,
    )
    sim = MockSimIO(start_alt_ft=740.0, start_agl_ft=0.0, start_ias_kt=0.0)
    pilot = Jaime2StudentPilot(
        cfg,
        sim_io=sim,
        decision_client=MockDecisionClient(),
        voice_player=player,
        clock_fn=lambda: now[0],
    )
    try:
        # Initial capture on ground at 740 ft
        pilot.step_once()
        assert pilot.config.stage == 4

        # Climb +650 ft -> auto-transitions to Stage 5 (OMAL nav)
        sim.on_ground = False
        sim.alt_msl_ft = 1400.0
        sim.agl_ft = 660.0
        sim.ias_kt = 80.0
        pilot._next_decision_t = 0.0
        now[0] = 5.0
        pilot.step_once()
        assert pilot.config.stage == 5

        # Position at OMAL RWY 01 final gate (4 NM out, aligned) -> auto-transitions to Stage 6 (landing)
        opp = (OMAL_RWY01_TRUE_HDG_DEG + 180.0) % 360.0
        lat_gate, lon_gate = offset_latlon_nm(OMAL_RWY01_LAT_DEG, OMAL_RWY01_LON_DEG, opp, 4.0)
        sim.lat_deg = lat_gate
        sim.lon_deg = lon_gate
        sim.hdg_deg = OMAL_RWY01_TRUE_HDG_DEG
        sim.alt_msl_ft = OMAL_RWY01_ELEV_FT + 1272.0
        pilot._next_decision_t = 0.0
        now[0] = 10.0
        pilot.step_once()
        assert pilot.config.stage == 6
    finally:
        player.stop()
        pilot.recorder.close()

    assert "nav_start" in player.played_keys
    assert "landing_start" in player.played_keys
    assert set(played).issubset({"nav_start", "landing_start", "takeoff_positive"})


def test_voice_director_silent_noop_when_wavs_missing(tmp_path) -> None:
    player = SoloVoicePlayer(tmp_path / "empty", enabled=True)
    director = SoloCommentaryDirector(player)
    director.on_ready()
    director.on_authority("jaime2", 0.0)
    director.on_touchdown(-90.0, 120.0)
    assert "touchdown_soft" in player.played_keys
    player.stop()
