from __future__ import annotations

from pathlib import Path

from jaime2.control import AxisCommand
from jaime2.experience import ExperienceMemory
from jaime2.telemetry import FlightSnapshot


def test_experience_memory_records_delayed_response_and_persists(tmp_path: Path) -> None:
    mem = ExperienceMemory("Cessna Skyhawk 172SP", tmp_path)
    s0 = FlightSnapshot(t_s=0.0, aircraft="Cessna Skyhawk 172SP", ias_kt=95, throttle_pct=60, bank_deg=0, pitch_deg=0, vs_fpm=0)
    mem.record_action(s0, AxisCommand(throttle=0.72, roll=0.20, pitch=0.10))

    assert mem.update(FlightSnapshot(t_s=0.6, ias_kt=96, throttle_pct=65, bank_deg=3.0, pitch_deg=1.5, vs_fpm=80))
    assert mem.update(FlightSnapshot(t_s=1.6, ias_kt=98, throttle_pct=70, bank_deg=8.0, pitch_deg=4.0, vs_fpm=200))
    assert mem.update(FlightSnapshot(t_s=3.1, ias_kt=101, throttle_pct=72, bank_deg=14.0, pitch_deg=5.0, vs_fpm=320))
    assert len(mem.samples) == 3

    summary = mem.summarize_for_prompt(s0)
    assert "roll+0.1->dB" in summary
    assert "pitch+0.1->dP" in summary
    assert "thr+10%->dVS" in summary

    mem.pilot_notes = ["Keep >=2400 RPM in level flight for stability."]
    mem.save()
    reloaded = ExperienceMemory("Cessna Skyhawk 172SP", tmp_path)
    assert reloaded.load() == 3
    assert "2400 RPM" in reloaded.summarize_for_prompt(s0)

    reloaded.switch_aircraft("P-51D Mustang")
    assert reloaded.aircraft_id == "p_51d_mustang"
    assert len(reloaded.samples) == 0
    assert reloaded.pilot_notes == []
    assert "2400 RPM" not in reloaded.summarize_for_prompt(s0)
