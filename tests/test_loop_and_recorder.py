from __future__ import annotations

import json
from pathlib import Path

from jaime2.app import Jaime2StudentPilot, detect_collision, should_send_image
from jaime2.config import RuntimeConfig
from jaime2.decisions import MockDecisionClient
from jaime2.sim_io import MockSimIO
from jaime2.telemetry import FlightSnapshot, HistoryBuffer


def test_should_send_image_energy_policy() -> None:
    assert not should_send_image(
        stage=1, image_mode="adaptive", now_t_s=10.0, last_image_t_s=-10.0,
        adaptive_interval_s=2.0, last_terrain_prob=None, interrupt_reason=None,
    )
    assert not should_send_image(
        stage=3, image_mode="adaptive", now_t_s=1.0, last_image_t_s=0.0,
        adaptive_interval_s=2.0, last_terrain_prob=0.1, interrupt_reason=None,
    )
    assert should_send_image(
        stage=3, image_mode="adaptive", now_t_s=2.5, last_image_t_s=0.0,
        adaptive_interval_s=2.0, last_terrain_prob=0.1, interrupt_reason=None,
    )
    assert should_send_image(
        stage=3, image_mode="adaptive", now_t_s=0.5, last_image_t_s=0.0,
        adaptive_interval_s=2.0, last_terrain_prob=0.65, interrupt_reason=None,
    )
    assert should_send_image(
        stage=3, image_mode="adaptive", now_t_s=0.5, last_image_t_s=0.0,
        adaptive_interval_s=2.0, last_terrain_prob=0.1, interrupt_reason="bank_jump(10deg)",
    )


def test_detect_collision_passive_only() -> None:
    assert not detect_collision(False, FlightSnapshot(t_s=1.0, on_ground=True, vs_fpm=-1200))
    assert detect_collision(True, FlightSnapshot(t_s=1.0, on_ground=True, vs_fpm=-800))
    assert not detect_collision(True, FlightSnapshot(t_s=1.0, on_ground=True, vs_fpm=-150, bank_deg=2.0, g_force=1.1))


def test_history_buffer_compact_table() -> None:
    buf = HistoryBuffer(max_age_s=6.0)
    for t in (0.0, 1.0, 2.0, 3.0, 4.0):
        buf.push(FlightSnapshot(t_s=t, ias_kt=95 + t), None)
    txt = buf.format_recent_table(4.5)
    assert "MANUAL" in txt
    assert len(txt.splitlines()) >= 3


def test_captain_holds_control_until_delegated_and_records_jsonl(tmp_path: Path) -> None:
    now = [0.0]

    def fake_clock() -> float:
        return now[0]

    cfg = RuntimeConfig(
        stage=1,
        mission="straight",
        log_dir=tmp_path / "logs",
        memory_dir=tmp_path / "mem",
        start_delegated=False,
        quiet=True,
    )
    sim = MockSimIO()
    pilot = Jaime2StudentPilot(
        cfg,
        sim_io=sim,
        decision_client=MockDecisionClient(),
        clock_fn=fake_clock,
    )

    # While Captain holds authority, zero axis commands are ever sent.
    pilot.step_once()
    now[0] = 0.5
    pilot.step_once()
    assert sim.sent_count == 0

    # Delegate via MOZA Btn 25.
    pilot.request_authority("jaime2", "moza_btn_25")
    now[0] = 1.0
    _, dec = pilot.step_once()
    assert dec is not None
    assert sim.sent_count == 1

    # Return control via MOZA Btn 26 -> sending stops immediately.
    pilot.request_authority("captain", "moza_btn_26")
    now[0] = 1.5
    pilot.step_once()
    assert sim.sent_count == 1

    pilot.recorder.close()
    lines = [json.loads(ln) for ln in pilot.recorder.path.read_text(encoding="utf-8").splitlines()]
    assert any(r["type"] == "decision" for r in lines)
    assert any(r["type"] == "authority" and r["mode"] == "jaime2" for r in lines)
    assert any(r["type"] == "authority" and r["mode"] == "captain" for r in lines)


def test_reclaim_during_inflight_decision_blocks_axis_send(tmp_path: Path) -> None:
    now = [0.0]
    cfg = RuntimeConfig(
        log_dir=tmp_path / "logs",
        memory_dir=tmp_path / "mem",
        start_delegated=True,
        quiet=True,
    )
    sim = MockSimIO()
    inner = MockDecisionClient()

    class ReclaimingClient:
        def __init__(self, pilot_ref: list[Jaime2StudentPilot]) -> None:
            self._ref = pilot_ref

        def decide(self, **kwargs):
            res = inner.decide(**kwargs)
            # Simulate Captain flipping MOZA 26 while waiting for network RTT.
            with self._ref[0]._authority_lock:
                self._ref[0]._authority = "captain"
            return res

    ref: list[Jaime2StudentPilot] = []
    pilot = Jaime2StudentPilot(
        cfg,
        sim_io=sim,
        decision_client=ReclaimingClient(ref),
        clock_fn=lambda: now[0],
    )
    ref.append(pilot)
    pilot.step_once()
    assert sim.sent_count == 0
    pilot.recorder.close()


def test_start_delegated_inherits_current_throttle_bumplessly(tmp_path: Path) -> None:
    cfg = RuntimeConfig(
        log_dir=tmp_path / "logs",
        memory_dir=tmp_path / "mem",
        start_delegated=True,
        quiet=True,
    )
    sim = MockSimIO()
    sim.throttle = 0.72
    pilot = Jaime2StudentPilot(
        cfg,
        sim_io=sim,
        decision_client=MockDecisionClient(),
        clock_fn=lambda: 0.0,
    )
    _, dec = pilot.step_once()
    assert dec is not None
    assert sim.last_sent is not None
    # Should stay near 0.72 rather than jumping toward default 0.50.
    assert abs(sim.last_sent.throttle - 0.72) < 0.05
    pilot.recorder.close()
