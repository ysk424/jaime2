"""JSONL flight recorder and session energy/efficiency summary for human examiner review."""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime
import json
from pathlib import Path
from typing import Any

from .control import AxisCommand
from .decisions import DecisionResult
from .telemetry import FlightSnapshot


@dataclass
class SessionStats:
    decisions: int = 0
    images_sent: int = 0
    total_input_tokens: int = 0
    total_output_tokens: int = 0
    total_estimated_usd: float = 0.0
    total_rtt_ms: float = 0.0
    total_interval_s: float = 0.0
    interrupts: int = 0
    api_errors: int = 0
    collisions: int = 0
    delegation_changes: int = 0

    def summary_text(self, elapsed_s: float) -> str:
        avg_rtt = self.total_rtt_ms / self.decisions if self.decisions else 0.0
        avg_int = self.total_interval_s / self.decisions if self.decisions else 0.0
        avg_hz = (self.decisions / elapsed_s) if elapsed_s > 0.1 else 0.0
        return (
            f"=== JAIME2 Session Summary ===\n"
            f"  elapsed_s       : {elapsed_s:.1f} s\n"
            f"  decisions       : {self.decisions} (avg {avg_hz:.2f} Hz, avg next={avg_int:.2f} s)\n"
            f"  images_sent     : {self.images_sent}\n"
            f"  input_tokens    : {self.total_input_tokens} (output={self.total_output_tokens})\n"
            f"  estimated_usd   : ${self.total_estimated_usd:.5f}\n"
            f"  avg_rtt_ms      : {avg_rtt:.1f} ms\n"
            f"  interrupts      : {self.interrupts}\n"
            f"  collisions      : {self.collisions}\n"
            f"  api_errors      : {self.api_errors}\n"
            f"  delegations     : {self.delegation_changes}"
        )


class FlightRecorder:
    """Appends one JSON line per event/decision to a local JSONL file (Git-ignored)."""

    def __init__(self, log_dir: Path, *, session_id: str | None = None) -> None:
        self.log_dir = Path(log_dir)
        self.log_dir.mkdir(parents=True, exist_ok=True)
        stamp = session_id or datetime.now().strftime("%Y%m%d_%H%M%S")
        self.session_id = stamp
        self.path = self.log_dir / f"jaime2_{stamp}.jsonl"
        self.stats = SessionStats()
        self._fp = self.path.open("a", encoding="utf-8")

    def close(self) -> None:
        if not self._fp.closed:
            self._fp.close()

    def _write(self, record: dict[str, Any]) -> None:
        record.setdefault("session_id", self.session_id)
        self._fp.write(json.dumps(record, ensure_ascii=False) + "\n")
        self._fp.flush()

    def record_event(self, event_type: str, t_s: float, **data: Any) -> None:
        if event_type == "collision":
            self.stats.collisions += 1
        elif event_type == "api_error":
            self.stats.api_errors += 1
        elif event_type == "authority":
            self.stats.delegation_changes += 1
        self._write({"type": event_type, "t_s": round(t_s, 3), **data})

    def record_decision(
        self,
        *,
        t_s: float,
        stage: int,
        mission: str,
        authority: str,
        snapshot: FlightSnapshot,
        decision: DecisionResult,
        sent_command: AxisCommand,
        actual_dt_s: float,
        interrupt_reason: str | None,
        nav: dict[str, Any] | None = None,
    ) -> None:
        self.stats.decisions += 1
        if decision.used_image:
            self.stats.images_sent += 1
        self.stats.total_input_tokens += decision.input_tokens
        self.stats.total_output_tokens += decision.output_tokens
        self.stats.total_estimated_usd += decision.estimated_usd
        self.stats.total_rtt_ms += decision.rtt_ms
        self.stats.total_interval_s += decision.next_check_in_s
        if interrupt_reason:
            self.stats.interrupts += 1

        self._write(
            {
                "type": "decision",
                "t_s": round(t_s, 3),
                "stage": stage,
                "mission": mission,
                "authority": authority,
                "actual_dt_s": round(actual_dt_s, 3),
                "next_check_in_s": decision.next_check_in_s,
                "interrupt_reason": interrupt_reason,
                "rtt_ms": decision.rtt_ms,
                "input_tokens": decision.input_tokens,
                "output_tokens": decision.output_tokens,
                "estimated_usd": round(decision.estimated_usd, 7),
                "used_image": decision.used_image,
                "image_framing": decision.image_framing,
                "terrain_ahead_prob": decision.terrain_ahead_prob,
                "terrain_action": decision.terrain_action,
                "takeoff_phase": decision.takeoff_phase,
                "flaps_cmd": decision.flaps_cmd,
                "landing_phase": decision.landing_phase,
                "brake_cmd": decision.brake_cmd,
                "nav": nav,
                "is_mock": decision.is_mock,
                "snapshot": snapshot.to_dict(),
                "target_command": decision.target_command.to_dict(),
                "sent_command": sent_command.to_dict(),
                "raw_answers": decision.raw_answers,
                "raw_usage": decision.raw_usage,
            }
        )
