"""Aircraft experience memory (PID-free, learns response magnitude & lag from actual flight outcomes)."""

from __future__ import annotations

from dataclasses import asdict, dataclass
import json
from pathlib import Path
from typing import Any

from .control import AxisCommand
from .telemetry import FlightSnapshot, normalize_aircraft_id


@dataclass(frozen=True)
class ExperienceSample:
    """One observed (state, 3-axis command) -> delayed physical response measurement."""

    horizon_s: float
    ias_kt: float
    throttle_cmd: float
    d_throttle_pct: float
    roll_cmd: float
    pitch_cmd: float
    d_bank_deg: float
    d_pitch_deg: float
    d_vs_fpm: float
    d_ias_kt: float


@dataclass
class _PendingObservation:
    start_t_s: float
    start_snap: FlightSnapshot
    command: AxisCommand
    d_throttle_pct: float
    remaining_horizons: list[float]


class ExperienceMemory:
    """Stores per-aircraft empirical input->response samples and builds lean context hints for Decision 2.

    Contains NO PID constants, NO hand-tuned per-aircraft gains, and NO control law.
    """

    DEFAULT_HORIZONS_S: tuple[float, ...] = (0.5, 1.5, 3.0)

    def __init__(
        self,
        aircraft_title: str,
        memory_dir: Path,
        *,
        max_samples: int = 800,
        horizons_s: tuple[float, ...] = DEFAULT_HORIZONS_S,
    ) -> None:
        self.aircraft_title = aircraft_title or "unknown"
        self.aircraft_id = normalize_aircraft_id(self.aircraft_title)
        self.memory_dir = Path(memory_dir)
        self.path = self.memory_dir / f"{self.aircraft_id}.json"
        self.max_samples = max(50, int(max_samples))
        self.horizons_s = tuple(sorted(float(h) for h in horizons_s))
        self.samples: list[ExperienceSample] = []
        self.pilot_notes: list[str] = []
        self._pending: list[_PendingObservation] = []

    def load(self) -> int:
        if not self.path.exists():
            return 0
        try:
            raw = json.loads(self.path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            return 0
        items = raw.get("samples", []) if isinstance(raw, dict) else []
        loaded: list[ExperienceSample] = []
        for item in items:
            if not isinstance(item, dict):
                continue
            try:
                loaded.append(ExperienceSample(**item))
            except TypeError:
                continue
        self.samples = loaded[-self.max_samples :]
        notes_raw = raw.get("pilot_notes", []) if isinstance(raw, dict) else []
        if isinstance(notes_raw, list):
            self.pilot_notes = [str(n).strip() for n in notes_raw if str(n).strip()]
        return len(self.samples)

    def save(self) -> None:
        self.memory_dir.mkdir(parents=True, exist_ok=True)
        payload: dict[str, Any] = {
            "aircraft": self.aircraft_title,
            "aircraft_id": self.aircraft_id,
            "sample_count": len(self.samples),
            "pilot_notes": self.pilot_notes,
            "samples": [asdict(s) for s in self.samples[-self.max_samples :]],
        }
        tmp = self.path.with_suffix(".tmp")
        tmp.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
        tmp.replace(self.path)

    def switch_aircraft(self, aircraft_title: str) -> None:
        new_id = normalize_aircraft_id(aircraft_title)
        if new_id == self.aircraft_id:
            return
        if self.samples or self.pilot_notes:
            self.save()
        self.aircraft_title = aircraft_title or "unknown"
        self.aircraft_id = new_id
        self.path = self.memory_dir / f"{self.aircraft_id}.json"
        self.samples = []
        self.pilot_notes = []
        self._pending = []
        self.load()

    def record_action(self, snapshot: FlightSnapshot, command: AxisCommand) -> None:
        d_thr = command.throttle * 100.0 - snapshot.throttle_pct
        self._pending.append(
            _PendingObservation(
                start_t_s=snapshot.t_s,
                start_snap=snapshot,
                command=command,
                d_throttle_pct=d_thr,
                remaining_horizons=list(self.horizons_s),
            )
        )
        if len(self._pending) > 120:
            self._pending = self._pending[-120:]

    def update(self, current: FlightSnapshot) -> list[ExperienceSample]:
        """Finalize any pending observations whose horizon elapsed by current.t_s."""
        new_samples: list[ExperienceSample] = []
        still_pending: list[_PendingObservation] = []

        for obs in self._pending:
            elapsed = current.t_s - obs.start_t_s
            if elapsed < 0.0:
                continue
            rem: list[float] = []
            for h in obs.remaining_horizons:
                if elapsed >= h:
                    # Only record when the observed horizon isn't wildly stale.
                    if elapsed <= h + 2.5:
                        sample = ExperienceSample(
                            horizon_s=round(h, 2),
                            ias_kt=round(obs.start_snap.ias_kt, 1),
                            throttle_cmd=round(obs.command.throttle, 3),
                            d_throttle_pct=round(obs.d_throttle_pct, 1),
                            roll_cmd=round(obs.command.roll, 3),
                            pitch_cmd=round(obs.command.pitch, 3),
                            d_bank_deg=round(current.bank_deg - obs.start_snap.bank_deg, 2),
                            d_pitch_deg=round(current.pitch_deg - obs.start_snap.pitch_deg, 2),
                            d_vs_fpm=round(current.vs_fpm - obs.start_snap.vs_fpm, 0),
                            d_ias_kt=round(current.ias_kt - obs.start_snap.ias_kt, 1),
                        )
                        self.samples.append(sample)
                        new_samples.append(sample)
                else:
                    rem.append(h)
            if rem:
                obs.remaining_horizons = rem
                still_pending.append(obs)

        self._pending = still_pending
        if len(self.samples) > self.max_samples:
            self.samples = self.samples[-self.max_samples :]
        return new_samples

    def summarize_for_prompt(self, snapshot: FlightSnapshot, *, ias_window_kt: float = 25.0) -> str:
        """Return a very short empirical summary plus any aircraft-specific instructor notes."""
        note_line = (
            "\nNOTE: " + " | ".join(self.pilot_notes[:3])
            if self.pilot_notes
            else ""
        )
        if not self.samples:
            return f"EXP: first flight (no prior response memory yet){note_line}"

        nearby = [s for s in self.samples if abs(s.ias_kt - snapshot.ias_kt) <= ias_window_kt]
        pool = nearby if len(nearby) >= 5 else self.samples

        roll_15 = [s for s in pool if s.horizon_s == 1.5 and abs(s.roll_cmd) >= 0.06]
        pitch_15 = [s for s in pool if s.horizon_s == 1.5 and abs(s.pitch_cmd) >= 0.05]
        thr_30 = [s for s in pool if s.horizon_s == 3.0 and abs(s.d_throttle_pct) >= 4.0]

        parts: list[str] = [f"EXP(n={len(pool)},IAS~{snapshot.ias_kt:.0f}):"]
        if roll_15:
            ratio = _median([s.d_bank_deg / s.roll_cmd for s in roll_15 if abs(s.roll_cmd) > 1e-3])
            parts.append(f"roll+0.1->dB{ratio * 0.1:+.1f}deg/1.5s")
        if pitch_15:
            ratio = _median([s.d_pitch_deg / s.pitch_cmd for s in pitch_15 if abs(s.pitch_cmd) > 1e-3])
            parts.append(f"pitch+0.1->dP{ratio * 0.1:+.1f}deg/1.5s")
        if thr_30:
            ratio = _median([s.d_vs_fpm / s.d_throttle_pct for s in thr_30 if abs(s.d_throttle_pct) > 1e-3])
            parts.append(f"thr+10%->dVS{ratio * 10.0:+.0f}fpm/3s")

        if len(parts) == 1:
            return f"EXP(n={len(pool)}): collecting response samples{note_line}"
        return " ".join(parts) + note_line


def _median(values: list[float]) -> float:
    if not values:
        return 0.0
    s = sorted(values)
    mid = len(s) // 2
    if len(s) % 2 == 1:
        return s[mid]
    return 0.5 * (s[mid - 1] + s[mid])
