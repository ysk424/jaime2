"""3-axis flight control representation, probability weighting, and human-like hand-rate smoothing.

Rules:
- Strictly 3 axes only: throttle [0..1], roll [-1..1], pitch [-1..1].
- NO PID gains, NO terrain avoidance overrides, NO autopilot corrections.
- AxisSlewLimiter only models physical wrist/arm movement speed so controls do not teleport in 1 frame.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Mapping

AXIS_MAX_INT = 16383


def clamp(value: float, lo: float, hi: float) -> float:
    return lo if value < lo else hi if value > hi else value


@dataclass(frozen=True)
class AxisCommand:
    """Normalized flight control command: throttle [0..1], roll/pitch/rudder [-1..+1].

    - roll:   -1=left, +1=right
    - pitch:  -1=nose down (push), +1=nose up (pull)
    - rudder: -1=left yaw, +1=right yaw
    """

    throttle: float = 0.5
    roll: float = 0.0
    pitch: float = 0.0
    rudder: float = 0.0

    def clamped(self) -> AxisCommand:
        return AxisCommand(
            throttle=clamp(float(self.throttle), 0.0, 1.0),
            roll=clamp(float(self.roll), -1.0, 1.0),
            pitch=clamp(float(self.pitch), -1.0, 1.0),
            rudder=clamp(float(self.rudder), -1.0, 1.0),
        )

    def apply_delta(
        self,
        d_throttle: float,
        d_roll: float,
        d_pitch: float,
        d_rudder: float = 0.0,
    ) -> AxisCommand:
        return AxisCommand(
            throttle=self.throttle + d_throttle,
            roll=self.roll + d_roll,
            pitch=self.pitch + d_pitch,
            rudder=self.rudder + d_rudder,
        ).clamped()

    def to_simconnect_events(self, *, include_rudder: bool = True) -> dict[str, int]:
        """Convert normalized command to MSFS SimConnect axis event values (-16383..+16383)."""
        c = self.clamped()
        throttle_axis = int(round((c.throttle * 2.0 - 1.0) * AXIS_MAX_INT))
        # Verified empirically in MSFS 2024 Stage 1 (KLXV):
        #   AXIS_AILERONS_SET negative = right roll (positive roll cmd).
        #   AXIS_ELEVATOR_SET negative = pull back / nose up (positive pitch cmd).
        aileron_axis = int(round(-c.roll * AXIS_MAX_INT))
        elevator_axis = int(round(-c.pitch * AXIS_MAX_INT))
        events = {
            "AXIS_THROTTLE_SET": throttle_axis,
            "AXIS_AILERONS_SET": aileron_axis,
            "AXIS_ELEVATOR_SET": elevator_axis,
        }
        if include_rudder:
            # Verified empirically in MSFS 2024 Stage A (OMAK):
            #   AXIS_RUDDER_SET negative = right rudder (positive rudder cmd).
            #   All three primary surface axis events share inverted sign in this SimConnect setup.
            events["AXIS_RUDDER_SET"] = int(round(-c.rudder * AXIS_MAX_INT))
        return events

    def to_dict(self) -> dict[str, float]:
        c = self.clamped()
        return {
            "throttle": round(c.throttle, 4),
            "roll": round(c.roll, 4),
            "pitch": round(c.pitch, 4),
            "rudder": round(c.rudder, 4),
        }

    def format_short(self, *, show_rudder: bool = False) -> str:
        c = self.clamped()
        base = f"T:{c.throttle:.2f} R:{c.roll:+.2f} P:{c.pitch:+.2f}"
        return f"{base} Y:{c.rudder:+.2f}" if show_rudder or abs(c.rudder) > 1e-4 else base


def probability_weighted_value(
    probabilities: Mapping[str, float],
    option_values: Mapping[str, float],
    fallback: float = 0.0,
) -> float:
    """Compute calibrated expectation from a Decision 2 choice probability map."""
    total_p = 0.0
    weighted = 0.0
    for key, val in option_values.items():
        p = probabilities.get(key)
        if p is None:
            continue
        pf = max(0.0, float(p))
        total_p += pf
        weighted += pf * float(val)
    if total_p <= 1e-9:
        return fallback
    return weighted / total_p


class AxisSlewLimiter:
    """Smooths physical lever/stick movement speed between decisions (NOT a feedback/PID controller)."""

    def __init__(
        self,
        *,
        throttle_rate_per_s: float = 0.35,
        roll_rate_per_s: float = 0.80,
        pitch_rate_per_s: float = 0.65,
        rudder_rate_per_s: float = 0.90,
    ) -> None:
        self.throttle_rate_per_s = max(0.05, float(throttle_rate_per_s))
        self.roll_rate_per_s = max(0.05, float(roll_rate_per_s))
        self.pitch_rate_per_s = max(0.05, float(pitch_rate_per_s))
        self.rudder_rate_per_s = max(0.05, float(rudder_rate_per_s))
        self._current = AxisCommand()

    @property
    def current(self) -> AxisCommand:
        return self._current

    def reset(self, cmd: AxisCommand) -> AxisCommand:
        """Bumplessly adopt the aircraft's current control state when the Captain delegates control."""
        self._current = cmd.clamped()
        return self._current

    def step_toward(self, target: AxisCommand, dt_s: float) -> AxisCommand:
        """Advance current output toward target respecting max physical hand speed over dt_s."""
        dt = max(0.0, float(dt_s))
        tgt = target.clamped()
        if dt <= 0.0:
            return self._current
        self._current = AxisCommand(
            throttle=_slew(self._current.throttle, tgt.throttle, self.throttle_rate_per_s * dt),
            roll=_slew(self._current.roll, tgt.roll, self.roll_rate_per_s * dt),
            pitch=_slew(self._current.pitch, tgt.pitch, self.pitch_rate_per_s * dt),
            rudder=_slew(self._current.rudder, tgt.rudder, self.rudder_rate_per_s * dt),
        ).clamped()
        return self._current


def _slew(cur: float, tgt: float, max_step: float) -> float:
    diff = tgt - cur
    if abs(diff) <= max_step:
        return tgt
    return cur + max_step if diff > 0.0 else cur - max_step
