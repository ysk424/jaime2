"""MSFS 2024 SimConnect I/O (universal physical SimVars + 3-axis events only) and offline MockSimIO."""

from __future__ import annotations

import math
import time
from typing import Protocol

from simconnect import SimConnect

from .control import AxisCommand, clamp
from .telemetry import UNIVERSAL_SIMVARS, FlightSnapshot


class SimIO(Protocol):
    def read_snapshot(self, t_s: float) -> FlightSnapshot | None: ...
    def send_axes(self, cmd: AxisCommand, *, include_rudder: bool = False) -> None: ...
    def set_flaps(self, action: str, *, current_index: int = 0) -> dict[str, object]: ...
    def apply_brakes(self, level: str) -> None: ...
    def close(self) -> None: ...


_FLAP_EVENTS: dict[str, str] = {
    "up": "FLAPS_UP",
    "step_up": "FLAPS_DECR",
    "step_down": "FLAPS_INCR",
}


class SimConnectIO:
    """Connects to MSFS 2024 via vendored simconnect-py313; sends ONLY Throttle / Aileron / Elevator."""

    def __init__(self, *, dll_path: str | None = None, name: str = "JAIME2_StudentPilot") -> None:
        self._sc = SimConnect(name=name, dll_path=dll_path, verbose=False)
        self._flap_input_event_hash: int | None = None
        self._flap_input_event_checked = False

    def _get_flap_input_event_hash(self) -> int | None:
        if self._flap_input_event_hash is not None:
            return self._flap_input_event_hash
        try:
            events = self._sc.enumerate_input_events(timeout_seconds=1.5)
            h = events.get("HANDLING_FLAPS")
            if h is not None:
                self._flap_input_event_hash = int(h)
        except Exception:
            return None
        return self._flap_input_event_hash

    def read_snapshot(self, t_s: float) -> FlightSnapshot | None:
        raw = self._sc.get_simdata(UNIVERSAL_SIMVARS, timeout_seconds=0.8)
        if not raw:
            return None
        return FlightSnapshot.from_simdata(dict(raw), t_s=t_s)

    def send_axes(self, cmd: AxisCommand, *, include_rudder: bool = False) -> None:
        events = cmd.to_simconnect_events(include_rudder=include_rudder)
        for event_name, value in events.items():
            self._sc.send_event(event_name, int(value))

    def set_flaps(self, action: str, *, current_index: int = 0) -> dict[str, object]:
        # Prefer MSFS 2024 Input Event 'HANDLING_FLAPS' when exposed by the aircraft.
        # Verified empirically on MSFS 2024 C172SP: value scale is 0..16384 (not 0..3):
        #   0 -> 0% (#0), 5461 -> 33% (#1), 10923 -> 67% (#2), 16384 -> 100% (#3).
        flap_hash = self._get_flap_input_event_hash()
        if flap_hash is not None:
            try:
                if action == "up":
                    val = 0.0
                elif action == "step_down":
                    target_idx = min(3, int(current_index) + 1)
                    val = float(round(16384.0 * target_idx / 3.0))
                elif action == "step_up":
                    target_idx = max(0, int(current_index) - 1)
                    val = float(round(16384.0 * target_idx / 3.0))
                else:
                    return {"via": "noop", "action": action}
                self._sc.set_input_event(flap_hash, val)
                return {"via": "HANDLING_FLAPS", "value": int(val)}
            except Exception as exc:
                return {"via": "HANDLING_FLAPS_ERR", "error": str(exc)}

        if action == "up":
            try:
                self._sc.set_simdatum("FLAPS HANDLE INDEX", 0, "number")
            except Exception:
                pass
            self._sc.send_event("FLAPS_UP", 0)
            self._sc.send_event("FLAPS_SET", 0)
            return {"via": "FLAPS_UP+SET", "value": 0}
        if action == "step_up":
            self._sc.send_event("FLAPS_DECR", 0)
            return {"via": "FLAPS_DECR"}
        if action == "step_down":
            self._sc.send_event("FLAPS_INCR", 0)
            return {"via": "FLAPS_INCR"}
        event_name = _FLAP_EVENTS.get(action)
        if event_name is not None:
            self._sc.send_event(event_name, 0)
            return {"via": event_name}
        return {"via": "noop", "action": action}

    def apply_brakes(self, level: str) -> None:
        """Apply wheel brakes on ground only using standard MSFS BRAKES event pulses."""
        if level == "light":
            self._sc.send_event("BRAKES", 0)
        elif level == "firm":
            self._sc.send_event("BRAKES", 0)
            self._sc.send_event("BRAKES", 0)

    def close(self) -> None:
        self._sc.Close()


class MockSimIO:
    """Simple offline Skyhawk-like flight physics mock for testing without MSFS 2024."""

    def __init__(
        self,
        *,
        aircraft: str = "Cessna Skyhawk 172SP (MOCK)",
        start_alt_ft: float = 4200.0,
        start_agl_ft: float = 1600.0,
        start_ias_kt: float = 98.0,
        wind_dir_deg: float = 270.0,
        wind_kt: float = 6.0,
        start_lat_deg: float = 24.32,
        start_lon_deg: float = 55.55,
    ) -> None:
        self.aircraft = aircraft
        self.lat_deg = float(start_lat_deg)
        self.lon_deg = float(start_lon_deg)
        self.alt_msl_ft = float(start_alt_ft)
        self.agl_ft = float(start_agl_ft)
        self.ias_kt = float(start_ias_kt)
        self.vs_fpm = 0.0
        self.pitch_deg = 0.0
        self.bank_deg = 0.0
        self.hdg_deg = 90.0
        self.pitch_rate = 0.0
        self.roll_rate = 0.0
        self.yaw_rate = 0.0
        self.throttle = 0.65
        self.roll_in = 0.0
        self.pitch_in = 0.0
        self.rudder_in = 0.0
        self.wind_dir_deg = float(wind_dir_deg)
        self.wind_kt = float(wind_kt)
        self.on_ground = False
        self._last_t: float | None = None
        self.sent_count = 0
        self.last_sent: AxisCommand | None = None
        self.flaps_index = 0
        self.flap_events: list[str] = []
        self.brake_events: list[str] = []

    def _advance(self, t_s: float) -> None:
        if self._last_t is None:
            self._last_t = t_s
            return
        dt = clamp(t_s - self._last_t, 0.0, 0.5)
        self._last_t = t_s
        if dt <= 0.0 or self.on_ground:
            return

        # Mild airframe response + subtle turbulence wave
        gust_roll = 0.8 * math.sin(t_s * 0.7)
        gust_pitch = 0.3 * math.cos(t_s * 0.5)
        target_roll_rate = self.roll_in * 42.0 - self.bank_deg * 0.35 + gust_roll
        target_pitch_rate = self.pitch_in * 24.0 - self.pitch_deg * 0.65 + gust_pitch

        self.roll_rate += (target_roll_rate - self.roll_rate) * min(1.0, dt * 4.0)
        self.pitch_rate += (target_pitch_rate - self.pitch_rate) * min(1.0, dt * 3.5)
        self.bank_deg = clamp(self.bank_deg + self.roll_rate * dt, -85.0, 85.0)
        self.pitch_deg = clamp(self.pitch_deg + self.pitch_rate * dt, -45.0, 45.0)

        self.yaw_rate = 1091.0 * math.tan(math.radians(self.bank_deg)) / max(40.0, self.ias_kt)
        self.hdg_deg = (self.hdg_deg + self.yaw_rate * dt) % 360.0

        target_ias = 58.0 + self.throttle * 72.0 - self.pitch_deg * 2.1
        self.ias_kt = max(35.0, self.ias_kt + (target_ias - self.ias_kt) * min(1.0, dt * 0.45))

        target_vs = (self.pitch_deg * 170.0) + ((self.throttle - 0.65) * 900.0)
        self.vs_fpm += (target_vs - self.vs_fpm) * min(1.0, dt * 1.1)

        d_alt = (self.vs_fpm / 60.0) * dt
        self.alt_msl_ft += d_alt
        self.agl_ft += d_alt
        dist_nm = (self.ias_kt / 3600.0) * dt
        rad = math.radians(self.hdg_deg)
        self.lat_deg += (dist_nm * math.cos(rad)) / 60.0
        self.lon_deg += (dist_nm * math.sin(rad)) / (60.0 * max(0.2, math.cos(math.radians(self.lat_deg))))
        if self.agl_ft <= 0.0:
            self.agl_ft = 0.0
            self.on_ground = True

    def read_snapshot(self, t_s: float) -> FlightSnapshot:
        self._advance(t_s)
        g_force = 1.0 / max(0.3, math.cos(math.radians(self.bank_deg))) + (self.pitch_rate * 0.02)
        return FlightSnapshot(
            t_s=t_s,
            aircraft=self.aircraft,
            lat_deg=self.lat_deg,
            lon_deg=self.lon_deg,
            alt_msl_ft=self.alt_msl_ft,
            agl_ft=self.agl_ft,
            ias_kt=self.ias_kt,
            tas_kt=self.ias_kt * 1.06,
            gs_kt=max(20.0, self.ias_kt * 1.06 - self.wind_kt * 0.3),
            vs_fpm=self.vs_fpm,
            pitch_deg=self.pitch_deg,
            bank_deg=self.bank_deg,
            hdg_mag_deg=self.hdg_deg,
            hdg_true_deg=self.hdg_deg,
            pitch_rate_dps=self.pitch_rate,
            yaw_rate_dps=self.yaw_rate,
            roll_rate_dps=self.roll_rate,
            aoa_deg=clamp(4.0 + self.pitch_deg * 0.4, -8.0, 20.0),
            g_force=clamp(g_force, -1.0, 4.5),
            slip_ball=self.roll_in * 8.0,
            stall_warn=self.ias_kt < 50.0,
            overspeed_warn=self.ias_kt > 158.0,
            on_ground=self.on_ground,
            throttle_pct=self.throttle * 100.0,
            eng_rpm=700.0 + self.throttle * 1950.0,
            turb_n1_pct=0.0,
            elevator_pos=self.pitch_in,
            aileron_pos=self.roll_in,
            rudder_pos=self.rudder_in,
            flaps_index=self.flaps_index,
            flaps_pct=(self.flaps_index / 3.0) * 100.0,
            wind_dir_deg=self.wind_dir_deg,
            wind_kt=self.wind_kt,
        )

    def send_axes(self, cmd: AxisCommand, *, include_rudder: bool = False) -> None:
        c = cmd.clamped()
        self.throttle = c.throttle
        self.roll_in = c.roll
        self.pitch_in = c.pitch
        if include_rudder:
            self.rudder_in = c.rudder
        self.sent_count += 1
        self.last_sent = c
        if self._last_t is None:
            self._last_t = time.monotonic()

    def set_flaps(self, action: str, *, current_index: int = 0) -> dict[str, object]:
        _ = current_index
        if action == "up":
            self.flaps_index = 0
            self.flap_events.append("up")
            return {"via": "mock", "target_index": 0}
        elif action == "step_up":
            self.flaps_index = max(0, self.flaps_index - 1)
            self.flap_events.append("step_up")
            return {"via": "mock", "target_index": self.flaps_index}
        elif action == "step_down":
            self.flaps_index = min(3, self.flaps_index + 1)
            self.flap_events.append("step_down")
            return {"via": "mock", "target_index": self.flaps_index}
        return {"via": "mock_noop"}

    def apply_brakes(self, level: str) -> None:
        if level in ("light", "firm") and self.on_ground:
            self.brake_events.append(level)
            decel = 3.0 if level == "light" else 7.0
            self.ias_kt = max(0.0, self.ias_kt - decel)

    def close(self) -> None:
        return None
