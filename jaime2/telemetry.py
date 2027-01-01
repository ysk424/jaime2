"""Universal G3000-independent flight state, short-term history buffer, and vestibular interrupt detector."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Any

from .control import AxisCommand

# Strictly physical SimVars shared across Skyhawk, P-51 Mustang, Citation, etc.
# Zero G1000 / G3000 / AP / FMS / terrain radar dependencies.
UNIVERSAL_SIMVARS: list[dict[str, str]] = [
    {"name": "TITLE"},
    {"name": "PLANE LATITUDE", "units": "degrees"},
    {"name": "PLANE LONGITUDE", "units": "degrees"},
    {"name": "PLANE ALTITUDE", "units": "feet"},
    {"name": "PLANE ALT ABOVE GROUND", "units": "feet"},
    {"name": "PLANE ALT ABOVE GROUND MINUS CG", "units": "feet"},
    {"name": "AIRSPEED INDICATED", "units": "knots"},
    {"name": "AIRSPEED TRUE", "units": "knots"},
    {"name": "GROUND VELOCITY", "units": "knots"},
    {"name": "VERTICAL SPEED", "units": "feet per minute"},
    {"name": "PLANE PITCH DEGREES", "units": "degrees"},
    {"name": "PLANE BANK DEGREES", "units": "degrees"},
    {"name": "PLANE HEADING DEGREES MAGNETIC", "units": "degrees"},
    {"name": "PLANE HEADING DEGREES TRUE", "units": "degrees"},
    {"name": "ROTATION VELOCITY BODY X", "units": "degrees per second"},
    {"name": "ROTATION VELOCITY BODY Y", "units": "degrees per second"},
    {"name": "ROTATION VELOCITY BODY Z", "units": "degrees per second"},
    {"name": "INCIDENCE ALPHA", "units": "degrees"},
    {"name": "G FORCE", "units": "Gforce"},
    {"name": "TURN COORDINATOR BALL", "units": "position 128"},
    {"name": "STALL WARNING", "units": "bool"},
    {"name": "OVERSPEED WARNING", "units": "bool"},
    {"name": "SIM ON GROUND", "units": "bool"},
    {"name": "GENERAL ENG THROTTLE LEVER POSITION:1", "units": "percent"},
    {"name": "GENERAL ENG RPM:1", "units": "rpm"},
    {"name": "TURB ENG N1:1", "units": "percent"},
    {"name": "ELEVATOR POSITION", "units": "position"},
    {"name": "AILERON POSITION", "units": "position"},
    {"name": "RUDDER POSITION", "units": "position"},
    {"name": "FLAPS HANDLE INDEX", "units": "number"},
    {"name": "FLAPS HANDLE PERCENT", "units": "percent"},
    {"name": "AMBIENT WIND DIRECTION", "units": "degrees"},
    {"name": "AMBIENT WIND VELOCITY", "units": "knots"},
]


def normalize_aircraft_id(title: str | None) -> str:
    """Turn MSFS aircraft TITLE into a safe lowercase file stem."""
    raw = (title or "unknown").strip().lower()
    out: list[str] = []
    prev_sep = False
    for ch in raw:
        if ch.isalnum():
            out.append(ch)
            prev_sep = False
        elif not prev_sep:
            out.append("_")
            prev_sep = True
    return "".join(out).strip("_") or "unknown"


@dataclass(frozen=True)
class FlightSnapshot:
    """Universal physical aircraft state at one moment in time."""

    t_s: float
    aircraft: str = "unknown"
    lat_deg: float = 0.0
    lon_deg: float = 0.0
    alt_msl_ft: float = 0.0
    agl_ft: float = 0.0
    alt_agl_minus_cg_ft: float | None = None
    ias_kt: float = 0.0
    tas_kt: float = 0.0
    gs_kt: float = 0.0
    vs_fpm: float = 0.0
    pitch_deg: float = 0.0
    bank_deg: float = 0.0
    hdg_mag_deg: float = 0.0
    hdg_true_deg: float = 0.0
    pitch_rate_dps: float = 0.0
    yaw_rate_dps: float = 0.0
    roll_rate_dps: float = 0.0
    aoa_deg: float = 0.0
    g_force: float = 1.0
    slip_ball: float = 0.0
    stall_warn: bool = False
    overspeed_warn: bool = False
    on_ground: bool = False
    throttle_pct: float = 50.0
    eng_rpm: float = 0.0
    turb_n1_pct: float = 0.0
    elevator_pos: float = 0.0
    aileron_pos: float = 0.0
    rudder_pos: float = 0.0
    flaps_index: int = 0
    flaps_pct: float = 0.0
    wind_dir_deg: float = 0.0
    wind_kt: float = 0.0

    @classmethod
    def from_simdata(cls, raw: dict[str, Any], *, t_s: float) -> FlightSnapshot:
        """Build a FlightSnapshot from a SimConnect SimData mapping."""
        def _f(name: str, default: float = 0.0) -> float:
            val = raw.get(name)
            try:
                out = float(val)
                return out if math.isfinite(out) else default
            except (TypeError, ValueError):
                return default

        def _b(name: str) -> bool:
            return bool(raw.get(name))

        title = raw.get("TITLE")
        if isinstance(title, bytes):
            title = title.decode("utf-8", errors="ignore")
        title_str = str(title or "unknown").strip("\x00 ").strip() or "unknown"

        # MSFS SimConnect empirical sign convention (verified in Stage 1 KLXV flight):
        #   PLANE PITCH DEGREES: negative = nose up  -> negate so + = nose up
        #   PLANE BANK DEGREES : positive = left wing down -> negate so + = right bank
        #   ROTATION VELOCITY BODY X (pitch) / Z (roll): match angle signs -> negate
        #   ROTATION VELOCITY BODY Y (yaw): positive = right turn (keep as-is)
        raw_agl_cg = raw.get("PLANE ALT ABOVE GROUND MINUS CG")
        try:
            agl_cg_val: float | None = float(raw_agl_cg) if raw_agl_cg is not None else None
            if agl_cg_val is not None and not math.isfinite(agl_cg_val):
                agl_cg_val = None
        except (TypeError, ValueError):
            agl_cg_val = None

        return cls(
            t_s=float(t_s),
            aircraft=title_str,
            lat_deg=_f("PLANE LATITUDE"),
            lon_deg=_f("PLANE LONGITUDE"),
            alt_msl_ft=_f("PLANE ALTITUDE"),
            agl_ft=_f("PLANE ALT ABOVE GROUND"),
            alt_agl_minus_cg_ft=agl_cg_val,
            ias_kt=_f("AIRSPEED INDICATED"),
            tas_kt=_f("AIRSPEED TRUE"),
            gs_kt=_f("GROUND VELOCITY"),
            vs_fpm=_f("VERTICAL SPEED"),
            pitch_deg=-_f("PLANE PITCH DEGREES"),
            bank_deg=-_f("PLANE BANK DEGREES"),
            hdg_mag_deg=_f("PLANE HEADING DEGREES MAGNETIC") % 360.0,
            hdg_true_deg=_f("PLANE HEADING DEGREES TRUE", _f("PLANE HEADING DEGREES MAGNETIC")) % 360.0,
            pitch_rate_dps=-_f("ROTATION VELOCITY BODY X"),
            yaw_rate_dps=_f("ROTATION VELOCITY BODY Y"),
            roll_rate_dps=-_f("ROTATION VELOCITY BODY Z"),
            aoa_deg=_f("INCIDENCE ALPHA"),
            g_force=_f("G FORCE", 1.0),
            slip_ball=_f("TURN COORDINATOR BALL"),
            stall_warn=_b("STALL WARNING"),
            overspeed_warn=_b("OVERSPEED WARNING"),
            on_ground=_b("SIM ON GROUND"),
            throttle_pct=_f("GENERAL ENG THROTTLE LEVER POSITION:1", 50.0),
            eng_rpm=_f("GENERAL ENG RPM:1"),
            turb_n1_pct=_f("TURB ENG N1:1"),
            elevator_pos=_f("ELEVATOR POSITION"),
            aileron_pos=_f("AILERON POSITION"),
            rudder_pos=_f("RUDDER POSITION"),
            flaps_index=int(round(_f("FLAPS HANDLE INDEX"))),
            flaps_pct=_f("FLAPS HANDLE PERCENT"),
            wind_dir_deg=_f("AMBIENT WIND DIRECTION") % 360.0,
            wind_kt=_f("AMBIENT WIND VELOCITY"),
        )

    def wheel_agl_ft(self, fallback_gear_height_ft: float = 4.0) -> float:
        """Main-wheel height above surface (ft), preferring MSFS PLANE ALT ABOVE GROUND MINUS CG."""
        if self.alt_agl_minus_cg_ft is not None:
            return max(0.0, self.alt_agl_minus_cg_ft)
        return max(0.0, self.agl_ft - fallback_gear_height_ft)

    def current_bumpless_command(self) -> AxisCommand:
        """Initial neutral-stick + current-throttle state used when taking control from the Captain."""
        return AxisCommand(
            throttle=max(0.0, min(1.0, self.throttle_pct / 100.0)),
            roll=0.0,
            pitch=0.0,
        )

    def format_compact(self) -> str:
        """Token-lean single-line summary for Decision 2."""
        power = f"N1={self.turb_n1_pct:.0f}%" if self.turb_n1_pct > 1.0 else f"RPM={self.eng_rpm:.0f}"
        flags = ""
        if self.stall_warn:
            flags += " STALL!"
        if self.overspeed_warn:
            flags += " OVRSPD!"
        if self.on_ground:
            flags += " GND"
        return (
            f"IAS={self.ias_kt:.0f} ALT={self.alt_msl_ft:.0f} AGL={self.agl_ft:.0f} "
            f"VS={self.vs_fpm:+.0f} HDG={self.hdg_mag_deg:03.0f} "
            f"P={self.pitch_deg:+.1f} B={self.bank_deg:+.1f} "
            f"Pr={self.pitch_rate_dps:+.1f} Rr={self.roll_rate_dps:+.1f} "
            f"AoA={self.aoa_deg:+.1f} G={self.g_force:.2f} BALL={self.slip_ball:+.0f} "
            f"THR={self.throttle_pct:.0f}% {power} FLP={self.flaps_pct:.0f}%(#{self.flaps_index}) "
            f"W={self.wind_dir_deg:03.0f}/{self.wind_kt:.0f}kt{flags}"
        )

    def to_dict(self) -> dict[str, Any]:
        return {
            "t_s": round(self.t_s, 3),
            "aircraft": self.aircraft,
            "lat_deg": round(self.lat_deg, 6),
            "lon_deg": round(self.lon_deg, 6),
            "alt_msl_ft": round(self.alt_msl_ft, 1),
            "agl_ft": round(self.agl_ft, 1),
            "alt_agl_minus_cg_ft": round(self.alt_agl_minus_cg_ft, 2) if self.alt_agl_minus_cg_ft is not None else None,
            "ias_kt": round(self.ias_kt, 1),
            "tas_kt": round(self.tas_kt, 1),
            "gs_kt": round(self.gs_kt, 1),
            "vs_fpm": round(self.vs_fpm, 0),
            "pitch_deg": round(self.pitch_deg, 2),
            "bank_deg": round(self.bank_deg, 2),
            "hdg_mag_deg": round(self.hdg_mag_deg, 1),
            "hdg_true_deg": round(self.hdg_true_deg, 1),
            "pitch_rate_dps": round(self.pitch_rate_dps, 2),
            "yaw_rate_dps": round(self.yaw_rate_dps, 2),
            "roll_rate_dps": round(self.roll_rate_dps, 2),
            "aoa_deg": round(self.aoa_deg, 2),
            "g_force": round(self.g_force, 2),
            "slip_ball": round(self.slip_ball, 1),
            "stall_warn": self.stall_warn,
            "overspeed_warn": self.overspeed_warn,
            "on_ground": self.on_ground,
            "throttle_pct": round(self.throttle_pct, 1),
            "eng_rpm": round(self.eng_rpm, 0),
            "turb_n1_pct": round(self.turb_n1_pct, 1),
            "elevator_pos": round(self.elevator_pos, 3),
            "aileron_pos": round(self.aileron_pos, 3),
            "rudder_pos": round(self.rudder_pos, 3),
            "flaps_index": self.flaps_index,
            "flaps_pct": round(self.flaps_pct, 1),
            "wind_dir_deg": round(self.wind_dir_deg, 0),
            "wind_kt": round(self.wind_kt, 1),
        }


@dataclass(frozen=True)
class HistoryEntry:
    snapshot: FlightSnapshot
    command: AxisCommand | None


class HistoryBuffer:
    """Short-term ring buffer (default 6 s) providing compact lead/lag context to Decision 2."""

    def __init__(self, max_age_s: float = 6.0, maxlen: int = 300) -> None:
        self.max_age_s = max(1.0, float(max_age_s))
        self._items: deque[HistoryEntry] = deque(maxlen=maxlen)

    def push(self, snapshot: FlightSnapshot, command: AxisCommand | None) -> None:
        self._items.append(HistoryEntry(snapshot=snapshot, command=command))
        cutoff = snapshot.t_s - self.max_age_s
        while self._items and self._items[0].snapshot.t_s < cutoff:
            self._items.popleft()

    def clear(self) -> None:
        self._items.clear()

    def sample_at_offsets(
        self,
        now_t_s: float,
        offsets_s: tuple[float, ...] = (-4.0, -2.5, -1.2, -0.5),
    ) -> list[HistoryEntry]:
        """Pick up to len(offsets_s) distinct past entries closest to requested offsets."""
        if not self._items:
            return []
        picked: list[HistoryEntry] = []
        used_t: set[float] = set()
        for off in offsets_s:
            target_t = now_t_s + off
            best: HistoryEntry | None = None
            best_dt = 0.85
            for item in self._items:
                if item.snapshot.t_s >= now_t_s - 0.15 or item.snapshot.t_s in used_t:
                    continue
                dt = abs(item.snapshot.t_s - target_t)
                if dt < best_dt:
                    best_dt = dt
                    best = item
            if best is not None:
                picked.append(best)
                used_t.add(best.snapshot.t_s)
        picked.sort(key=lambda e: e.snapshot.t_s)
        return picked

    def format_recent_table(
        self,
        now_t_s: float,
        offsets_s: tuple[float, ...] = (-4.0, -2.5, -1.2, -0.5),
    ) -> str:
        """Compact multi-line history table so Decision 2 sees input-to-response lag."""
        samples = self.sample_at_offsets(now_t_s, offsets_s=offsets_s)
        if not samples:
            return "(no prior samples)"
        lines: list[str] = []
        for entry in samples:
            s = entry.snapshot
            age = s.t_s - now_t_s
            cmd_str = entry.command.format_short() if entry.command is not None else "MANUAL"
            lines.append(
                f"{age:+.1f}s IAS={s.ias_kt:.0f} ALT={s.alt_msl_ft:.0f} VS={s.vs_fpm:+.0f} "
                f"HDG={s.hdg_mag_deg:03.0f} P={s.pitch_deg:+.1f} B={s.bank_deg:+.1f} [{cmd_str}]"
            )
        return "\n".join(lines)


class VestibularInterrupt:
    """Detects sudden physical upsets (inner-ear cues ONLY).

    Explicitly does NOT trigger on terrain proximity, AGL, or altitude loss.
    """

    def __init__(
        self,
        *,
        bank_jump_deg: float = 8.0,
        pitch_jump_deg: float = 5.0,
        g_jump: float = 0.35,
        cooldown_s: float = 0.35,
    ) -> None:
        self.bank_jump_deg = float(bank_jump_deg)
        self.pitch_jump_deg = float(pitch_jump_deg)
        self.g_jump = float(g_jump)
        self.cooldown_s = float(cooldown_s)
        self._baseline: FlightSnapshot | None = None
        self._last_fire_t: float = -999.0

    def arm(self, snapshot: FlightSnapshot) -> None:
        self._baseline = snapshot

    def check(self, current: FlightSnapshot) -> str | None:
        if self._baseline is None:
            self._baseline = current
            return None
        if current.t_s - self._last_fire_t < self.cooldown_s:
            return None

        d_bank = abs(current.bank_deg - self._baseline.bank_deg)
        d_pitch = abs(current.pitch_deg - self._baseline.pitch_deg)
        d_g = abs(current.g_force - self._baseline.g_force)

        reason: str | None = None
        if d_bank >= self.bank_jump_deg:
            reason = f"bank_jump({d_bank:.1f}deg)"
        elif d_pitch >= self.pitch_jump_deg:
            reason = f"pitch_jump({d_pitch:.1f}deg)"
        elif d_g >= self.g_jump:
            reason = f"g_jump({d_g:.2f}G)"

        if reason is not None:
            self._baseline = current
            self._last_fire_t = current.t_s
        return reason
