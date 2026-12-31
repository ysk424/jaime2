"""Generic MSFS 2020/2024 MockSimConnect for offline development, demos, and testing."""

import logging
import math
import time
from collections.abc import Callable
from typing import Any

from .datadef import DataDefinition, SimData, SimDataHandler, SimVarsSpec, _norm_simvars
from .scdefs import DATATYPE_INT32, DATATYPE_STRING256
from .scvars import validate_event, validate_simvar

logger = logging.getLogger(__name__)

# Simple unit scale factors relative to default MSFS SimVar units
_UNIT_CONVERSIONS: dict[tuple[str, str], Callable[[float], float]] = {
    ("feet", "meters"): lambda ft: ft * 0.3048,
    ("meters", "feet"): lambda m: m / 0.3048,
    ("inhg", "hectopascal"): lambda hg: hg * 33.863886666667,
    ("inhg", "millibars"): lambda hg: hg * 33.863886666667,
    ("millibars", "inhg"): lambda mb: mb / 33.863886666667,
    ("hectopascal", "inhg"): lambda hpa: hpa / 33.863886666667,
    ("knots", "meters per second"): lambda kt: kt * 0.514444,
    ("radians", "degrees"): lambda rad: math.degrees(rad),
    ("degrees", "radians"): lambda deg: math.radians(deg),
    ("mhz", "hz"): lambda mhz: mhz * 1_000_000.0,
    ("hz", "mhz"): lambda hz: hz / 1_000_000.0,
}


def _convert_unit(val: Any, from_unit: str | None, to_unit: str | None) -> Any:
    if not isinstance(val, (int, float)) or not from_unit or not to_unit:
        return val
    f_u, t_u = from_unit.lower(), to_unit.lower()
    if f_u == t_u:
        return val
    fn = _UNIT_CONVERSIONS.get((f_u, t_u))
    return fn(float(val)) if fn else val


class MockSimConnect:
    """Drop-in replacement for SimConnect that generates realistic synthetic flight telemetry."""

    def __init__(self, name: str = "MockSimConnect", verbose: bool = True, **kwargs: Any):
        self.name = name
        self.verbose = verbose
        self._closed = False
        self._datadefs: dict[str, DataDefinition] = {}
        self._subscriptions: list[tuple[DataDefinition, SimDataHandler | None]] = []
        self._t0 = time.time()
        self._last_pump_tick = -1
        self._overrides: dict[str, Any] = {
            "BAROMETER PRESSURE": 1013.25,
            "HEADING OFFSET": 0.0,
            "NAV RADIAL:1": 45.0,
            "NAV ACTIVE FREQUENCY:1": 110.50,
            "NAV STANDBY FREQUENCY:1": 108.00,
            "NAV IDENT:1": "",
            "NAV OBS:1": 0.0,
            "NAV HAS LOCALIZER:1": 0,
            "NAV HAS GLIDE SLOPE:1": 0,
            "AUTOPILOT APPROACH HOLD": 0,
            "GPS WP PREV ID": "",
            "GPS WP NEXT ID": "",
            "GPS APPROACH AIRPORT ID": "",
            "GPS APPROACH APPROACH ID": "",
            "GPS APPROACH TRANSITION ID": "",
            "GPS IS APPROACH LOADED": 0,
            "GPS IS APPROACH ACTIVE": 0,
            "ADF CARD": 0.0,
            "ELECTRICAL MASTER BATTERY": 1,
            "GENERAL ENG GENERATOR ACTIVE:1": 1,
            "ELECTRICAL BATTERY BUS VOLTAGE": 24.5,
            "TITLE": "Cessna Skyhawk G1000 Asobo",
            "ATC ID": "ASXGS",
            "TRANSPONDER CODE:1": 1200,
            "SIM ON GROUND": 0,
        }
        self.event_history: list[tuple[str, int]] = []
        self._input_events_enabled: bool = bool(kwargs.get("enable_input_events", True))
        self._input_event_hashes: dict[str, int] = {
            "LIGHTING_LANDING_1": 0x1001,
            "LIGHTING_TAXI_1": 0x1002,
            "LIGHTING_BEACON_1": 0x1003,
            "LIGHTING_NAV_1": 0x1004,
            "LIGHTING_STROBE_1": 0x1005,
            "LIGHTING_WING_1": 0x1006,
            "LIGHTING_LOGO_1": 0x1007,
            "AIRLINER_NO_SMOKING": 0x2001,
            "AIRLINER_SEATBELTS": 0x2002,
        }
        self._input_event_values: dict[int, float] = {
            0x1001: 1.0,
            0x1002: 0.0,
            0x1003: 1.0,
            0x1004: 1.0,
            0x1005: 1.0,
            0x1006: 0.0,
            0x1007: 0.0,
            0x2001: 0.0,
            0x2002: 0.0,
        }
        self._ie_to_simvar: dict[int, str] = {
            0x1001: "LIGHT LANDING",
            0x1002: "LIGHT TAXI",
            0x1003: "LIGHT BEACON",
            0x1004: "LIGHT NAV",
            0x1005: "LIGHT STROBE",
            0x1006: "LIGHT WING",
            0x1007: "LIGHT LOGO",
            0x2001: "CABIN NO SMOKING ALERT SWITCH",
            0x2002: "CABIN SEATBELTS ALERT SWITCH",
        }
        self.input_event_history: list[tuple[int, float | str]] = []

    @property
    def has_input_events(self) -> bool:
        return self._input_events_enabled

    def enumerate_input_events(self, timeout_seconds: float = 2.0) -> dict[str, int]:
        if not self._input_events_enabled:
            return {}
        return dict(self._input_event_hashes)

    def get_input_event(self, event_hash: int, timeout_seconds: float = 1.0) -> float | str | None:
        if not self._input_events_enabled:
            return None
        return self._input_event_values.get(int(event_hash))

    def set_input_event(self, event_hash: int, value: float | str) -> None:
        if not self._input_events_enabled:
            raise OSError("MockSimConnect Input Events disabled")
        h = int(event_hash)
        self.input_event_history.append((h, value))
        if isinstance(value, (int, float)):
            fval = float(value)
            self._input_event_values[h] = fval
            simvar = self._ie_to_simvar.get(h)
            if simvar is not None:
                self._overrides[simvar] = 1 if fval >= 0.5 else 0

    def __enter__(self) -> "MockSimConnect":
        return self

    def __exit__(self, exc_type: Any, exc_value: Any, traceback: Any) -> None:
        self.Close()

    def Close(self) -> int:
        self._closed = True
        return 0

    def AddToDataDefinition(self, *args: Any, **kwargs: Any) -> None:
        """No-op stub called by DataDefinition.__init__."""

    def _canonical_key(self, name: str) -> str:
        return name.upper().replace("_", " ")

    def _compute_simvar(self, name: str, target_units: str | None, dtyp: int) -> Any:
        key = self._canonical_key(name)
        t = time.time() - self._t0
        baro_mb = float(self._overrides.get("BAROMETER PRESSURE", 1013.25))
        alt_ft = float(
            self._overrides.get(
                "PLANE ALTITUDE",
                self._overrides.get(
                    "INDICATED ALTITUDE",
                    5500.0 + 250.0 * math.sin(t * 0.2) + (baro_mb - 1013.25) * 27.3,
                ),
            )
        )
        hdg_deg = (120.0 + 15.0 * math.sin(t * 0.15) + float(self._overrides.get("HEADING OFFSET", 0.0))) % 360.0

        dynamic: dict[str, tuple[Any, str]] = {
            "INDICATED ALTITUDE": (alt_ft, "feet"),
            "PLANE ALTITUDE": (alt_ft, "feet"),
            "PLANE ALT ABOVE GROUND": (max(0.0, alt_ft - 450.0), "feet"),
            "PLANE ALT ABOVE GROUND MINUS CG": (max(0.0, alt_ft - 456.0), "feet"),
            "RADIO HEIGHT": (max(0.0, alt_ft - 456.0), "feet"),
            "GEAR TOTAL PCT EXTENDED": (100.0 if self._overrides.get("GEAR HANDLE POSITION", 0) else 0.0, "percent"),
            "BAROMETER PRESSURE": (baro_mb, "millibars"),
            "KOHLSMAN SETTING MB": (baro_mb, "millibars"),
            "KOHLSMAN SETTING MB:1": (baro_mb, "millibars"),
            "KOHLSMAN SETTING HG": (baro_mb / 33.863886666667, "inHg"),
            "KOHLSMAN SETTING HG:1": (baro_mb / 33.863886666667, "inHg"),
            "HEADING INDICATOR": (hdg_deg, "degrees"),
            "MAGNETIC COMPASS": (hdg_deg, "degrees"),
            "PLANE HEADING DEGREES MAGNETIC": (hdg_deg, "degrees"),
            "PLANE HEADING DEGREES TRUE": (hdg_deg, "degrees"),
            "AUTOPILOT HEADING LOCK DIR": (float(self._overrides.get("AUTOPILOT HEADING LOCK DIR", hdg_deg)) % 360.0, "degrees"),
            "ATTITUDE INDICATOR PITCH DEGREES": (4.0 * math.sin(t * 0.4), "degrees"),
            "PLANE PITCH DEGREES": (4.0 * math.sin(t * 0.4), "degrees"),
            "ATTITUDE INDICATOR BANK DEGREES": (12.0 * math.sin(t * 0.3), "degrees"),
            "PLANE BANK DEGREES": (12.0 * math.sin(t * 0.3), "degrees"),
            "TURN INDICATOR RATE": (1.5 * math.cos(t * 0.3), "degrees"),
            "TURN COORDINATOR BALL": (15.0 * math.sin(t * 0.5), "position"),
            "AIRSPEED INDICATED": (108.0 + 8.0 * math.cos(t * 0.2), "knots"),
            "AIRSPEED BARBER POLE": (236.0, "knots"),
            "AIRSPEED TRUE": (116.0 + 8.0 * math.cos(t * 0.2), "knots"),
            "OVERSPEED WARNING": (0, "bool"),
            "STALL WARNING": (0, "bool"),
            "LIGHT LANDING": (int(self._overrides.get("LIGHT LANDING", 1)), "bool"),
            "LIGHT TAXI": (int(self._overrides.get("LIGHT TAXI", 0)), "bool"),
            "LIGHT BEACON": (int(self._overrides.get("LIGHT BEACON", 1)), "bool"),
            "LIGHT NAV": (int(self._overrides.get("LIGHT NAV", 1)), "bool"),
            "LIGHT STROBE": (int(self._overrides.get("LIGHT STROBE", 1)), "bool"),
            "LIGHT RECOGNITION": (int(self._overrides.get("LIGHT RECOGNITION", 0)), "bool"),
            "LIGHT WING": (int(self._overrides.get("LIGHT WING", 0)), "bool"),
            "LIGHT LOGO": (int(self._overrides.get("LIGHT LOGO", 0)), "bool"),
            "CABIN NO SMOKING ALERT SWITCH": (int(self._overrides.get("CABIN NO SMOKING ALERT SWITCH", 0)), "bool"),
            "CABIN SEATBELTS ALERT SWITCH": (int(self._overrides.get("CABIN SEATBELTS ALERT SWITCH", 0)), "bool"),
            "VERTICAL SPEED": (400.0 * math.cos(t * 0.2), "feet/minute"),
            "ADF RADIAL": ((280.0 + 10.0 * math.sin(t * 0.1)) % 360.0, "degrees"),
            "ADF CARD": (float(self._overrides.get("ADF CARD", 0.0)) % 360.0, "degrees"),
            "NAV RADIAL:1": (float(self._overrides.get("NAV RADIAL:1", 45.0)) % 360.0, "degrees"),
            "NAV RADIAL ERROR:1": (4.0 * math.sin(t * 0.25), "degrees"),
            "NAV TOFROM:1": (1, "Enum"),
            "SUCTION PRESSURE": (5.2 + 0.05 * math.sin(t * 0.5), "inHg"),
            "ENG FUEL PRESSURE:1": (5.4 + 0.1 * math.sin(t * 0.7), "psi"),
            "ENG OIL PRESSURE:1": (78.0 + 1.5 * math.sin(t * 0.3), "psi"),
            "ENG OIL TEMPERATURE:1": (615.0 + 2.0 * math.sin(t * 0.1), "rankine"),
            "ENG MANIFOLD PRESSURE:1": (24.5 + 1.0 * math.sin(t * 0.25), "inHg"),
            "GENERAL ENG RPM:1": (2350.0 + 30.0 * math.sin(t * 0.25), "rpm"),
            "ENG CYLINDER HEAD TEMPERATURE:1": (810.0 + 4.0 * math.sin(t * 0.1), "rankine"),
            "PLANE LATITUDE": (47.4502 + 0.001 * math.sin(t * 0.05), "degrees"),
            "PLANE LONGITUDE": (-122.3088 + 0.001 * math.cos(t * 0.05), "degrees"),
            "ZULU TIME": ((time.time() % 86400), "seconds"),
            "ABSOLUTE TIME": (time.time() + 62135596800.0, "seconds"),
        }

        if key in self._overrides and key not in ("BAROMETER PRESSURE", "PLANE ALTITUDE", "INDICATED ALTITUDE"):
            val = self._overrides[key]
            sv = validate_simvar(name, settable=False)
            base_unit = (sv.get("units_std") or sv.get("units")) if sv else target_units
            return _convert_unit(val, base_unit, target_units)

        if key in dynamic:
            val, base_unit = dynamic[key]
            return _convert_unit(val, base_unit, target_units)

        if dtyp == DATATYPE_STRING256:
            return self._overrides.get(key, "MOCK")
        if dtyp == DATATYPE_INT32:
            return int(self._overrides.get(key, 0))
        return float(self._overrides.get(key, 0.0))

    def _populate_datadef(self, dd: DataDefinition) -> bool:
        latest_before = dd.simdata.latest()
        for d in dd.defs:
            dd.simdata[d["name"]] = self._compute_simvar(d["name"], d["units"], d["dtyp"])
        return dd.simdata.latest() > latest_before

    def get_simdatum(self, name: str, units: str | None = None, timeout_seconds: float = 1.0) -> Any:
        return list(self.get_simdata([dict(name=name, units=units)], timeout_seconds=timeout_seconds).values())[0]

    def get_simdata(self, simvars: SimVarsSpec, timeout_seconds: float = 1.0) -> SimData:
        dd = DataDefinition.create(self, simvars)
        self._populate_datadef(dd)
        return dd.simdata

    def subscribe_simdata(
        self,
        simvars: SimVarsSpec,
        period: int = 0,
        skip_periods: int = 0,
        interval: int = 1,
        repeat_count: int = 0,
        flags: int = 0,
        callback: SimDataHandler | None = None,
    ) -> DataDefinition:
        dd = DataDefinition.create(self, simvars)
        self._populate_datadef(dd)
        self._subscriptions.append((dd, callback))
        return dd

    def set_simdatum(self, name: str, value: Any, units: str | None = None) -> None:
        self.set_simdata([dict(name=name, value=value, units=units)])

    def set_simdata(self, simdata: SimVarsSpec) -> None:
        for d in _norm_simvars(simdata):
            key = self._canonical_key(d["name"])
            sv = validate_simvar(d["name"], settable=True)
            base_unit = (sv.get("units_std") or sv.get("units")) if sv else d.get("units")
            val = _convert_unit(d.get("value"), d.get("units"), base_unit)
            self._overrides[key] = val
            if key == "INDICATED ALTITUDE":
                self._overrides["PLANE ALTITUDE"] = val
            elif key == "PLANE ALTITUDE":
                self._overrides["INDICATED ALTITUDE"] = val

    def send_event(self, event: str, data: int = 0) -> None:
        evt = validate_event(event)
        self.event_history.append((evt, data))
        if evt == "KOHLSMAN_INC":
            self._overrides["BAROMETER PRESSURE"] = float(self._overrides.get("BAROMETER PRESSURE", 1013.25)) + 0.34
        elif evt == "KOHLSMAN_DEC":
            self._overrides["BAROMETER PRESSURE"] = float(self._overrides.get("BAROMETER PRESSURE", 1013.25)) - 0.34
        elif evt == "HEADING_BUG_SET":
            self._overrides["AUTOPILOT HEADING LOCK DIR"] = float(int(data) % 360)
        elif evt == "AP_ALT_VAR_SET_ENGLISH":
            self._overrides["AUTOPILOT ALTITUDE LOCK VAR"] = float(data)
        elif evt == "AP_VS_VAR_SET_ENGLISH":
            signed = int(data) if int(data) < 0x80000000 else int(data) - 0x100000000
            self._overrides["AUTOPILOT VERTICAL HOLD VAR"] = float(signed)
        elif evt in ("AP_PANEL_HEADING_ON", "AP_HDG_HOLD_ON"):
            self._overrides["AUTOPILOT HEADING LOCK"] = 1
        elif evt in ("AP_PANEL_HEADING_OFF", "AP_HDG_HOLD_OFF"):
            self._overrides["AUTOPILOT HEADING LOCK"] = 0
        elif evt == "AP_ALT_HOLD_ON":
            self._overrides["AUTOPILOT ALTITUDE LOCK"] = 1
        elif evt == "AP_ALT_HOLD_OFF":
            self._overrides["AUTOPILOT ALTITUDE LOCK"] = 0
        elif evt == "AP_VS_ON":
            self._overrides["AUTOPILOT VERTICAL HOLD"] = 1
        elif evt == "AP_VS_OFF":
            self._overrides["AUTOPILOT VERTICAL HOLD"] = 0
        elif evt == "AP_NAV1_HOLD_ON":
            self._overrides["AUTOPILOT NAV1 LOCK"] = 1
        elif evt == "AP_NAV1_HOLD_OFF":
            self._overrides["AUTOPILOT NAV1 LOCK"] = 0
        elif evt == "AP_APR_HOLD_ON":
            self._overrides["AUTOPILOT APPROACH HOLD"] = 1
        elif evt == "AP_APR_HOLD_OFF":
            self._overrides["AUTOPILOT APPROACH HOLD"] = 0
        elif evt == "NAV1_RADIO_SET_HZ":
            self._overrides["NAV ACTIVE FREQUENCY:1"] = float(int(data)) / 1_000_000.0
        elif evt == "NAV1_STBY_SET_HZ":
            self._overrides["NAV STANDBY FREQUENCY:1"] = float(int(data)) / 1_000_000.0
        elif evt == "NAV1_RADIO_SWAP":
            act = float(self._overrides.get("NAV ACTIVE FREQUENCY:1", 110.50))
            stby = float(self._overrides.get("NAV STANDBY FREQUENCY:1", 108.00))
            self._overrides["NAV ACTIVE FREQUENCY:1"] = stby
            self._overrides["NAV STANDBY FREQUENCY:1"] = act
        elif evt == "VOR1_SET":
            self._overrides["NAV OBS:1"] = float(int(data) % 360)
        elif evt == "AUTOPILOT_ON":
            self._overrides["AUTOPILOT MASTER"] = 1
        elif evt == "AUTOPILOT_OFF":
            self._overrides["AUTOPILOT MASTER"] = 0
        elif evt == "LANDING_LIGHTS_SET":
            self._overrides["LIGHT LANDING"] = 1 if data else 0
        elif evt == "TAXI_LIGHTS_SET":
            self._overrides["LIGHT TAXI"] = 1 if data else 0
        elif evt == "BEACON_LIGHTS_SET":
            self._overrides["LIGHT BEACON"] = 1 if data else 0
        elif evt == "NAV_LIGHTS_SET":
            self._overrides["LIGHT NAV"] = 1 if data else 0
        elif evt == "STROBES_SET":
            self._overrides["LIGHT STROBE"] = 1 if data else 0
        elif evt == "TOGGLE_RECOGNITION_LIGHTS":
            self._overrides["LIGHT RECOGNITION"] = 0 if self._overrides.get("LIGHT RECOGNITION", 0) else 1
        elif evt == "TOGGLE_WING_LIGHTS":
            self._overrides["LIGHT WING"] = 0 if self._overrides.get("LIGHT WING", 0) else 1
        elif evt == "TOGGLE_LOGO_LIGHTS":
            self._overrides["LIGHT LOGO"] = 0 if self._overrides.get("LIGHT LOGO", 0) else 1
        elif evt == "CABIN_NO_SMOKING_ALERT_SWITCH_TOGGLE":
            self._overrides["CABIN NO SMOKING ALERT SWITCH"] = (
                0 if self._overrides.get("CABIN NO SMOKING ALERT SWITCH", 0) else 1
            )
        elif evt == "CABIN_SEATBELTS_ALERT_SWITCH_TOGGLE":
            self._overrides["CABIN SEATBELTS ALERT SWITCH"] = (
                0 if self._overrides.get("CABIN SEATBELTS ALERT SWITCH", 0) else 1
            )
        elif evt == "HEADING_BUG_INC":
            self._overrides["AUTOPILOT HEADING LOCK DIR"] = (
                float(self._overrides.get("AUTOPILOT HEADING LOCK DIR", 0.0)) + 1.0
            ) % 360
        elif evt == "HEADING_BUG_DEC":
            self._overrides["AUTOPILOT HEADING LOCK DIR"] = (
                float(self._overrides.get("AUTOPILOT HEADING LOCK DIR", 0.0)) - 1.0
            ) % 360
        elif evt == "VOR1_OBI_INC":
            self._overrides["NAV RADIAL:1"] = float(self._overrides.get("NAV RADIAL:1", 45.0)) + 1.0
        elif evt == "VOR1_OBI_DEC":
            self._overrides["NAV RADIAL:1"] = float(self._overrides.get("NAV RADIAL:1", 45.0)) - 1.0
        elif evt == "ADF_CARD_INC":
            self._overrides["ADF CARD"] = float(self._overrides.get("ADF CARD", 0.0)) + 1.0
        elif evt == "ADF_CARD_DEC":
            self._overrides["ADF CARD"] = float(self._overrides.get("ADF CARD", 0.0)) - 1.0

    def receive(self, timeout_seconds: float | None = None) -> bool:
        """Pump mock subscriptions at most once per 20ms slice so `while sc.receive(): pass` terminates."""
        tick = int(time.time() * 50)
        if tick == self._last_pump_tick:
            return False
        self._last_pump_tick = tick
        any_updated = False
        for dd, callback in self._subscriptions:
            if self._populate_datadef(dd):
                any_updated = True
                if callback:
                    callback(dd.simdata)
        return any_updated
