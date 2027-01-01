"""Pure geographic navigation helpers and OMAL RWY 01 final-gate geometry (no G3000/ILS dependency)."""

from __future__ import annotations

from dataclasses import dataclass
import math

EARTH_RADIUS_NM = 3440.065

# OMAL (Al Ain International Airport) RWY 01 (MSFS 2024 measured threshold ~852 ft MSL; OurAirports lists 869 ft).
OMAL_RWY01_LAT_DEG = 24.243799209594727
OMAL_RWY01_LON_DEG = 55.60660171508789
OMAL_RWY01_ELEV_FT = 852.0
OMAL_RWY01_TRUE_HDG_DEG = 7.0
OMAL_RWY01_FINAL_GATE_NM = 4.0
GLIDE_SLOPE_FT_PER_NM = 318.0  # ~3.0 degree glide path


def haversine_nm(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2.0) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2.0) ** 2
    return 2.0 * EARTH_RADIUS_NM * math.asin(min(1.0, math.sqrt(max(0.0, a))))


def initial_bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    x = math.sin(dl) * math.cos(p2)
    y = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return math.degrees(math.atan2(x, y)) % 360.0


def offset_latlon_nm(lat_deg: float, lon_deg: float, true_bearing_deg: float, dist_nm: float) -> tuple[float, float]:
    """Destination (lat, lon) starting at (lat_deg, lon_deg) going dist_nm along true_bearing_deg."""
    ang = dist_nm / EARTH_RADIUS_NM
    brg = math.radians(true_bearing_deg)
    lat1 = math.radians(lat_deg)
    lon1 = math.radians(lon_deg)
    sin_lat2 = math.sin(lat1) * math.cos(ang) + math.cos(lat1) * math.sin(ang) * math.cos(brg)
    lat2 = math.asin(max(-1.0, min(1.0, sin_lat2)))
    y = math.sin(brg) * math.sin(ang) * math.cos(lat1)
    x = math.cos(ang) - math.sin(lat1) * math.sin(lat2)
    lon2 = lon1 + math.atan2(y, x)
    return math.degrees(lat2), math.degrees(lon2)


def signed_angle_diff_deg(a: float, b: float) -> float:
    """Return signed (a - b) in [-180, +180)."""
    return ((a - b + 180.0) % 360.0) - 180.0


def runway_cross_track_nm(
    lat_deg: float,
    lon_deg: float,
    thr_lat_deg: float,
    thr_lon_deg: float,
    rwy_true_hdg_deg: float,
) -> tuple[float, float]:
    """Return (along_track_nm_from_thr, cross_track_nm_right_of_centerline).

    along_track_nm < 0 means aircraft is before (on approach to) the threshold.
    cross_track_nm > 0 means aircraft is right of the extended runway centerline.
    """
    dist = haversine_nm(thr_lat_deg, thr_lon_deg, lat_deg, lon_deg)
    brg = initial_bearing_deg(thr_lat_deg, thr_lon_deg, lat_deg, lon_deg)
    rel = math.radians(signed_angle_diff_deg(brg, rwy_true_hdg_deg))
    along = dist * math.cos(rel)
    cross = dist * math.sin(rel)
    return along, cross


@dataclass(frozen=True)
class NavGuidance:
    phase: str  # "enroute_to_gate" | "align_final" | "gate_ready"
    target_bearing_deg: float
    heading_error_deg: float  # target_bearing - current_hdg (+ = turn right, - = turn left)
    dist_to_gate_nm: float
    dist_to_thr_nm: float
    along_track_nm: float
    cross_track_nm: float  # + = right of extended centerline, - = left
    rwy_hdg_err_deg: float  # rwy_true_hdg - current_hdg (+ = turn right)
    target_alt_msl_ft: float
    alt_error_ft: float  # current_alt - target_alt (+ = too high, - = too low)
    gate_ready: bool

    def format_compact(self) -> str:
        return (
            f"NAV[{self.phase}] tgtBRG={self.target_bearing_deg:03.0f} turn={self.heading_error_deg:+.0f}deg "
            f"Dgate={self.dist_to_gate_nm:.1f}NM Dthr={self.dist_to_thr_nm:.1f}NM "
            f"XTRK={self.cross_track_nm:+.2f}NM rwyErr={self.rwy_hdg_err_deg:+.0f}deg "
            f"tgtALT={self.target_alt_msl_ft:.0f} altErr={self.alt_error_ft:+.0f}ft"
        )


def compute_omal_rwy01_guidance(
    *,
    lat_deg: float,
    lon_deg: float,
    hdg_true_deg: float,
    alt_msl_ft: float,
    gate_dist_nm: float = OMAL_RWY01_FINAL_GATE_NM,
) -> NavGuidance:
    """Compute Stage B guidance from telemetry position toward a landable OMAL RWY 01 final gate."""
    inbound_opp = (OMAL_RWY01_TRUE_HDG_DEG + 180.0) % 360.0
    gate_lat, gate_lon = offset_latlon_nm(
        OMAL_RWY01_LAT_DEG,
        OMAL_RWY01_LON_DEG,
        inbound_opp,
        gate_dist_nm,
    )
    gate_alt_ft = OMAL_RWY01_ELEV_FT + gate_dist_nm * GLIDE_SLOPE_FT_PER_NM

    dist_gate = haversine_nm(lat_deg, lon_deg, gate_lat, gate_lon)
    dist_thr = haversine_nm(lat_deg, lon_deg, OMAL_RWY01_LAT_DEG, OMAL_RWY01_LON_DEG)
    along, cross = runway_cross_track_nm(
        lat_deg, lon_deg, OMAL_RWY01_LAT_DEG, OMAL_RWY01_LON_DEG, OMAL_RWY01_TRUE_HDG_DEG
    )
    rwy_hdg_err = signed_angle_diff_deg(OMAL_RWY01_TRUE_HDG_DEG, hdg_true_deg)

    # Ready for Stage C/D when lined up 2.0-5.0 NM out, near centerline, on runway heading & glide altitude.
    gate_ready = (
        -5.0 <= along <= -2.0
        and abs(cross) <= 0.35
        and abs(rwy_hdg_err) <= 15.0
        and abs(alt_msl_ft - (OMAL_RWY01_ELEV_FT + abs(along) * GLIDE_SLOPE_FT_PER_NM)) <= 250.0
    )

    if gate_ready:
        phase = "gate_ready"
        tgt_brg = initial_bearing_deg(lat_deg, lon_deg, OMAL_RWY01_LAT_DEG, OMAL_RWY01_LON_DEG)
        tgt_alt = OMAL_RWY01_ELEV_FT + max(0.0, abs(along)) * GLIDE_SLOPE_FT_PER_NM
    elif dist_gate <= 1.8 or (-6.0 <= along <= -1.0 and abs(cross) <= 1.0):
        phase = "align_final"
        # Aim toward a dynamic intercept point on the extended centerline ahead of the aircraft.
        aim_back_nm = max(0.8, min(3.0, abs(along) - 1.0)) if along < -1.5 else 0.0
        aim_lat, aim_lon = offset_latlon_nm(
            OMAL_RWY01_LAT_DEG, OMAL_RWY01_LON_DEG, inbound_opp, aim_back_nm
        )
        tgt_brg = initial_bearing_deg(lat_deg, lon_deg, aim_lat, aim_lon)
        # Hold gate altitude while still outside gate_dist_nm so transitioning into align_final never jumps tgtALT upward.
        glide_alt = OMAL_RWY01_ELEV_FT + max(0.5, abs(along)) * GLIDE_SLOPE_FT_PER_NM
        tgt_alt = min(gate_alt_ft, glide_alt) if along < -gate_dist_nm else glide_alt
    else:
        phase = "enroute_to_gate"
        tgt_brg = initial_bearing_deg(lat_deg, lon_deg, gate_lat, gate_lon)
        tgt_alt = gate_alt_ft

    turn_err = signed_angle_diff_deg(tgt_brg, hdg_true_deg)
    return NavGuidance(
        phase=phase,
        target_bearing_deg=tgt_brg,
        heading_error_deg=turn_err,
        dist_to_gate_nm=dist_gate,
        dist_to_thr_nm=dist_thr,
        along_track_nm=along,
        cross_track_nm=cross,
        rwy_hdg_err_deg=rwy_hdg_err,
        target_alt_msl_ft=tgt_alt,
        alt_error_ft=alt_msl_ft - tgt_alt,
        gate_ready=gate_ready,
    )


@dataclass(frozen=True)
class LandingGuidance:
    """Telemetry-only guidance for OMAL RWY 01 final approach, flare, touchdown, and rollout."""

    phase: str  # "final_approach" | "short_final" | "flare" | "rollout" | "stopped"
    along_track_nm: float  # negative = before threshold, positive = down the runway
    cross_track_nm: float  # + = right of centerline, - = left
    dist_to_thr_nm: float
    intercept_turn_deg: float  # + = turn right to intercept centerline
    rwy_hdg_err_deg: float  # + = nose left of runway heading (steer/turn right)
    gp_alt_msl_ft: float
    gp_error_ft: float  # + = high above 3-deg path, - = low
    rwy_agl_ft: float
    wheel_agl_ft: float  # radar/surface-referenced height above runway surface (~0 at touchdown)

    def format_compact(self) -> str:
        if self.along_track_nm >= 0.0 and self.phase not in ("rollout", "stopped"):
            pos_tag = " SKIM_IDLE" if self.wheel_agl_ft <= 12.0 else " OVER_RWY"
        else:
            pos_tag = ""
        x_ft = self.cross_track_nm * 6076.1
        return (
            f"LND[{self.phase}] along={self.along_track_nm:+.2f}NM XTRK={self.cross_track_nm:+.3f}NM({x_ft:+.0f}ft) "
            f"turn={self.intercept_turn_deg:+.1f}deg rwyErr={self.rwy_hdg_err_deg:+.1f}deg "
            f"gpALT={self.gp_alt_msl_ft:.0f} gpErr={self.gp_error_ft:+.0f}ft wheelAGL={self.wheel_agl_ft:.1f}ft{pos_tag}"
        )


def compute_omal_rwy01_landing_guidance(
    *,
    lat_deg: float,
    lon_deg: float,
    hdg_true_deg: float,
    alt_msl_ft: float,
    on_ground: bool,
    gs_kt: float,
    agl_ft: float | None = None,
    alt_agl_minus_cg_ft: float | None = None,
    gear_agl_offset_ft: float = 4.0,
) -> LandingGuidance:
    """Compute final approach & rollout geometry toward OMAL RWY 01 (aim point 0.15 NM past threshold)."""
    along, cross = runway_cross_track_nm(
        lat_deg, lon_deg, OMAL_RWY01_LAT_DEG, OMAL_RWY01_LON_DEG, OMAL_RWY01_TRUE_HDG_DEG
    )
    dist_thr = haversine_nm(lat_deg, lon_deg, OMAL_RWY01_LAT_DEG, OMAL_RWY01_LON_DEG)
    rwy_hdg_err = signed_angle_diff_deg(OMAL_RWY01_TRUE_HDG_DEG, hdg_true_deg)
    rwy_agl = alt_msl_ft - OMAL_RWY01_ELEV_FT
    # Match jaime's virtual PAPI height source: prefer PLANE ALT ABOVE GROUND MINUS CG across all aircraft.
    if alt_agl_minus_cg_ft is not None:
        wheel_agl = max(0.0, alt_agl_minus_cg_ft)
    elif agl_ft is not None:
        wheel_agl = max(0.0, agl_ft - gear_agl_offset_ft)
    else:
        wheel_agl = max(0.0, rwy_agl)

    # Always aim at a point AHEAD on the (extended) runway centerline so intercept_turn_deg
    # never flips to +/-180 deg after passing the 0.15 NM aiming point.
    lead_nm = max(0.35, min(1.0, abs(cross) * 2.5 + 0.35))
    target_along_nm = along + lead_nm
    if target_along_nm >= 0.0:
        tgt_lat, tgt_lon = offset_latlon_nm(
            OMAL_RWY01_LAT_DEG, OMAL_RWY01_LON_DEG, OMAL_RWY01_TRUE_HDG_DEG, target_along_nm
        )
    else:
        inbound_opp = (OMAL_RWY01_TRUE_HDG_DEG + 180.0) % 360.0
        tgt_lat, tgt_lon = offset_latlon_nm(
            OMAL_RWY01_LAT_DEG, OMAL_RWY01_LON_DEG, inbound_opp, abs(target_along_nm)
        )
    intercept_brg = initial_bearing_deg(lat_deg, lon_deg, tgt_lat, tgt_lon)
    intercept_turn = signed_angle_diff_deg(intercept_brg, hdg_true_deg)

    dist_to_aim = max(0.0, 0.15 - along) if along <= 0.15 else 0.0
    gp_alt = OMAL_RWY01_ELEV_FT + dist_to_aim * GLIDE_SLOPE_FT_PER_NM
    gp_err = alt_msl_ft - gp_alt

    # Once actually past the threshold, treat altitude above the runway surface (wheel_agl) as truth
    # so the aircraft never floats down the entire 4,000 m runway chasing MSL threshold offsets.
    if along >= 0.0 and not on_ground:
        gp_err = wheel_agl

    if on_ground and gs_kt < 5.0:
        phase = "stopped"
    elif on_ground:
        phase = "rollout"
    elif wheel_agl <= 25.0 and along >= -0.35:
        phase = "flare"
    elif along >= -1.2 or wheel_agl <= 350.0:
        phase = "short_final"
    else:
        phase = "final_approach"

    return LandingGuidance(
        phase=phase,
        along_track_nm=along,
        cross_track_nm=cross,
        dist_to_thr_nm=dist_thr,
        intercept_turn_deg=intercept_turn,
        rwy_hdg_err_deg=rwy_hdg_err,
        gp_alt_msl_ft=gp_alt,
        gp_error_ft=gp_err,
        rwy_agl_ft=rwy_agl,
        wheel_agl_ft=wheel_agl,
    )
