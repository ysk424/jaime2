"""JAIME2 v0.1 (Student Pilot) main loop, adaptive cadence controller, and CLI."""

from __future__ import annotations

import argparse
from collections.abc import Callable
from pathlib import Path
import queue
import sys
import threading
import time
from typing import Any

from .authority import AuthorityMode, AuthorityMonitor
from .commentary import DEFAULT_SOLO_VOICES_DIR, SoloCommentaryDirector, SoloVoicePlayer
from .config import (
    DEFAULT_DECISION_MODEL,
    DEFAULT_LOG_DIR,
    DEFAULT_MEMORY_DIR,
    DELEGATE_BUTTON,
    MOZA_MTQ_PID,
    MOZA_MTQ_VID,
    RETURN_BUTTON,
    STAGE_ALIASES,
    STAGE_LABELS,
    ImageMode,
    RuntimeConfig,
    VisionFraming,
)
from .control import AxisSlewLimiter
from .decisions import DecisionResult, GeminiDecisionClient, MockDecisionClient
from .experience import ExperienceMemory
from .gemini_key import load_gemini_api_key
from .nav import LandingGuidance, NavGuidance, compute_omal_rwy01_guidance, compute_omal_rwy01_landing_guidance
from .recorder import FlightRecorder
from .sim_io import MockSimIO, SimConnectIO, SimIO
from .telemetry import FlightSnapshot, HistoryBuffer, VestibularInterrupt
from .vision import ForwardVisionCapturer


def signed_heading_error_deg(current_hdg: float, reference_hdg: float) -> float:
    """Return signed heading drift in [-180, +180): positive = drifted right of runway."""
    return ((current_hdg - reference_hdg + 180.0) % 360.0) - 180.0


def parse_stage_arg(raw: str) -> int:
    key = str(raw).strip().lower()
    if key in STAGE_ALIASES:
        return STAGE_ALIASES[key]
    raise argparse.ArgumentTypeError(
        f"不明なステージ指定です: {raw!r} (1|2|3|4|takeoff|a)"
    )


def should_send_image(
    *,
    stage: int,
    image_mode: ImageMode,
    now_t_s: float,
    last_image_t_s: float,
    adaptive_interval_s: float,
    last_terrain_prob: float | None,
    interrupt_reason: str | None,
    on_ground: bool = False,
    agl_ft: float | None = None,
) -> bool:
    """Energy-saving forward-vision policy (no radar/terrain map cheats)."""
    if image_mode == "off":
        return False
    if image_mode == "always":
        return True
    # Adaptive mode: Stage 1, 2, 5 (telemetry nav), and 6 (final/landing) rely purely on instruments
    # so RTT stays ~200 ms with zero timeout spikes (Stage 6 images spiked RTT to 1.4-4.8 s and caused bank divergence).
    if stage in (1, 2, 5, 6):
        return False
    if stage == 4:
        # Watch runway centerline closely on ground roll and liftoff, then thin out above 50 ft AGL to keep RTT fast.
        if on_ground or (agl_ft is not None and agl_ft < 50.0):
            return True
        if interrupt_reason is not None:
            return True
        return (now_t_s - last_image_t_s) >= adaptive_interval_s
    if interrupt_reason is not None:
        return True
    if last_terrain_prob is not None and last_terrain_prob >= 0.45:
        return True
    return (now_t_s - last_image_t_s) >= adaptive_interval_s


def detect_collision(prev_airborne: bool, snap: FlightSnapshot) -> bool:
    """Observe impact events for logging ONLY (never triggers avoidance overrides)."""
    if not prev_airborne or not snap.on_ground:
        return False
    return abs(snap.vs_fpm) > 450.0 or abs(snap.bank_deg) > 25.0 or snap.g_force > 2.2


class Jaime2StudentPilot:
    """Coordinates authority (MOZA 25/26), adaptive Decision 2 loop, experience memory, and recording."""

    def __init__(
        self,
        config: RuntimeConfig,
        *,
        sim_io: SimIO,
        decision_client: Any,
        vision_capturer: ForwardVisionCapturer | None = None,
        recorder: FlightRecorder | None = None,
        voice_player: SoloVoicePlayer | None = None,
        clock_fn: Callable[[], float] = time.monotonic,
        printer: Callable[[str], None] = print,
    ) -> None:
        self.config = config
        self.sim_io = sim_io
        self.decision_client = decision_client
        self.vision_capturer = vision_capturer
        self.recorder = recorder or FlightRecorder(config.log_dir)
        self._clock = clock_fn
        self._print = printer

        self._authority_lock = threading.Lock()
        self._authority: AuthorityMode = "jaime2" if config.start_delegated else "captain"
        self._pending_authority: tuple[AuthorityMode, str] | None = None

        self.history = HistoryBuffer(max_age_s=6.0)
        self.limiter = AxisSlewLimiter()
        self.vestibular = VestibularInterrupt()
        self.experience = ExperienceMemory(
            config.aircraft_override or "unknown",
            config.memory_dir,
        )
        self.experience.load()

        self._t0 = self._clock()
        self._last_step_t = 0.0
        self._next_decision_t = 0.0
        self._last_decision_t: float | None = None
        self._last_image_t = -999.0
        self._last_terrain_prob: float | None = None
        self._last_target_cmd = None
        self._was_airborne = False
        self._collision_logged = False
        self._cmd_queue: queue.Queue[str] = queue.Queue()
        self._last_save_count = len(self.experience.samples)
        self._latest_snapshot: FlightSnapshot | None = None
        self._bumpless_initialized = not config.start_delegated
        self._takeoff_rwy_hdg: float | None = None
        self._takeoff_field_elev_ft: float | None = None
        self._gate_ready_logged = False
        self._touchdown_logged = False
        self._stopped_logged = False
        self._prev_vs_fpm = 0.0
        self._prev_ias_kt = 0.0
        self._last_flap_t = -999.0
        self._skim_idle_since: float | None = None
        self.voice = voice_player or SoloVoicePlayer(
            config.voices_dir,
            enabled=config.voice_enabled,
            on_log=self._emit,
        )
        self.commentary = SoloCommentaryDirector(self.voice)

    @property
    def authority(self) -> AuthorityMode:
        with self._authority_lock:
            return self._authority

    def request_authority(self, mode: AuthorityMode, reason: str) -> None:
        """Thread-safe authority switch request (called by MOZA 25/26 monitor or console)."""
        with self._authority_lock:
            self._pending_authority = (mode, reason)

    def enqueue_console_command(self, line: str) -> None:
        self._cmd_queue.put(line)

    def _emit(self, msg: str) -> None:
        if not self.config.quiet:
            self._print(msg)

    def _capture_takeoff_reference(self, snap: FlightSnapshot) -> None:
        self._takeoff_rwy_hdg = snap.hdg_mag_deg
        self._takeoff_field_elev_ft = snap.alt_msl_ft
        self._emit(
            f"[TAKEOFF] 滑走路基準を記録しました: rwy_hdg={snap.hdg_mag_deg:03.0f}° elev={snap.alt_msl_ft:.0f}ft"
        )
        self.recorder.record_event(
            "takeoff_ref",
            snap.t_s,
            rwy_hdg_deg=round(snap.hdg_mag_deg, 1),
            field_elev_ft=round(snap.alt_msl_ft, 1),
        )

    def _build_stage_context(
        self, snap: FlightSnapshot
    ) -> tuple[str | None, float | None, NavGuidance | None, LandingGuidance | None]:
        if self.config.stage == 4:
            if self._takeoff_rwy_hdg is None:
                self._capture_takeoff_reference(snap)
            rwy_hdg = self._takeoff_rwy_hdg if self._takeoff_rwy_hdg is not None else snap.hdg_mag_deg
            elev = self._takeoff_field_elev_ft if self._takeoff_field_elev_ft is not None else snap.alt_msl_ft
            hdg_err = signed_heading_error_deg(snap.hdg_mag_deg, rwy_hdg)
            alt_gain = snap.alt_msl_ft - elev
            ctx = (
                f"TO rwy_hdg={rwy_hdg:03.0f} hdg_err={hdg_err:+.1f}deg "
                f"elev={elev:.0f}ft alt_gain={alt_gain:+.0f}ft on_gnd={int(snap.on_ground)}"
            )
            return ctx, hdg_err, None, None
        if self.config.stage == 5:
            nav = compute_omal_rwy01_guidance(
                lat_deg=snap.lat_deg,
                lon_deg=snap.lon_deg,
                hdg_true_deg=snap.hdg_true_deg,
                alt_msl_ft=snap.alt_msl_ft,
            )
            return nav.format_compact(), None, nav, None
        if self.config.stage == 6:
            lnd = compute_omal_rwy01_landing_guidance(
                lat_deg=snap.lat_deg,
                lon_deg=snap.lon_deg,
                hdg_true_deg=snap.hdg_true_deg,
                alt_msl_ft=snap.alt_msl_ft,
                on_ground=snap.on_ground,
                gs_kt=snap.gs_kt,
                agl_ft=snap.agl_ft,
                alt_agl_minus_cg_ft=snap.alt_agl_minus_cg_ft,
            )
            ctx = lnd.format_compact()
            if not snap.on_ground and lnd.along_track_nm >= 0.0 and lnd.wheel_agl_ft <= 15.0 and snap.throttle_pct <= 10.0:
                if self._skim_idle_since is None:
                    self._skim_idle_since = snap.t_s
                skim_s = snap.t_s - self._skim_idle_since
                ctx += f" IDLE_SKIM={skim_s:.1f}s"
                if skim_s >= 4.5 and snap.flaps_index > 0:
                    ctx += " RETRACT_FLAPS_TO_SETTLE!"
            else:
                self._skim_idle_since = None
            return ctx, None, None, lnd
        return None, None, None, None

    def _apply_pending_authority(self, snap: FlightSnapshot) -> None:
        with self._authority_lock:
            req = self._pending_authority
            self._pending_authority = None
        if req is None:
            return
        new_mode, reason = req
        with self._authority_lock:
            if self._authority == new_mode:
                return
            self._authority = new_mode

        self.recorder.record_event("authority", snap.t_s, mode=new_mode, reason=reason)
        if new_mode == "jaime2":
            # Bumpless takeover: inherit current throttle and neutral stick.
            bumpless = snap.current_bumpless_command()
            self.limiter.reset(bumpless)
            self._bumpless_initialized = True
            self._last_target_cmd = bumpless
            self._next_decision_t = snap.t_s
            self._last_decision_t = None
            self._last_terrain_prob = None
            self.vestibular.arm(snap)
            if self.config.stage == 4:
                self._capture_takeoff_reference(snap)
            self._emit(f"[AUTH] 操縦権 -> JAIME2 ({reason}) | 初期引き継ぎ {bumpless.format_short()}")
            self.commentary.on_authority("jaime2", snap.t_s)
        else:
            self._last_target_cmd = None
            self._emit(f"[AUTH] 操縦権 -> 機長 ({reason}) | 3軸送信を即停止しました")
            self.commentary.on_authority("captain", snap.t_s)

    def _process_console_commands(self, t_s: float) -> bool:
        """Process operator commands; returns True when quit was requested."""
        while True:
            try:
                raw = self._cmd_queue.get_nowait()
            except queue.Empty:
                return False
            cmd = raw.strip()
            if not cmd:
                continue
            low = cmd.lower()
            if low in ("quit", "exit", "q"):
                return True
            if low in ("take", "delegate", "jaime2"):
                self.request_authority("jaime2", "console")
            elif low in ("release", "return", "captain"):
                self.request_authority("captain", "console")
            elif low.startswith("stage "):
                parts = low.split()
                if len(parts) == 2 and parts[1] in STAGE_ALIASES:
                    self.config.stage = STAGE_ALIASES[parts[1]]
                    if self.config.stage == 4:
                        self._takeoff_rwy_hdg = None
                        self._takeoff_field_elev_ft = None
                    if self.config.stage == 5:
                        self._gate_ready_logged = False
                    if self.config.stage == 6:
                        self._touchdown_logged = False
                        self._stopped_logged = False
                        self._skim_idle_since = None
                    self.recorder.record_event("stage", t_s, stage=self.config.stage)
                    self._emit(f"[STAGE] -> {STAGE_LABELS[self.config.stage]}")
            elif low.startswith("img "):
                mode = low.split(maxsplit=1)[1].strip()
                if mode in ("off", "adaptive", "always"):
                    self.config.image_mode = mode  # type: ignore[assignment]
                    self._emit(f"[VISION] image_mode -> {mode}")
                elif mode in ("crop", "full"):
                    self.config.vision_framing = mode  # type: ignore[assignment]
                    if self.vision_capturer is not None:
                        self.vision_capturer.framing = mode  # type: ignore[assignment]
                    self._emit(f"[VISION] framing -> {mode}")
            elif low == "status":
                snap = self._latest_snapshot
                s_txt = snap.format_compact() if snap else "(no telemetry)"
                self._emit(
                    f"[STATUS] auth={self.authority} stage={self.config.stage} "
                    f"mission={self.config.mission!r} img={self.config.image_mode}/{self.config.vision_framing} "
                    f"exp={len(self.experience.samples)} | {s_txt}"
                )
            else:
                self.config.mission = cmd
                self.recorder.record_event("mission", t_s, mission=cmd)
                self._next_decision_t = t_s  # Wake up to react to the Captain's new instruction.
                self._emit(f"[MISSION] -> {cmd!r}")

    def step_once(self) -> tuple[bool, DecisionResult | None]:
        """Execute one tick of telemetry, authority handling, adaptive decision, and 3-axis output.

        Returns (should_quit, decision_or_none).
        """
        t_s = self._clock() - self._t0
        if self._process_console_commands(t_s):
            return True, None

        snap = self.sim_io.read_snapshot(t_s)
        if snap is None:
            return False, None
        self._latest_snapshot = snap

        if self.config.aircraft_override is None and snap.aircraft != self.experience.aircraft_title:
            self.experience.switch_aircraft(snap.aircraft)
            self._last_save_count = len(self.experience.samples)
            self._emit(f"[AIRCRAFT] {snap.aircraft} (既存経験 {len(self.experience.samples)} 件)")

        self._apply_pending_authority(snap)
        if not self._bumpless_initialized and self.authority == "jaime2":
            bumpless = snap.current_bumpless_command()
            self.limiter.reset(bumpless)
            self._last_target_cmd = bumpless
            self.vestibular.arm(snap)
            self._bumpless_initialized = True

        # Observe touchdown / rollout stop / impact events passively (NO terrain rescue).
        if not snap.on_ground and snap.agl_ft > 30.0:
            self._was_airborne = True
            self._collision_logged = False
            self._touchdown_logged = False
            self._stopped_logged = False
        elif self.config.stage == 6 and self._was_airborne and snap.on_ground and not self._touchdown_logged:
            self._touchdown_logged = True
            lnd_td = compute_omal_rwy01_landing_guidance(
                lat_deg=snap.lat_deg,
                lon_deg=snap.lon_deg,
                hdg_true_deg=snap.hdg_true_deg,
                alt_msl_ft=snap.alt_msl_ft,
                on_ground=True,
                gs_kt=snap.gs_kt,
                agl_ft=snap.agl_ft,
                alt_agl_minus_cg_ft=snap.alt_agl_minus_cg_ft,
            )
            self.recorder.record_event(
                "touchdown",
                t_s,
                vs_fpm=round(self._prev_vs_fpm, 0),
                ias_kt=round(self._prev_ias_kt, 1),
                bank_deg=round(snap.bank_deg, 1),
                cross_nm=round(lnd_td.cross_track_nm, 3),
                along_nm=round(lnd_td.along_track_nm, 3),
            )
            self._emit(
                f"[TOUCHDOWN] VS={self._prev_vs_fpm:+.0f}fpm IAS={self._prev_ias_kt:.0f}kt "
                f"B={snap.bank_deg:+.1f}° XTRK={lnd_td.cross_track_nm:+.2f}NM along={lnd_td.along_track_nm:+.2f}NM"
            )
            self.commentary.on_touchdown(self._prev_vs_fpm, t_s)
        elif detect_collision(self._was_airborne, snap) and not self._collision_logged:
            self._collision_logged = True
            self.recorder.record_event(
                "collision",
                t_s,
                vs_fpm=round(snap.vs_fpm, 0),
                bank_deg=round(snap.bank_deg, 1),
                g_force=round(snap.g_force, 2),
            )
            self._emit(f"[COLLISION] 衝突を検知しました（観察記録済み | VS={snap.vs_fpm:+.0f} B={snap.bank_deg:+.1f}）")
        if self.config.stage == 6 and snap.on_ground and self._touchdown_logged and snap.gs_kt < 5.0 and not self._stopped_logged:
            self._stopped_logged = True
            self.recorder.record_event("stopped", t_s, alt_msl_ft=round(snap.alt_msl_ft, 0))
            self._emit("[STOPPED] OMAL RWY01 滑走停止しました！")
            self.commentary.on_stopped(t_s)
        self._prev_vs_fpm = snap.vs_fpm
        self._prev_ias_kt = snap.ias_kt

        self.experience.update(snap)
        if len(self.experience.samples) - self._last_save_count >= 15:
            self.experience.save()
            self._last_save_count = len(self.experience.samples)

        dt_step = max(0.0, t_s - self._last_step_t)
        self._last_step_t = t_s

        current_auth = self.authority
        if current_auth != "jaime2":
            self.history.push(snap, None)
            return False, None

        interrupt_reason = self.vestibular.check(snap)
        due = t_s >= self._next_decision_t or interrupt_reason is not None
        decision: DecisionResult | None = None

        if due:
            use_img = self.vision_capturer is not None and should_send_image(
                stage=self.config.stage,
                image_mode=self.config.image_mode,
                now_t_s=t_s,
                last_image_t_s=self._last_image_t,
                adaptive_interval_s=self.config.adaptive_image_interval_s,
                last_terrain_prob=self._last_terrain_prob,
                interrupt_reason=interrupt_reason,
                on_ground=snap.on_ground,
                agl_ft=snap.agl_ft,
            )
            vision = None
            if use_img and self.vision_capturer is not None:
                try:
                    vision = self.vision_capturer.capture(self.config.vision_framing)
                    self._last_image_t = t_s
                except Exception as exc:
                    self.recorder.record_event("vision_error", t_s, error=str(exc))

            hist_text = self.history.format_recent_table(t_s)
            exp_hint = self.experience.summarize_for_prompt(snap)
            stage_ctx, hdg_err, nav, lnd = self._build_stage_context(snap)

            # Seamless Solo Flight progression: Stage A (4) -> Stage B (5) -> Stage C/D (6)
            if self.config.solo_mode:
                if self.config.stage == 4 and not snap.on_ground:
                    elev = self._takeoff_field_elev_ft if self._takeoff_field_elev_ft is not None else snap.alt_msl_ft
                    if (snap.alt_msl_ft - elev) >= 600.0:
                        self.config.stage = 5
                        self._gate_ready_logged = False
                        self.recorder.record_event("stage", t_s, stage=5, reason="solo_auto_climb_complete")
                        self._emit("[SOLO] 安全高度到達 (+600ft) -> Stage B (OMAL RWY01 航法) へ自動移行！")
                        self.commentary.on_stage_transition(5, t_s)
                        stage_ctx, hdg_err, nav, lnd = self._build_stage_context(snap)
                elif self.config.stage == 5 and nav is not None:
                    on_approach_gate = nav.gate_ready or (
                        nav.along_track_nm >= -3.2
                        and abs(nav.cross_track_nm) <= 0.25
                        and abs(nav.rwy_hdg_err_deg) <= 15.0
                    ) or nav.along_track_nm >= -2.5
                    if on_approach_gate:
                        self.config.stage = 6
                        self._touchdown_logged = False
                        self._stopped_logged = False
                        self._skim_idle_since = None
                        self.recorder.record_event("stage", t_s, stage=6, reason="solo_auto_gate_reached")
                        self._emit("[SOLO] ファイナルゲート到達 -> Stage C/D (OMAL RWY01 着陸) へ自動移行！")
                        self.commentary.on_stage_transition(6, t_s)
                        stage_ctx, hdg_err, nav, lnd = self._build_stage_context(snap)

            if nav is not None and nav.gate_ready and not self._gate_ready_logged:
                self._gate_ready_logged = True
                self.recorder.record_event(
                    "gate_ready",
                    t_s,
                    along_nm=round(nav.along_track_nm, 2),
                    cross_nm=round(nav.cross_track_nm, 2),
                    rwy_hdg_err_deg=round(nav.rwy_hdg_err_deg, 1),
                    alt_msl_ft=round(snap.alt_msl_ft, 0),
                )
                self._emit(
                    f"[GATE READY] OMAL RWY01 着陸可能エリア到達！"
                    f" D={nav.dist_to_thr_nm:.1f}NM XTRK={nav.cross_track_nm:+.2f}NM "
                    f"rwyErr={nav.rwy_hdg_err_deg:+.0f}° ALT={snap.alt_msl_ft:.0f}ft"
                )

            try:
                decision = self.decision_client.decide(
                    stage=self.config.stage,
                    mission=self.config.mission,
                    snapshot=snap,
                    history_table=hist_text,
                    experience_hint=exp_hint,
                    vision=vision,
                    takeoff_context=stage_ctx,
                )
            except Exception as exc:
                self.recorder.record_event("api_error", t_s, error=str(exc))
                self._next_decision_t = t_s + 1.0
                self._emit(f"[API ERR] {exc} (1.0s後に再試行)")
                self.history.push(snap, self.limiter.current)
                return False, None

            # If Captain reclaimed control while API call was in flight, DO NOT send any axis event.
            if self.authority != "jaime2":
                self.history.push(snap, None)
                return False, decision

            actual_dt = (t_s - self._last_decision_t) if self._last_decision_t is not None else 0.0
            self._last_decision_t = t_s
            self._last_target_cmd = decision.target_command
            self._last_terrain_prob = decision.terrain_ahead_prob
            self._next_decision_t = t_s + decision.next_check_in_s
            self.vestibular.arm(snap)

            sent_cmd = self.limiter.step_toward(decision.target_command, max(dt_step, 0.15))
            # In Stage 6, only use rudder close to the runway (<= 80 ft wheelAGL or on ground) to prevent cross-controlled bank oscillation on approach.
            use_rudder = self.config.stage == 4 or (
                self.config.stage == 6 and (snap.on_ground or (lnd is not None and lnd.wheel_agl_ft <= 80.0))
            )
            self.sim_io.send_axes(sent_cmd, include_rudder=use_rudder)
            # Brakes are strictly ground-only in Stage C/D (Stage 6).
            if self.config.stage == 6 and snap.on_ground and decision.brake_cmd in ("light", "firm"):
                self.sim_io.apply_brakes(decision.brake_cmd)
                self.recorder.record_event("brake", t_s, level=decision.brake_cmd, gs_kt=round(snap.gs_kt, 1))
            if decision.flaps_cmd != "hold" and (t_s - self._last_flap_t) >= 2.5:
                flap_target_map = {"up": 0, "flap_1": 1, "flap_2": 2, "flap_3": 3}
                should_send_flap = True
                if decision.flaps_cmd in flap_target_map:
                    tgt_idx = flap_target_map[decision.flaps_cmd]
                    if snap.flaps_index == tgt_idx:
                        should_send_flap = False
                    elif self.config.stage == 6 and snap.on_ground and tgt_idx > snap.flaps_index:
                        should_send_flap = False
                elif decision.flaps_cmd in ("up", "step_up") and snap.flaps_index <= 0:
                    should_send_flap = False
                elif decision.flaps_cmd == "step_down" and (snap.flaps_pct >= 99.0 or (self.config.stage == 6 and snap.on_ground)):
                    should_send_flap = False
                if should_send_flap:
                    self._last_flap_t = t_s
                    flap_info = self.sim_io.set_flaps(decision.flaps_cmd, current_index=snap.flaps_index)
                    self.recorder.record_event(
                        "flaps",
                        t_s,
                        action=decision.flaps_cmd,
                        prev_index=snap.flaps_index,
                        prev_pct=snap.flaps_pct,
                        **flap_info,
                    )
                    self._emit(f"[FLAP] {decision.flaps_cmd} from {snap.flaps_pct:.0f}%(#{snap.flaps_index}) -> {flap_info}")
                    self.commentary.on_flaps(decision.flaps_cmd, t_s)
            self.commentary.tick(
                t_s=t_s,
                stage=self.config.stage,
                snap=snap,
                nav=nav,
                lnd=lnd,
                takeoff_phase=decision.takeoff_phase,
            )
            self.experience.record_action(snap, sent_cmd)
            self.history.push(snap, sent_cmd)

            nav_tag = (
                f" {nav.phase} D={nav.dist_to_thr_nm:.1f}NM turn={nav.heading_error_deg:+.0f} X={nav.cross_track_nm:+.2f} dA={nav.alt_error_ft:+.0f}"
                if nav is not None
                else (
                    f" {lnd.phase} along={lnd.along_track_nm:+.2f} X={lnd.cross_track_nm:+.2f} gp={lnd.gp_error_ft:+.0f} wAGL={lnd.wheel_agl_ft:.1f}"
                    if lnd is not None
                    else ""
                )
            )
            nav_dict = (
                {
                    "phase": nav.phase,
                    "target_bearing_deg": round(nav.target_bearing_deg, 1),
                    "heading_error_deg": round(nav.heading_error_deg, 1),
                    "dist_to_gate_nm": round(nav.dist_to_gate_nm, 2),
                    "dist_to_thr_nm": round(nav.dist_to_thr_nm, 2),
                    "along_track_nm": round(nav.along_track_nm, 2),
                    "cross_track_nm": round(nav.cross_track_nm, 2),
                    "rwy_hdg_err_deg": round(nav.rwy_hdg_err_deg, 1),
                    "target_alt_msl_ft": round(nav.target_alt_msl_ft, 0),
                    "alt_error_ft": round(nav.alt_error_ft, 0),
                    "gate_ready": nav.gate_ready,
                }
                if nav is not None
                else (
                    {
                        "phase": lnd.phase,
                        "along_track_nm": round(lnd.along_track_nm, 2),
                        "cross_track_nm": round(lnd.cross_track_nm, 3),
                        "dist_to_thr_nm": round(lnd.dist_to_thr_nm, 2),
                        "intercept_turn_deg": round(lnd.intercept_turn_deg, 1),
                        "rwy_hdg_err_deg": round(lnd.rwy_hdg_err_deg, 1),
                        "gp_alt_msl_ft": round(lnd.gp_alt_msl_ft, 0),
                        "gp_error_ft": round(lnd.gp_error_ft, 0),
                        "rwy_agl_ft": round(lnd.rwy_agl_ft, 0),
                        "wheel_agl_ft": round(lnd.wheel_agl_ft, 1),
                    }
                    if lnd is not None
                    else None
                )
            )
            self.recorder.record_decision(
                t_s=t_s,
                stage=self.config.stage,
                mission=self.config.mission,
                authority=current_auth,
                snapshot=snap,
                decision=decision,
                sent_command=sent_cmd,
                actual_dt_s=actual_dt,
                interrupt_reason=interrupt_reason,
                nav=nav_dict,
            )

            img_tag = f" img:{decision.image_framing}" if decision.used_image else ""
            int_tag = f" INT:{interrupt_reason}" if interrupt_reason else ""
            terr_tag = f" TERR={decision.terrain_ahead_prob:.2f}" if decision.terrain_ahead_prob is not None else ""
            act_tag = f" ACT={decision.terrain_action}" if decision.terrain_action and decision.terrain_action != "none" else ""
            to_tag = f" PH={decision.takeoff_phase}" if decision.takeoff_phase else ""
            err_tag = f" dH={hdg_err:+.1f}" if hdg_err is not None else ""
            flp_tag = f" FLP={decision.flaps_cmd}" if decision.flaps_cmd != "hold" else ""
            brk_tag = f" BRK={decision.brake_cmd}" if decision.brake_cmd != "none" else ""
            self._emit(
                f"[J2] t={t_s:5.1f}s S{self.config.stage} | next={decision.next_check_in_s:.1f}s "
                f"rtt={decision.rtt_ms:.0f}ms tok={decision.input_tokens}{img_tag}{int_tag}{terr_tag}{act_tag}{to_tag}{err_tag}{flp_tag}{brk_tag}{nav_tag} | "
                f"{sent_cmd.format_short(show_rudder=use_rudder)} | IAS={snap.ias_kt:.0f} ALT={snap.alt_msl_ft:.0f} B={snap.bank_deg:+.1f} F={snap.flaps_pct:.0f}%"
            )
            return False, decision

        # Between decisions: smoothly continue toward last target at physical hand speed (no PID).
        if self._last_target_cmd is not None:
            sent_cmd = self.limiter.step_toward(self._last_target_cmd, dt_step)
            between_rudder = self.config.stage == 4 or (
                self.config.stage == 6 and (snap.on_ground or snap.wheel_agl_ft() <= 80.0)
            )
            self.sim_io.send_axes(sent_cmd, include_rudder=between_rudder)
            self.history.push(snap, sent_cmd)
        else:
            self.history.push(snap, None)
        return False, None

    def run(self, *, tick_sleep_s: float = 0.08) -> str:
        start_t = self._clock()
        self.recorder.record_event(
            "session_start",
            0.0,
            model=self.config.model,
            stage=self.config.stage,
            mission=self.config.mission,
            image_mode=self.config.image_mode,
            vision_framing=self.config.vision_framing,
            mock_sim=self.config.mock_sim,
            mock_ai=self.config.mock_ai,
        )
        try:
            while True:
                elapsed = self._clock() - start_t
                if self.config.duration_s is not None and elapsed >= self.config.duration_s:
                    break
                should_quit, _ = self.step_once()
                if should_quit:
                    break
                time.sleep(max(0.01, tick_sleep_s))
        except KeyboardInterrupt:
            pass
        finally:
            self.experience.save()
            elapsed = self._clock() - start_t
            summary = self.recorder.stats.summary_text(elapsed)
            self.recorder.record_event("session_end", elapsed, log_path=str(self.recorder.path))
            self.recorder.close()
        return summary


# Extended key second codes returned by Windows msvcrt.getwch() after prefix '\x00' or '\xe0'.
_WIN_ARROW_TO_COMMAND: dict[str, str] = {
    "H": "climb",    # Up arrow
    "P": "descend",  # Down arrow
    "K": "left",     # Left arrow
    "M": "right",    # Right arrow
}


def map_keypress_to_command(key: str, ext_key: str | None = None) -> str | None:
    """Translate a single console keypress (or Windows arrow escape pair) into a JAIME2 command."""
    if key in ("\x00", "\xe0") and ext_key is not None:
        return _WIN_ARROW_TO_COMMAND.get(ext_key)
    if key == " ":
        return "straight"
    if key == "\x03":  # Ctrl+C
        return "quit"
    low = key.lower()
    mapping = {
        "1": "stage 1",
        "2": "stage 2",
        "3": "stage 3",
        "4": "stage 4",
        "5": "stage 5",
        "6": "stage 6",
        "q": "quit",
        "s": "status",
        "t": "take",
        "r": "release",
        "i": "img_cycle",
        "f": "framing_cycle",
    }
    return mapping.get(low)


def _start_stdin_reader(pilot: Jaime2StudentPilot, stop_event: threading.Event) -> threading.Thread:
    """Use instant single-key arrow control on Windows interactive consoles; fallback to line input."""
    use_msvcrt = False
    try:
        import msvcrt

        use_msvcrt = sys.stdin.isatty()
    except ImportError:
        msvcrt = None  # type: ignore[assignment]

    if use_msvcrt and msvcrt is not None:
        def _key_reader() -> None:
            while not stop_event.is_set():
                if not msvcrt.kbhit():
                    time.sleep(0.03)
                    continue
                ch = msvcrt.getwch()
                ext = msvcrt.getwch() if ch in ("\x00", "\xe0") else None
                mapped = map_keypress_to_command(ch, ext)
                if mapped is None:
                    continue
                if mapped == "img_cycle":
                    order = ("off", "adaptive", "always")
                    nxt = order[(order.index(pilot.config.image_mode) + 1) % len(order)]
                    pilot.enqueue_console_command(f"img {nxt}")
                elif mapped == "framing_cycle":
                    nxt = "full" if pilot.config.vision_framing == "crop" else "crop"
                    pilot.enqueue_console_command(f"img {nxt}")
                else:
                    pilot.enqueue_console_command(mapped)

        th = threading.Thread(target=_key_reader, name="jaime2-keys", daemon=True)
        th.start()
        return th

    def _reader() -> None:
        while not stop_event.is_set():
            try:
                line = sys.stdin.readline()
            except Exception:
                return
            if not line:
                return
            pilot.enqueue_console_command(line)

    th = threading.Thread(target=_reader, name="jaime2-console", daemon=True)
    th.start()
    return th


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="JAIME2 v0.1 — Student Pilot (Gemini Decision 2, 3-axis only)")
    p.add_argument(
        "--stage",
        type=parse_stage_arg,
        default=1,
        help="実験ステージ (1:直進 / 2:旋回 / 3:山回避 / 4|a|takeoff:離陸 / 5|b|gate:航法 / 6|c|d|landing:着陸 / solo|e:通しソロ)",
    )
    p.add_argument("--solo", action="store_true", help="OMAK RWY15 -> OMAL RWY01 通しソロフライト（自動遷移＋英語コパイロット音声）")
    p.add_argument("--voice", action="store_true", help="事前録音した英語コパイロット音声を有効化")
    p.add_argument("--no-voice", action="store_true", help="英語コパイロット音声を無効化")
    p.add_argument("--voices-dir", type=Path, default=DEFAULT_SOLO_VOICES_DIR, help="事前録音 WAV フォルダ (既定: voices/solo)")
    p.add_argument("--mission", default="straight", help="初期ミッション指示 (例: straight, right, left, climb)")
    p.add_argument("--model", default=DEFAULT_DECISION_MODEL, help=f"Decision モデル (既定: {DEFAULT_DECISION_MODEL})")
    p.add_argument(
        "--image-mode",
        choices=("off", "adaptive", "always"),
        default="adaptive",
        help="前方画像モード (既定: adaptive = Stage 3 のみ間引き送信)",
    )
    p.add_argument(
        "--framing",
        choices=("crop", "full"),
        default="crop",
        help="前方画像の切り出し (既定: crop = 風防正面トリミング / full = 画面全体縮小)",
    )
    p.add_argument("--monitor", type=int, default=1, help="キャプチャ対象モニター番号 (既定: 1)")
    p.add_argument("--img-interval", type=float, default=2.0, help="adaptive 時の通常画像間隔秒 (既定: 2.0)")
    p.add_argument("--vid", type=lambda s: int(s, 0), default=MOZA_MTQ_VID, help=f"MOZA HID VID (既定: 0x{MOZA_MTQ_VID:04X})")
    p.add_argument("--pid", type=lambda s: int(s, 0), default=MOZA_MTQ_PID, help=f"MOZA HID PID (既定: 0x{MOZA_MTQ_PID:04X})")
    p.add_argument("--delegate-btn", type=int, default=DELEGATE_BUTTON, help=f"操縦委譲ボタン (既定: {DELEGATE_BUTTON})")
    p.add_argument("--return-btn", type=int, default=RETURN_BUTTON, help=f"操縦返却ボタン (既定: {RETURN_BUTTON})")
    p.add_argument("--no-hid", action="store_true", help="MOZA HID 監視を無効化（コンソール操作のみ）")
    p.add_argument("--start-delegated", action="store_true", help="開始直後から JAIME2 に委譲（--mock テスト用）")
    p.add_argument("--mock", action="store_true", help="MSFS と Gemini API の両方をオフライン Mock で実行")
    p.add_argument("--mock-sim", action="store_true", help="MSFS のみオフライン Mock で実行")
    p.add_argument("--mock-ai", action="store_true", help="Gemini Decision 2 のみ Mock で実行")
    p.add_argument("--duration", type=float, default=None, help="自動終了する秒数（省略時は quit / Ctrl+C まで）")
    p.add_argument("--dll-path", default=None, help="SimConnect.dll の明示パス")
    p.add_argument("--log-dir", type=Path, default=DEFAULT_LOG_DIR, help="JSONL ログ出力先")
    p.add_argument("--memory-dir", type=Path, default=DEFAULT_MEMORY_DIR, help="機体経験メモリ保存先")
    return p


def main(argv: list[str] | None = None) -> int:
    raw_argv = list(sys.argv[1:] if argv is None else argv)
    args = build_arg_parser().parse_args(raw_argv)
    # Recognize --solo OR --stage solo / --stage e
    stage_raw_is_solo = False
    for i, tok in enumerate(raw_argv):
        if tok == "--stage" and i + 1 < len(raw_argv) and raw_argv[i + 1].strip().lower() in ("solo", "e"):
            stage_raw_is_solo = True
        elif tok.startswith("--stage=") and tok.split("=", 1)[1].strip().lower() in ("solo", "e"):
            stage_raw_is_solo = True
    solo_mode = bool(args.solo or stage_raw_is_solo)
    stage = 4 if args.solo else args.stage
    voice_enabled = False if args.no_voice else bool(args.voice or solo_mode)
    config = RuntimeConfig(
        model=args.model,
        stage=stage,
        mission=args.mission,
        image_mode=args.image_mode,
        vision_framing=args.framing,
        monitor_index=args.monitor,
        adaptive_image_interval_s=max(0.3, float(args.img_interval)),
        mock_sim=bool(args.mock or args.mock_sim),
        mock_ai=bool(args.mock or args.mock_ai),
        no_hid=bool(args.no_hid),
        start_delegated=bool(args.start_delegated),
        vid=args.vid,
        pid=args.pid,
        delegate_button=args.delegate_btn,
        return_button=args.return_btn,
        log_dir=args.log_dir,
        memory_dir=args.memory_dir,
        voices_dir=args.voices_dir,
        solo_mode=solo_mode,
        voice_enabled=voice_enabled,
        dll_path=args.dll_path,
        duration_s=args.duration,
    )

    sim_io: SimIO
    if config.mock_sim:
        sim_io = MockSimIO()
        print("[SIM] Offline MockSimIO を使用します")
    else:
        sim_io = SimConnectIO(dll_path=config.dll_path)
        print("[SIM] MSFS 2024 SimConnect に接続しました（3軸のみ送信）")

    if config.mock_ai:
        decision_client: Any = MockDecisionClient(
            min_interval_s=config.min_interval_s,
            max_interval_s=config.max_interval_s,
        )
        print("[AI ] Offline MockDecisionClient を使用します")
    else:
        api_key = load_gemini_api_key()
        decision_client = GeminiDecisionClient(
            api_key,
            model=config.model,
            timeout_s=config.api_timeout_s,
            min_interval_s=config.min_interval_s,
            max_interval_s=config.max_interval_s,
        )
        print(f"[AI ] Gemini Decisions API ({config.model}) 準備完了")

    vision: ForwardVisionCapturer | None = None
    if config.image_mode != "off" and not (config.mock_sim and config.mock_ai):
        vision = ForwardVisionCapturer(
            monitor_index=config.monitor_index,
            framing=config.vision_framing,
            crop_box=config.crop_box,
            max_width=config.image_max_width,
            max_height=config.image_max_height,
            jpeg_quality=config.image_quality,
        )

    recorder = FlightRecorder(config.log_dir)
    pilot = Jaime2StudentPilot(
        config,
        sim_io=sim_io,
        decision_client=decision_client,
        vision_capturer=vision,
        recorder=recorder,
    )

    hid_monitor: AuthorityMonitor | None = None
    if not config.no_hid:
        try:
            hid_monitor = AuthorityMonitor(
                vid=config.vid,
                pid=config.pid,
                delegate_button=config.delegate_button,
                return_button=config.return_button,
                on_change=pilot.request_authority,
            )
            init_btn_mode = hid_monitor.start()
            print(
                f"[HID] {hid_monitor.product_name} 監視開始 "
                f"(Btn {config.delegate_button}=委譲 / Btn {config.return_button}=返却)"
            )
            if init_btn_mode == "jaime2" and not config.start_delegated:
                print(
                    f"[HID] 現在 Btn {config.delegate_button} 側です。安全のため機長保持で開始します。"
                    f"一度 {config.return_button} へ戻してから {config.delegate_button} へ入れてください。"
                )
        except OSError as exc:
            print(f"[HID] MOZA デバイスを開けませんでした ({exc})。コンソール take / release を使用できます。")

    stop_console = threading.Event()
    _start_stdin_reader(pilot, stop_console)

    if config.voice_enabled:
        present, total = pilot.voice.available_count()
        print(f"[VOICE] English Solo Co-pilot ready: {present}/{total} clips ({config.voices_dir})")
        pilot.voice.start()
        if present > 0:
            pilot.commentary.on_ready()

    solo_tag = " [SOLO AUTO 4->5->6]" if config.solo_mode else ""
    print(
        f"[READY] JAIME2 v0.1 (Student Pilot) | stage={STAGE_LABELS[config.stage]}{solo_tag} "
        f"| mission={config.mission!r} | auth={pilot.authority}\n"
        f"        矢印キー(即時): ←左旋回 / →右旋回 / ↑上昇 / ↓降下 / Space直進\n"
        f"        その他(即時): 1-6:Stage(4=離陸/5=ゲート/6=着陸) / i:画像モード / f:crop↔full / t:委譲 / r:返却 / s:状態 / q:終了\n"
        f"        ログ: {recorder.path}"
    )

    try:
        summary = pilot.run()
    finally:
        stop_console.set()
        if hid_monitor is not None:
            hid_monitor.stop()
        pilot.voice.stop()
        sim_io.close()

    print(summary)
    print(f"  experience_file : {pilot.experience.path} ({len(pilot.experience.samples)} samples)")
    print(f"  log_file        : {recorder.path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
