"""Pre-recorded bright English co-pilot commentary for JAIME2 Solo Flight (YouTube-ready, ALPA-friendly)."""

from __future__ import annotations

from pathlib import Path
import queue
import threading
from typing import Callable

from .nav import LandingGuidance, NavGuidance
from .telemetry import FlightSnapshot

DEFAULT_SOLO_VOICES_DIR = Path("voices") / "solo"
DEFAULT_TTS_MODEL = "gemini-2.5-flash-preview-tts"
DEFAULT_VOICE_NAME = "Despina"

# Every line is bright, upbeat, professional English ATC-style phrasing addressing the Captain frequently.
SOLO_VOICE_SCRIPTS: dict[str, str] = {
    # Pre-flight / Delegate
    "solo_ready": (
        "Good day, Captain! Flight controls are checked and ready. "
        "Whenever you're set, flip switch twenty-five and I'll fly us from Al Ain Airport over to Al Ain International."
    ),
    "takeoff_handover": (
        "I have the flight controls, Captain! Lined up on Runway One-Five. "
        "Powered by Gemini Decision Two, let's go fly!"
    ),
    # Stage A — Takeoff & Initial Climb
    "takeoff_power": (
        "Advancing throttle smoothly to full power, Captain. "
        "Engine instruments are in the green, tracking centerline with rudder."
    ),
    "takeoff_accel": (
        "Airspeed is alive, Captain! Runway One-Five centerline looks sharp."
    ),
    "takeoff_rotate": (
        "Rotating now, Captain! Easy back pressure, nose coming up smoothly."
    ),
    "takeoff_positive": (
        "Positive rate, Captain! We are airborne off Runway One-Five!"
    ),
    "takeoff_flaps_up": (
        "Safe climb speed reached, Captain. Retracting flaps now and accelerating smoothly."
    ),
    "takeoff_climb_chatter": (
        "Steady climb out of Al Ain Airport, Captain. "
        "No autopilot, no G3000 guidance—just real-time AI decisions on the stick, rudder, and throttle."
    ),
    # Stage B — Navigation & Cruise to OMAL RWY 01 Gate
    "nav_start": (
        "Safe altitude reached, Captain! Handing over to navigation mode for Al Ain International, Runway Zero-One. "
        "I'll steer us right onto the final approach gate using raw position telemetry."
    ),
    "nav_turn": (
        "Rolling smoothly onto our intercept heading, Captain. "
        "Keeping the bank comfortable and the ride nice and smooth."
    ),
    "nav_cruise_1": (
        "Settling into cruise, Captain. Right now I'm slowing my decision rate down to save compute—just like a real pilot scanning calmly in straight-and-level flight."
    ),
    "nav_cruise_2": (
        "Desert terrain below is clear and wide open, Captain. "
        "Holding altitude cleanly and keeping engine RPM right in the sweet spot."
    ),
    "nav_cruise_3": (
        "Quick status check, Captain! Instruments are green, wings are level, and we're tracking straight toward Runway Zero-One."
    ),
    "nav_cruise_4": (
        "Fun fact while we cruise, Captain: there's zero PID loop under the hood—just Gemini Decision Two flying the airplane like a student pilot learning by feel!"
    ),
    "nav_cruise_5": (
        "Everything feels super smooth out here, Captain. "
        "You've got the best seat in the house, and I've got the flight controls!"
    ),
    "nav_cruise_6": (
        "Right on schedule for Al Ain International, Captain. "
        "All of this runs for just pennies per flight—pretty cool times for aviation, right?"
    ),
    "nav_halfway": (
        "About halfway to the final approach gate, Captain. Profile and airspeed look right on the money."
    ),
    "nav_align": (
        "Coming up on the extended centerline for Runway Zero-One, Captain! "
        "Turning gently onto final and getting ready to configure the airplane."
    ),
    # Stage C/D — Final Approach, Touchdown & Rollout
    "landing_start": (
        "Established on final approach for Al Ain International, Runway Zero-One, Captain! "
        "Four miles out, switching into landing mode now."
    ),
    "flap_1": (
        "Flaps one selected, Captain. Holding level attitude to bleed off speed cleanly."
    ),
    "flap_2": (
        "Flaps two selected, Captain. Airspeed is coming down nicely—nice and stable."
    ),
    "flap_3": (
        "Full flaps selected, Captain! Configured for landing on Runway Zero-One, targeting right around sixty knots."
    ),
    "approach_stable": (
        "Short final is stabilized, Captain! Wings level, centerline right out front, holding steady power."
    ),
    "approach_chatter": (
        "Speeding up my decision loop now, Captain—checking about three times a second as we come down final, right around human reflex speed."
    ),
    "alt_300": "Three hundred feet, Captain. Looking great!",
    "alt_200": "Two hundred feet, Captain. Centerline looks sharp!",
    "alt_100": "One hundred feet, Captain. Ready to bring her in.",
    "alt_50": "Fifty feet, Captain! Holding attitude nice and steady.",
    "skim_idle": (
        "Over the runway, Captain—throttle coming back to idle, holding the nose slightly up. Let's kiss the pavement!"
    ),
    "touchdown_soft": (
        "Touchdown! Butter smooth, Captain! Throttle idle, rudder straight, applying brakes now!"
    ),
    "touchdown_firm": (
        "We are down on Runway Zero-One, Captain! Throttle idle, holding centerline, braking smoothly."
    ),
    "rollout": (
        "Decelerating cleanly down the centerline, Captain. Plenty of runway ahead."
    ),
    "stopped": (
        "And we are stopped on Runway Zero-One, Captain! "
        "Al Ain Airport takeoff to full-stop landing—autonomous solo flight complete! Thank you for flying with me, Captain!"
    ),
    "solo_wrap": (
        "Every single flight control input on this trip came from Gemini Decision Two, Captain. "
        "Not bad for a student pilot, huh?"
    ),
    "captain_return": (
        "You have the flight controls, Captain! Standing by whenever you're ready."
    ),
    # Lighthearted cockpit banter for cruise gaps (YouTube charm!)
    "banter_snickers": (
        "Uh, Captain... weren't you supposed to be on a diet? No Snickers on my flight deck!"
    ),
    "banter_coffee": (
        "How's that coffee treating you, Captain? Keep the lid on—I'm working hard to earn a smooth-landing compliment today!"
    ),
    "banter_seat": (
        "Pretty nice view from the left seat, huh, Captain? And the best part is, my arms don't even get tired holding the yoke!"
    ),
    "banter_passengers": (
        "Just checking on our imaginary passengers in the back, Captain—looks like everyone's still fast asleep. Not bad!"
    ),
    "banter_sunscreen": (
        "Hope you brought sunglasses, Captain. Plenty of desert sun out here—clear skies and zero excuses!"
    ),
    "banter_checkride": (
        "By the way, Captain, if any airline chief pilot is watching this... yes, I totally meant to fly that line!"
    ),
}

CRUISE_CHATTER_KEYS: tuple[str, ...] = (
    "nav_cruise_1",
    "banter_snickers",
    "nav_cruise_2",
    "banter_coffee",
    "nav_cruise_3",
    "banter_passengers",
    "nav_cruise_4",
    "banter_seat",
    "nav_cruise_5",
    "banter_sunscreen",
    "nav_cruise_6",
    "banter_checkride",
)


def _play_wav_blocking(path: Path) -> None:
    """Play a WAV file synchronously on a worker thread (Windows stdlib winsound)."""
    try:
        import winsound

        winsound.PlaySound(str(path), winsound.SND_FILENAME | winsound.SND_NODEFAULT)
    except Exception:
        pass


class SoloVoicePlayer:
    """Non-blocking FIFO queue player for pre-recorded WAV voice clips."""

    def __init__(
        self,
        voices_dir: Path = DEFAULT_SOLO_VOICES_DIR,
        *,
        enabled: bool = True,
        play_fn: Callable[[Path], None] | None = None,
        on_log: Callable[[str], None] | None = None,
    ) -> None:
        self.voices_dir = Path(voices_dir)
        self.enabled = bool(enabled)
        self._play_fn = play_fn or _play_wav_blocking
        self._on_log = on_log
        self._queue: queue.Queue[str | None] = queue.Queue()
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self.played_keys: list[str] = []

    def available_count(self) -> tuple[int, int]:
        total = len(SOLO_VOICE_SCRIPTS)
        present = sum(1 for key in SOLO_VOICE_SCRIPTS if (self.voices_dir / f"{key}.wav").is_file())
        return present, total

    def start(self) -> None:
        if not self.enabled or self._thread is not None:
            return
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._worker, name="jaime2-voice", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        self._queue.put(None)
        if self._thread is not None:
            self._thread.join(timeout=1.5)
            self._thread = None

    def clear_pending(self) -> None:
        while True:
            try:
                item = self._queue.get_nowait()
                if item is None:
                    break
            except queue.Empty:
                break

    def enqueue(self, key: str, *, clear: bool = False) -> bool:
        """Queue a clip key without blocking the flight loop. Returns True if queued."""
        if not self.enabled or key not in SOLO_VOICE_SCRIPTS:
            return False
        if clear:
            self.clear_pending()
        self.played_keys.append(key)
        wav_path = self.voices_dir / f"{key}.wav"
        if not wav_path.is_file():
            return False
        if self._thread is None:
            self.start()
        if self._on_log is not None:
            self._on_log(f"[JAIME] {SOLO_VOICE_SCRIPTS[key]}")
        self._queue.put(str(wav_path))
        return True

    def _worker(self) -> None:
        while not self._stop_event.is_set():
            try:
                item = self._queue.get(timeout=0.5)
            except queue.Empty:
                continue
            if item is None:
                return
            self._play_fn(Path(item))


class SoloCommentaryDirector:
    """Chooses lively, context-accurate English callouts during the Solo Flight."""

    def __init__(self, player: SoloVoicePlayer, *, chatter_interval_s: float = 14.0) -> None:
        self.player = player
        self.chatter_interval_s = max(8.0, float(chatter_interval_s))
        self._once: set[str] = set()
        self._last_chatter_t: float = -999.0
        self._cruise_idx = 0

    def reset_for_flight(self) -> None:
        self._once.clear()
        self._last_chatter_t = -999.0
        self._cruise_idx = 0

    def _say_once(self, key: str, t_s: float, *, clear: bool = False) -> bool:
        if key in self._once:
            return False
        self._once.add(key)
        if self.player.enqueue(key, clear=clear):
            self._last_chatter_t = t_s
            return True
        return False

    def on_ready(self) -> None:
        self.player.enqueue("solo_ready")

    def on_authority(self, mode: str, t_s: float) -> None:
        if mode == "jaime2":
            self._say_once("takeoff_handover", t_s, clear=True)
        else:
            self.player.enqueue("captain_return", clear=True)

    def on_stage_transition(self, new_stage: int, t_s: float) -> None:
        if new_stage == 5:
            self._say_once("nav_start", t_s)
        elif new_stage == 6:
            self._say_once("landing_start", t_s)

    def on_flaps(self, action: str, t_s: float) -> None:
        if action in ("flap_1", "flap_2", "flap_3"):
            self._say_once(action, t_s)
        elif action == "up":
            self._say_once("takeoff_flaps_up", t_s)

    def on_touchdown(self, vs_fpm: float, t_s: float) -> None:
        if abs(vs_fpm) <= 220.0:
            self._say_once("touchdown_soft", t_s, clear=True)
        else:
            self._say_once("touchdown_firm", t_s, clear=True)

    def on_stopped(self, t_s: float) -> None:
        self._say_once("stopped", t_s, clear=True)
        self._say_once("solo_wrap", t_s)

    def tick(
        self,
        *,
        t_s: float,
        stage: int,
        snap: FlightSnapshot,
        nav: NavGuidance | None,
        lnd: LandingGuidance | None,
        takeoff_phase: str | None = None,
    ) -> None:
        """Emit phase callouts and lively cruise chatter without interfering with control."""
        if stage == 4:
            if snap.on_ground and snap.throttle_pct >= 65.0:
                self._say_once("takeoff_power", t_s)
            if snap.on_ground and snap.ias_kt >= 35.0:
                self._say_once("takeoff_accel", t_s)
            if takeoff_phase == "rotate" or (snap.on_ground and snap.ias_kt >= 54.0):
                self._say_once("takeoff_rotate", t_s)
            if not snap.on_ground and snap.agl_ft >= 35.0:
                self._say_once("takeoff_positive", t_s)
            if not snap.on_ground and snap.agl_ft >= 280.0 and (t_s - self._last_chatter_t) >= 12.0:
                self._say_once("takeoff_climb_chatter", t_s)
            return

        if stage == 5 and nav is not None:
            if abs(nav.heading_error_deg) >= 25.0 and abs(snap.bank_deg) >= 8.0:
                self._say_once("nav_turn", t_s)
            elif nav.phase == "align_final":
                self._say_once("nav_align", t_s)
            elif 4.5 <= nav.dist_to_thr_nm <= 7.5:
                self._say_once("nav_halfway", t_s)
            if (t_s - self._last_chatter_t) >= self.chatter_interval_s:
                if self._cruise_idx < len(CRUISE_CHATTER_KEYS):
                    key = CRUISE_CHATTER_KEYS[self._cruise_idx]
                    self._cruise_idx += 1
                    self._last_chatter_t = t_s
                    self.player.enqueue(key)
            return

        if stage == 6 and lnd is not None:
            if snap.on_ground:
                if 5.0 <= snap.gs_kt <= 32.0:
                    self._say_once("rollout", t_s)
                return
            w = lnd.wheel_agl_ft
            if lnd.phase == "short_final" and w <= 320.0:
                self._say_once("alt_300", t_s)
            if w <= 215.0:
                self._say_once("alt_200", t_s)
            if w <= 115.0:
                self._say_once("alt_100", t_s)
            if w <= 58.0:
                self._say_once("alt_50", t_s)
            if lnd.along_track_nm >= 0.0 and w <= 12.0:
                self._say_once("skim_idle", t_s)
            if lnd.phase == "short_final" and w > 330.0 and (t_s - self._last_chatter_t) >= 14.0:
                if "approach_stable" not in self._once:
                    self._say_once("approach_stable", t_s)
                else:
                    self._say_once("approach_chatter", t_s)
