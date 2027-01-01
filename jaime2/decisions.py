"""Gemini Decision 2 client, energy-saving prompt builder, adaptive cadence selector, and offline mock."""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
import time
from typing import Any
import urllib.error
import urllib.request

from .config import DECISION_INPUT_USD_PER_1M, DEFAULT_DECISION_MODEL, STAGE_LABELS
from .control import AxisCommand, clamp, probability_weighted_value
from .telemetry import FlightSnapshot
from .vision import CapturedVision

DECISIONS_ENDPOINT = "https://generativelanguage.googleapis.com/v1beta/decisions"

# Stick-position choices avoid unbounded runaway during slow (2-4 s) adaptive cadence checks.
ROLL_CMD_VALUES: dict[str, float] = {
    "hard_left": -0.45,
    "left": -0.22,
    "slight_left": -0.08,
    "center": 0.0,
    "slight_right": 0.08,
    "right": 0.22,
    "hard_right": 0.45,
}
RUDDER_CMD_VALUES: dict[str, float] = {
    "hard_left": -0.55,
    "left": -0.28,
    "slight_left": -0.10,
    "center": 0.0,
    "slight_right": 0.10,
    "right": 0.28,
    "hard_right": 0.55,
}
PITCH_CMD_VALUES: dict[str, float] = {
    "push_hard": -0.40,
    "push": -0.18,
    "slight_push": -0.06,
    "center": 0.0,
    "slight_pull": 0.06,
    "pull": 0.18,
    "pull_hard": 0.45,
}
THROTTLE_DELTA_VALUES: dict[str, float] = {
    "cut": -0.25,
    "slight_down": -0.05,
    "hold": 0.0,
    "slight_up": 0.05,
    "add": 0.15,
}
CHECK_INTERVAL_VALUES: dict[str, float] = {
    "0.3s": 0.3,
    "1.0s": 1.0,
    "2.5s": 2.5,
    "4.0s": 4.0,
}

ROLL_CRITERIA: dict[str, str] = {
    "hard_left": "Strong left aileron (fast left bank or urgent left turn/avoidance).",
    "left": "Moderate left aileron (steady left turn or correcting strong right bank).",
    "slight_left": "Gentle left aileron (small correction or shallow left bank).",
    "center": "Aileron centered (hold current roll attitude).",
    "slight_right": "Gentle right aileron (small correction or shallow right bank).",
    "right": "Moderate right aileron (steady right turn or correcting strong left bank).",
    "hard_right": "Strong right aileron (fast right bank or urgent right turn/avoidance).",
}
RUDDER_CRITERIA: dict[str, str] = {
    "hard_left": "Strong left rudder (drifting significantly right on runway: hdg_err >> 0).",
    "left": "Moderate left rudder (correcting right drift on runway: hdg_err > 0).",
    "slight_left": "Gentle left rudder (small right drift correction).",
    "center": "Rudder centered (tracking straight on centerline / ball centered).",
    "slight_right": "Gentle right rudder (small left drift correction).",
    "right": "Moderate right rudder (correcting left drift on runway: hdg_err < 0).",
    "hard_right": "Strong right rudder (drifting significantly left on runway: hdg_err << 0).",
}
PITCH_CRITERIA: dict[str, str] = {
    "push_hard": "Strong nose-down elevator (urgent recovery from high pitch/stall).",
    "push": "Moderate nose-down elevator (descend or lower nose noticeably).",
    "slight_push": "Gentle nose-down elevator (small pitch-down trim feel).",
    "center": "Elevator centered (hold current pitch feel).",
    "slight_pull": "Gentle nose-up elevator (small pitch-up or gentle climb).",
    "pull": "Moderate nose-up elevator (climb smoothly or flare out of descent).",
    "pull_hard": "Strong nose-up elevator (urgent climb to clear terrain ahead).",
}
THROTTLE_CRITERIA: dict[str, str] = {
    "cut": "Reduce throttle strongly (too fast or steep descent).",
    "slight_down": "Reduce throttle slightly.",
    "hold": "Keep current throttle setting.",
    "slight_up": "Add throttle slightly.",
    "add": "Add throttle strongly (low speed, climbing, or clearing ridge).",
}
INTERVAL_CRITERIA: dict[str, str] = {
    "0.3s": "Urgent/dynamic: mountain close, steep upset, active rapid maneuver, or high risk.",
    "1.0s": "Active: turning, adjusting attitude, or flying in tighter terrain.",
    "2.5s": "Routine: mildly correcting or calm gentle cruise with good margin.",
    "4.0s": "Relaxed: steady wings-level flight with open margin; save attention/API load.",
}


TERRAIN_ACTION_CRITERIA: dict[str, str] = {
    "none": "Path ahead looks clear; follow mission normally.",
    "climb_early": "Ridge/terrain visible ahead; start climbing decisively now with power to clear it.",
    "bank_left": "Climb alone won't clear terrain ahead; left side looks more open, turn left.",
    "bank_right": "Climb alone won't clear terrain ahead; right side looks more open, turn right.",
}
TAKEOFF_PHASE_CRITERIA: dict[str, str] = {
    "ground_roll": "Still on runway accelerating below rotation speed (~55 kt); add full power smoothly and stay straight on centerline.",
    "rotate": "Reached rotation speed (~55-60 kt) or lifting off; gently pull nose up (~6-8 deg pitch) to lift off smoothly.",
    "initial_climb": "Airborne below target +1000 ft AGL; keep full power, wings level on runway heading, steady climb speed.",
    "climb_complete": "Safely climbed past +1000 ft AGL; stabilize speed and attitude for normal flight.",
}
TAKEOFF_INTERVAL_CRITERIA: dict[str, str] = {
    "0.3s": "Ground roll, rotation, liftoff, low AGL (<300 ft), or any deviation needing tight attention.",
    "1.0s": "Steady initial climb (300-1000 ft AGL) with wings near level.",
    "2.5s": "Safely above +1000 ft AGL with calm stable climb/cruise.",
    "4.0s": "Well above +1000 ft AGL, very calm straight flight.",
}


FLAPS_CMD_CRITERIA: dict[str, str] = {
    "hold": "Keep current flap setting.",
    "up": "Retract flaps completely (0% / #0) once safely airborne and climbing (IAS>=65-70kt, AGL>=150-300ft).",
    "flap_1": "Set FLAP 1 (#1 / 33%, ~10 deg) for takeoff or initial approach (takes ~2s to deploy).",
    "flap_2": "Set FLAP 2 (#2 / 67%, ~20 deg) for approach deceleration.",
    "flap_3": "Set FLAP 3 (#3 / 100%, ~30 deg full flaps) for short final landing.",
}
VALID_FLAP_CMDS: tuple[str, ...] = ("hold", "up", "flap_1", "flap_2", "flap_3", "step_up", "step_down")


BRAKE_CMD_CRITERIA: dict[str, str] = {
    "none": "No brakes (airborne, flaring, or already stopped).",
    "light": "Gentle wheel braking after touchdown while decelerating steadily.",
    "firm": "Firm wheel braking on runway rollout to slow down decisively and stop.",
}
LANDING_PHASE_CRITERIA: dict[str, str] = {
    "final_approach": "Above ~350 ft wheelAGL; align centerline, 3-deg path, ~65 kt with flaps, sink rate ~-300..-420 fpm.",
    "short_final": "350 ft down to ~15 ft wheelAGL; hold centerline, ~60-64 kt, steady VS -300..-400 fpm with CALM steady power (NO 0%<->95% pumping!). NEVER push nose below +1 deg when VS briefly flattens — just trim slightly down and let it settle.",
    "flare": "ATTITUDE HOLD (priority #1!): once <= ~12-15 ft over runway (SKIM_IDLE), CUT throttle to IDLE and simply HOLD +2..+4 deg pitch calmly until mains kiss down — NEVER add power back! If RETRACT_FLAPS_TO_SETTLE!, choose flaps_cmd='up'.",
    "rollout": "On ground after touchdown; throttle idle, hold runway heading with rudder, apply brakes to decelerate.",
    "stopped": "On ground and nearly stopped (<5 kt); hold throttle idle and brakes.",
}


@dataclass(frozen=True)
class DecisionResult:
    target_command: AxisCommand
    next_check_in_s: float
    terrain_ahead_prob: float | None
    rtt_ms: float
    input_tokens: int
    output_tokens: int
    estimated_usd: float
    raw_answers: dict[str, Any]
    used_image: bool
    image_framing: str | None
    is_mock: bool = False
    raw_usage: dict[str, Any] | None = None
    terrain_action: str | None = None
    takeoff_phase: str | None = None
    flaps_cmd: str = "hold"
    landing_phase: str | None = None
    brake_cmd: str = "none"


def build_prompt_text(
    *,
    stage: int,
    mission: str,
    snapshot: FlightSnapshot,
    history_table: str,
    experience_hint: str,
    has_image: bool,
    takeoff_context: str | None = None,
) -> str:
    """Build a minimal, token-lean context block for Gemini Decision 2."""
    stage_label = STAGE_LABELS.get(stage, f"S{stage}")
    vision_note = "IMG=fwd_view" if has_image else "IMG=none"
    if stage == 4:
        rule_line = (
            " 4-axis + flaps takeoff (Throttle/Roll/Pitch/Rudder/Flaps, NO brakes): advance smoothly to full power, "
            "use RUDDER on ground roll to hold runway centerline (hdg_err=current-runway: + means drifted RIGHT -> apply LEFT rudder; "
            "- means drifted LEFT -> apply RIGHT rudder), keep wings level with ailerons, rotate smoothly ~55-60kt (pitch ~6-8deg), "
            "retract flaps once safely airborne and climbing (IAS>=65-70kt, AGL>=150-300ft)."
        )
    elif stage == 5:
        rule_line = (
            " 3-axis telemetry nav to OMAL RWY01 final gate (4NM out, ~2140ft MSL, true hdg 007). "
            "Follow turn=tgtBRG-hdg (+ turn RIGHT, - turn LEFT), hold target altitude (altErr=alt-tgtALT: + too high, - too low), "
            "cruise smoothly ~85-100kt (slow toward 75-85kt when aligning final)."
        )
    elif stage == 6:
        rule_line = (
            " 4-axis + flaps + brakes landing on OMAL RWY01 (true hdg 007, half-width ~74ft, aim point +0.15NM past threshold). "
            "Goal: TOUCHDOWN ZONE (along=+0.10..+0.35NM, |XTRK|<40ft!) + butter touchdown (-60..-160 fpm, wings level). "
            "Slow at IDLE with LEVEL pitch (0..+2 deg) for flap_1->flap_2->flap_3. "
            "GLIDEPATH TRACKING (CRITICAL — do NOT fly +250ft parallel above the slope!): "
            "Drive gpErr back toward 0 ft before crossing the threshold! "
            "If gpErr > +40ft (TOO HIGH, while wheelAGL > 50ft): descend steeper at VS -450..-580 fpm with lower steady power (~32-45%) until gpErr is near 0 ft! "
            "If gpErr < -40ft (too low): flatten to VS -200..-280 fpm with ~55-68% power. "
            "When |gpErr| <= 40ft (on slope): hold calm ~60-64kt, VS -300..-380fpm (~45-60% power). "
            "ANTI-OSCILLATION: use smooth steady throttle steps (NO 0%<->95% pumping!). "
            "COMMITTED LANDING (<=15ft wheelAGL, SKIM_IDLE): "
            "CUT throttle straight to IDLE and focus 100% on gently HOLDING +2.5..+4.0 deg pitch until mains kiss down softly! "
            "If still airborne after ~4.5s at idle (RETRACT_FLAPS_TO_SETTLE!), set flaps_cmd='up'. "
            "Rollout (on_gnd=1): throttle idle, RUDDER straight, apply brakes until stopped."
        )
    elif has_image:
        rule_line = (
            " 3-axis only (T/R/P), smooth human flying, no autopilot. "
            "If terrain is ahead, start climbing early; if climb won't clear it in time, bank toward open sky (L/R)."
        )
    else:
        rule_line = " 3-axis only (T/R/P), smooth human flying, no autopilot."
    extra = f"\n{takeoff_context}" if takeoff_context else ""
    return (
        f"JAIME2 StudentPilot | {stage_label} | M={mission} | {vision_note}\n"
        f"{rule_line.strip()}\n"
        f"NOW {snapshot.format_compact()}{extra}\n"
        f"{experience_hint}\n"
        f"HIST:\n{history_table}"
    )


def build_questions(stage: int, *, include_terrain: bool = False) -> dict[str, Any]:
    """Minimal question set per stage to stay energy-efficient."""
    if stage == 4:
        return {
            "roll_cmd": {
                "type": "choice",
                "instructions": "Choose aileron position to keep wings level (especially during liftoff and climb; use rudder for ground steering).",
                "criteria": ROLL_CRITERIA,
            },
            "rudder_cmd": {
                "type": "choice",
                "instructions": "Choose rudder pedal position to hold runway centerline (hdg_err > 0 = right drift -> LEFT rudder; hdg_err < 0 = left drift -> RIGHT rudder) and center slip ball in climb.",
                "criteria": RUDDER_CRITERIA,
            },
            "pitch_cmd": {
                "type": "choice",
                "instructions": "Choose elevator position for takeoff: center while accelerating below ~55kt, smooth pull to rotate ~55-60kt, hold ~6-8deg climb after liftoff.",
                "criteria": PITCH_CRITERIA,
            },
            "throttle_delta": {
                "type": "choice",
                "instructions": "Choose throttle adjustment for takeoff: smoothly add to full power (100%) for ground roll and initial climb.",
                "criteria": THROTTLE_CRITERIA,
            },
            "next_check_in": {
                "type": "choice",
                "instructions": "How soon to re-check? Check fast (0.3s) on ground roll, rotation, and low AGL; relax once safely climbed.",
                "criteria": TAKEOFF_INTERVAL_CRITERIA,
            },
            "takeoff_phase": {
                "type": "choice",
                "instructions": "Identify the current takeoff phase.",
                "criteria": TAKEOFF_PHASE_CRITERIA,
            },
            "flaps_cmd": {
                "type": "choice",
                "instructions": "Choose flap action based on FLP% and takeoff phase (retract once safely climbing).",
                "criteria": FLAPS_CMD_CRITERIA,
            },
        }
    if stage == 5:
        return {
            "roll_cmd": {
                "type": "choice",
                "instructions": "Choose aileron position to turn smoothly toward tgtBRG (turn > 0 -> RIGHT bank, turn < 0 -> LEFT bank, near 0 -> wings level; max ~20-25deg bank).",
                "criteria": ROLL_CRITERIA,
            },
            "pitch_cmd": {
                "type": "choice",
                "instructions": "Choose elevator position to reach/hold tgtALT smoothly (altErr < 0 -> slightly nose up, altErr > 0 -> slightly nose down).",
                "criteria": PITCH_CRITERIA,
            },
            "throttle_delta": {
                "type": "choice",
                "instructions": "Choose throttle adjustment for smooth cruise (~85-100kt enroute, ~75-85kt aligning final).",
                "criteria": THROTTLE_CRITERIA,
            },
            "next_check_in": {
                "type": "choice",
                "instructions": "Prefer 2.5-4.0s when tracking steadily enroute; use 1.0s while turning strongly or aligning final.",
                "criteria": INTERVAL_CRITERIA,
            },
        }
    if stage == 6:
        return {
            "roll_cmd": {
                "type": "choice",
                "instructions": (
                    "Choose aileron position to align with centerline (turn > 0 -> RIGHT bank, turn < 0 -> LEFT bank; cap bank <= 15 deg on approach, wings level in SKIM_IDLE and rollout). "
                    "LEAD THE ROLL using roll rate Rr: when bank is already turning quickly toward your target (|Rr| >= 3 deg/s), return to 'center' EARLY so you don't overshoot left-right!"
                ),
                "criteria": ROLL_CRITERIA,
            },
            "rudder_cmd": {
                "type": "choice",
                "instructions": (
                    "Choose rudder pedal position: keep 'center' above 80 ft wheelAGL (use ailerons only while maneuvering on approach!). "
                    "Only near touchdown / on ground (<=80ft or on_gnd=1), use rudder to hold runway heading (rwyErr > 0 -> RIGHT rudder; rwyErr < 0 -> LEFT rudder)."
                ),
                "criteria": RUDDER_CRITERIA,
            },
            "pitch_cmd": {
                "type": "choice",
                "instructions": (
                    "Choose elevator position: when slowing for flaps hold level (0..+2 deg); on approach/short final (>15ft) track gpErr->0ft "
                    "(if gpErr > +40ft allow steeper -450..-580 fpm descent; if on slope hold +1..+3 deg for -300..-380 fpm; if VS flattens above slope do NOT hold nose high); "
                    "below 15ft wheelAGL (SKIM_IDLE) gently raise and HOLD +2.5..+4.0 deg pitch (stop pulling past +5 deg) for a soft touchdown; on ground center."
                ),
                "criteria": PITCH_CRITERIA,
            },
            "throttle_delta": {
                "type": "choice",
                "instructions": (
                    "Choose throttle adjustment: CUT to idle while level to slow for flaps; on approach (>15ft) track gpErr->0ft smoothly "
                    "(if gpErr > +40ft ease down to steady ~32-45% power; if on slope keep steady ~45-60%; if gpErr < -40ft ~55-68% — NEVER surge to 85-95% or chop below 25%!); "
                    "once <=15ft wheelAGL (SKIM_IDLE), CUT straight to IDLE and COMMIT — NEVER add power back! Hold idle in rollout."
                ),
                "criteria": THROTTLE_CRITERIA,
            },
            "brake_cmd": {
                "type": "choice",
                "instructions": "Choose wheel brake level (MUST be 'none' while airborne; light/firm on ground after touchdown to stop).",
                "criteria": BRAKE_CMD_CRITERIA,
            },
            "flaps_cmd": {
                "type": "choice",
                "instructions": "Choose explicit flap notch for landing: flap_1 first (wait ~2s for physical extension), then flap_2 on final, flap_3 on short final so you descend steadily at ~60kt; hold once set or on ground.",
                "criteria": {
                    "hold": "Keep current flap setting (already at target notch, waiting ~2s for extension, or on ground).",
                    "flap_1": "Set FLAP 1 (#1 / 33%) as first landing notch.",
                    "flap_2": "Set FLAP 2 (#2 / 67%) after FLAP 1 has extended.",
                    "flap_3": "Set FLAP 3 (#3 / 100% full) on short final.",
                    "up": "Retract flaps completely if floating at idle too long (RETRACT_FLAPS_TO_SETTLE!) or for a go-around.",
                },
            },
            "landing_phase": {
                "type": "choice",
                "instructions": "Identify current landing phase.",
                "criteria": LANDING_PHASE_CRITERIA,
            },
            "next_check_in": {
                "type": "choice",
                "instructions": "Use 1.0s on final approach (>350ft AGL), 0.3s on short final/flare/rollout, and 2.5s once stopped.",
                "criteria": TAKEOFF_INTERVAL_CRITERIA,
            },
        }

    questions: dict[str, Any] = {
        "roll_cmd": {
            "type": "choice",
            "instructions": (
                "Choose target aileron stick position. Follow mission M; if terrain ahead cannot be cleared "
                "by climbing in time, bank smoothly toward the more open side."
            ),
            "criteria": ROLL_CRITERIA,
        },
        "pitch_cmd": {
            "type": "choice",
            "instructions": (
                "Choose target elevator stick position. Follow mission M; as soon as a ridge/terrain is visible "
                "ahead, climb decisively right away."
            ),
            "criteria": PITCH_CRITERIA,
        },
        "throttle_delta": {
            "type": "choice",
            "instructions": "Choose throttle adjustment from current THR%; add power promptly when climbing over terrain.",
            "criteria": THROTTLE_CRITERIA,
        },
        "next_check_in": {
            "type": "choice",
            "instructions": "How soon should you re-check flight state? Prefer longer intervals when calm to save energy.",
            "criteria": INTERVAL_CRITERIA,
        },
    }
    # Only ask about visible terrain when a forward image is actually attached.
    if include_terrain:
        questions["terrain_ahead"] = {
            "type": "noul",
            "instructions": "In the visible forward view, is terrain or a ridge close enough to require avoidance or early climb?",
        }
        questions["terrain_action"] = {
            "type": "choice",
            "instructions": "If terrain is visible ahead, choose the best pilot response (early climb first; turn left/right if too late to climb over).",
            "criteria": TERRAIN_ACTION_CRITERIA,
        }
    _ = stage
    return questions


def build_decisions_payload(
    *,
    model: str,
    prompt_text: str,
    questions: dict[str, Any],
    vision: CapturedVision | None = None,
    image_resolution: str = "low",
) -> dict[str, Any]:
    """Construct the exact JSON payload for POST /v1beta/decisions (Interactions-style flat image block)."""
    if vision is None:
        input_field: Any = prompt_text
    else:
        input_field = [
            {"type": "text", "text": prompt_text},
            {
                "type": "image",
                "mime_type": "image/jpeg",
                "data": vision.to_base64(),
                "resolution": image_resolution,
            },
        ]
    return {
        "model": model,
        "input": input_field,
        "questions": questions,
    }


def _extract_choice_probs(answer: Any) -> dict[str, float]:
    if not isinstance(answer, dict):
        return {}
    probs = answer.get("probabilities")
    if isinstance(probs, dict):
        return {str(k): float(v) for k, v in probs.items()}
    chosen = answer.get("choice")
    if chosen is not None:
        return {str(chosen): 1.0}
    return {}


def _extract_usage_tokens(response_json: dict[str, Any]) -> tuple[int, int, dict[str, Any]]:
    """Extract input/output token counts across REST schema variants and retain raw usage for inspection."""
    usage_raw = response_json.get("usageMetadata")
    if not isinstance(usage_raw, dict):
        usage_raw = response_json.get("usage")
    if not isinstance(usage_raw, dict):
        return 0, 0, {"response_keys": sorted(str(k) for k in response_json.keys())}

    in_tok = 0
    for key in ("total_input_tokens", "input_tokens", "promptTokenCount", "prompt_token_count", "totalInputTokens"):
        val = usage_raw.get(key)
        if val is not None:
            try:
                in_tok = int(val)
                break
            except (TypeError, ValueError):
                pass
    out_tok = 0
    for key in ("total_output_tokens", "output_tokens", "candidatesTokenCount", "output_token_count", "totalOutputTokens"):
        val = usage_raw.get(key)
        if val is not None:
            try:
                out_tok = int(val)
                break
            except (TypeError, ValueError):
                pass
    return in_tok, out_tok, dict(usage_raw)


def parse_decision_response(
    response_json: dict[str, Any],
    *,
    current_throttle: float,
    rtt_ms: float,
    min_interval_s: float = 0.3,
    max_interval_s: float = 4.0,
    used_image: bool = False,
    image_framing: str | None = None,
    is_mock: bool = False,
) -> DecisionResult:
    """Parse Decision 2 calibrated probabilities into smooth continuous 3-axis targets."""
    answers = response_json.get("answers", {})
    if not isinstance(answers, dict):
        answers = {}

    roll_probs = _extract_choice_probs(answers.get("roll_cmd"))
    pitch_probs = _extract_choice_probs(answers.get("pitch_cmd"))
    rudder_probs = _extract_choice_probs(answers.get("rudder_cmd"))
    thr_probs = _extract_choice_probs(answers.get("throttle_delta"))
    interval_probs = _extract_choice_probs(answers.get("next_check_in"))

    roll_target = probability_weighted_value(roll_probs, ROLL_CMD_VALUES, fallback=0.0)
    pitch_target = probability_weighted_value(pitch_probs, PITCH_CMD_VALUES, fallback=0.0)
    rudder_target = probability_weighted_value(rudder_probs, RUDDER_CMD_VALUES, fallback=0.0)
    thr_delta = probability_weighted_value(thr_probs, THROTTLE_DELTA_VALUES, fallback=0.0)

    next_check = probability_weighted_value(interval_probs, CHECK_INTERVAL_VALUES, fallback=1.0)
    # If urgent probability is meaningful, bias faster like a human waking up.
    urgent_p = float(interval_probs.get("0.3s", 0.0))
    if urgent_p >= 0.45:
        next_check = min(next_check, 0.35)
    next_check = clamp(next_check, min_interval_s, max_interval_s)

    terrain_prob: float | None = None
    terrain_ans = answers.get("terrain_ahead")
    if isinstance(terrain_ans, dict) and terrain_ans.get("noul") is not None:
        terrain_prob = clamp(float(terrain_ans["noul"]), 0.0, 1.0)

    terrain_action: str | None = None
    action_ans = answers.get("terrain_action")
    if isinstance(action_ans, dict):
        if action_ans.get("choice") is not None:
            terrain_action = str(action_ans["choice"])
        else:
            ap = _extract_choice_probs(action_ans)
            if ap:
                terrain_action = max(ap, key=ap.__getitem__)

    takeoff_phase: str | None = None
    phase_ans = answers.get("takeoff_phase")
    if isinstance(phase_ans, dict):
        if phase_ans.get("choice") is not None:
            takeoff_phase = str(phase_ans["choice"])
        else:
            pp = _extract_choice_probs(phase_ans)
            if pp:
                takeoff_phase = max(pp, key=pp.__getitem__)

    flaps_cmd = "hold"
    flap_ans = answers.get("flaps_cmd")
    if isinstance(flap_ans, dict):
        if flap_ans.get("choice") is not None:
            cand = str(flap_ans["choice"])
        else:
            fp = _extract_choice_probs(flap_ans)
            cand = max(fp, key=fp.__getitem__) if fp else "hold"
        if cand in VALID_FLAP_CMDS:
            flaps_cmd = cand

    landing_phase: str | None = None
    lnd_ans = answers.get("landing_phase")
    if isinstance(lnd_ans, dict):
        if lnd_ans.get("choice") is not None:
            landing_phase = str(lnd_ans["choice"])
        else:
            lp = _extract_choice_probs(lnd_ans)
            if lp:
                landing_phase = max(lp, key=lp.__getitem__)

    brake_cmd = "none"
    brk_ans = answers.get("brake_cmd")
    if isinstance(brk_ans, dict):
        if brk_ans.get("choice") is not None:
            bc = str(brk_ans["choice"])
        else:
            bp = _extract_choice_probs(brk_ans)
            bc = max(bp, key=bp.__getitem__) if bp else "none"
        if bc in ("none", "light", "firm"):
            brake_cmd = bc

    in_tok, out_tok, raw_usage = _extract_usage_tokens(response_json)
    est_usd = (in_tok / 1_000_000.0) * DECISION_INPUT_USD_PER_1M

    return DecisionResult(
        target_command=AxisCommand(
            throttle=current_throttle + thr_delta,
            roll=roll_target,
            pitch=pitch_target,
            rudder=rudder_target,
        ).clamped(),
        next_check_in_s=round(next_check, 3),
        terrain_ahead_prob=terrain_prob,
        rtt_ms=round(rtt_ms, 1),
        input_tokens=in_tok,
        output_tokens=out_tok,
        estimated_usd=est_usd,
        raw_answers=answers,
        used_image=used_image,
        image_framing=image_framing,
        is_mock=is_mock,
        raw_usage=raw_usage,
        terrain_action=terrain_action,
        takeoff_phase=takeoff_phase,
        flaps_cmd=flaps_cmd,
        landing_phase=landing_phase,
        brake_cmd=brake_cmd,
    )


class GeminiDecisionClient:
    """Zero-dependency REST client for Gemini Decisions API (gemini-decision-2)."""

    def __init__(
        self,
        api_key: str,
        *,
        model: str = DEFAULT_DECISION_MODEL,
        timeout_s: float = 5.0,
        min_interval_s: float = 0.3,
        max_interval_s: float = 4.0,
    ) -> None:
        self.api_key = api_key
        self.model = model
        self.timeout_s = max(0.5, float(timeout_s))
        self.min_interval_s = float(min_interval_s)
        self.max_interval_s = float(max_interval_s)

    def decide(
        self,
        *,
        stage: int,
        mission: str,
        snapshot: FlightSnapshot,
        history_table: str,
        experience_hint: str,
        vision: CapturedVision | None = None,
        takeoff_context: str | None = None,
    ) -> DecisionResult:
        prompt_text = build_prompt_text(
            stage=stage,
            mission=mission,
            snapshot=snapshot,
            history_table=history_table,
            experience_hint=experience_hint,
            has_image=vision is not None,
            takeoff_context=takeoff_context,
        )
        questions = build_questions(stage, include_terrain=(stage not in (4, 5, 6) and vision is not None))
        payload = build_decisions_payload(
            model=self.model,
            prompt_text=prompt_text,
            questions=questions,
            vision=vision,
        )
        body = json.dumps(payload).encode("utf-8")
        req = urllib.request.Request(
            DECISIONS_ENDPOINT,
            data=body,
            headers={
                "Content-Type": "application/json",
                "x-goog-api-key": self.api_key,
            },
            method="POST",
        )
        t0 = time.perf_counter()
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
                raw_json = json.loads(resp.read().decode("utf-8"))
        except urllib.error.HTTPError as exc:
            detail = ""
            try:
                detail = exc.read().decode("utf-8", errors="ignore")[:300]
            except Exception:
                pass
            raise RuntimeError(f"Decisions API HTTP {exc.code}: {detail}") from exc
        rtt_ms = (time.perf_counter() - t0) * 1000.0
        return parse_decision_response(
            raw_json,
            current_throttle=clamp(snapshot.throttle_pct / 100.0, 0.0, 1.0),
            rtt_ms=rtt_ms,
            min_interval_s=self.min_interval_s,
            max_interval_s=self.max_interval_s,
            used_image=vision is not None,
            image_framing=vision.framing if vision is not None else None,
            is_mock=False,
        )


class MockDecisionClient:
    """Offline mock emitting realistic Decision 2 probability shapes for pipeline & logging tests."""

    def __init__(
        self,
        *,
        min_interval_s: float = 0.3,
        max_interval_s: float = 4.0,
    ) -> None:
        self.min_interval_s = float(min_interval_s)
        self.max_interval_s = float(max_interval_s)

    def decide(
        self,
        *,
        stage: int,
        mission: str,
        snapshot: FlightSnapshot,
        history_table: str,
        experience_hint: str,
        vision: CapturedVision | None = None,
        takeoff_context: str | None = None,
    ) -> DecisionResult:
        _ = takeoff_context
        if stage == 4:
            if snapshot.on_ground and snapshot.ias_kt < 55.0:
                phase = "ground_roll"
                pitch_probs = {"center": 0.90, "slight_pull": 0.10}
                interval_probs = {"0.3s": 0.90, "1.0s": 0.10}
                thr_probs = {"add": 0.95, "hold": 0.05}
                flaps_cmd = "flap_1" if snapshot.flaps_index == 0 else "hold"
            elif snapshot.on_ground or snapshot.agl_ft < 50.0:
                phase = "rotate"
                pitch_probs = {"pull": 0.70, "slight_pull": 0.30}
                interval_probs = {"0.3s": 0.90, "1.0s": 0.10}
                thr_probs = {"add": 0.80, "hold": 0.20}
                flaps_cmd = "hold"
            elif snapshot.agl_ft < 1000.0:
                phase = "initial_climb"
                pitch_probs = {"slight_pull": 0.65, "pull": 0.20, "center": 0.15}
                interval_probs = {"1.0s": 0.70, "0.3s": 0.20, "2.5s": 0.10}
                thr_probs = {"hold": 0.85, "add": 0.15}
                flaps_cmd = "up" if snapshot.flaps_index > 0 and snapshot.agl_ft >= 200.0 and snapshot.ias_kt >= 65.0 else "hold"
            else:
                phase = "climb_complete"
                pitch_probs = {"center": 0.80, "slight_pull": 0.20}
                interval_probs = {"2.5s": 0.65, "4.0s": 0.25, "1.0s": 0.10}
                thr_probs = {"hold": 0.90, "slight_down": 0.10}
                flaps_cmd = "up" if snapshot.flaps_index > 0 else "hold"
            roll_probs = {"center": 0.80, "slight_left": 0.10, "slight_right": 0.10}
            rudder_probs = {"center": 0.80, "slight_left": 0.10, "slight_right": 0.10}
            if takeoff_context and "hdg_err=+" in takeoff_context:
                rudder_probs = {"left": 0.65, "slight_left": 0.25, "center": 0.10}
            elif takeoff_context and "hdg_err=-" in takeoff_context:
                rudder_probs = {"right": 0.65, "slight_right": 0.25, "center": 0.10}
            fake_to = {
                "answers": {
                    "roll_cmd": {"type": "choice", "probabilities": roll_probs},
                    "rudder_cmd": {"type": "choice", "probabilities": rudder_probs},
                    "pitch_cmd": {"type": "choice", "probabilities": pitch_probs},
                    "throttle_delta": {"type": "choice", "probabilities": thr_probs},
                    "next_check_in": {"type": "choice", "probabilities": interval_probs},
                    "takeoff_phase": {"type": "choice", "choice": phase, "probabilities": {phase: 0.9}},
                    "flaps_cmd": {"type": "choice", "choice": flaps_cmd, "probabilities": {flaps_cmd: 0.9}},
                },
                "usageMetadata": {"total_input_tokens": 250 + (266 if vision else 0), "total_output_tokens": 0},
            }
            return parse_decision_response(
                fake_to,
                current_throttle=clamp(snapshot.throttle_pct / 100.0, 0.0, 1.0),
                rtt_ms=1.0,
                min_interval_s=self.min_interval_s,
                max_interval_s=self.max_interval_s,
                used_image=vision is not None,
                image_framing=vision.framing if vision is not None else None,
                is_mock=True,
            )

        if stage == 5:
            turn_err = 0.0
            alt_err = 0.0
            if takeoff_context:
                for tok in takeoff_context.split():
                    if tok.startswith("turn="):
                        try:
                            turn_err = float(tok.split("=", 1)[1].replace("deg", ""))
                        except ValueError:
                            pass
                    elif tok.startswith("altErr="):
                        try:
                            alt_err = float(tok.split("=", 1)[1].replace("ft", ""))
                        except ValueError:
                            pass
            bank_target = max(-22.0, min(22.0, turn_err * 0.6))
            b_diff = bank_target - snapshot.bank_deg
            if abs(b_diff) < 3.0:
                roll_probs = {"center": 0.85, "slight_left": 0.075, "slight_right": 0.075}
            elif b_diff > 10.0:
                roll_probs = {"right": 0.70, "slight_right": 0.25, "center": 0.05}
            elif b_diff > 0.0:
                roll_probs = {"slight_right": 0.75, "center": 0.25}
            elif b_diff < -10.0:
                roll_probs = {"left": 0.70, "slight_left": 0.25, "center": 0.05}
            else:
                roll_probs = {"slight_left": 0.75, "center": 0.25}

            p_target = max(-5.0, min(5.0, -alt_err * 0.015))
            p_diff = p_target - snapshot.pitch_deg
            if abs(p_diff) < 1.2:
                pitch_probs = {"center": 0.85, "slight_pull": 0.075, "slight_push": 0.075}
            elif p_diff > 0.0:
                pitch_probs = {"slight_pull": 0.75, "pull": 0.15, "center": 0.10}
            else:
                pitch_probs = {"slight_push": 0.75, "push": 0.15, "center": 0.10}

            thr_probs = {"hold": 0.85, "slight_up": 0.15} if snapshot.ias_kt < 88.0 else {"hold": 0.85, "slight_down": 0.15}
            interval_probs = {"1.0s": 0.75, "2.5s": 0.25} if abs(turn_err) > 12.0 else {"2.5s": 0.65, "4.0s": 0.25, "1.0s": 0.10}
            fake_nav = {
                "answers": {
                    "roll_cmd": {"type": "choice", "probabilities": roll_probs},
                    "pitch_cmd": {"type": "choice", "probabilities": pitch_probs},
                    "throttle_delta": {"type": "choice", "probabilities": thr_probs},
                    "next_check_in": {"type": "choice", "probabilities": interval_probs},
                },
                "usageMetadata": {"total_input_tokens": 260, "total_output_tokens": 0},
            }
            return parse_decision_response(
                fake_nav,
                current_throttle=clamp(snapshot.throttle_pct / 100.0, 0.0, 1.0),
                rtt_ms=1.0,
                min_interval_s=self.min_interval_s,
                max_interval_s=self.max_interval_s,
                used_image=False,
                image_framing=None,
                is_mock=True,
            )

        if stage == 6:
            if snapshot.on_ground and snapshot.gs_kt < 5.0:
                l_phase = "stopped"
                thr_probs = {"cut": 1.0}
                pitch_probs = {"center": 1.0}
                brk_cmd = "firm"
                interval_probs = {"2.5s": 1.0}
            elif snapshot.on_ground:
                l_phase = "rollout"
                thr_probs = {"cut": 1.0}
                pitch_probs = {"center": 1.0}
                brk_cmd = "firm" if snapshot.gs_kt > 20.0 else "light"
                interval_probs = {"0.3s": 0.9, "1.0s": 0.1}
            elif snapshot.agl_ft <= 45.0:
                l_phase = "flare"
                thr_probs = {"cut": 0.85, "slight_down": 0.15}
                pitch_probs = {"pull": 0.65, "slight_pull": 0.35}
                brk_cmd = "none"
                interval_probs = {"0.3s": 0.95, "1.0s": 0.05}
            else:
                l_phase = "short_final" if snapshot.agl_ft <= 350.0 else "final_approach"
                thr_probs = {"hold": 0.65, "slight_down": 0.25, "slight_up": 0.10}
                pitch_probs = {"slight_push": 0.45, "center": 0.40, "slight_pull": 0.15}
                brk_cmd = "none"
                interval_probs = {"0.3s": 0.8, "1.0s": 0.2} if l_phase == "short_final" else {"1.0s": 0.85, "2.5s": 0.15}
            if snapshot.on_ground:
                lnd_flaps = "hold"
            elif snapshot.flaps_index == 0:
                lnd_flaps = "flap_1"
            elif snapshot.flaps_index == 1:
                lnd_flaps = "flap_2"
            elif snapshot.agl_ft <= 350.0 and snapshot.flaps_index < 3:
                lnd_flaps = "flap_3"
            else:
                lnd_flaps = "hold"
            fake_lnd = {
                "answers": {
                    "roll_cmd": {"type": "choice", "probabilities": {"center": 0.9, "slight_left": 0.05, "slight_right": 0.05}},
                    "rudder_cmd": {"type": "choice", "probabilities": {"center": 0.9, "slight_left": 0.05, "slight_right": 0.05}},
                    "pitch_cmd": {"type": "choice", "probabilities": pitch_probs},
                    "throttle_delta": {"type": "choice", "probabilities": thr_probs},
                    "brake_cmd": {"type": "choice", "choice": brk_cmd, "probabilities": {brk_cmd: 0.95}},
                    "flaps_cmd": {"type": "choice", "choice": lnd_flaps, "probabilities": {lnd_flaps: 0.9}},
                    "landing_phase": {"type": "choice", "choice": l_phase, "probabilities": {l_phase: 0.95}},
                    "next_check_in": {"type": "choice", "probabilities": interval_probs},
                },
                "usageMetadata": {"total_input_tokens": 270 + (266 if vision else 0), "total_output_tokens": 0},
            }
            return parse_decision_response(
                fake_lnd,
                current_throttle=clamp(snapshot.throttle_pct / 100.0, 0.0, 1.0),
                rtt_ms=1.0,
                min_interval_s=self.min_interval_s,
                max_interval_s=self.max_interval_s,
                used_image=vision is not None,
                image_framing=vision.framing if vision is not None else None,
                is_mock=True,
            )

        m = mission.lower()
        target_bank = 0.0
        if "left" in m:
            target_bank = -18.0
        elif "right" in m:
            target_bank = 18.0

        bank_err = target_bank - snapshot.bank_deg
        if abs(bank_err) < 2.5:
            roll_probs = {"center": 0.85, "slight_left": 0.075, "slight_right": 0.075}
        elif bank_err > 10.0:
            roll_probs = {"right": 0.70, "slight_right": 0.25, "center": 0.05}
        elif bank_err > 0.0:
            roll_probs = {"slight_right": 0.75, "center": 0.25}
        elif bank_err < -10.0:
            roll_probs = {"left": 0.70, "slight_left": 0.25, "center": 0.05}
        else:
            roll_probs = {"slight_left": 0.75, "center": 0.25}

        target_pitch = 0.0
        if "climb" in m:
            target_pitch = 5.0
        elif "descend" in m:
            target_pitch = -4.0

        pitch_err = target_pitch - snapshot.pitch_deg
        if abs(pitch_err) < 1.5:
            pitch_probs = {"center": 0.85, "slight_pull": 0.075, "slight_push": 0.075}
        elif pitch_err > 0.0:
            pitch_probs = {"slight_pull": 0.75, "pull": 0.15, "center": 0.10}
        else:
            pitch_probs = {"slight_push": 0.75, "push": 0.15, "center": 0.10}

        if snapshot.ias_kt < 85.0:
            thr_probs = {"slight_up": 0.70, "add": 0.20, "hold": 0.10}
        elif snapshot.ias_kt > 115.0:
            thr_probs = {"slight_down": 0.70, "cut": 0.15, "hold": 0.15}
        else:
            thr_probs = {"hold": 0.85, "slight_up": 0.075, "slight_down": 0.075}

        calm = abs(bank_err) < 3.0 and abs(pitch_err) < 2.0 and not snapshot.stall_warn
        if snapshot.stall_warn or abs(snapshot.bank_deg) > 30.0:
            interval_probs = {"0.3s": 0.85, "1.0s": 0.15}
        elif not calm or "turn" in m or "left" in m or "right" in m:
            interval_probs = {"1.0s": 0.75, "2.5s": 0.15, "0.3s": 0.10}
        else:
            interval_probs = {"4.0s": 0.55, "2.5s": 0.35, "1.0s": 0.10}

        answers: dict[str, Any] = {
            "roll_cmd": {"type": "choice", "probabilities": roll_probs},
            "pitch_cmd": {"type": "choice", "probabilities": pitch_probs},
            "throttle_delta": {"type": "choice", "probabilities": thr_probs},
            "next_check_in": {"type": "choice", "probabilities": interval_probs},
        }
        if stage >= 3 or vision is not None:
            is_close = snapshot.agl_ft <= 600
            answers["terrain_ahead"] = {"type": "noul", "noul": 0.12 if not is_close else 0.78}
            answers["terrain_action"] = {
                "type": "choice",
                "choice": "none" if not is_close else "climb_early",
                "probabilities": (
                    {"none": 0.85, "climb_early": 0.15}
                    if not is_close
                    else {"climb_early": 0.65, "bank_left": 0.20, "bank_right": 0.15}
                ),
            }

        in_tok = 220 + (266 if vision is not None else 0)
        fake = {
            "answers": answers,
            "usageMetadata": {
                "total_input_tokens": in_tok,
                "total_output_tokens": 0,
                "total_tokens": in_tok,
            },
        }
        # Simulate human-like ~150 ms response time? Keep fast (0.5 ms) for offline tests.
        _ = (history_table, experience_hint, math.isfinite(snapshot.ias_kt))
        return parse_decision_response(
            fake,
            current_throttle=clamp(snapshot.throttle_pct / 100.0, 0.0, 1.0),
            rtt_ms=1.0,
            min_interval_s=self.min_interval_s,
            max_interval_s=self.max_interval_s,
            used_image=vision is not None,
            image_framing=vision.framing if vision is not None else None,
            is_mock=True,
        )
