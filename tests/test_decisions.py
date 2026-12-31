from __future__ import annotations

import pytest

from jaime2.decisions import (
    MockDecisionClient,
    build_decisions_payload,
    build_prompt_text,
    build_questions,
    parse_decision_response,
)
from jaime2.telemetry import FlightSnapshot
from jaime2.vision import CapturedVision


def test_payload_lean_text_vs_multimodal_image() -> None:
    snap = FlightSnapshot(t_s=1.0, aircraft="Cessna 172", alt_msl_ft=4200, agl_ft=1500, ias_kt=98)
    prompt = build_prompt_text(
        stage=1,
        mission="straight",
        snapshot=snap,
        history_table="(no prior samples)",
        experience_hint="EXP: first flight",
        has_image=False,
    )
    q1 = build_questions(1)
    assert "terrain_ahead" not in q1
    p_text = build_decisions_payload(model="gemini-decision-2", prompt_text=prompt, questions=q1)
    assert isinstance(p_text["input"], str)

    q3_no_img = build_questions(3, include_terrain=False)
    assert "terrain_ahead" not in q3_no_img
    assert "terrain_action" not in q3_no_img
    q3 = build_questions(3, include_terrain=True)
    assert "terrain_ahead" in q3
    assert "terrain_action" in q3
    vis = CapturedVision(jpeg_bytes=b"\xff\xd8\xff", width=320, height=180, framing="crop", monitor_index=1)
    p_img = build_decisions_payload(model="gemini-decision-2", prompt_text=prompt, questions=q3, vision=vis)
    assert isinstance(p_img["input"], list)
    assert p_img["input"][1]["type"] == "image"
    assert p_img["input"][1]["mime_type"] == "image/jpeg"
    assert "data" in p_img["input"][1]
    assert "inline_data" not in p_img["input"][1]
    assert p_img["input"][1]["resolution"] == "low"


def test_parse_decision_response_weighted_and_urgent_interval() -> None:
    raw = {
        "answers": {
            "roll_cmd": {"type": "choice", "probabilities": {"center": 0.5, "slight_right": 0.5}},
            "pitch_cmd": {"type": "choice", "probabilities": {"slight_pull": 1.0}},
            "throttle_delta": {"type": "choice", "probabilities": {"slight_up": 0.5, "hold": 0.5}},
            "next_check_in": {"type": "choice", "probabilities": {"0.3s": 0.6, "4.0s": 0.4}},
            "terrain_ahead": {"type": "noul", "noul": 0.82},
            "terrain_action": {"type": "choice", "choice": "climb_early", "probabilities": {"climb_early": 0.7, "bank_left": 0.3}},
        },
        "usageMetadata": {"total_input_tokens": 500, "total_output_tokens": 0},
    }
    res = parse_decision_response(raw, current_throttle=0.6, rtt_ms=165.0, used_image=True, image_framing="crop")
    assert res.target_command.roll == pytest.approx(0.04)
    assert res.target_command.pitch == pytest.approx(0.06)
    assert res.target_command.throttle == pytest.approx(0.625)
    # High urgent probability biases cadence down even if 4.0s has tail probability.
    assert res.next_check_in_s <= 0.35
    assert res.terrain_ahead_prob == pytest.approx(0.82)
    assert res.terrain_action == "climb_early"
    assert res.input_tokens == 500
    assert res.output_tokens == 0
    assert res.estimated_usd == pytest.approx(0.00005)


def test_parse_usage_variants() -> None:
    raw_alt = {
        "answers": {},
        "usage": {"input_tokens": 312, "output_tokens": 0},
    }
    res = parse_decision_response(raw_alt, current_throttle=0.5, rtt_ms=150.0)
    assert res.input_tokens == 312
    assert res.output_tokens == 0
    assert res.raw_usage == {"input_tokens": 312, "output_tokens": 0}

    raw_missing = {"answers": {}}
    res2 = parse_decision_response(raw_missing, current_throttle=0.5, rtt_ms=150.0)
    assert res2.input_tokens == 0
    assert res2.raw_usage == {"response_keys": ["answers"]}


def test_mock_decision_client_adaptive_cadence() -> None:
    client = MockDecisionClient()
    calm = FlightSnapshot(t_s=0.0, ias_kt=98, bank_deg=0.5, pitch_deg=0.2, agl_ft=1500)
    r_calm = client.decide(
        stage=1, mission="straight", snapshot=calm, history_table="", experience_hint="", vision=None
    )
    assert r_calm.next_check_in_s >= 2.5

    r_turn = client.decide(
        stage=2, mission="right", snapshot=calm, history_table="", experience_hint="", vision=None
    )
    assert r_turn.target_command.roll > 0.0
    assert r_turn.next_check_in_s < r_calm.next_check_in_s
