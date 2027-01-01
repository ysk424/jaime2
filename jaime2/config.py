"""Configuration and shared constants for JAIME2 v0.1 (Student Pilot)."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Literal

DEFAULT_DECISION_MODEL = "gemini-decision-2"
DECISION_INPUT_USD_PER_1M = 0.10

# MOZA MTQ Throttle Panel (matches jaime convention: 27=ON / 28=OFF -> 25=Delegate / 26=Return)
MOZA_MTQ_VID = 0x346E
MOZA_MTQ_PID = 0x1101
DELEGATE_BUTTON = 25
RETURN_BUTTON = 26

ImageMode = Literal["off", "adaptive", "always"]
VisionFraming = Literal["crop", "full"]
StageNumber = Literal[1, 2, 3]

STAGE_LABELS: dict[int, str] = {
    1: "S1_STRAIGHT",
    2: "S2_TURN",
    3: "S3_TERRAIN_AVOID",
    4: "STAGE_A_TAKEOFF",
    5: "STAGE_B_NAV_GATE",
    6: "STAGE_CD_LANDING",
}

STAGE_ALIASES: dict[str, int] = {
    "1": 1,
    "straight": 1,
    "2": 2,
    "turn": 2,
    "3": 3,
    "terrain": 3,
    "4": 4,
    "a": 4,
    "takeoff": 4,
    "5": 5,
    "b": 5,
    "nav": 5,
    "gate": 5,
    "approach_gate": 5,
    "6": 6,
    "c": 6,
    "d": 6,
    "land": 6,
    "landing": 6,
    "e": 4,
    "solo": 4,
}

DEFAULT_LOG_DIR = Path("logs")
DEFAULT_MEMORY_DIR = Path("memory/local")
DEFAULT_SOLO_VOICES_DIR = Path("voices") / "solo"


@dataclass
class RuntimeConfig:
    """Runtime configuration for a JAIME2 Student Pilot session."""

    model: str = DEFAULT_DECISION_MODEL
    stage: int = 1
    mission: str = "straight"
    image_mode: ImageMode = "adaptive"
    vision_framing: VisionFraming = "crop"
    monitor_index: int = 1
    crop_box: tuple[float, float, float, float] = (0.18, 0.12, 0.82, 0.62)
    image_max_width: int = 512
    image_max_height: int = 320
    image_quality: int = 68
    adaptive_image_interval_s: float = 2.0
    min_interval_s: float = 0.3
    max_interval_s: float = 4.0
    api_timeout_s: float = 5.0
    mock_sim: bool = False
    mock_ai: bool = False
    no_hid: bool = False
    start_delegated: bool = False
    vid: int = MOZA_MTQ_VID
    pid: int = MOZA_MTQ_PID
    delegate_button: int = DELEGATE_BUTTON
    return_button: int = RETURN_BUTTON
    log_dir: Path = DEFAULT_LOG_DIR
    memory_dir: Path = DEFAULT_MEMORY_DIR
    voices_dir: Path = DEFAULT_SOLO_VOICES_DIR
    solo_mode: bool = False
    voice_enabled: bool = False
    dll_path: str | None = None
    aircraft_override: str | None = None
    duration_s: float | None = None
    quiet: bool = False
