from __future__ import annotations

from PIL import Image

from jaime2.authority import select_authority_from_buttons
from jaime2.telemetry import FlightSnapshot, VestibularInterrupt
from jaime2.vision import apply_windshield_crop


def test_moza_25_26_authority_selection() -> None:
    assert select_authority_from_buttons({25}) == "jaime2"
    assert select_authority_from_buttons({26}) == "captain"
    assert select_authority_from_buttons(set()) is None
    assert select_authority_from_buttons({25, 26}) is None


def test_windshield_crop_dimensions() -> None:
    img = Image.new("RGB", (1000, 500), (10, 20, 30))
    cropped = apply_windshield_crop(img, (0.2, 0.1, 0.8, 0.6))
    assert cropped.size == (600, 250)


def test_vestibular_interrupt_ignores_terrain_agl_drop() -> None:
    vi = VestibularInterrupt(bank_jump_deg=8.0, pitch_jump_deg=5.0, g_jump=0.35)
    base = FlightSnapshot(t_s=0.0, agl_ft=2000.0, bank_deg=0.0, pitch_deg=0.0, g_force=1.0)
    assert vi.check(base) is None

    # Dropping AGL straight toward a mountain must NOT trigger an artificial TAWS interrupt.
    low_agl = FlightSnapshot(t_s=1.0, agl_ft=50.0, bank_deg=0.5, pitch_deg=0.2, g_force=1.01)
    assert vi.check(low_agl) is None

    sudden_bank = FlightSnapshot(t_s=1.5, agl_ft=1500.0, bank_deg=12.0, pitch_deg=0.0, g_force=1.0)
    reason = vi.check(sudden_bank)
    assert reason is not None and reason.startswith("bank_jump")
