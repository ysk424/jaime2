"""Forward cockpit vision capture supporting windshield crop (default) and full-window downscale comparison."""

from __future__ import annotations

import base64
from collections.abc import Callable
from dataclasses import dataclass
import io

import mss
from PIL import Image

from .config import VisionFraming


@dataclass(frozen=True)
class CapturedVision:
    jpeg_bytes: bytes
    width: int
    height: int
    framing: VisionFraming
    monitor_index: int

    def to_base64(self) -> str:
        return base64.b64encode(self.jpeg_bytes).decode("ascii")


def apply_windshield_crop(
    img: Image.Image,
    crop_box: tuple[float, float, float, float],
) -> Image.Image:
    """Crop a normalized (left, top, right, bottom) rectangle representing the forward windshield view."""
    l_frac, t_frac, r_frac, b_frac = crop_box
    w, h = img.size
    left = max(0, min(w - 1, int(round(w * l_frac))))
    top = max(0, min(h - 1, int(round(h * t_frac))))
    right = max(left + 1, min(w, int(round(w * r_frac))))
    bottom = max(top + 1, min(h, int(round(h * b_frac))))
    return img.crop((left, top, right, bottom))


class ForwardVisionCapturer:
    """Captures compact JPEG frames for Stage 3 terrain avoidance without external radar/terrain data."""

    def __init__(
        self,
        *,
        monitor_index: int = 1,
        framing: VisionFraming = "crop",
        crop_box: tuple[float, float, float, float] = (0.18, 0.12, 0.82, 0.62),
        max_width: int = 512,
        max_height: int = 320,
        jpeg_quality: int = 68,
        capture_fn: Callable[[VisionFraming], CapturedVision] | None = None,
    ) -> None:
        self.monitor_index = max(0, int(monitor_index))
        self.framing: VisionFraming = framing
        self.crop_box = crop_box
        self.max_width = max(160, int(max_width))
        self.max_height = max(120, int(max_height))
        self.jpeg_quality = max(35, min(92, int(jpeg_quality)))
        self._capture_fn = capture_fn

    def capture(self, framing: VisionFraming | None = None) -> CapturedVision:
        mode: VisionFraming = framing or self.framing
        if self._capture_fn is not None:
            return self._capture_fn(mode)

        with mss.mss() as sct:
            monitors = sct.monitors
            idx = self.monitor_index
            if idx >= len(monitors):
                idx = 1 if len(monitors) > 1 else 0
            raw = sct.grab(monitors[idx])
            img = Image.frombytes("RGB", raw.size, raw.bgra, "raw", "BGRX")

        if mode == "crop":
            img = apply_windshield_crop(img, self.crop_box)

        if img.width > self.max_width or img.height > self.max_height:
            img.thumbnail((self.max_width, self.max_height), Image.Resampling.BILINEAR)

        buf = io.BytesIO()
        img.save(buf, format="JPEG", quality=self.jpeg_quality, optimize=True)
        return CapturedVision(
            jpeg_bytes=buf.getvalue(),
            width=img.width,
            height=img.height,
            framing=mode,
            monitor_index=idx,
        )
