"""Pre-record JAIME2 Solo Flight English co-pilot WAV clips using Gemini TTS (Despina).

All generated WAV files are saved under voices/solo/ (Git-ignored).
Pure Python stdlib — zero extra dependencies required.
"""

from __future__ import annotations

import argparse
import base64
import json
from pathlib import Path
import struct
import time
import urllib.error
import urllib.parse
import urllib.request
import wave

from jaime2.commentary import (
    DEFAULT_SOLO_VOICES_DIR,
    DEFAULT_TTS_MODEL,
    DEFAULT_VOICE_NAME,
    SOLO_VOICE_SCRIPTS,
)
from jaime2.gemini_key import load_gemini_api_key


def trim_pcm16_silence(
    pcm_bytes: bytes,
    sample_rate: int = 24000,
    threshold: int = 220,
    pad_ms: float = 35.0,
) -> bytes:
    """Trim leading and trailing silence from mono 16-bit signed PCM."""
    count = len(pcm_bytes) // 2
    if count == 0:
        return pcm_bytes
    samples = struct.unpack(f"<{count}h", pcm_bytes[: count * 2])
    first = next((i for i, v in enumerate(samples) if abs(v) >= threshold), None)
    if first is None:
        return pcm_bytes
    last = next((i for i in range(count - 1, -1, -1) if abs(samples[i]) >= threshold), count - 1)
    pad = int(sample_rate * (pad_ms / 1000.0))
    start = max(0, first - pad)
    end = min(count, last + pad + 1)
    return struct.pack(f"<{end - start}h", *samples[start:end])


def _extract_audio_bytes(res: dict) -> tuple[bytes, int]:
    """Extract raw mono PCM16 bytes and sample rate from Gemini TTS response."""
    candidates = res.get("candidates") or []
    for cand in candidates:
        parts = (cand.get("content") or {}).get("parts") or []
        for part in parts:
            inline = part.get("inlineData") or part.get("inline_data")
            if not inline or not inline.get("data"):
                continue
            mime = str(inline.get("mimeType") or inline.get("mime_type") or "")
            raw = base64.b64decode(inline["data"])
            if "wav" in mime.lower():
                import io

                with wave.open(io.BytesIO(raw), "rb") as wf:
                    return wf.readframes(wf.getnframes()), wf.getframerate()
            sr = 24000
            if "rate=" in mime:
                try:
                    sr = int(mime.split("rate=")[1].split(";")[0].strip())
                except ValueError:
                    sr = 24000
            return raw, sr
    raise RuntimeError(f"TTS応答に音声データが含まれていません: {json.dumps(res)[:300]}")


def synthesize_english_line(
    api_key: str,
    line: str,
    *,
    model: str = DEFAULT_TTS_MODEL,
    voice: str = DEFAULT_VOICE_NAME,
    timeout_s: float = 45.0,
) -> tuple[bytes, int]:
    """Call Gemini TTS REST API and return (trimmed_pcm16_bytes, sample_rate)."""
    url = (
        f"https://generativelanguage.googleapis.com/v1beta/models/{model}:generateContent?key="
        + urllib.parse.quote(api_key, safe="")
    )
    style_prompt = (
        "Read ONLY the following line aloud in bright, upbeat, warm, enthusiastic, and highly professional English "
        "like a friendly airline First Officer sitting right next to the Captain in a Cessna 172 cockpit. "
        "Clear ATC-standard pronunciation, natural confident pace, smiling tone:\n"
        f"{line}"
    )
    payload = {
        "contents": [{"parts": [{"text": style_prompt}]}],
        "generationConfig": {
            "responseModalities": ["AUDIO"],
            "speechConfig": {
                "voiceConfig": {
                    "prebuiltVoiceConfig": {
                        "voiceName": voice,
                    }
                }
            },
        },
    }

    last_err: Exception | None = None
    for attempt in range(4):
        try:
            req = urllib.request.Request(
                url,
                data=json.dumps(payload).encode("utf-8"),
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib.request.urlopen(req, timeout=timeout_s) as resp:
                data = json.loads(resp.read().decode("utf-8"))
            pcm, sr = _extract_audio_bytes(data)
            return trim_pcm16_silence(pcm, sr), sr
        except urllib.error.HTTPError as exc:
            body = exc.read().decode("utf-8", errors="ignore")
            last_err = RuntimeError(f"HTTP {exc.code}: {body[:240]}")
            if exc.code == 429 or exc.code >= 500:
                wait_s = 6.0 * (attempt + 1)
                print(f"    [RETRY] HTTP {exc.code} -> {wait_s:.0f}s 待機...")
                time.sleep(wait_s)
                continue
            break
        except Exception as exc:
            last_err = exc
            time.sleep(2.0 * (attempt + 1))
    assert last_err is not None
    raise last_err


def write_wav(path: Path, pcm_bytes: bytes, sample_rate: int = 24000) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with wave.open(str(path), "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(sample_rate)
        wf.writeframes(pcm_bytes)


def main() -> int:
    p = argparse.ArgumentParser(description="Pre-record JAIME2 Solo Flight English WAV clips (Gemini TTS)")
    p.add_argument("--out-dir", type=Path, default=DEFAULT_SOLO_VOICES_DIR, help="Output folder (default: voices/solo)")
    p.add_argument("--model", default=DEFAULT_TTS_MODEL, help=f"TTS model (default: {DEFAULT_TTS_MODEL})")
    p.add_argument("--voice", default=DEFAULT_VOICE_NAME, help=f"Voice name (default: {DEFAULT_VOICE_NAME})")
    p.add_argument("--delay", type=float, default=1.2, help="Seconds between API requests (default: 1.2)")
    p.add_argument("--only", nargs="*", default=None, help="Generate only specific clip keys")
    p.add_argument("--force", action="store_true", help="Overwrite existing WAV files")
    p.add_argument("--list", action="store_true", help="List script keys and exit")
    args = p.parse_args()

    if args.list:
        for k, v in SOLO_VOICE_SCRIPTS.items():
            print(f"{k:22s}: {v}")
        return 0

    api_key = load_gemini_api_key()
    keys = args.only if args.only else list(SOLO_VOICE_SCRIPTS.keys())
    args.out_dir.mkdir(parents=True, exist_ok=True)

    done = 0
    skipped = 0
    for idx, key in enumerate(keys, 1):
        if key not in SOLO_VOICE_SCRIPTS:
            print(f"[SKIP] unknown key: {key}")
            continue
        out_path = args.out_dir / f"{key}.wav"
        if out_path.is_file() and not args.force:
            print(f"[{idx:02d}/{len(keys):02d}] SKIP (exists) {key}.wav")
            skipped += 1
            continue
        text = SOLO_VOICE_SCRIPTS[key]
        print(f"[{idx:02d}/{len(keys):02d}] REC {key}.wav -> {text[:64]}...")
        pcm, sr = synthesize_english_line(api_key, text, model=args.model, voice=args.voice)
        write_wav(out_path, pcm, sr)
        dur_s = (len(pcm) / 2) / sr
        print(f"    OK ({dur_s:.1f}s @ {sr}Hz) -> {out_path}")
        done += 1
        if idx < len(keys) and args.delay > 0:
            time.sleep(args.delay)

    print(f"\n完了: 生成 {done} 件 / スキップ {skipped} 件 / 保存先 {args.out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
