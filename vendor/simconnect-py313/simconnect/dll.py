"""SimConnect.dll discovery and 64-bit validation for MSFS 2024 / Python 3.13."""

from __future__ import annotations

import os
import platform
import struct
from pathlib import Path
from typing import Any

from .scdefs import windll

SIMCONNECT_DLL_ENV = "SIMCONNECT_DLL_PATH"
_PE_MACHINE_AMD64 = 0x8664
_PE_MACHINE_I386 = 0x014C


def _normalize_candidate(raw: str | os.PathLike[str]) -> Path:
    path = Path(raw).expanduser()
    if path.is_dir():
        return path / "SimConnect.dll"
    return path


def default_dll_search_paths() -> list[Path]:
    """Return ordered default candidate paths for 64-bit MSFS 2024 / 2020 SimConnect.dll."""
    candidates: list[Path] = []

    msfs2024_sdk = os.environ.get("MSFS2024_SDK")
    if msfs2024_sdk:
        candidates.append(Path(msfs2024_sdk) / "SimConnect SDK" / "lib" / "SimConnect.dll")

    candidates.append(Path(r"C:\MSFS 2024 SDK\SimConnect SDK\lib\SimConnect.dll"))

    msfs_sdk = os.environ.get("MSFS_SDK")
    if msfs_sdk:
        candidates.append(Path(msfs_sdk) / "SimConnect SDK" / "lib" / "SimConnect.dll")

    candidates.extend(
        [
            Path(r"C:\MSFS SDK\SimConnect SDK\lib\SimConnect.dll"),
            Path(r"C:\XboxGames\Microsoft Flight Simulator 2024\Content\SimConnect.dll"),
            Path(r"C:\Program Files (x86)\Steam\steamapps\common\Limitless\SimConnect.dll"),
            Path(r"C:\Program Files (x86)\Steam\steamapps\common\MicrosoftFlightSimulator2024\SimConnect.dll"),
            Path(r"C:\Program Files (x86)\Steam\steamapps\common\MicrosoftFlightSimulator\SimConnect.dll"),
            Path.cwd() / "lib" / "SimConnect.dll",
            Path.cwd() / "SimConnect.dll",
            Path(__file__).resolve().parent / "SimConnect.dll",
            Path(r"C:\Program Files\LorbyAxisAndOhs_MSFS24\SimConnect.dll"),
        ]
    )

    # Deduplicate while preserving search priority
    seen: set[str] = set()
    unique: list[Path] = []
    for p in candidates:
        key = str(p).casefold()
        if key not in seen:
            seen.add(key)
            unique.append(p)
    return unique


def _dll_supports_input_events(dll_file: Path) -> bool:
    """Return True if a 64-bit SimConnect.dll exports the MSFS 2024 Input Events API."""
    try:
        data = dll_file.read_bytes()
    except OSError:
        return False
    return b"SimConnect_EnumerateInputEvents" in data and b"SimConnect_SetInputEvent" in data


def resolve_simconnect_dll_path(dll_path: str | os.PathLike[str] | None = None) -> Path:
    """Resolve SimConnect.dll from explicit argument, SIMCONNECT_DLL_PATH, or default MSFS 2024 paths."""
    if dll_path is not None and str(dll_path).strip():
        candidate = _normalize_candidate(dll_path)
        if candidate.is_file():
            return candidate.resolve()
        raise FileNotFoundError(
            f"Specified SimConnect.dll not found: {candidate}\n"
            f"Pass a valid 64-bit SimConnect.dll path or set {SIMCONNECT_DLL_ENV}."
        )

    env_val = os.environ.get(SIMCONNECT_DLL_ENV, "").strip()
    if env_val:
        candidate = _normalize_candidate(env_val)
        if candidate.is_file():
            return candidate.resolve()
        raise FileNotFoundError(
            f"{SIMCONNECT_DLL_ENV} points to a non-existent file: {candidate}\n"
            f"Update {SIMCONNECT_DLL_ENV} to a valid 64-bit MSFS 2024 SDK SimConnect.dll."
        )

    searched = default_dll_search_paths()
    existing = [p for p in searched if p.is_file()]
    if existing:
        # Prefer an MSFS 2024 DLL that exports Input Events (needed for cockpit B-var switches like No Smoking / Seatbelts)
        for candidate in existing:
            if _dll_supports_input_events(candidate):
                return candidate.resolve()
        return existing[0].resolve()

    searched_list = "\n".join(f"  - {p}" for p in searched)
    raise FileNotFoundError(
        "SimConnect.dll could not be found automatically.\n"
        f"Set environment variable {SIMCONNECT_DLL_ENV} or pass dll_path=... to SimConnect().\n"
        "Example (MSFS 2024 SDK):\n"
        r'  $env:SIMCONNECT_DLL_PATH = "C:\MSFS 2024 SDK\SimConnect SDK\lib\SimConnect.dll"'
        "\nSearched locations:\n"
        f"{searched_list}"
    )


def _read_pe_machine(dll_file: Path) -> int | None:
    """Read Windows PE COFF machine type (returns None if not a valid PE file)."""
    try:
        with dll_file.open("rb") as fh:
            dos = fh.read(64)
            if len(dos) < 64 or dos[:2] != b"MZ":
                return None
            pe_offset = struct.unpack_from("<I", dos, 60)[0]
            fh.seek(pe_offset)
            pe_hdr = fh.read(6)
            if len(pe_hdr) < 6 or pe_hdr[:4] != b"PE\x00\x00":
                return None
            return struct.unpack_from("<H", pe_hdr, 4)[0]
    except OSError:
        return None


def load_simconnect_dll(dll_path: str | os.PathLike[str] | None = None) -> tuple[Any, Path]:
    """Resolve, validate architecture, and load SimConnect.dll via ctypes."""
    resolved = resolve_simconnect_dll_path(dll_path)

    py_bits = platform.architecture()[0]
    machine = _read_pe_machine(resolved)
    if py_bits == "64bit" and machine == _PE_MACHINE_I386:
        raise OSError(
            f"32-bit SimConnect.dll cannot be loaded in 64-bit Python: {resolved}\n"
            "Use the 64-bit SimConnect.dll from the MSFS 2024 SDK."
        )
    if py_bits == "32bit" and machine == _PE_MACHINE_AMD64:
        raise OSError(
            f"64-bit SimConnect.dll cannot be loaded in 32-bit Python: {resolved}\n"
            "Run with 64-bit Python 3.13."
        )

    dll = windll.LoadLibrary(str(resolved))
    return dll, resolved
