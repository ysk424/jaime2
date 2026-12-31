"""Load GEMINI_API_KEY from Windows user environment or process environment."""

from __future__ import annotations

import os


def load_gemini_api_key() -> str:
    """Return GEMINI_API_KEY from HKCU\\Environment (Windows) or os.environ."""
    try:
        import winreg

        with winreg.OpenKey(winreg.HKEY_CURRENT_USER, "Environment") as reg_key:
            val, _ = winreg.QueryValueEx(reg_key, "GEMINI_API_KEY")
            if isinstance(val, str) and val.strip():
                return val.strip()
    except (ImportError, OSError):
        pass
    env_key = os.environ.get("GEMINI_API_KEY", "").strip()
    if env_key:
        return env_key
    raise RuntimeError(
        "環境変数 GEMINI_API_KEY が見つかりません。Windows ユーザー環境変数または環境変数 GEMINI_API_KEY を設定してください。"
    )
