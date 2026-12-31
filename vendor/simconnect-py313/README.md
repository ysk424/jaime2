# simconnect-py313

MIT-licensed fork of [patricksurry/pysimconnect](https://github.com/patricksurry/pysimconnect), stripped to the zero-dependency core SimConnect `ctypes` wrapper and updated for **Python 3.13** and **MSFS 2024**.

## Key Changes from Upstream

- Pure PEP 621 `pyproject.toml` (`setuptools>=68`, `requires-python = ">=3.13"`, zero third-party runtime dependencies).
- Replaced `os.path` / unclosed `open()` resource loading with `importlib.resources` and `pathlib.Path`.
- Removed bundled proprietary `SimConnect.dll`; added `resolve_simconnect_dll_path()` supporting an explicit `dll_path` argument, `SIMCONNECT_DLL_PATH` environment variable, MSFS 2024 SDK / Steam / Xbox default locations, and 64-bit PE architecture validation.
- Hardened Python 3.13 `ctypes` handling: cached `DispatchProc` callback, UTF-8 `str`/`bytes` encoding for `STRING256` data packing, 32-bit unsigned `DWORD` conversion for `send_event`, and graceful optional symbol binding for newer MSFS 2024 SDK DLLs.
