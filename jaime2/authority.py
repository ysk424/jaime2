"""MOZA MTQ Button 25/26 toggle monitor for Captain -> JAIME2 flight control delegation.

Convention matches jaime's AFK Guard (27=ON / 28=OFF):
- Button 25 = DELEGATE (ON: JAIME2 flies 3 axes)
- Button 26 = RETURN   (OFF: Captain flies; JAIME2 stops sending axis events immediately)
"""

from __future__ import annotations

from collections.abc import Callable
import ctypes
from ctypes import wintypes
import threading
import time
from typing import Literal

from .config import DELEGATE_BUTTON, MOZA_MTQ_PID, MOZA_MTQ_VID, RETURN_BUTTON

AuthorityMode = Literal["captain", "jaime2"]

_DIGCF_PRESENT = 0x00000002
_DIGCF_DEVICEINTERFACE = 0x00000010
_GENERIC_READ = 0x80000000
_FILE_SHARE_READ = 0x00000001
_FILE_SHARE_WRITE = 0x00000002
_OPEN_EXISTING = 3
_FILE_FLAG_OVERLAPPED = 0x40000000
_INVALID_HANDLE_VALUE = wintypes.HANDLE(-1).value
_ERROR_IO_PENDING = 997
_WAIT_OBJECT_0 = 0x00000000
_WAIT_TIMEOUT = 0x00000102
_HIDP_INPUT = 0
_HIDP_STATUS_SUCCESS = 0x00110000
_USAGE_PAGE_BUTTON = 0x0009


class _GUID(ctypes.Structure):
    _fields_ = [
        ("Data1", wintypes.DWORD),
        ("Data2", wintypes.WORD),
        ("Data3", wintypes.WORD),
        ("Data4", ctypes.c_ubyte * 8),
    ]


class _SP_DEVICE_INTERFACE_DATA(ctypes.Structure):
    _fields_ = [
        ("cbSize", wintypes.DWORD),
        ("InterfaceClassGuid", _GUID),
        ("Flags", wintypes.DWORD),
        ("Reserved", ctypes.c_size_t),
    ]


class _HIDD_ATTRIBUTES(ctypes.Structure):
    _fields_ = [
        ("Size", wintypes.DWORD),
        ("VendorID", wintypes.USHORT),
        ("ProductID", wintypes.USHORT),
        ("VersionNumber", wintypes.USHORT),
    ]


class _HIDP_CAPS(ctypes.Structure):
    _fields_ = [
        ("Usage", wintypes.USHORT),
        ("UsagePage", wintypes.USHORT),
        ("InputReportByteLength", wintypes.USHORT),
        ("OutputReportByteLength", wintypes.USHORT),
        ("FeatureReportByteLength", wintypes.USHORT),
        ("Reserved", wintypes.USHORT * 17),
        ("NumberLinkCollectionNodes", wintypes.USHORT),
        ("NumberInputButtonCaps", wintypes.USHORT),
        ("NumberInputValueCaps", wintypes.USHORT),
        ("NumberInputDataIndices", wintypes.USHORT),
        ("NumberOutputButtonCaps", wintypes.USHORT),
        ("NumberOutputValueCaps", wintypes.USHORT),
        ("NumberOutputDataIndices", wintypes.USHORT),
        ("NumberFeatureButtonCaps", wintypes.USHORT),
        ("NumberFeatureValueCaps", wintypes.USHORT),
        ("NumberFeatureDataIndices", wintypes.USHORT),
    ]


class _OVERLAPPED(ctypes.Structure):
    _fields_ = [
        ("Internal", ctypes.c_size_t),
        ("InternalHigh", ctypes.c_size_t),
        ("Offset", wintypes.DWORD),
        ("OffsetHigh", wintypes.DWORD),
        ("hEvent", wintypes.HANDLE),
    ]


def select_authority_from_buttons(
    active_buttons: set[int],
    *,
    delegate_button: int = DELEGATE_BUTTON,
    return_button: int = RETURN_BUTTON,
) -> AuthorityMode | None:
    """Resolve exclusive MOZA 25/26 toggle state; returns None when neither or both are pressed."""
    has_on = delegate_button in active_buttons
    has_off = return_button in active_buttons
    if has_off and not has_on:
        return "captain"
    if has_on and not has_off:
        return "jaime2"
    return None


def _load_win_apis():
    setupapi = ctypes.WinDLL("setupapi.dll", use_last_error=True)
    hid = ctypes.WinDLL("hid.dll", use_last_error=True)
    kernel32 = ctypes.WinDLL("kernel32.dll", use_last_error=True)

    hid.HidD_GetHidGuid.argtypes = [ctypes.POINTER(_GUID)]
    hid.HidD_GetHidGuid.restype = None

    setupapi.SetupDiGetClassDevsW.argtypes = [
        ctypes.POINTER(_GUID),
        wintypes.LPCWSTR,
        wintypes.HWND,
        wintypes.DWORD,
    ]
    setupapi.SetupDiGetClassDevsW.restype = wintypes.HANDLE

    setupapi.SetupDiEnumDeviceInterfaces.argtypes = [
        wintypes.HANDLE,
        ctypes.c_void_p,
        ctypes.POINTER(_GUID),
        wintypes.DWORD,
        ctypes.POINTER(_SP_DEVICE_INTERFACE_DATA),
    ]
    setupapi.SetupDiEnumDeviceInterfaces.restype = wintypes.BOOL

    setupapi.SetupDiGetDeviceInterfaceDetailW.argtypes = [
        wintypes.HANDLE,
        ctypes.POINTER(_SP_DEVICE_INTERFACE_DATA),
        ctypes.c_void_p,
        wintypes.DWORD,
        ctypes.POINTER(wintypes.DWORD),
        ctypes.c_void_p,
    ]
    setupapi.SetupDiGetDeviceInterfaceDetailW.restype = wintypes.BOOL
    setupapi.SetupDiDestroyDeviceInfoList.argtypes = [wintypes.HANDLE]
    setupapi.SetupDiDestroyDeviceInfoList.restype = wintypes.BOOL

    kernel32.CreateFileW.argtypes = [
        wintypes.LPCWSTR,
        wintypes.DWORD,
        wintypes.DWORD,
        ctypes.c_void_p,
        wintypes.DWORD,
        wintypes.DWORD,
        wintypes.HANDLE,
    ]
    kernel32.CreateFileW.restype = wintypes.HANDLE
    kernel32.CloseHandle.argtypes = [wintypes.HANDLE]
    kernel32.CloseHandle.restype = wintypes.BOOL
    kernel32.CreateEventW.argtypes = [ctypes.c_void_p, wintypes.BOOL, wintypes.BOOL, wintypes.LPCWSTR]
    kernel32.CreateEventW.restype = wintypes.HANDLE
    kernel32.ResetEvent.argtypes = [wintypes.HANDLE]
    kernel32.ResetEvent.restype = wintypes.BOOL
    kernel32.ReadFile.argtypes = [
        wintypes.HANDLE,
        ctypes.c_void_p,
        wintypes.DWORD,
        ctypes.POINTER(wintypes.DWORD),
        ctypes.POINTER(_OVERLAPPED),
    ]
    kernel32.ReadFile.restype = wintypes.BOOL
    kernel32.WaitForSingleObject.argtypes = [wintypes.HANDLE, wintypes.DWORD]
    kernel32.WaitForSingleObject.restype = wintypes.DWORD
    kernel32.GetOverlappedResult.argtypes = [
        wintypes.HANDLE,
        ctypes.POINTER(_OVERLAPPED),
        ctypes.POINTER(wintypes.DWORD),
        wintypes.BOOL,
    ]
    kernel32.GetOverlappedResult.restype = wintypes.BOOL
    kernel32.CancelIoEx.argtypes = [wintypes.HANDLE, ctypes.POINTER(_OVERLAPPED)]
    kernel32.CancelIoEx.restype = wintypes.BOOL

    hid.HidD_GetAttributes.argtypes = [wintypes.HANDLE, ctypes.POINTER(_HIDD_ATTRIBUTES)]
    hid.HidD_GetAttributes.restype = wintypes.BOOL
    hid.HidD_GetProductString.argtypes = [wintypes.HANDLE, ctypes.c_void_p, wintypes.ULONG]
    hid.HidD_GetProductString.restype = wintypes.BOOL
    hid.HidD_GetPreparsedData.argtypes = [wintypes.HANDLE, ctypes.POINTER(ctypes.c_void_p)]
    hid.HidD_GetPreparsedData.restype = wintypes.BOOL
    hid.HidD_FreePreparsedData.argtypes = [ctypes.c_void_p]
    hid.HidD_FreePreparsedData.restype = wintypes.BOOL
    hid.HidP_GetCaps.argtypes = [ctypes.c_void_p, ctypes.POINTER(_HIDP_CAPS)]
    hid.HidP_GetCaps.restype = wintypes.LONG
    hid.HidP_MaxUsageListLength.argtypes = [ctypes.c_int, wintypes.USHORT, ctypes.c_void_p]
    hid.HidP_MaxUsageListLength.restype = wintypes.ULONG
    hid.HidP_GetUsages.argtypes = [
        ctypes.c_int,
        wintypes.USHORT,
        wintypes.USHORT,
        ctypes.POINTER(wintypes.USHORT),
        ctypes.POINTER(wintypes.ULONG),
        ctypes.c_void_p,
        ctypes.c_char_p,
        wintypes.ULONG,
    ]
    hid.HidP_GetUsages.restype = wintypes.LONG
    return setupapi, hid, kernel32


def find_hid_device(vid: int = MOZA_MTQ_VID, pid: int = MOZA_MTQ_PID) -> tuple[str, str]:
    setupapi, hid, kernel32 = _load_win_apis()
    guid = _GUID()
    hid.HidD_GetHidGuid(ctypes.byref(guid))
    devinfo = setupapi.SetupDiGetClassDevsW(
        ctypes.byref(guid), None, None, _DIGCF_PRESENT | _DIGCF_DEVICEINTERFACE
    )
    if devinfo == _INVALID_HANDLE_VALUE:
        raise OSError(f"SetupDiGetClassDevsW failed (err={ctypes.get_last_error()})")

    try:
        idx = 0
        cb_detail = 8 if ctypes.sizeof(ctypes.c_void_p) == 8 else 6
        while True:
            iface = _SP_DEVICE_INTERFACE_DATA()
            iface.cbSize = ctypes.sizeof(iface)
            if not setupapi.SetupDiEnumDeviceInterfaces(
                devinfo, None, ctypes.byref(guid), idx, ctypes.byref(iface)
            ):
                break
            idx += 1

            req = wintypes.DWORD(0)
            setupapi.SetupDiGetDeviceInterfaceDetailW(
                devinfo, ctypes.byref(iface), None, 0, ctypes.byref(req), None
            )
            if req.value == 0:
                continue
            buf = ctypes.create_string_buffer(req.value)
            ctypes.cast(buf, ctypes.POINTER(wintypes.DWORD))[0] = cb_detail
            if not setupapi.SetupDiGetDeviceInterfaceDetailW(
                devinfo, ctypes.byref(iface), buf, req.value, None, None
            ):
                continue

            path = ctypes.wstring_at(ctypes.addressof(buf) + 4)
            handle = kernel32.CreateFileW(
                path, _GENERIC_READ, _FILE_SHARE_READ | _FILE_SHARE_WRITE, None, _OPEN_EXISTING, 0, None
            )
            if handle == _INVALID_HANDLE_VALUE:
                continue
            try:
                attrs = _HIDD_ATTRIBUTES(Size=ctypes.sizeof(_HIDD_ATTRIBUTES))
                if not hid.HidD_GetAttributes(handle, ctypes.byref(attrs)):
                    continue
                if attrs.VendorID != vid or attrs.ProductID != pid:
                    continue
                pp = ctypes.c_void_p()
                if not hid.HidD_GetPreparsedData(handle, ctypes.byref(pp)):
                    continue
                try:
                    caps = _HIDP_CAPS()
                    hid.HidP_GetCaps(pp, ctypes.byref(caps))
                    if caps.NumberInputButtonCaps == 0:
                        continue
                finally:
                    hid.HidD_FreePreparsedData(pp)
                pbuf = ctypes.create_unicode_buffer(256)
                ok_name = hid.HidD_GetProductString(handle, pbuf, ctypes.sizeof(pbuf))
                return path, (pbuf.value if ok_name else f"VID_{vid:04X}&PID_{pid:04X}")
            finally:
                kernel32.CloseHandle(handle)
    finally:
        setupapi.SetupDiDestroyDeviceInfoList(devinfo)

    raise FileNotFoundError(
        f"HID デバイス VID=0x{vid:04X} PID=0x{pid:04X} が見つかりませんでした。USB 接続を確認してください。"
    )


def _stream_hid_buttons(
    device_path: str,
    on_report: Callable[[set[int]], None],
    *,
    stop_event: threading.Event,
) -> None:
    _, hid, kernel32 = _load_win_apis()
    handle = kernel32.CreateFileW(
        device_path,
        _GENERIC_READ,
        _FILE_SHARE_READ | _FILE_SHARE_WRITE,
        None,
        _OPEN_EXISTING,
        _FILE_FLAG_OVERLAPPED,
        None,
    )
    if handle == _INVALID_HANDLE_VALUE:
        raise OSError(f"CreateFileW failed (err={ctypes.get_last_error()}): {device_path}")

    pp = ctypes.c_void_p()
    event = kernel32.CreateEventW(None, True, False, None)
    pending = False
    ov = _OVERLAPPED()
    ov.hEvent = event

    try:
        if not hid.HidD_GetPreparsedData(handle, ctypes.byref(pp)):
            raise OSError("HidD_GetPreparsedData failed")
        caps = _HIDP_CAPS()
        hid.HidP_GetCaps(pp, ctypes.byref(caps))
        report_len = caps.InputReportByteLength
        max_usages = hid.HidP_MaxUsageListLength(_HIDP_INPUT, _USAGE_PAGE_BUTTON, pp)

        report_buf = ctypes.create_string_buffer(report_len)
        usage_buf = (wintypes.USHORT * max_usages)()
        bytes_read = wintypes.DWORD(0)

        while not stop_event.is_set():
            if not pending:
                kernel32.ResetEvent(event)
                ov.Offset = 0
                ov.OffsetHigh = 0
                ok = kernel32.ReadFile(
                    handle, report_buf, report_len, ctypes.byref(bytes_read), ctypes.byref(ov)
                )
                if ok:
                    got_report = True
                else:
                    err = ctypes.get_last_error()
                    if err != _ERROR_IO_PENDING:
                        raise OSError(f"ReadFile failed (err={err})")
                    pending = True
                    got_report = False
            else:
                got_report = False

            if pending:
                wait_rc = kernel32.WaitForSingleObject(event, 100)
                if wait_rc == _WAIT_TIMEOUT:
                    continue
                if wait_rc != _WAIT_OBJECT_0:
                    raise OSError(f"WaitForSingleObject failed (rc={wait_rc})")
                if not kernel32.GetOverlappedResult(handle, ctypes.byref(ov), ctypes.byref(bytes_read), False):
                    raise OSError(f"GetOverlappedResult failed (err={ctypes.get_last_error()})")
                pending = False
                got_report = True

            if not got_report or bytes_read.value == 0:
                continue

            usage_len = wintypes.ULONG(max_usages)
            status = hid.HidP_GetUsages(
                _HIDP_INPUT,
                _USAGE_PAGE_BUTTON,
                0,
                usage_buf,
                ctypes.byref(usage_len),
                pp,
                report_buf,
                bytes_read.value,
            )
            if (status & 0xFFFFFFFF) != _HIDP_STATUS_SUCCESS:
                continue

            on_report({int(usage_buf[i]) for i in range(usage_len.value)})
    finally:
        if pending:
            kernel32.CancelIoEx(handle, ctypes.byref(ov))
        if pp:
            hid.HidD_FreePreparsedData(pp)
        if event:
            kernel32.CloseHandle(event)
        kernel32.CloseHandle(handle)


class AuthorityMonitor:
    """Shared-mode background HID listener watching MOZA MTQ Button 25/26 toggle."""

    def __init__(
        self,
        *,
        vid: int = MOZA_MTQ_VID,
        pid: int = MOZA_MTQ_PID,
        delegate_button: int = DELEGATE_BUTTON,
        return_button: int = RETURN_BUTTON,
        on_change: Callable[[AuthorityMode, str], None] | None = None,
    ) -> None:
        self.vid = vid
        self.pid = pid
        self.delegate_button = int(delegate_button)
        self.return_button = int(return_button)
        self._on_change = on_change
        self.device_path, self.product_name = find_hid_device(vid, pid)
        self._stop_event = threading.Event()
        self._initial_ready = threading.Event()
        self._lock = threading.Lock()
        self._last_toggle: AuthorityMode | None = None
        self._thread: threading.Thread | None = None
        self._last_error: str | None = None

    @property
    def last_toggle(self) -> AuthorityMode | None:
        with self._lock:
            return self._last_toggle

    @property
    def last_error(self) -> str | None:
        return self._last_error

    def start(self, wait_initial_s: float = 0.5) -> AuthorityMode | None:
        if self._thread is not None and self._thread.is_alive():
            return self.last_toggle
        self._stop_event.clear()
        self._initial_ready.clear()
        self._thread = threading.Thread(target=self._run, name="jaime2-moza-25-26", daemon=True)
        self._thread.start()
        self._initial_ready.wait(timeout=max(0.05, wait_initial_s))
        return self.last_toggle

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def _run(self) -> None:
        def _handle_report(pressed: set[int]) -> None:
            is_initial = not self._initial_ready.is_set()
            mode = select_authority_from_buttons(
                pressed,
                delegate_button=self.delegate_button,
                return_button=self.return_button,
            )
            fire = False
            if mode is not None:
                with self._lock:
                    if self._last_toggle != mode:
                        self._last_toggle = mode
                        fire = not is_initial
            if is_initial:
                self._initial_ready.set()
            if fire and mode is not None and self._on_change is not None:
                reason = f"moza_btn_{self.delegate_button if mode == 'jaime2' else self.return_button}"
                try:
                    self._on_change(mode, reason)
                except Exception:
                    pass

        disconnected_once = False
        while not self._stop_event.is_set():
            try:
                if disconnected_once:
                    self.device_path, self.product_name = find_hid_device(self.vid, self.pid)
                    disconnected_once = False
                _stream_hid_buttons(self.device_path, _handle_report, stop_event=self._stop_event)
                if self._stop_event.is_set():
                    break
            except Exception as exc:
                self._last_error = str(exc)
                disconnected_once = True
                self._initial_ready.set()
                # On unexpected HID disconnect, yield control safely back to Captain? Keep running with wait.
            self._stop_event.wait(1.5)
        self._initial_ready.set()
