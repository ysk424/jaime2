from __future__ import annotations

import itertools
import logging
import os
import struct
from ctypes import POINTER, addressof, byref, c_char, c_double, c_void_p, cast, create_string_buffer, sizeof
from pathlib import Path
from time import sleep, time
from typing import Any

from .datadef import DataDefinition, SimData, SimDataHandler, SimVarsSpec, _norm_simvars, map_event_id
from .dll import load_simconnect_dll
from .receiver import Receiver, ReceiverInstance, _default_receivers
from .scdefs import (
    DATA_INPUT_EVENT_DESCRIPTOR,
    DATA_REQUEST_FLAG_CHANGED,
    DATA_REQUEST_FLAG_TAGGED,
    DWORD,
    EVENT_FLAG_GROUPID_IS_PRIORITY,
    GROUP_PRIORITY_HIGHEST,
    HANDLE,
    INPUT_EVENT_TYPE_STRING,
    OBJECT_ID_USER,
    PERIOD_ONCE,
    PERIOD_SECOND,
    RECV,
    RECV_ENUMERATE_INPUT_EVENTS,
    RECV_FACILITIES_LIST,
    RECV_GET_INPUT_EVENT,
    DispatchProc,
    _decls,
)

RECV_P = POINTER(RECV)

logger = logging.getLogger(__name__)
logging.getLogger("simconnect").setLevel(os.environ.get("LOGLEVEL", "INFO"))


class SimConnect:
    def __init__(
        self,
        name: str | bytes = "JaimeSimConnect",
        dll_path: str | os.PathLike[str] | None = None,
        default_receivers: list[ReceiverInstance] = _default_receivers,
        poll_interval_seconds: float = 0.05,
        verbose: bool = True,
    ):
        self.verbose = verbose
        try:
            dll, resolved_path = load_simconnect_dll(dll_path)
        except Exception:
            if self.verbose:
                logger.error("Failed to load SimConnect DLL (dll_path=%s)", dll_path)
            raise
        self.dll_path: Path = resolved_path
        self._decls = _decls(dll)
        self.hsc = HANDLE()
        app_name = name.encode("utf-8") if isinstance(name, str) else bytes(name)

        try:
            self._decls["Open"](byref(self.hsc), app_name, None, 0, 0, 0)
        except OSError:
            if self.verbose:
                logger.error("Failed to open SimConnect, is Flight Simulator running?")
            raise

        self._reqid_iter = itertools.count()
        self._receivers: list[ReceiverInstance] = list(default_receivers)
        self._datadefs: dict[str, DataDefinition] = {}
        self._event_ids: dict[str, int] = {}
        self._closed = False
        self.poll_interval_seconds = poll_interval_seconds
        # Keep ctypes callback wrapper alive for the lifetime of this connection
        self._dispatch_cb = DispatchProc(self._dispatcher)

    def Close(self) -> int:
        if not self._closed:
            self._closed = True
            return self._decls["Close"](self.hsc)
        return 0

    def __enter__(self) -> SimConnect:
        return self

    def __exit__(self, exc_type: Any, exc_value: Any, traceback: Any) -> None:
        self.Close()

    def __getattr__(self, k: str) -> Any:
        decls = self.__dict__.get("_decls")
        if decls is not None and k in decls:
            return self._dispatch(decls[k])
        raise AttributeError(f"{type(self).__name__!r} object has no attribute {k!r}")

    def _dispatch(self, f: Any):
        """Dispatch to a registered SimConnect SDK function with the active handle."""

        def _callable(*args: Any) -> Any:
            encoded = [arg.encode("utf-8") if isinstance(arg, str) else arg for arg in args]
            return f(self.hsc, *encoded)

        return _callable

    def add_receiver(self, rtype: type[RECV], receiver: Receiver) -> ReceiverInstance:
        """Register a receiver callback for a RECV subclass."""
        inst = ReceiverInstance(rtype, receiver)
        self._receivers.append(inst)
        return inst

    def remove_receiver(self, receiver: Receiver | ReceiverInstance) -> bool:
        """Remove a receiver callback or instance; return True if removed."""
        n = len(self._receivers)
        self._receivers = [r for r in self._receivers if r._receiver != receiver and r != receiver]
        return len(self._receivers) < n

    def _dispatcher(self, pRecv: Any, nSize: int, pContext: Any) -> None:
        """Dispatch incoming SimConnect RECV packets to registered handlers."""
        recv = ReceiverInstance.cast_recv(pRecv)
        logger.debug("receive: got %s (size=%s, context=%s)", recv.__class__.__name__, nSize, pContext)
        self._received = sum(r.receive(recv) for r in self._receivers)
        if not self._received and self.verbose:
            logger.warning("receive: no receiver found for %s", recv.__class__.__name__)

    def receive(self, timeout_seconds: float | None = None) -> bool:
        """
        Poll SimConnect for messages, dispatching to registered receivers.
        Polls at least once until a message arrives or timeout expires.
        """
        tmax = (time() + timeout_seconds) if (timeout_seconds is not None and timeout_seconds > 0) else None
        self._received = 0
        while True:
            self.CallDispatch(self._dispatch_cb, None)
            if self._received or tmax is None or time() >= tmax:
                break
            sleep(self.poll_interval_seconds)
        return self._received > 0

    def get_simdatum(self, name: str, units: str | None = None, timeout_seconds: float = 1.0) -> Any:
        """Fetch a one-off value for a single SimVar."""
        spec = {"name": name, "units": units}
        simdata = self.get_simdata([spec], timeout_seconds=timeout_seconds)
        return next(iter(simdata.values())) if simdata else None

    def get_simdata(self, simvars: SimVarsSpec, timeout_seconds: float = 1.0) -> SimData:
        """Fetch a fresh one-off snapshot of one or more SimVars."""
        dd = DataDefinition.create(self, simvars)
        req_id = next(self._reqid_iter)
        got_reply = False

        def _on_reply(_data: SimData) -> None:
            nonlocal got_reply
            got_reply = True

        rx = dd.add_receiver(self, req_id, callback=_on_reply)
        try:
            self.RequestDataOnSimObject(
                req_id,
                dd.id,
                OBJECT_ID_USER,
                PERIOD_ONCE,
                0,
                0,
                1,
                1,
            )
            tmax = time() + max(0.05, float(timeout_seconds or 1.0))
            while not got_reply:
                remaining = tmax - time()
                if remaining <= 0:
                    break
                if not self.receive(remaining):
                    break
        finally:
            self.remove_receiver(rx)
        if not got_reply:
            return SimData()
        snapshot = SimData()
        snapshot.update(dd.simdata)
        return snapshot

    def subscribe_simdata(
        self,
        simvars: SimVarsSpec,
        period: int = PERIOD_SECOND,
        skip_periods: int = 0,
        interval: int = 1,
        repeat_count: int = 0,
        flags: int = DATA_REQUEST_FLAG_CHANGED | DATA_REQUEST_FLAG_TAGGED,
        callback: SimDataHandler | None = None,
    ) -> DataDefinition:
        """Create and subscribe to a SimVar DataDefinition."""
        dd = DataDefinition.create(self, simvars)
        req_id = next(self._reqid_iter)
        dd.add_receiver(self, req_id, callback)
        self.RequestDataOnSimObject(
            req_id, dd.id, OBJECT_ID_USER, period, flags, skip_periods, interval, repeat_count
        )
        return dd

    def set_simdatum(self, name: str, value: Any, units: str | None = None) -> None:
        """Set a single settable SimVar."""
        self.set_simdata([{"name": name, "units": units, "value": value}])

    def set_simdata(self, simdata: SimVarsSpec) -> None:
        """Set one or more SimVars given {name, value, [units], [type]}."""
        sds = _norm_simvars(simdata)
        dd = DataDefinition.create(self, sds, settable=True)
        if not all("value" in d for d in sds):
            raise ValueError("set_simdata: must specify 'value' for each item")
        values = {d["name"]: d["value"] for d in sds}
        data = dd._pack_data(values)
        logger.debug("setting simdata %s (%d bytes)", sds, sizeof(data))
        self.SetDataOnSimObject(
            dd.id,
            OBJECT_ID_USER,
            0,
            0,
            sizeof(data),
            cast(byref(data), c_void_p),
        )

    def send_event(self, event: str, data: int = 0) -> None:
        """Send a SimConnect client event (e.g. HEADING_BUG_SET) with an unsigned 32-bit DWORD payload."""
        client_id = map_event_id(self, event)
        dw_data = DWORD(int(data) & 0xFFFFFFFF)
        self.TransmitClientEvent(
            OBJECT_ID_USER,
            client_id,
            dw_data,
            GROUP_PRIORITY_HIGHEST,
            EVENT_FLAG_GROUPID_IS_PRIORITY,
        )

    @property
    def has_input_events(self) -> bool:
        """True if the loaded SimConnect.dll supports the MSFS 2024 Input Events API."""
        decls = self.__dict__.get("_decls") or {}
        return all(k in decls for k in ("EnumerateInputEvents", "GetInputEvent", "SetInputEvent"))

    def enumerate_input_events(self, timeout_seconds: float = 2.0) -> dict[str, int]:
        """Enumerate all Input Events exposed by the currently loaded aircraft as {Name: Hash}."""
        if not self.has_input_events:
            return {}
        req_id = next(self._reqid_iter)
        events: dict[str, int] = {}
        done = False
        header_sz = sizeof(RECV_FACILITIES_LIST)
        entry_sz = sizeof(DATA_INPUT_EVENT_DESCRIPTOR)

        def _on_enum(recv: RECV_ENUMERATE_INPUT_EVENTS) -> bool:
            nonlocal done
            if recv.dwRequestID != req_id:
                return False
            total_sz = int(recv.dwSize)
            arr_sz = int(recv.dwArraySize)
            if total_sz > header_sz and arr_sz > 0:
                buf = bytes((c_char * total_sz).from_address(addressof(recv)))
                payload = buf[header_sz:]
                max_items = min(arr_sz, len(payload) // entry_sz)
                for i in range(max_items):
                    chunk = payload[i * entry_sz : (i + 1) * entry_sz]
                    name = chunk[:64].split(b"\x00", 1)[0].decode("utf-8", errors="replace").strip()
                    hval = struct.unpack_from("<Q", chunk, 64)[0]
                    if name:
                        events[name] = hval
            entry_no = int(recv.dwEntryNumber)
            out_of = int(recv.dwOutOf)
            if out_of <= 0 or entry_no + 1 >= out_of:
                done = True
            return True

        rx = self.add_receiver(RECV_ENUMERATE_INPUT_EVENTS, _on_enum)
        try:
            self.EnumerateInputEvents(req_id)
            tmax = time() + max(0.2, float(timeout_seconds or 2.0))
            while not done:
                remaining = tmax - time()
                if remaining <= 0 or not self.receive(remaining):
                    break
        finally:
            self.remove_receiver(rx)
        return events

    def get_input_event(self, event_hash: int, timeout_seconds: float = 1.0) -> float | str | None:
        """Read the current value of an aircraft Input Event (B-var) by its 64-bit hash."""
        if not self.has_input_events:
            return None
        req_id = next(self._reqid_iter)
        result: list[float | str] = []

        def _on_get(recv: RECV_GET_INPUT_EVENT) -> bool:
            if recv.dwRequestID != req_id:
                return False
            if int(recv.eType) == INPUT_EVENT_TYPE_STRING:
                total_sz = int(recv.dwSize)
                if total_sz > 20:
                    buf = bytes((c_char * total_sz).from_address(addressof(recv)))
                    raw_s = buf[20:].split(b"\x00", 1)[0].decode("utf-8", errors="replace")
                    result.append(raw_s)
            else:
                result.append(float(recv.Value))
            return True

        rx = self.add_receiver(RECV_GET_INPUT_EVENT, _on_get)
        try:
            self.GetInputEvent(req_id, int(event_hash))
            tmax = time() + max(0.1, float(timeout_seconds or 1.0))
            while not result:
                remaining = tmax - time()
                if remaining <= 0 or not self.receive(remaining):
                    break
        finally:
            self.remove_receiver(rx)
        return result[0] if result else None

    def set_input_event(self, event_hash: int, value: float | str) -> None:
        """Write a numeric (double) or string value to an aircraft Input Event (B-var) by its 64-bit hash."""
        if not self.has_input_events:
            raise OSError("Loaded SimConnect.dll does not support MSFS 2024 Input Events.")
        if isinstance(value, str):
            raw = value.encode("utf-8") + b"\x00"
            buf = create_string_buffer(raw)
            self.SetInputEvent(int(event_hash), len(raw), cast(buf, c_void_p))
        else:
            val = c_double(float(value))
            self.SetInputEvent(int(event_hash), sizeof(val), cast(byref(val), c_void_p))
