"""Minimal ctypes binding to the supplied ICP DAS CANFD Linux SDK (v0.1.2).

Types and signatures follow production_test/CAN-sdk/.../include/canfd.h,
not Windows DLL types.
No device serial number, firmware, LED or persistent identity is written.
"""

import ctypes as C
from dataclasses import dataclass
import multiprocessing
import os
from pathlib import Path
import platform
import signal


class CanError(RuntimeError):
    pass


@dataclass(frozen=True)
class Frame:
    identifier: int
    data: bytes
    mode: int = 0
    rtr: int = 0
    fdf: int = 0
    kind: int = 0


def default_library():
    arch = platform.machine().lower()
    suffix = {"x86_64": "64", "amd64": "64", "aarch64": "arm64",
              "arm64": "arm64", "armv7l": "arm", "i686": "32"}.get(arch)
    if suffix is None:
        raise CanError(f"Unsupported SDK architecture: {arch}; use --library")
    return (Path(__file__).resolve().parent / "CAN-sdk" / "CANFD_v0.1.2"
            / "CANFD" / "lib" / f"libCANFD_{suffix}.so.1.0")


def event_error(port, frame):
    """Decode SDK event format (manual 5.6.2/7.3/7.4); never count as data."""
    if (frame.identifier, frame.mode, frame.rtr, frame.fdf, len(frame.data)) != (0x0EEEEEEE, 1, 0, 0, 8):
        return CanError(f"Adapter CAN{port}: malformed SDK event {frame}")
    status = int.from_bytes(frame.data[:4], "little")
    errors = int.from_bytes(frame.data[4:], "little")
    last_error = ("no error", "stuff error", "form error", "ACK error (no acknowledgement)",
                  "bit-1 error", "bit-0 error", "CRC error", "no new bus event")[status & 7]
    return CanError(
        f"Adapter CAN{port}: CAN bus event: {last_error}; "
        f"status=0x{status:08X}, error_counter=0x{errors:08X}, "
        f"TEC={errors & 255}, REC={(errors >> 8) & 127}, "
        f"warning={bool(status & 0x40)}, passive={bool(status & 0x20)}, "
        f"bus_off={bool(status & 0x80)}. "
        "Check UUT READY/error output, CAN_H/CAN_L/GND wiring, termination and bitrate.")


class _NativeAdapter:
    """One exclusive SDK connection; configuration belongs to this test run.

    Both adapter ports are disabled on close, including after partial startup.
    Previous adapter settings are not restored. Do not share it with a utility.
    """

    PID = 0x020C
    NO_DATA = 0x10102

    def __init__(self, library=None, *, api=None):
        try:
            self.api = api if api is not None else C.CDLL(str(library or default_library()))
        except OSError as exc:
            raise CanError(f"Cannot load ICP DAS SDK: {exc}") from exc
        self.device = None
        b, w, d = C.c_uint8, C.c_uint16, C.c_uint32
        p = C.POINTER
        signatures = {
            "ScanDevice": (C.c_int, []),
            "ListDevice": (b, [p(w), p(d)]),
            "OpenDevice": (C.c_int, [p(w), w, d]),
            "CloseDevice": (C.c_int, [w]),
            "SetCANOPMode": (C.c_int, [w, b, w, w, w]),
            "SetCANHWSendMode": (C.c_int, [w, b, b]),
            "SetCANADBaudRate": (C.c_int, [w, b, d, d, w, w]),
            "SetCANGlobalFilter": (C.c_int, [w, b, b, b]),
            "SetCANSTDIDFilter": (C.c_int, [w, b, w, p(w), p(w)]),
            "SetCANEXTIDFilter": (C.c_int, [w, b, w, p(d), p(d)]),
            "ClearCANRxBuf": (C.c_int, [w, b]),
            "ClearCANTxBuf": (C.c_int, [w, b]),
            "GetCANRxMsg": (C.c_int, [w, b, p(b), p(b), p(d), p(b), p(b),
                                     p(b), p(b), p(d), p(d)]),
            "SetCANTxMsg": (C.c_int, [w, b, b, d, b, b, b, p(b)]),
        }
        for name, (result, arguments) in signatures.items():
            function = getattr(self.api, "CANFD_" + name)
            function.restype, function.argtypes = result, arguments

    def call(self, name, *args):
        code = getattr(self.api, "CANFD_" + name)(*args)
        if code != 0:
            raise CanError(f"CANFD_{name} failed: {code:#x} (check USB permissions/connection)")

    def discover(self):
        pids, bids = (C.c_uint16 * 8)(), (C.c_uint32 * 8)()
        # ListDevice scans and returns the count; see SDK examples/list.c.
        count = self.api.CANFD_ListDevice(pids, bids)
        if not 0 <= count <= 8:
            raise CanError(f"CANFD_ListDevice returned invalid count {count}")
        return [(pids[i], bids[i]) for i in range(count) if pids[i] == self.PID]

    def open(self, bid=None):
        devices = self.discover()
        selected = [item for item in devices if bid is None or item[1] == bid]
        if len(selected) != 1:
            raise CanError(f"Expected exactly one matching I-7565M-FD; found {len(selected)}. "
                           "Use --list and --bid to select one.")
        handle = C.c_uint16()
        self.call("OpenDevice", C.byref(handle), *selected[0])
        self.device = handle.value
        return selected[0][1]

    def configure(self):
        for port in (1, 2):
            self.call("SetCANHWSendMode", self.device, port, 0)
            self.call("SetCANOPMode", self.device, port, 0, 0, 0)
            # Profile 1: Classical CAN 1 Mbit/s; unused FD phase set to same rate.
            self.call("SetCANADBaudRate", self.device, port, 1_000_000, 1_000_000, 8000, 8000)
            self.call("SetCANGlobalFilter", self.device, port, 1, 1)
            low_w, high_w = (C.c_uint16 * 1)(0), (C.c_uint16 * 1)(0x7FF)
            low_d, high_d = (C.c_uint32 * 1)(0), (C.c_uint32 * 1)(0x1FFFFFFF)
            self.call("SetCANSTDIDFilter", self.device, port, 1, low_w, high_w)
            self.call("SetCANEXTIDFilter", self.device, port, 1, low_d, high_d)
            self.call("ClearCANTxBuf", self.device, port)
            self.call("ClearCANRxBuf", self.device, port)
            self.call("SetCANOPMode", self.device, port, 1, 0, 0)

    def send(self, port, frame):
        if port not in (1, 2) or not 0 <= frame.identifier <= 0x7FF or len(frame.data) > 8:
            raise CanError("Invalid Classical CAN frame/port")
        if frame.mode or frame.rtr or frame.fdf or frame.kind:
            raise CanError("Only standard Classical CAN data frames are supported")
        data = (C.c_uint8 * 64)(*frame.data)
        self.call("SetCANTxMsg", self.device, port, 0, frame.identifier, 0, 0, len(frame.data), data)

    def receive(self, port):
        kind, mode, rtr, fdf, dlc = (C.c_uint8() for _ in range(5))
        identifier, seconds, micros = (C.c_uint32() for _ in range(3))
        data = (C.c_uint8 * 64)()
        code = self.api.CANFD_GetCANRxMsg(
            self.device, port, C.byref(kind), C.byref(mode), C.byref(identifier),
            C.byref(rtr), C.byref(fdf), C.byref(dlc), data, C.byref(seconds), C.byref(micros))
        if code == self.NO_DATA:
            return None
        if code != 0:
            raise CanError(f"CANFD_GetCANRxMsg failed: {code:#x}")
        if dlc.value > 8:
            raise CanError(f"Unexpected CAN FD/invalid DLC {dlc.value} on adapter CAN{port}")
        frame = Frame(identifier.value, bytes(data[:dlc.value]), mode.value,
                      rtr.value, fdf.value, kind.value)
        if kind.value == 1:
            raise event_error(port, frame)
        return frame

    def close(self, *, release_native=True):
        """Disable both ports. Native release is omitted ONLY in an exiting worker.

        The supplied x86-64 SDK cancels detached threads and frees their context
        without waiting for thread exit. The process owner instead closes kernel
        descriptors and releases native memory by terminating the whole process.
        """
        if self.device is None:
            return
        errors = []
        for port in (1, 2):
            for name, args in (("SetCANHWSendMode", (0,)), ("SetCANOPMode", (0, 0, 0)),
                               ("ClearCANTxBuf", ())):
                try:
                    self.call(name, self.device, port, *args)
                except CanError as exc:
                    errors.append(str(exc))
        if release_native:
            try:
                self.call("CloseDevice", self.device)
            except CanError as exc:
                errors.append(str(exc))
        self.device = None
        if errors:
            raise CanError("Adapter cleanup failed: " + "; ".join(errors))


def _sdk_worker(connection, library):
    """Own the native SDK in one disposable process, with no native close race.

    Only the CLI parent receives Ctrl-C. It drains an in-flight reply before
    requesting port shutdown. After acknowledged shutdown, os._exit terminates
    all SDK threads/descriptors together, bypassing native/Python destructors.
    No sleeps, private SDK memory offsets or binary patches are involved.
    """
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    try:
        adapter = _NativeAdapter(library)
        connection.send((True, None))
    except Exception as exc:
        connection.send((False, str(exc)))
        os._exit(1)
    actions = {"discover", "open", "configure", "send", "receive", "close"}
    while True:
        try:
            name, args = connection.recv()
        except EOFError:
            os._exit(1)
        try:
            if name not in actions:
                raise CanError("Invalid SDK worker operation")
            result = (adapter.close(release_native=False) if name == "close"
                      else getattr(adapter, name)(*args))
            connection.send((True, result))
        except Exception as exc:
            connection.send((False, str(exc)))
        if name == "close":
            os._exit(0)


class _ProcessAdapter:
    """Serialize vendor API calls; native faults/timeouts can never become PASS.

    Hardware configuration is acknowledged through the public SDK before the
    worker exits. The parent waits for that exit. If a call hangs/crashes, cleanup
    is reported as failed, the process is terminated/reaped, and USB reconnection
    may be needed. One adapter is exclusively owned for the worker lifetime.
    """

    def __init__(self, library=None):
        # spawn, rather than fork, avoids inheriting existing Python/native locks.
        context = multiprocessing.get_context("spawn")
        self.connection, child = context.Pipe()
        self.process = context.Process(target=_sdk_worker, args=(child, library), daemon=True)
        self.pending = True  # First reply acknowledges library load.
        self.closed = False
        self.process.start()
        child.close()
        try:
            self._receive()
        except BaseException:
            self._reap()
            raise

    def _receive(self):
        if not self.connection.poll(30):
            raise CanError("SDK worker did not answer within 30 seconds; adapter state is unknown")
        try:
            success, result = self.connection.recv()
        except (EOFError, OSError) as exc:
            raise CanError("SDK worker terminated unexpectedly; adapter state is unknown") from exc
        self.pending = False
        if not success:
            raise CanError(result)
        return result

    def _request(self, name, *args):
        if self.closed or self.pending:
            raise CanError("SDK worker is closed or still processing an earlier operation")
        self.pending = True
        try:
            self.connection.send((name, args))
        except (BrokenPipeError, OSError) as exc:
            raise CanError("SDK worker connection lost; adapter state is unknown") from exc
        return self._receive()

    def _reap(self):
        if self.process.is_alive():
            self.process.terminate()
        self.process.join(2)
        if self.process.is_alive():
            self.process.kill()
            self.process.join(2)
        self.connection.close()
        self.closed = True

    def discover(self):
        return self._request("discover")

    def open(self, bid=None):
        return self._request("open", bid)

    def configure(self):
        return self._request("configure")

    def send(self, port, frame):
        return self._request("send", port, frame)

    def receive(self, port):
        return self._request("receive", port)

    def close(self):
        if self.closed:
            return
        try:
            if self.pending:
                # Ctrl-C can interrupt the parent while a native call continues.
                # Consume its reply before sending another command over the pipe.
                try:
                    self._receive()
                except CanError:
                    if self.pending:
                        raise
            self._request("close")
            self.process.join(2)
            if self.process.is_alive() or self.process.exitcode != 0:
                raise CanError("SDK worker shutdown was not confirmed")
        except CanError as exc:
            raise CanError(f"Adapter cleanup failed: {exc}") from exc
        finally:
            self._reap()


def Adapter(library=None, *, api=None):
    """Create a process-owned real adapter, or an injected API for unit fixtures.

    Native API ownership is intentionally not exposed in the production path.
    Process isolation also contains unexpected SDK faults during communication.
    """
    return _NativeAdapter(library, api=api) if api is not None else _ProcessAdapter(library)
