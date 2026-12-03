#!/usr/bin/env python3
"""One USB or UDP production operation; one API A JSON object on stdout."""

import argparse
from contextlib import redirect_stdout
from functools import partial
from ipaddress import IPv4Address
import json
import math
import os
from pathlib import Path, PureWindowsPath
import re
import shlex
import sys
import time

if __package__:
    from .station_state import BusyError, allocate_id, station_lock
else:
    from station_state import BusyError, allocate_id, station_lock


MAX_CAPTURE_BYTES = 4096
MAX_RESULT_LINE_BYTES = 6 * MAX_CAPTURE_BYTES + 512
MAX_DIAGNOSTIC_BYTES = 8192
MAX_WIRE_COMMAND_BYTES = 254
TAG = "@PT_RESULT "
PREFIX = re.compile(r"^(?:[ \t]*saluki>[ \t]*)+")
ANSI = re.compile(r"\x1b\[[0-?]*[ -/]*[@-~]")


class RunnerError(Exception):
    def __init__(self, status, message):
        self.status, self.message = status, message
        super().__init__(message)


def failure(status, message):
    return {"status": status, "command_exit_code": None, "output": None,
            "message": message[:512]}


def unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError("Duplicate JSON key")
        result[key] = value
    return result


def reject_constant(value):
    raise ValueError("Nonfinite JSON number")


def strict_json(text):
    def finite_float(value):
        number = float(value)
        if not math.isfinite(number):
            raise ValueError("Nonfinite JSON number")
        return number
    return json.loads(text, object_pairs_hook=unique_object, parse_constant=reject_constant,
                      parse_float=finite_float)


class Diagnostics:
    def __init__(self):
        self.data = b""
        self.truncated = False

    def add(self, text):
        raw = (str(text) + "\n").encode("utf-8", "backslashreplace")
        self.truncated |= len(self.data) + len(raw) > MAX_DIAGNOSTIC_BYTES
        self.data = (self.data + raw)[-MAX_DIAGNOSTIC_BYTES:]

    def emit(self):
        if self.truncated:
            print("[diagnostics truncated; retaining last 8192 bytes]", file=sys.stderr)
        # Escape control characters from device logs before writing the terminal.
        text = self.data.decode("utf-8", "replace")
        safe = "".join(char if char == "\n" or char.isprintable()
                       else char.encode("unicode_escape").decode("ascii") for char in text)
        print(safe, file=sys.stderr, end="" if safe.endswith("\n") else "\n")


def default_state_dir(platform=None, environ=None, home=None):
    """Choose an account-writable location without installation provisioning."""
    platform = sys.platform if platform is None else platform
    environ = os.environ if environ is None else environ
    home = str(Path.home()) if home is None else str(home)
    if platform == "win32":
        root = environ.get("LOCALAPPDATA", "")
        if not PureWindowsPath(root).is_absolute():
            root = str(PureWindowsPath(home) / "AppData" / "Local")
        return str(PureWindowsPath(root) / "rt1189" / "ProductionTest")
    root = environ.get("XDG_STATE_HOME", "")
    if not Path(root).is_absolute():
        root = str(Path(home) / ".local" / "state")
    return str(Path(root) / "rt1189-production-test")


def load_config(path):
    try:
        with Path(path).open("r", encoding="utf-8") as stream:
            text = stream.read(16385)
        if len(text) > 16384:
            raise ValueError("Station configuration exceeds 16384 characters")
        config = strict_json(text)
        allowed = {"transport", "port", "dut_ip", "dut_port", "state_dir",
                   "connect_timeout_ms", "exec_timeout_ms", "response_margin_ms"}
        if not isinstance(config, dict) or set(config) - allowed:
            raise ValueError("Unknown station configuration fields")
        port = config.get("port")
        transport = config.setdefault("transport", "usb")
        if transport == "usb":
            if not isinstance(port, str) or not re.fullmatch(r"(?:/dev/[^\s\x00]+|COM[1-9][0-9]*)", port):
                raise ValueError("Set port to an explicit /dev/... or COM... serial endpoint")
            if {"dut_ip", "dut_port"} & set(config):
                raise ValueError("dut_ip/dut_port apply only to UDP transport")
        elif transport == "udp":
            if port != "udpin:192.168.202.254:14540":
                raise ValueError("UDP requires port udpin:192.168.202.254:14540 for the current firmware")
            ip = config.get("dut_ip")
            address = IPv4Address(ip) if isinstance(ip, str) else None
            if (address is None or str(address) != ip or address.is_unspecified
                    or address.is_multicast or ip == "255.255.255.255"):
                raise ValueError("dut_ip must be an explicit unicast IPv4 address")
            if type(config.get("dut_port")) is not int or not 1 <= config["dut_port"] <= 65535:
                raise ValueError("dut_port must be an integer from 1 to 65535")
        else:
            raise ValueError("transport must be usb or udp")
        for name, default in (("connect_timeout_ms", 1000), ("exec_timeout_ms", 10000),
                              ("response_margin_ms", 500)):
            value = config.setdefault(name, default)
            if type(value) is not int or not 1 <= value <= 0xffffffff:
                raise ValueError(f"{name} must be a positive uint32 integer")
        if "state_dir" not in config:
            config["state_dir"] = default_state_dir()
        if not isinstance(config["state_dir"], str) or not Path(config["state_dir"]).is_absolute():
            raise ValueError("state_dir must be an absolute path")
        return config
    except (OSError, ValueError, KeyError, RecursionError) as exc:
        raise RunnerError("CONFIG_ERROR", f"Cannot load station configuration: {exc}") from exc


def build_command(command, request_id, timeout_ms):
    # Validate framing, not operation names or their arguments. The device owns
    # command support; this runner owns the correlation/deadline metadata.
    if (not isinstance(command, str) or not command.strip(" \t") or not command.isascii()
            or any((ord(char) < 32 and char != "\t") or ord(char) == 127 for char in command)
            or any(char in command for char in ";&|<>`$")):
        raise RunnerError("INVALID_COMMAND", "Expected one nonempty ASCII command without shell operators or control characters.")
    command = command.strip(" \t")
    try:
        tokens = shlex.split(command)
    except ValueError as exc:
        raise RunnerError("INVALID_COMMAND", f"Invalid command quoting: {exc}") from exc
    if not tokens or not tokens[0]:
        raise RunnerError("INVALID_COMMAND", "Expected a command name.")
    if any(token.split("=", 1)[0] in {"--request-id", "--timeout-ms"} for token in tokens):
        raise RunnerError("INVALID_COMMAND", "Request ID and timeout metadata are supplied by the runner.")
    wire = f"{command} --request-id {request_id} --timeout-ms {timeout_ms}"
    if len(wire.encode("ascii")) > MAX_WIRE_COMMAND_BYTES:
        raise RunnerError("INVALID_COMMAND", "Complete wire command exceeds the shell limit.")
    return wire + "\n"


def validate_result(line, request_id):
    try:
        result = strict_json(line[len(TAG):])
        if not isinstance(result, dict):
            raise ValueError("Result must be an object")
        identity = result.get("id")
        if not isinstance(identity, str) or not re.fullmatch(r"[0-9a-f]{4}", identity):
            raise ValueError("Invalid or uncorrelatable result ID")
        if identity != request_id:
            return None
        fields = {"v", "id", "status", "command_exit_code", "output"}
        if not fields <= set(result) or set(result) - fields - {"message"}:
            raise ValueError("Unexpected result fields")
        if type(result["v"]) is not int:
            raise ValueError("Protocol version must be an integer")
        if result["v"] != 1:
            raise RunnerError("UNSUPPORTED_VERSION", "Unsupported firmware protocol version")
        if not isinstance(result["status"], str) or not re.fullmatch(r"[A-Z][A-Z0-9_]{0,47}", result["status"]):
            raise ValueError("Invalid firmware status token")
        if result["command_exit_code"] is not None:
            raise ValueError("Direct operation must have null child exit status")
        if result["status"] == "OK":
            if not isinstance(result["output"], str) or "message" in result:
                raise ValueError("Invalid success payload")
            if len(result["output"].encode("utf-8")) > MAX_CAPTURE_BYTES:
                raise ValueError("Payload exceeds capture limit")
        elif (result["output"] is not None or not isinstance(result.get("message"), str)
              or not 1 <= len(result["message"].encode("utf-8")) <= 160):
            raise ValueError("Invalid failure payload/message")
        return {key: value for key, value in result.items() if key not in ("v", "id")}
    except (ValueError, TypeError, RecursionError) as exc:
        raise RunnerError("PROTOCOL_ERROR", f"Invalid firmware result: {exc}") from exc


class ResultReader:
    """Bounded physical-line framing, allowing only the board's prompt prefix."""
    def __init__(self, request_id, diagnostics):
        self.request_id, self.diagnostics = request_id, diagnostics
        self.pending = ""
        self.result = None
        self.complete = False

    def feed(self, data):
        for char in data:
            if char == "\n":
                line = PREFIX.sub("", ANSI.sub("", self.pending).rstrip("\r"))
                self.pending = ""
                if line.startswith(TAG):
                    result = validate_result(line, self.request_id)
                    if result is None:
                        self.diagnostics.add("Ignored result for another request ID")
                    elif self.result is not None and result != self.result:
                        raise RunnerError("PROTOCOL_ERROR", "Conflicting matching final results")
                    else:
                        self.result = result
            else:
                self.pending += char
                if len(self.pending) >= MAX_RESULT_LINE_BYTES:
                    raise RunnerError("PROTOCOL_ERROR", "Receive line exceeds encoded result limit")
        # Process the entire received fragment before accepting a boundary, so
        # duplicates in the same packet cannot conceal a conflicting result.
        plain = ANSI.sub("", self.pending)
        if self.result is not None and PREFIX.fullmatch(plain):
            self.complete = True


def exchange(command, config, request_id, diagnostics, transport_factory=None):
    if transport_factory is None:
        if config.get("transport", "usb") == "udp":
            if __package__:
                from .udp_shell import UdpShell
            else:
                from udp_shell import UdpShell
            transport_factory = partial(UdpShell, peer=(config["dut_ip"], config["dut_port"]))
        else:
            if __package__:
                from .usb_shell import UsbShell
            else:
                from usb_shell import UsbShell
            transport_factory = UsbShell
    wire = build_command(command, request_id, config["exec_timeout_ms"])
    phase = "connect"
    connection = None
    try:
        deadline = time.monotonic() + config["connect_timeout_ms"] / 1000
        connection = transport_factory(config["port"], deadline, diagnostics.add)
        connection.ready(deadline)
        if time.monotonic() >= deadline:
            raise TimeoutError("Connection deadline expired")
        phase = "submission"
        diagnostics.add(f"id={request_id} wire={wire.rstrip()}")
        deadline = time.monotonic() + (config["exec_timeout_ms"] + config["response_margin_ms"]) / 1000
        # A write failure can mean partial submission. Never send again.
        connection.write(wire, deadline)
        phase = "result"
        reader = ResultReader(request_id, diagnostics)
        while time.monotonic() < deadline:
            data = connection.read(deadline)
            if data:
                diagnostics.add(data)
                reader.feed(data)
                if time.monotonic() >= deadline:
                    raise TimeoutError("Response deadline expired")
                if reader.complete:
                    return reader.result
        raise TimeoutError("No complete matching result and subsequent shell prompt")
    except RunnerError:
        raise
    except TimeoutError as exc:
        status = "CONNECT_TIMEOUT" if phase == "connect" else "RESULT_TIMEOUT"
        raise RunnerError(status, str(exc) + ("; outcome unknown; no automatic resend." if phase != "connect" else "")) from exc
    except (OSError, ConnectionError) as exc:
        status = "CONNECT_ERROR" if phase == "connect" else "LINK_LOST"
        raise RunnerError(status, str(exc) + ("; outcome unknown; no automatic resend." if phase != "connect" else "")) from exc
    finally:
        # Repeat correlation metadata after receive diagnostics so a noisy
        # device cannot evict it from the bounded diagnostic tail.
        diagnostics.add(f"id={request_id} wire={wire.rstrip()} phase={phase}")
        if connection is not None:
            try:
                connection.close()
            except Exception as exc:
                diagnostics.add(f"Close failed: {exc}")
                raise RunnerError("LINK_LOST", f"Could not release MAVLink connection: {exc}") from exc


def run(command, config_path, diagnostics, transport_factory=None, *, timeout_ms=None):
    if timeout_ms is not None and (type(timeout_ms) is not int or not 1 <= timeout_ms <= 0xffffffff):
        raise RunnerError("INVALID_COMMAND", "--timeout-ms must be an integer from 1 to 4294967295.")
    build_command(command, "0000", 1)  # Validate syntax before reading configuration.
    config = load_config(config_path)
    if timeout_ms is not None:
        config["exec_timeout_ms"] = timeout_ms
    build_command(command, "0000", config["exec_timeout_ms"])  # Actual wire size before state/transport access.
    directory = Path(config["state_dir"])
    try:
        directory.mkdir(parents=True, exist_ok=True)
        with station_lock(directory / "uut.lock"):
            request_id = allocate_id(directory, diagnostics.add)
            diagnostics.add(f"allocated id={request_id}")
            return exchange(command, config, request_id, diagnostics, transport_factory)
    except BusyError as exc:
        raise RunnerError("BUSY", str(exc)) from exc
    except OSError as exc:
        raise RunnerError("COUNTER_STATE_ERROR", f"Station state I/O failed: {exc}") from exc


class JsonArgumentParser(argparse.ArgumentParser):
    def error(self, message):
        raise RunnerError("INVALID_COMMAND", message)


def parse_timeout_ms(text):
    if not re.fullmatch(r"[0-9]+", text) or not 1 <= int(text) <= 0xffffffff:
        raise argparse.ArgumentTypeError("must be a decimal integer from 1 to 4294967295")
    return int(text)


def main(argv=None):
    diagnostics = Diagnostics()
    started = time.monotonic()
    try:
        parser = JsonArgumentParser(description=__doc__, allow_abbrev=False, add_help=False)
        parser.add_argument("--command", required=True)
        parser.add_argument("--timeout-ms", type=parse_timeout_ms,
                            help="Override the station execution timeout for this call (milliseconds).")
        args = parser.parse_args(argv)
        # Imports/progress from dependencies must never contaminate API A.
        with redirect_stdout(sys.stderr):
            result = run(args.command, Path(__file__).resolve().with_name("station.json"), diagnostics,
                         timeout_ms=args.timeout_ms)
    except RunnerError as exc:
        result = failure(exc.status, exc.message)
    except ImportError as exc:
        result = failure("CONFIG_ERROR", f"Install the locked Python dependencies: {exc}")
    except KeyboardInterrupt:
        result = failure("LINK_LOST", "Interrupted; a submitted operation may have completed. No automatic resend.")
    except Exception as exc:
        result = failure("CONFIG_ERROR", f"Unexpected runner failure ({type(exc).__name__}): {exc}")
    diagnostics.add(f"status={result['status']} elapsed_ms={(time.monotonic() - started) * 1000:.1f}")
    diagnostics.emit()
    print(json.dumps(result, separators=(",", ":"), ensure_ascii=True, allow_nan=False))
    return 0 if result["status"] == "OK" else 1


if __name__ == "__main__":
    sys.exit(main())
