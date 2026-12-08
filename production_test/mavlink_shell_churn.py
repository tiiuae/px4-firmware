#!/usr/bin/env python3
"""Repeatedly start/stop the MAVLink shell to inject debug-console diagnostics."""

import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import math
import time

try:
    from .debug_uart_test import AnsiFilter, PROMPT
except ImportError:
    from debug_uart_test import AnsiFilter, PROMPT


def positive_seconds(value):
    value = float(value)
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError("must be finite and greater than zero")
    return value


def run(args, record, mavutil):
    """Reuse one transport; confirm each startup before requesting its release.

    Release has no protocol acknowledgement. Counts describe observed shell
    prompts and sent release requests, not confirmed task exits. Finally sends
    a release for an active/potentially started shell even on timeout/Ctrl-C.
    """
    link = mavutil.mavlink_connection(args.endpoint, autoreconnect=False)
    constants = mavutil.mavlink
    active = False
    completed = 0
    last_heartbeat = float("-inf")

    def heartbeat():
        nonlocal last_heartbeat
        if time.monotonic() - last_heartbeat >= 1:
            link.mav.heartbeat_send(constants.MAV_TYPE_GENERIC,
                                    constants.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            last_heartbeat = time.monotonic()

    def control(data, flags):
        link.mav.serial_control_send(constants.SERIAL_CONTROL_DEV_SHELL, flags,
                                     0, 0, len(data), list(data) + [0] * (70 - len(data)))
        record("control", flags=flags, data_hex=data.hex())

    try:
        heartbeat()
        target = link.wait_heartbeat(timeout=args.timeout)
        if target is None:
            raise TimeoutError("No MAVLink heartbeat received")
        system, component = target.get_srcSystem(), target.get_srcComponent()
        record("target", system=system, component=component)
        print(f"Target: {system}/{component}; cycling shells for {args.duration:g} s", flush=True)
        started = time.monotonic()
        while time.monotonic() - started < args.duration:
            heartbeat()
            active = True  # A failed send may already have reached the device.
            control(b"\n", constants.SERIAL_CONTROL_FLAG_EXCLUSIVE |
                    constants.SERIAL_CONTROL_FLAG_RESPOND)
            deadline = time.monotonic() + args.timeout
            ansi, output = AnsiFilter(), bytearray()
            while PROMPT not in output:
                heartbeat()
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError(f"Cycle {completed + 1}: no shell prompt")
                message = link.recv_match(type="SERIAL_CONTROL", blocking=True,
                                          timeout=min(remaining, 0.1))
                if message is None:
                    continue
                if ((message.get_srcSystem(), message.get_srcComponent()) != (system, component)
                        or message.device != constants.SERIAL_CONTROL_DEV_SHELL
                        or not message.flags & constants.SERIAL_CONTROL_FLAG_REPLY):
                    continue
                if not 0 <= message.count <= 70:
                    raise ValueError("Invalid SERIAL_CONTROL byte count")
                data = bytes(message.data[:message.count])
                record("rx", cycle=completed + 1, data_hex=data.hex())
                output.extend(ansi.feed(data))
                if len(output) > 65536:
                    raise ValueError("Shell startup output exceeds 65536 bytes")
            control(b"", 0)
            active = False
            completed += 1
            record("cycle", number=completed)
        elapsed = time.monotonic() - started
        return {"cycles": completed, "elapsed_s": round(elapsed, 3)}
    finally:
        try:
            if active:
                control(b"", 0)
        finally:
            link.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("endpoint", help="e.g. udpin:192.168.202.254:14540")
    parser.add_argument("--duration", type=positive_seconds, default=30,
                        help="cycling duration in seconds (default: 30)")
    parser.add_argument("--timeout", type=positive_seconds, default=3,
                        help="heartbeat/startup timeout in seconds (default: 3)")
    parser.add_argument("--log", type=Path, help="new JSONL capture filename")
    args = parser.parse_args(argv)
    stamp = datetime.now(timezone.utc).strftime("%Y%m%d-%H%M%S-%f")
    path = args.log or Path(f"mavlink-shell-churn-{stamp}.jsonl")
    started = time.monotonic()
    try:
        with path.open("x", encoding="ascii") as stream:
            def record(event, **fields):
                stream.write(json.dumps({"event": event,
                                         "elapsed_ms": round((time.monotonic() - started) * 1000, 3),
                                         **fields}) + "\n")
                stream.flush()
            print(f"Capture: {path}", flush=True)
            record("begin", endpoint=args.endpoint, duration=args.duration, timeout=args.timeout)
            try:
                from pymavlink import mavutil
                result = run(args, record, mavutil)
            except BaseException as exc:
                record("fail", error=f"{type(exc).__name__}: {exc}")
                raise
            record("complete", **result)
        print(f"Completed {result['cycles']} prompt-confirmed starts and release requests "
              f"in {result['elapsed_s']:.3f} s")
        return 0
    except KeyboardInterrupt:
        print("Interrupted; shell release attempted")
        return 130
    except Exception as exc:
        print(f"FAIL: {exc}")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
