#!/usr/bin/env python3
"""Verify raw UART echo; optionally manage prodtest start/stop over USB or UDP.

Without --station, start the device echo service manually and stop it afterward.
The --port endpoint is the UART data channel, separate from the MAVLink control
endpoint in --station. A managed run owns the global UART echo session.
"""

import argparse
from contextlib import redirect_stdout
from pathlib import Path
import re
import struct
import sys
import time


BAUD_RATES = (9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600)


def positive_int(text):
    value = int(text)
    if not 1 <= value <= 1000000:
        raise argparse.ArgumentTypeError("must be from 1 to 1000000")
    return value


def timeout_seconds(text):
    value = float(text)
    if not 0 < value <= 300:
        raise argparse.ArgumentTypeError("must be greater than zero and at most 300 seconds")
    return value


def payload(sequence, size):
    """Include a changing sequence plus every byte value in sufficiently large blocks."""
    header = struct.pack("<II", sequence, sequence ^ 0xffffffff)
    pattern = bytes((index + sequence * 17) & 0xff for index in range(256))
    return (header + pattern * ((size + 255) // 256))[:size]


def verify_block(port, expected, timeout):
    """Write/read one exact binary block under a shared monotonic deadline."""
    deadline = time.monotonic() + timeout
    offset = 0
    while offset < len(expected):
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError(f"write timeout after {offset}/{len(expected)} bytes")
        port.write_timeout = remaining
        written = port.write(expected[offset:])
        if not written:
            raise OSError("UART write made no progress")
        offset += written

    received = bytearray()
    while len(received) < len(expected):
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError(f"echo timeout after {len(received)}/{len(expected)} bytes")
        port.timeout = min(remaining, 0.1)
        received.extend(port.read(len(expected) - len(received)))
    if received != expected:
        index = next(i for i, (actual, wanted) in enumerate(zip(received, expected)) if actual != wanted)
        raise ValueError(f"echo mismatch at byte {index}: expected 0x{expected[index]:02x}, "
                         f"received 0x{received[index]:02x}")
    # Do not silently discard duplicate/unsolicited bytes between blocks.
    port.timeout = 0.05
    if port.read(1):
        raise ValueError("unexpected extra UART data after echo block")


def control_command(command, station):
    """Use the existing correlated production protocol on its separate transport."""
    if __package__:
        from . import uut_command
    else:
        import uut_command
    diagnostics = uut_command.Diagnostics()
    try:
        with redirect_stdout(sys.stderr):
            result = uut_command.run(command, station, diagnostics, timeout_ms=3000)
        if result["status"] != "OK":
            raise RuntimeError(f"{command}: {result['status']}: {result.get('message', '')}")
        return result["output"]
    finally:
        diagnostics.emit()


def run(args, serial_factory=None, control=control_command):
    """Run stop-and-wait blocks, always attempting global stop in managed mode."""
    if serial_factory is None:
        import serial
        serial_factory = serial.Serial

    failure = None
    submitted = False
    try:
        with serial_factory(port=args.port, baudrate=args.baud, bytesize=8, parity="N", stopbits=1,
                            timeout=0.1, write_timeout=args.timeout, xonxoff=False,
                            rtscts=False, dsrdtr=False) as port:
            port.reset_input_buffer()
            if args.station:
                # Set cleanup ownership before submission: a lost acknowledgment
                # does not establish that the device failed to start.
                submitted = True
                control(f"prodtest uart start {args.uart} --baud {args.baud}", args.station)
            for sequence in range(args.rounds):
                try:
                    verify_block(port, payload(sequence, args.block_size), args.timeout)
                except Exception as exc:
                    raise RuntimeError(f"block {sequence + 1}/{args.rounds}: {exc}") from exc
    except BaseException as exc:
        failure = exc
    finally:
        if submitted:
            try:
                stopped = control("prodtest uart stop", args.station)
                if "UART echo: stopped" not in stopped or "Active port: none" not in stopped:
                    raise RuntimeError("device did not confirm UART echo stopped")
            except BaseException as exc:
                if failure is None:
                    failure = exc
                else:
                    print(f"Cleanup also failed: {exc}; verify prodtest uart status.", file=sys.stderr)
    if failure is not None:
        raise failure
    return args.rounds * args.block_size


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--port", required=True, help="UART data endpoint, e.g. /dev/ttyACM0 or COM5")
    parser.add_argument("--uart", default="LPUART1", help="device hardware name (used with --station)")
    parser.add_argument("--baud", type=int, choices=BAUD_RATES, default=115200)
    parser.add_argument("--rounds", type=positive_int, default=20)
    parser.add_argument("--block-size", type=positive_int, default=1024)
    parser.add_argument("--timeout", type=timeout_seconds, default=3.0, help="seconds per block")
    parser.add_argument("--station", type=Path, help="enable automatic start/stop using this MAVLink station JSON")
    args = parser.parse_args(argv)
    if not re.fullmatch(r"LPUART[1-9][0-9]*", args.uart):
        parser.error("--uart must be a hardware name such as LPUART1")
    if args.block_size > 16384:
        parser.error("--block-size must be at most 16384")
    started = time.monotonic()
    try:
        count = run(args)
    except KeyboardInterrupt:
        print("FAIL: interrupted", file=sys.stderr)
        return 130
    except Exception as exc:
        print(f"FAIL: {exc}", file=sys.stderr)
        return 1
    print(f"PASS: {args.rounds} blocks, {count} bytes sent and verified, "
          f"{time.monotonic() - started:.3f} s")
    if not args.station:
        print("Echo remains active; run prodtest uart stop on the device when finished.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
