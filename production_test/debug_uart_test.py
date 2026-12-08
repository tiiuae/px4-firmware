#!/usr/bin/env python3
"""Debug-console functional test; allows inserted diagnostics, unlike raw echo.

Sends a fixed payload corpus through `prodtest reversetext`. Does not take over
the console, suppress logging, start a worker, or use a MAVLink control connection.
"""

import argparse
from contextlib import nullcontext
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import re
import sys
import time


CORPUS_VERSION = 1
MATCHER_VERSION = 2
CORPUS_SHA256 = "8eed82811456b51c1e9fb3faff5a04d7f238f1a93943e3b074f6d790487fc2c4"
CORPUS_PATH = Path(__file__).with_name("debug_uart_payloads.txt")
COMMAND = b"prodtest reversetext "
PROMPT = b"saluki>"
BAUD_RATES = (9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600)


class TestFailure(Exception):
    """An incomplete exchange, malformed terminal sequence or bounded-input failure."""


def is_subsequence(expected, received):
    position = 0
    for byte in received:
        if position < len(expected) and byte == expected[position]:
            position += 1
    return position == len(expected)


def load_payloads():
    """Use exactly the reviewed corpus; never generate or select random payloads."""
    # Git checkouts may use CRLF on Windows; the transmitted corpus is ASCII
    # lines without their terminators, and its identity uses canonical LF.
    raw = CORPUS_PATH.read_bytes().replace(b"\r\n", b"\n")
    if hashlib.sha256(raw).hexdigest() != CORPUS_SHA256:
        raise ValueError("Fixed payload corpus hash mismatch")
    payloads = tuple(raw.splitlines())
    if len(payloads) != 320 or len(set(payloads)) != 320:
        raise ValueError("Expected 320 unique fixed payloads")
    for payload in payloads:
        if not re.fullmatch(rb"[a-z0-9]{32}[A-Z]{32}", payload):
            raise ValueError("Invalid fixed payload format")
        if is_subsequence(payload[::-1], COMMAND + payload + b"\r\n"):
            raise ValueError("Reversed payload can match its command echo")
    return payloads


class AnsiFilter:
    """Incremental ESC/CSI/OSC/control-string filter, bounded across serial reads.

    Does not emulate cursor movement or remove ordinary diagnostic text. Raw
    bytes remain in the capture log. Malformed/overlong controls fail the test
    rather than silently swallowing an unbounded amount of possible test data.
    """

    def __init__(self):
        self.state = "text"
        self.length = 0

    def feed(self, data):
        output = bytearray()
        for byte in data:
            if self.state == "text":
                if byte == 27:
                    self.state, self.length = "escape", 1
                else:
                    output.append(byte)
                continue
            self.length += 1
            if self.length > 1024:
                raise TestFailure("ANSI sequence exceeds 1024 bytes")
            if self.state == "escape":
                if byte == ord("["):
                    self.state = "csi"
                elif byte == ord("]"):
                    self.state = "osc"
                elif byte in b"PX^_":
                    self.state = "string"
                elif 0x20 <= byte <= 0x2f:
                    self.state = "intermediate"
                elif 0x30 <= byte <= 0x7e:
                    self.state = "text"
                else:
                    raise TestFailure("Malformed ANSI escape sequence")
            elif self.state == "csi":
                if 0x40 <= byte <= 0x7e:
                    self.state = "text"
                elif not 0x20 <= byte <= 0x3f:
                    raise TestFailure("Malformed ANSI CSI sequence")
            elif self.state == "intermediate":
                if 0x30 <= byte <= 0x7e:
                    self.state = "text"
                elif not 0x20 <= byte <= 0x2f:
                    raise TestFailure("Malformed ANSI intermediate sequence")
            elif self.state in ("osc", "string"):
                if byte == 7 and self.state == "osc":
                    self.state = "text"
                elif byte == 27:
                    self.state += "_escape"
            else:  # OSC or another control string awaiting ESC-backslash.
                if byte == ord("\\"):
                    self.state = "text"
                elif byte != 27:
                    self.state = self.state.removesuffix("_escape")
        return bytes(output)


class ResponseMatcher:
    """Consume command echo through LF, then match the reversal and a line prompt.

    Only the reversal allows insertion-tolerant payload matching. Its state is
    never advanced by command-echo bytes. Echo matching also tolerates inserted
    diagnostics, but requires the entire command and a subsequent newline.
    The final prompt must be contiguous at a line's start (optional whitespace),
    after the response. ANSI filtering happens before this matcher sees bytes.
    An empty expected value requests only a prompt during startup synchronization.
    """

    def __init__(self, expected):
        self.expected = expected
        self.echo = COMMAND + expected[::-1] + b"\n" if expected else b""
        self.echo_position = 0
        self.position = 0
        self.prompt_position = 0
        self.skipped = 0
        self.prompt_line_start = not expected

    @property
    def phase(self):
        if self.echo_position < len(self.echo):
            return "command_echo"
        if self.position < len(self.expected):
            return "response"
        if self.prompt_position < len(PROMPT):
            return "prompt"
        return "complete"

    @property
    def complete(self):
        return self.phase == "complete"

    def feed(self, data):
        for byte in data:
            if self.echo_position < len(self.echo):
                # Echo is overhead, never evidence for response characters.
                self.skipped += 1
                if byte == self.echo[self.echo_position]:
                    self.echo_position += 1
            elif self.position < len(self.expected):
                if byte == self.expected[self.position]:
                    self.position += 1
                else:
                    self.skipped += 1
            elif self.prompt_position < len(PROMPT):
                if byte in (10, 13):
                    self.skipped += self.prompt_position + 1
                    self.prompt_position = 0
                    self.prompt_line_start = True
                elif self.prompt_line_start and self.prompt_position == 0 and byte in (32, 9):
                    self.skipped += 1
                elif self.prompt_line_start and byte == PROMPT[self.prompt_position]:
                    self.prompt_position += 1
                else:
                    # Previously matched prefix bytes were diagnostic text too.
                    self.skipped += self.prompt_position + 1
                    self.prompt_position = 0
                    self.prompt_line_start = False
            else:
                self.skipped += 1


def read_data(port, deadline, record):
    remaining = deadline - time.monotonic()
    if remaining <= 0:
        return b""
    port.timeout = min(remaining, 0.1)
    data = port.read(max(1, min(port.in_waiting, 1024)))
    if data:
        record("rx", data_hex=data.hex(), text=data.decode("ascii", "backslashreplace"))
    return data


def write_all(port, data, deadline, record):
    offset = 0
    while offset < len(data):
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TestFailure(f"command write timeout after {offset}/{len(data)} bytes")
        port.write_timeout = remaining
        count = port.write(data[offset:])
        if not count:
            raise TestFailure("command write made no progress")
        record("tx", data_hex=data[offset:offset + count].hex())
        offset += count


def receive(port, expected, ansi, deadline, limit, record):
    matcher = ResponseMatcher(expected)
    received = 0
    try:
        while time.monotonic() < deadline:
            data = read_data(port, deadline, record)
            received += len(data)
            if received > limit:
                raise TestFailure(f"receive limit exceeded ({limit} bytes)")
            matcher.feed(ansi.feed(data))
            if matcher.complete:
                if time.monotonic() >= deadline:
                    raise TestFailure("complete response arrived after the exchange deadline")
                record("exchange_complete", echo_matched=matcher.echo_position,
                       response_matched=matcher.position, prompt_matched=matcher.prompt_position,
                       received_bytes=received, nonmatching_bytes=matcher.skipped)
                return received, matcher.skipped
        raise TestFailure(f"timeout: phase={matcher.phase}; echo matched {matcher.echo_position}/{len(matcher.echo)}; "
                          f"response matched {matcher.position}/{len(expected)}; "
                          f"prompt matched {matcher.prompt_position}/{len(PROMPT)}; ANSI state={ansi.state}")
    except Exception:
        record("incomplete", phase=matcher.phase, echo_matched=matcher.echo_position,
               echo_expected=len(matcher.echo), expected=expected.decode("ascii"), matched=matcher.position,
               prompt_matched=matcher.prompt_position, received_bytes=received, ansi_state=ansi.state)
        raise


def synchronize(port, timeout, limit, record):
    """Capture the initially queued bytes, then request a prompt amid ongoing logs."""
    deadline = time.monotonic() + timeout
    pending = port.in_waiting
    if pending > limit:
        raise TestFailure("startup output exceeds receive limit")
    # Snapshot the initial queue rather than waiting for silence: diagnostics
    # may continue indefinitely, and the matcher is designed to tolerate them.
    while pending:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TestFailure("startup capture timed out")
        port.timeout = min(0.1, remaining)
        data = port.read(min(pending, 1024))
        if not data:
            continue
        record("rx", data_hex=data.hex(), text=data.decode("ascii", "backslashreplace"))
        pending -= len(data)
    ansi = AnsiFilter()
    deadline = time.monotonic() + timeout
    write_all(port, b"\n", deadline, record)
    receive(port, b"", ansi, deadline, limit, record)
    return ansi


def run(args, record, serial_factory=None):
    payloads = load_payloads()[:args.blocks]
    if serial_factory is None:
        import serial
        serial_factory = serial.Serial
    received = skipped = 0
    with serial_factory(port=args.port, baudrate=args.baud, bytesize=8, parity="N", stopbits=1,
                        timeout=0.1, write_timeout=args.timeout, xonxoff=False,
                        rtscts=False, dsrdtr=False) as port:
        ansi = synchronize(port, args.timeout, args.max_receive_bytes, record)
        for index, payload in enumerate(payloads, 1):
            record("block", number=index, payload=payload.decode("ascii"), expected=payload[::-1].decode("ascii"))
            deadline = time.monotonic() + args.timeout
            try:
                write_all(port, COMMAND + payload + b"\n", deadline, record)
                count, extras = receive(port, payload[::-1], ansi, deadline, args.max_receive_bytes, record)
            except Exception as exc:
                raise TestFailure(f"block {index}/{args.blocks}: {exc}") from exc
            received += count
            skipped += extras
            record("block_pass", number=index, received_bytes=count, nonmatching_bytes=extras)
    return {"blocks": len(payloads), "payload_bytes_each_direction": sum(map(len, payloads)),
            "received_bytes": received, "nonmatching_filtered_bytes": skipped}


def positive_int(text):
    value = int(text)
    if not 1 <= value <= 16777216:
        raise argparse.ArgumentTypeError("must be from 1 to 16777216")
    return value


def timeout_seconds(text):
    value = float(text)
    if not 0 < value <= 300:
        raise argparse.ArgumentTypeError("must be greater than zero and at most 300 seconds")
    return value


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--port", required=True, help="debug UART endpoint, e.g. /dev/ttyACM1 or COM6")
    parser.add_argument("--baud", type=int, choices=BAUD_RATES, default=115200)
    parser.add_argument("--blocks", type=positive_int, default=320, help="fixed corpus prefix length (1..320)")
    parser.add_argument("--timeout", type=timeout_seconds, default=3.0, help="seconds per exchange")
    parser.add_argument("--max-receive-bytes", type=positive_int, default=65536, help="raw receive limit per exchange")
    parser.add_argument("--log", type=Path,
                        help="enable JSONL capture to this new file (default: disabled); never overwrite")
    args = parser.parse_args(argv)
    if args.blocks > 320:
        parser.error("--blocks must be from 1 to 320")
    stamp = datetime.now(timezone.utc).strftime("%Y%m%d-%H%M%S-%f")
    path = args.log
    started = time.monotonic()
    try:
        with (path.open("x", encoding="ascii") if path is not None else nullcontext()) as stream:
            def record(event, **fields):
                if stream is None:
                    return
                json.dump({"event": event, "elapsed_ms": round((time.monotonic() - started) * 1000, 3), **fields},
                          stream, ensure_ascii=True, allow_nan=False)
                stream.write("\n")
                stream.flush()
            record("begin", utc=stamp, matcher_version=MATCHER_VERSION,
                   corpus_version=CORPUS_VERSION, corpus_sha256=CORPUS_SHA256,
                   port=args.port, baud=args.baud, blocks=args.blocks, timeout=args.timeout,
                   max_receive_bytes=args.max_receive_bytes)
            if path is not None:
                print(f"Capture: {path}")
            try:
                summary = run(args, record)
            except BaseException as exc:
                record("fail", error=f"{type(exc).__name__}: {exc}")
                raise
            record("pass", **summary)
    except KeyboardInterrupt:
        print("FAIL: interrupted; no background test service needs stopping", file=sys.stderr)
        return 130
    except Exception as exc:
        print(f"FAIL: {exc}", file=sys.stderr)
        return 1
    print(f"PASS: {summary['blocks']} blocks, {summary['payload_bytes_each_direction']} payload characters "
          f"each direction recovered; {summary['nonmatching_filtered_bytes']} nonmatching filtered bytes; "
          f"{time.monotonic() - started:.3f} s")
    print("Debug-console functional test: inserted text is tolerated; this is not exact binary integrity testing.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
