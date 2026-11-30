#!/usr/bin/env python3
"""Development-only Stage 2 USB smoke test; requires a flashed, ready DUT."""

import argparse
import json
import re
import sys
import time

if __package__:
    from .run_command import run_command
else:
    from run_command import run_command


def unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"Duplicate JSON key: {key}")
        result[key] = value
    return result


def reject_constant(value):
    raise ValueError(f"Nonfinite JSON value: {value}")


def check_result(transcript, request_id, status, identity):
    lines = [line for line in transcript.splitlines() if line.startswith("@PT_RESULT ")]
    if len(lines) != 1:
        raise ValueError(f"Expected exactly one tagged result; got {len(lines)}")
    result = json.loads(lines[0][len("@PT_RESULT "):],
                        object_pairs_hook=unique_object, parse_constant=reject_constant)
    fields = {"v", "id", "status", "command_exit_code", "output"}
    if status != "OK":
        fields.add("message")
    if not isinstance(result, dict) or set(result) != fields:
        raise ValueError(f"Unexpected result fields: {result!r}")
    if type(result["v"]) is not int or result["v"] != 1:
        raise ValueError(f"Unexpected protocol version: {result['v']!r}")
    if result["id"] != request_id or result["status"] != status:
        raise ValueError(f"Unexpected ID/status: {result!r}")
    if result["command_exit_code"] is not None:
        raise ValueError("Direct GUID operation must have null child exit status")
    if result["output"] != (identity if status == "OK" else None):
        raise ValueError(f"Unexpected payload: {result['output']!r}")
    if status != "OK" and (not isinstance(result["message"], str)
                           or not result["message"] or len(result["message"]) > 160):
        raise ValueError("Missing or oversized failure explanation")


def check_diagnostics(transcript, request_id):
    lines = [line for line in transcript.splitlines() if line.startswith("@PT_DIAG ")]
    if len(lines) != 1:
        raise ValueError(f"Expected exactly one diagnostic line; got {len(lines)}")
    fields = lines[0][len("@PT_DIAG "):].split(", ")
    values = {}
    for field in fields:
        key, value = field.split("=", 1)
        if key in values:
            raise ValueError(f"Duplicate diagnostic field: {key}")
        values[key] = value
    if values.pop("id", None) != request_id:
        raise ValueError("Diagnostic request ID does not match")
    heap = {"shell_tasks", "heap_free_bytes", "heap_largest_free_bytes",
            "heap_used_start_bytes", "heap_used_end_bytes", "heap_used_delta_bytes", "heap_peak_used_bytes"}
    stack = {"stack_size_bytes", "stack_used_bytes", "stack_free_bytes"}
    if values.get("stack_monitoring") == "unavailable":
        stack = {"stack_monitoring"}
    if set(values) != heap | stack:
        raise ValueError(f"Missing or unexpected diagnostic fields: {values!r}")
    for key, value in values.items():
        if key != "stack_monitoring" and not re.fullmatch(r"-?[0-9]+", value):
            raise ValueError(f"Invalid diagnostic number: {key}={value}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="Explicit USB port, e.g. /dev/ttyACM2 or COM3")
    parser.add_argument("--diag", action="store_true", help="Request and validate protocol heap/stack diagnostics (requires diagnostic firmware)")
    parser.add_argument("--rounds", type=int, default=100)
    args = parser.parse_args()
    if not 1 <= args.rounds <= 60000:
        parser.error("--rounds must be between 1 and 60000")

    def execute(command):
        print(f"\n>>> {command}", flush=True)
        started = time.monotonic()
        # Legacy echo markers establish shell completion; JSON establishes the
        # operation result. Each call opens/closes USB. Never automatically retry.
        transcript = run_command(command, port=args.port, timeout=12, connect_timeout=1)
        print(transcript, flush=True)
        print(f"Host call elapsed: {time.monotonic() - started:.3f} s", flush=True)
        # NSH with input echo disabled can put output immediately after one
        # or more prompts. Strip only known prompts at physical line starts;
        # keep the printed transcript intact and never search inside echoes.
        return re.sub(r"(?m)^(?:[ \t]*saluki>[ \t]*)+", "", transcript)

    try:
        reference = execute("ver px4guid")
        guids = re.findall(r"(?m)^PX4GUID: ([0-9a-fA-F]+)\r?$", reference)
        if len(guids) != 1:
            raise ValueError("Could not obtain exactly one reference GUID")
        identity = f"PX4GUID: {guids[0]}\n"
        manual = execute("prodtest ver")
        if identity.rstrip() not in manual.splitlines() or not any(
                line == "prodtest ver: OK" or line.startswith("prodtest ver: OK,")
                for line in manual.splitlines()):
            raise ValueError("Manual identity output failed")
        summary = execute("prodtest status")
        if "@PT_RESULT " in summary or not all(
                re.search(rf"(?m)^{topic}\s", summary)
                for topic in ("sensor_accel", "sensor_gyro", "sensor_mag", "sensor_baro")):
            raise ValueError("Manual sensor summary missing or unexpectedly framed")

        cases = [
            ("prodtest ver --timeout-ms 10000 --request-id fff0", "fff0", "OK"),
            ("prodtest ver --request-id fff1 --timeout-ms 0", "fff1", "INVALID_COMMAND"),
            ("prodtest ver --request-id fff2", "fff2", "INVALID_COMMAND"),
            ("prodtest ver --request-id fff3 --timeout-ms 10000 extra", "fff3", "INVALID_COMMAND"),
            ("prodtest ver --request-id fff4 --timeout-ms 10000 --timeout-ms 10", "fff4", "INVALID_COMMAND"),
            ("prodtest ver --request-id FFF5 --timeout-ms 10000", None, "INVALID_COMMAND"),
            ("prodtest ver --request-id fff6 --request-id fff7 --timeout-ms 10000", None, "INVALID_COMMAND"),
            ("prodtest exec --request-id fff8 --timeout-ms 10000", "fff8", "UNSUPPORTED_COMMAND"),
        ]
        for command, request_id, status in cases:
            diagnostic = args.diag and status == "OK"
            transcript = execute(command + (" --diag" if diagnostic else ""))
            check_result(transcript, request_id, status, identity)
            if diagnostic:
                check_diagnostics(transcript, request_id)
        for number in range(args.rounds):
            request_id = f"{number:04x}"
            command = f"prodtest ver --request-id {request_id} --timeout-ms 10000"
            transcript = execute(command + (" --diag" if args.diag else ""))
            check_result(transcript, request_id, "OK", identity)
            if args.diag:
                check_diagnostics(transcript, request_id)
            print(f"PASS repeated read {number + 1}/{args.rounds}", flush=True)
        print("\nPASS: Stage 2 USB smoke checks completed.", flush=True)
        return 0
    except Exception as exc:
        print(f"\nFAIL: {exc}; stopped without retry.", file=sys.stderr, flush=True)
        return 1


if __name__ == "__main__":
    sys.exit(main())
