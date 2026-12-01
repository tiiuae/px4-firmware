#!/usr/bin/env python3
"""Development-only identity CLI qualification for Stages 3 and 4.

Successful reads require a ready DUT. Does not change the heartbeat rate.
Each sample starts the installed CLI in a new Python process, using station.json.
Expected failures are single-shot checks, never automatic retry batches.
"""

import argparse
from contextlib import ExitStack
from datetime import datetime, timezone
import math
from pathlib import Path
import re
import statistics
import subprocess
import sys
import time

if __package__:
    from .uut_command import strict_json
else:
    from uut_command import strict_json


ENTRYPOINT = Path(__file__).resolve().with_name("uut_command.py")
STATUSES = ("OK", "BUSY", "INVALID_COMMAND", "CONFIG_ERROR", "COUNTER_STATE_ERROR",
            "CONNECT_TIMEOUT", "CONNECT_ERROR", "RESULT_TIMEOUT", "LINK_LOST",
            "PROTOCOL_ERROR", "UNSUPPORTED_VERSION", "UNSUPPORTED_COMMAND",
            "GUID_READ_FAILED", "EXEC_TIMEOUT", "OUTPUT_LIMIT")
ELAPSED = re.compile(r"^status=(\S+) elapsed_ms=([0-9]+(?:\.[0-9]+)?)$", re.MULTILINE)


def check_response(stdout, stderr, returncode, expected_status="OK"):
    if len(stdout.splitlines()) != 1:
        raise ValueError("Expected exactly one JSON line on runner stdout")
    result = strict_json(stdout)
    fields = {"status", "command_exit_code", "output"}
    if not isinstance(result, dict) or set(result) not in (fields, fields | {"message"}):
        raise ValueError("Unexpected API A result fields")
    if expected_status not in STATUSES or result["status"] != expected_status:
        raise ValueError(f"Expected {expected_status}: exit={returncode}, result={result!r}")
    if result["command_exit_code"] is not None:
        raise ValueError("Identity requires null child status")
    if expected_status == "OK":
        if (returncode != 0 or not isinstance(result["output"], str)
                or not result["output"] or "message" in result):
            raise ValueError("Success requires exit 0 and nonempty text output")
    elif (returncode != 1 or result["output"] is not None
          or not isinstance(result.get("message"), str) or not result["message"]
          or len(result["message"]) > 512):
        raise ValueError("Failure requires exit 1, null output and a bounded message")
    matches = ELAPSED.findall(stderr)
    if len(matches) != 1 or matches[0][0] != expected_status:
        raise ValueError("Missing or ambiguous runner elapsed_ms diagnostic")
    elapsed_ms = float(matches[0][1])
    if not math.isfinite(elapsed_ms):
        raise ValueError("Invalid runner elapsed_ms")
    return result["output"], elapsed_ms


def timing_summary(values):
    ordered = sorted(values)
    p95 = ordered[math.ceil(0.95 * len(ordered)) - 1]
    return (f"n={len(values)} min={min(values):.1f} mean={statistics.mean(values):.1f} "
            f"median={statistics.median(values):.1f} p95={p95:.1f} max={max(values):.1f} ms")


def run_batch(args, emit):
    entrypoint = args.entrypoint.resolve() if args.entrypoint else ENTRYPOINT
    command = [sys.executable, str(entrypoint), "--command", "prodtest ver"]
    emit(f"UTC: {datetime.now(timezone.utc).isoformat(timespec='seconds')}")
    emit(f"Label: {args.label} (user supplied; heartbeat rate is not verified or changed)")
    emit(f"Python: {sys.version.split()[0]} ({sys.executable})")
    emit(f"Entry point: {entrypoint}")
    emit(f"Station configuration: {entrypoint.with_name('station.json')}")
    emit(f"Working directory: {Path.cwd()}")
    emit(f"Expected operational status: {args.expect_status}")
    emit(f"Rounds: {args.rounds}; fresh process/transport connection per round; no added delay")
    emit(f"Harness process timeout: {args.process_timeout:g} s per call")
    emit("Runner elapsed excludes Python startup and final output; host elapsed includes the whole child process.")
    host_times, runner_times, overhead_times = [], [], []
    reference = None
    for index in range(args.rounds):
        emit(f"\n>>> prodtest ver [{index + 1}/{args.rounds}]")
        started = time.monotonic()
        try:
            completed = subprocess.run(command, capture_output=True, text=True, encoding="utf-8",
                                       errors="replace", timeout=args.process_timeout, check=False)
        except subprocess.TimeoutExpired as exc:
            elapsed_ms = (time.monotonic() - started) * 1000
            emit(f"Host process elapsed: {elapsed_ms:.1f} ms")
            # TimeoutExpired can carry bytes even when text mode was requested.
            for name, data in (("stdout", exc.stdout), ("stderr", exc.stderr)):
                if data:
                    if isinstance(data, bytes):
                        data = data.decode("utf-8", "replace")
                    emit(f"Partial {name}:\n{data.rstrip()}")
            raise ValueError("Harness killed the timed-out Python process; firmware outcome may be unknown. "
                             "No retry or further samples.") from exc
        host_ms = (time.monotonic() - started) * 1000
        emit(f"Runner stdout:\n{completed.stdout.rstrip()}")
        emit(f"Runner stderr:\n{completed.stderr.rstrip()}")
        emit(f"Process exit: {completed.returncode}")
        emit(f"Host process elapsed: {host_ms:.1f} ms")
        output, runner_ms = check_response(completed.stdout, completed.stderr, completed.returncode,
                                           args.expect_status)
        if reference is None:
            reference = output
        elif output != reference:
            raise ValueError("Output changed from the first successful read; stopped without retry")
        host_times.append(host_ms)
        runner_times.append(runner_ms)
        overhead_times.append(host_ms - runner_ms)
        if args.expect_status == "OK":
            emit(f"PASS repeated read {index + 1}/{args.rounds}; runner elapsed: {runner_ms:.1f} ms")
        else:
            emit(f"PASS fault check: {args.expect_status}; runner elapsed: {runner_ms:.1f} ms")

    emit(f"\nSummary: {args.label}; p95 uses nearest rank; all samples include the first call")
    emit(f"Host process elapsed: {timing_summary(host_times)}")
    emit(f"Runner internal elapsed: {timing_summary(runner_times)}")
    emit(f"Process overhead estimate (host minus runner): {timing_summary(overhead_times)}")
    emit(f"First call: host={host_times[0]:.1f} ms runner={runner_times[0]:.1f} ms")
    if len(host_times) > 1:
        emit(f"Subsequent host process elapsed: {timing_summary(host_times[1:])}")
        emit(f"Subsequent runner internal elapsed: {timing_summary(runner_times[1:])}")
    if args.expect_status == "OK":
        emit("PASS: Stage 3/4 repeated USB reads completed; output stayed identical. No GUID acceptance decision made.")
    else:
        emit(f"PASS: expected operational failure {args.expect_status} observed once; no production PASS implied.")
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rounds", type=int, default=100, help="Sequential samples (default: 100)")
    parser.add_argument("--label", default="unlabelled", help="Test setting, e.g. heartbeat-1hz; informational only")
    parser.add_argument("--log", type=Path, help="Also save the transcript to a new file; refuses to overwrite")
    parser.add_argument("--entrypoint", type=Path,
                        help="Installed uut_command.py path; uses this interpreter and config beside that script")
    parser.add_argument("--expect-status", choices=STATUSES, default="OK",
                        help="Expected API A status; failures require --rounds 1")
    parser.add_argument("--process-timeout", type=float, default=20,
                        help="Harness guard in seconds per process, including startup (default: 20)")
    args = parser.parse_args(argv)
    if not 1 <= args.rounds <= 60000:
        parser.error("--rounds must be between 1 and 60000")
    if args.expect_status != "OK" and args.rounds != 1:
        parser.error("Expected failures require --rounds 1; no automatic retry batches")
    if not math.isfinite(args.process_timeout) or args.process_timeout <= 0:
        parser.error("--process-timeout must be a finite positive number")

    with ExitStack() as stack:
        try:
            log = stack.enter_context(args.log.open("x", encoding="utf-8")) if args.log else None
        except OSError as exc:
            print(f"FAIL: Cannot create log: {exc}; no calls made.", file=sys.stderr)
            return 1

        def emit(text):
            print(text, flush=True)
            if log is not None:
                print(text, file=log, flush=True)

        try:
            return run_batch(args, emit)
        except (OSError, ValueError, RecursionError, KeyboardInterrupt) as exc:
            message = "Interrupted; any submitted operation may have completed." if isinstance(exc, KeyboardInterrupt) else str(exc)
            print(f"FAIL: {message}; stopped without retry.", file=sys.stderr, flush=True)
            if log is not None:
                print(f"FAIL: {message}; stopped without retry.", file=log, flush=True)
            return 1


if __name__ == "__main__":
    sys.exit(main())
