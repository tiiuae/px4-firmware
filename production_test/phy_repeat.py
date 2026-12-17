#!/usr/bin/env python3
"""Repeat prodtest phy over USB, stopping at the first failure; save JSONL traces."""

import argparse
from contextlib import redirect_stdout
from datetime import datetime, timezone
import json
from pathlib import Path
import sys

if __package__:
    from . import uut_command
else:
    import uut_command


def record(stream, event, **fields):
    """Flush each record so completed exchanges survive an interrupted run."""
    stream.write(json.dumps({"time": datetime.now(timezone.utc).isoformat(),
                             "event": event, **fields}, ensure_ascii=True) + "\n")
    stream.flush()


class Capture:
    """Stream all diagnostics received by uut_command without its tail limit."""

    def __init__(self, stream, run):
        self.stream, self.run = stream, run

    def add(self, text):
        record(self.stream, "diagnostic", run=self.run, text=str(text))


def repeat(station, runs, stream):
    """Use the shared command API once per run; never resend an uncertain call."""
    record(stream, "start", station=str(station.resolve()), requested=runs,
           command="prodtest phy", timeout_ms=10000)
    passed = 0
    for number in range(1, runs + 1):
        record(stream, "run_start", run=number)
        try:
            with redirect_stdout(sys.stderr):
                result = uut_command.run("prodtest phy", station, Capture(stream, number),
                                         timeout_ms=10000)
        except uut_command.RunnerError as exc:
            result = uut_command.failure(exc.status, exc.message)
        except ImportError as exc:
            result = uut_command.failure("CONFIG_ERROR", f"Install the locked Python dependencies: {exc}")
        except KeyboardInterrupt:
            result = uut_command.failure("LINK_LOST", "Interrupted; outcome may be unknown. No automatic resend.")
        record(stream, "result", run=number, result=result)
        ok = result["status"] == "OK"
        passed += int(ok)
        print(f"{number}/{runs} {result['status']}: "
              f"{result.get('output') or result.get('message', '')}", flush=True)
        if not ok:
            break
    record(stream, "summary", status="PASS" if passed == runs else "FAIL",
           requested=runs, attempted=number, passed=passed)
    return 0 if passed == runs else 1


def positive_integer(text):
    value = int(text)
    if value < 1:
        raise argparse.ArgumentTypeError("must be positive")
    return value


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--station", type=Path, default=Path(__file__).with_name("station.json"),
                        help="Existing USB station configuration (default: adjacent station.json).")
    parser.add_argument("--runs", type=positive_integer, default=100)
    parser.add_argument("--log", type=Path, required=True, help="New JSONL capture file; never overwritten.")
    args = parser.parse_args(argv)
    try:
        with args.log.open("x", encoding="utf-8") as stream:
            return repeat(args.station, args.runs, stream)
    except (OSError, ValueError) as exc:
        print(f"PHY runner stopped: {exc}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("Interrupted; outcome may be unknown. No automatic resend.", file=sys.stderr)
        return 130


if __name__ == "__main__":
    sys.exit(main())
