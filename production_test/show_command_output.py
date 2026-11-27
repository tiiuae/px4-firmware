#!/usr/bin/env python3
"""Run run_command.py and display its stdout, stderr, and exit code separately.

Pass the same arguments as run_command.py, for example:
    uv run show_command_output.py --command "ver all"
"""

from pathlib import Path
import subprocess
import sys


def main(argv=None):
    args = sys.argv[1:] if argv is None else argv
    script = Path(__file__).resolve().with_name("run_command.py")
    try:
        result = subprocess.run(
            [sys.executable, "-X", "utf8", str(script), *args],
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
        )
    except OSError as exc:
        print("Could not start run_command.py: " + str(exc), file=sys.stderr)
        return 1

    # Both captured streams are displayed on the wrapper's stdout for inspection.
    # Stderr may contain normal connection progress, not just errors.
    for label, content in (("STDOUT (DUT console response)", result.stdout),
                           ("STDERR (runner progress and errors)", result.stderr)):
        print("=== " + label + " ===")
        print(content if content else "(empty)", end="" if content.endswith("\n") else "\n")
    print("=== EXIT CODE ===")
    print(result.returncode)
    return result.returncode


if __name__ == "__main__":
    sys.exit(main())
