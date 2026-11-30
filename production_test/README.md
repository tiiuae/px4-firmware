# Production test command runner

This folder is a standalone uv project. The parent
`px4-firmware/pyproject.toml` explicitly excludes `production_test` from its
workspace, so this project uses its own `production_test/.venv` and
`production_test/uv.lock`. It can also be copied to a production station.

From inside `production_test`, use uv's project workflow to create `.venv`
and install the declared dependencies:

```sh
uv sync
uv run python --version
uv run python -c "import sys; print(sys.prefix)"
```

In this checkout, the last command should print
`/home/jouko/work/wa/px4-firmware/production_test/.venv`.

The project uses Python **3.14.x**: `.python-version` selects 3.14, while
`requires-python = ">=3.14,<3.15"` prevents switching to another minor version.
Patch releases within 3.14 are allowed. uv downloads a suitable interpreter
if needed. `uv sync` recreates an existing environment if its Python version
is incompatible with this constraint.

Dependencies are declared in `pyproject.toml`. The first `uv sync` generates
`uv.lock`; commit it alongside `pyproject.toml` and `.python-version`. On
production stations, copy the project including those files and run
`uv sync --locked` to install the locked dependencies. `requirements.txt`
is retained as a reference for the original copied dependency versions.

For TestStand's Python adapter, ensure your installation supports Python 3.14
and select the matching architecture.

Run through uv without activating the environment:

```sh
uv run run_command.py --usbid 0x16C0,0x05E1,0 --command "ver all"
```

See [uv's Python version documentation](https://docs.astral.sh/uv/concepts/python-versions/)
for interpreter selection details.

Run one command over MAVLink USB on Linux:

```sh
.venv/bin/python run_command.py --usbid 0x16C0,0x05E1,0 --command "ver all"
```

On Windows (PowerShell):

```powershell
.\.venv\Scripts\python.exe run_command.py --usbid 0x16C0,0x05E1,0 --command "ver all"
```

Activation is optional when using the interpreter's explicit path. If you
activate the environment, the equivalent command is:

```sh
python run_command.py --usbid 0x16C0,0x05E1,0 --command "ver all"
```

With the environment activated, select an explicit USB serial port or direct
UART console:

```sh
python run_command.py --conn mavlink --port COM3 --command "ver all"
python run_command.py --conn uart --port COM4 --command "ver all"
```

Linux port names such as `/dev/ttyACM0` are also accepted. The DUT must expose
the serial port, and USB MAVLink must support the PX4 shell. The final USB ID
field is the exact serial-number string, not a device index. Use a unique ID
or explicit port when several matching units are connected.

In TestStand, launch this environment's interpreter using its absolute path
(`production_test/.venv/bin/python` on Linux or
`production_test\.venv\Scripts\python.exe` on Windows), pass the absolute script
path and arguments above, and capture stdout, stderr, and the process exit code.
No shell activation is needed for this approach. Alternatively, use the
Python adapter to call `run_command` in `run_command.py`. It returns a string
and raises an exception on a connection or response failure. Example:

```python
from production_test.run_command import run_command

output = run_command("ver all", usbid="0x16C0,0x05E1,0")
```

For that import, place the folder's parent on Python's module search path and
configure the adapter to use this virtual environment. Create `.venv` on each
test station; do not copy a virtual environment between computers.

CLI stdout contains the command response; connection messages and errors go to
stderr. To inspect both streams separately, use the wrapper with the same arguments:

```sh
uv run show_command_output.py --command "ver all"
```

The wrapper starts `run_command.py` with the same Python interpreter, captures
both streams, and displays labeled STDOUT, STDERR, and EXIT CODE sections after
the child finishes. Both sections are printed on the wrapper's stdout for
inspection. It returns the child's exit code. STDERR may contain normal
connection progress even when the command succeeds.

The runner executes unique `echo` markers before and after the command
and waits for the closing marker and subsequent prompt. This prevents delayed
startup prompts from being mistaken for command completion. Internal markers
and their command echoes are removed from successful output. The DUT shell
must support `echo`. ANSI terminal control sequences (such as NSH's clear-line
sequence) are stripped before marker matching and from successful output.

Exit codes: `0` means the command's completion marker and prompt were received, `1` means an error,
and `2` means a timeout or invalid CLI syntax. TestStand should inspect the
response to decide whether the production test passed; shell completion alone
does not establish command success.

Defaults: prompt `saluki>`, response timeout 10 seconds, connection timeout
50 seconds. Override with `--prompt`, `--timeout`, and `--connect-timeout`.
Commands must be single-line ASCII text. Reboot commands and commands that
never return the prompt will time out. Each call opens and closes its own
connection; do not run concurrent calls against the same DUT.

`saluki_comm.py` and `mavlink_shell.py` were copied from the sibling `prod-test`
repository. Local adaptations add bounded heartbeat waiting, serial write
timeouts, cleanup, package imports, exact explicit-port selection, and a shared
device-discovery/heartbeat deadline. Missing dependencies raise an import error
instead of exiting the caller's Python process. The original default UART baud is 115200;
the MAVLink serial connection uses 57600.

Run the simulated transport tests from this folder's parent (Linux example):

```sh
production_test/.venv/bin/python -m unittest production_test.test_run_command
```

## Stage 2 firmware USB smoke test

Flash the rebuilt Stage 2 image, wait for USB enumeration, and close other
MAVLink shell clients. From this directory on the Ubuntu host:

```bash
set -o pipefail
.venv/bin/python -u test_stage2_usb.py --port /dev/ttyACM2 --rounds 100 2>&1 | tee "stage2-$(date +%Y%m%d-%H%M%S).log"
```

Select the actual port; `/dev/ttyACM2` is an example. With the existing host uv
installation, `uv run python -u test_stage2_usb.py --port /dev/ttyACM2 --rounds 100`
is equivalent. On Windows use `.venv\Scripts\python.exe` and `--port COM3` (with
the actual port). The script uses the current project's Python/dependency setup;
it does not require the future Stage 3 Python version or station configuration.

Start with `--rounds 3` for a short smoke check. The script reads `ver px4guid`
once as a reference, checks bare `prodtest ver` and the four-topic manual
`prodtest status` summary, exercises option order and rejection cases, then
performs the requested number of framed GUID reads with separate USB sessions.
Each framed response must contain exactly one tagged JSON object with the
expected version/ID/status, null child exit status and the exact reference GUID
payload (or null output plus a bounded failure message). Duplicate JSON keys
and nonfinite JSON constants are rejected. The script stops on the first
failure without retry and exits nonzero. Keep the complete log for review.

This is a development smoke tool using the legacy runner's echo markers and
prompt handling, not the Stage 3 station runner. Its IDs are local to this run;
run it with exclusive access to an idle DUT, and resolve any previous unknown
operation before starting. Printed host durations include connection and shell
marker overhead; they are not firmware execution-time measurements. The script
cannot check the remote shell return code, deterministically induce `BUSY`,
GUID API faults or deadline expiry, or prove hard deadlines. Without `--diag`,
it does not sample protocol stack/memory usage. The standalone CMake suite covers the fault-injected paths;
target timing/stack/USB stability still require separate board verification.

The Stage 2 smoke script accepts NSH output immediately following one or more
`saluki>` prompts on a physical line, including the reference GUID, manual
summaries and tagged results. The log preserves the original transcript;
validation strips only those leading prompts. Tags embedded inside command
echoes or other log messages are not treated as result lines.

Run the transport and smoke-script regressions without hardware or dependencies
from the repository root:

```sh
python3 -m unittest production_test.test_run_command production_test.test_stage2_smoke -v
```

For repeated protocol heap/stack observations, rebuild and flash with
`CONFIG_PRODTEST_LEAK_DIAGNOSTICS=y`, then run from this directory:

```bash
set -o pipefail
uv run python -u test_stage2_usb.py --port /dev/ttyACM2 --rounds 100 --diag 2>&1 | tee stage2-usb-diag.log
```

The script adds `--diag` to the successful option-order check and each repeated
GUID request. Fixed rejection checks stay unchanged. Each monitored request
must produce exactly one complete `@PT_DIAG id=<matching-id>` line with all
shell/heap/stack fields (or `stack_monitoring=unavailable`). Missing, duplicate,
wrong-ID or incomplete diagnostics fail the smoke run. A non-diagnostic firmware
build rejects the option; the script stops without retry. The script logs the
observations; it does not impose leak or stack-headroom acceptance thresholds.
Protocol stack coloration now includes result serialization, but still excludes
subsequent diagnostic printing/flush and task exit. Heap snapshots exclude task
and shell creation/destruction. These remain observations rather than a proof
of memory stability or worst-case stack use. Bare manual diagnostics are unchanged.
