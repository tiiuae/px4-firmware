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
