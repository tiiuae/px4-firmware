# Production test command runners

## Epoch/time conversion

`epoc2time.py` converts either direction automatically. All times are **UTC**;
the human format is `YYYYMMDD-HHMMSS` with a 24-hour clock.

```sh
python3 production_test/epoc2time.py 1794214114
# 20261109-084834
python3 production_test/epoc2time.py 20261109-084834
# 1794214114
```

The output contains only the converted value. Invalid dates/formats fail with
an error. No third-party packages are needed. Check with
`python3 -m unittest production_test.test_epoc2time`.

## EVK CAN echo development (ICP DAS I-7565M-FD)

Build/upload `ssrc_imxrt1180-evk_prodtest` with CAN support, then run
`prodtest can start` from the UUT shell. The fixed configuration is Classical CAN at 1 Mbit/s,
standard IDs, 80% sample point. Echo stays active until `prodtest can stop`,
reboot or an I/O failure. Stop closes the echo sockets but leaves activated
controllers running at this fixed bitrate until reboot. They can still ACK
traffic; already queued responses may finish. Later starts reuse the interfaces
without reinitializing the original NuttX driver. There is no S-pin control.

Use **two separate buses**, with both pairs connected throughout development:

| Adapter terminal | EVK connection |
| --- | --- |
| CAN1 CAN_H (pin 4) | J34 pin 1, CAN1_H |
| CAN1 CAN_L (pin 2) | J34 pin 3, CAN1_L |
| CAN1 CAN_GND (pin 1) | J34 pin 2, GND |
| CAN2 CAN_H (pin 8) | J35 pin 1, CAN3_H |
| CAN2 CAN_L (pin 6) | J35 pin 3, CAN3_L |
| CAN2 CAN_GND (pin 5) | J35 pin 2, GND |

J34/J35 headers are not populated by default. Keep the EVK's factory R1344
fitted. AON18 is reserved for CAN3_TX; no external IMU DRDY output may drive
J47 pin 3. The board configuration removes the ICM20649 DRDY assignment.

The C4 EVK schematic shows 62 + 62 ohm termination on each CAN bus (R650/R651
and R659/R660). Use the adapter's 120 ohm termination on each corresponding
channel (DIP 1 and 2 ON); check actual board population. Do not join the two
buses or add another termination resistor across either existing termination.

The development tool uses Python's standard-library `ctypes` and the vendor
Linux SDK copied to `production_test/CAN-sdk/CANFD_v0.1.2/CANFD/`. It does not need SocketCAN,
python-can, a fixture, or a MAVLink connection. It loads the matching library
for x86/x86-64/ARM/ARM64; `--library` overrides its path. Run on the **Ubuntu
host with USB access**, not an execution container without the HID device.
The supplied SDK instructions require root access to `/dev/hidrawN`.

From the repository root, using the host's Python (or the existing project
environment's interpreter):

```sh
sudo python3 -m production_test.can_echo --list
sudo python3 -m production_test.can_echo --bid 0x62CFA9CB
```

`--bid` is optional when exactly one matching adapter is found. BID follows the
SDK's reported identity, normally the USB serial interpreted as hexadecimal;
verify it with `--list`. Device numbers such as `/dev/hidraw5` are not fixed.
The bitrate is fixed at 1 Mbit/s. Defaults are 10 rounds of 12 fixed
patterns per channel (120 frames each), a one-second response deadline per
exchange, and a final one-second observation window for extra frames. Use
`--rounds 1` for the shortest run, or `--timeout <seconds>` to change the deadline.

Each round sends a request on **both** adapter channels before collecting their
responses. Frames have 8-byte payloads: a fresh 4-byte run token, a 2-byte
sequence and two complementary pattern bytes. Patterns are 00/FF/55/AA and
walking ones. The host requires response ID 0x601 on adapter CAN1, 0x603 on
adapter CAN2, and exact payload/length/format matches. Wrong channels, stale,
duplicate, unexpected, missing or corrupt responses fail the run without retry.
The firmware supports lengths 0..8, but this initial development corpus uses
8-byte frames to carry run/sequence identity. This is a functional echo test,
not a load, timing-margin or analog electrical qualification.

Both adapter channels are configured for this run, including filters and
disabling scheduled hardware transmissions. Close other adapter applications.
On success, failure or Ctrl-C, the tool attempts to disable both channels,
clear their TX queues and exit its dedicated SDK worker process. The supplied
x86-64 SDK's `CANFD_CloseDevice` cancels detached native threads and frees their
state without waiting for thread exit; an intermittent segmentation fault was
observed after a failed test. The tool avoids that close path: after public API
port shutdown it exits the SDK process directly, letting the OS release all
threads, descriptors and native memory together. The parent confirms process
exit before reporting PASS. A native crash or unconfirmed cleanup fails the test.
Previous adapter settings are
not restored; identity and firmware are not modified. A cleanup error prevents
PASS. Exit codes: PASS/list success 0, failure 1, invalid arguments 2,
interruption 130. No log files are created. SDK calls have vendor-controlled
blocking behavior; the response timeout does not forcibly preempt a native
call. A separate 30-second per-operation watchdog terminates an unresponsive
worker and reports unknown adapter state/cleanup failure; USB reconnection may
then be required. The UUT service remains active until explicitly stopped.

An SDK event (`kind=1`, ID `0x0EEEEEEE`) is decoded as a bus diagnostic and fails
the test; its identifier/payload are never compared as an echo. The observed
status 0x75B and error counter 0x000C0060 indicate ACK error, transmit error
count 96, receive error count 0, and a warning state. The user confirmed that
this event resulted from omitting `prodtest can start`; the short paired test
passed after starting the service. Start the UUT echo before host transmission.

```sh
python3 -m unittest production_test.test_can_echo
```

This tool is for the ICP adapter during development. Windows 11/PXI-8512 and
fixture switching remain a separate production integration; frame verification
is separated from the vendor binding for that purpose. The user has confirmed
120 exact echo responses on each EVK port using the revised host tool with the
previous patched-driver firmware. The current firmware uses the unchanged NuttX
driver with board preparation and persistent interfaces; it needs a fresh EVK
build and hardware verification. Prior passes do not validate this refactor.

After uploading, start echo and run the paired host test. Stop echo, wait for any
queued transmission to finish, and confirm the host fails for missing echo
responses (an ACK error is no longer expected once the UUT controllers are up).
Start echo again and require another paired PASS without reboot. Repeat the
stop/start cycle, then reboot and repeat the first-start test. Hardware
activation failures require reboot; retained driver bus errors may also require
reboot. Always require the exact returned payload: a CAN acknowledgement alone
is insufficient evidence of an active echo service.

## Firmware targets and board ownership

Production-test development uses `ssrc_imxrt1180-evk_prodtest` on the evaluation
kit. `ssrc_salukini_prodtest` remains available for final-product integration.
The corresponding `*_default` targets retain the normal PX4 flight configuration.
Production firmware is the reduced hardware-test image; product firmware is the
normal flight configuration.

Build through the existing Docker workflow from the repository root:

```sh
./build.sh bin-imxrt1180-evk-prodtest imxrt1180-evk_prodtest
./build.sh bin-salukini-prodtest salukini_prodtest
```

The local `build-functions.txt` helper also accepts `px4build imxrt1180-evk_prodtest`
and `px4build salukini_prodtest` after sourcing it. That helper is locally ignored;
the commands above use tracked scripts. Every successful helper build creates
executable `f.sh` in the repository root for the selected artifact. Run it to
execute the certificate command followed by upload; upload stops if the first
command fails. The script works from any directory. The helper removes any
previous `f.sh` before starting a build and recreates it only after success, so a
failed build leaves no upload script. With the ARM/PX4 toolchain already
installed, the direct Make targets are `make ssrc_imxrt1180-evk_prodtest` and
`make ssrc_salukini_prodtest`.

Each board owns its `prodtest.px4board`, `nuttx-config/prodtest/defconfig` and
hardware/startup files. The parent repository shares `src/modules/prodtest`,
`ROMFS/prodtest` and this Python project. The shared ROMFS uses the selected
board's `rc.board_sensors`; its GUID API links against that board's architecture
library. No board-specific Python runner or duplicate GUID command is required.

For every future production-test change, record whether it applies to shared
code, both board profiles, EVK only or Salukini only. Update both profiles when
applicable and document intentional hardware differences. Commit changed board
files in their respective submodule repositories before updating the parent
repository pointers. CI includes both production-test builds as build-only
artifacts, alongside the existing product builds.

Historical Stage 1–5 EVK evidence used the Salukini build configuration. It does
not qualify the new EVK target. Verify boot, GUID/manual status, repeated USB
sessions, UDP identity and heartbeat rates on a rebuilt EVK image. Final Salukini
hardware and Windows/TestStand qualification remain separate. The existing EVK
`flash.sh` still points at a Salukini default artifact; do not use it as an EVK
production-test upload recipe. Confirm the EVK bootloader/upload workflow before
flashing. This port preserves existing bootloader metadata and binaries.

## Debug UART functional test

Build/upload firmware containing `prodtest reversetext <payload>` before using
the separate `debug_uart_test.py`. The command reverses 1..128 ASCII letters/digits
on its current shell; for example `prodtest reversetext ABC123` prints `321CBA`.
There is no background worker and no UART start/stop, console suppression or
MAVLink station configuration involved. Both firmware board profiles include it.

On the EVK, use J53 MCU-Link's secondary VCOM (confirmed as `/dev/ttyACM1` on
the user's host), keeping JP2/JP3 open and JP7 open. Device numbers can change.
Close any terminal on that port. Run from this directory using the existing
locked Python environment (`uv sync --locked` to prepare it):

```sh
uv run python debug_uart_test.py --port /dev/ttyACM1
```

Or run `.venv/bin/python debug_uart_test.py --port /dev/ttyACM1`. Windows COM
names are accepted; Windows and board qualification of this new test remain
outstanding. Standard-library host fixtures do not need PySerial, but a real
serial run does (already included in this project's dependencies).

Defaults are 115200 baud, 8N1 with flow control disabled, all 320 blocks, a
three-second deadline per command write/response/prompt exchange, and a 65,536-byte
raw receive allowance per exchange. Synchronization has its own bounded waits;
the reported total duration can exceed three seconds. Options include `--baud`,
`--blocks 1..320` (the same fixed prefix), `--timeout` and `--max-receive-bytes`.

Step 3 of the test plan uses a **fixed payload set** in
[`debug_uart_payloads.txt`](debug_uart_payloads.txt), corpus version 1. Its
canonical LF SHA-256 is
`8eed82811456b51c1e9fb3faff5a04d7f238f1a93943e3b074f6d790487fc2c4`.
All 320 unique payloads are 64 characters, cover all ASCII letters/digits across
the set, and are always transmitted in file order. No runtime randomization or
candidate skipping occurs. Windows CRLF line endings produce the same transmitted
payloads and canonical hash. Changed content/order is rejected. Each expected
reversal is also validated not to be a subsequence of its echoed command.
The default test sends and recovers 20,480 payload characters in each direction;
command/prompt overhead is additional.

The script captures pending startup output, requests a prompt with an empty
line, then issues one reversetext command at a time. It does not require the
console to remain quiet. On reception it preserves original bytes and filters
recognized ANSI controls across serial-read boundaries. Matcher version 2 first
consumes the complete command echo and its terminating LF, tolerating diagnostic
insertions in that echo. Only then does a separate response matcher require every
expected reversed character in order, allowing additional text anywhere in the
response. Command echo cannot supply any of the response characters.

This requires **device-side shell echo enabled**, as on the checked EVK image;
this is different from host-terminal local echo. Disabling device echo causes a
command_echo-phase timeout. The script itself does not generate local echo.
After the response, a contiguous `saluki>` prompt must begin a new line, optionally
preceded by spaces/tabs. ANSI sequences may occur between prompt characters and
are filtered, but ordinary inserted log text inside the prompt does not count as
a prompt. An interrupted/unrecognizable prompt fails rather than borrowing
letters from later diagnostics. Prompt characters may span serial reads.
Match state is not shared across blocks. Timeout, receive-limit, malformed-control
and serial errors fail the run without retry. A partial failed command may need completing
with Enter when reconnecting; there is no background service to stop.

**This is an insertion-tolerant console functional test.** Normal firmware logs,
stderr and system diagnostics remain enabled. Additional characters can mask
some missing or corrupted response characters, so PASS is not a claim of exact
binary integrity or zero physical transmission errors. The test only requires
that each expected response is recoverable. Command echo alone cannot pass the
fixed corpus and is now consumed in its own phase, never credited to the response.
Reported nonmatching bytes include normal command echo/prompts/logs and are not errors.
The existing `uart_echo.py` binary test is unchanged.

JSONL logging is disabled by default; normal runs create no capture file, including
on failure. Enable it for issue analysis with an explicit new filename:

```sh
uv run python debug_uart_test.py --port /dev/ttyACM1 --log debug-uart-investigation.jsonl
```

Existing files are never overwritten. When enabled, the log records the corpus version/hash, settings, per-block
payload/expected response, transmitted bytes, original received bytes as hex
with an ASCII rendering, matched position on failure, and final verdict. Capture
events are flushed as written. The begin event records matcher version 2;
exchange_complete events record echo/response/prompt match counts. Failure
events identify the current phase and command-echo progress separately from
response progress. Older captures without matcher_version used version 1,
which could incorrectly borrow a response prefix from command echo.
PASS exits 0; operational/dependency failure exits
1, invalid arguments exit 2, and interruption exits 130. Console settings and
firmware logging configuration are not changed by the command.

```sh
# From the repository root; no hardware needed:
python3 -m unittest production_test.test_debug_uart
```

To generate real console diagnostics during this test, run the shell lifecycle
stress script in another terminal. From the repository root:

```sh
production_test/.venv/bin/python production_test/mavlink_shell_churn.py udpin:192.168.202.254:14540
```

Then run `debug_uart_test.py` in the first terminal. The stress script defaults
to 30 seconds; use `--duration 60` for a longer window. Close other MAVLink shell
clients using that endpoint first. This script uses the network connection;
it does not open the debug UART. It reuses one MAVLink transport, sends the same
shell-start newline and release messages as `Tools/mavlink_shell.py`, waits for
each shell's prompt and immediately requests release and the next start. There
is no added delay between cycles. Each cycle should produce the device's
`Starting mavlink shell` and `Stopping mavlink shell` debug messages.

Startup waits are bounded by `--timeout` (default three seconds). The last cycle
may finish after the requested duration. Ctrl-C or a failed startup attempts
release before closing the transport. Release has no MAVLink acknowledgement,
so the summary counts prompt-confirmed starts and sent release requests; inspect
the debug UART capture to verify device messages and their positions. A new
`mavlink-shell-churn-<UTC timestamp>.jsonl` records settings, lifecycle requests,
received shell bytes, completed cycles and errors; `--log` selects a new path.
Frequent cycles increase the chance of interrupting a reversed response, but
do not guarantee it. This is a diagnostic stress tool, not a production test
verdict. No firmware changes are required.

```sh
python3 -m unittest production_test.test_mavlink_shell_churn
```

## UART echo verification

Firmware commands are `prodtest uart start LPUART1`, `prodtest uart stop`,
`prodtest uart status` and `prodtest uart list`. Only one port runs at a time;
a valid start on another port automatically stops the previous one. The EVK
allowlist currently contains only LPUART1 (`/dev/ttyS1`). Final Salukini UART
mappings remain unreviewed and unavailable; the service is shared and table driven.

The EVK uses J53 MCU-Link's primary VCOM for data (confirmed as host
`/dev/ttyACM0`), with the secondary VCOM carrying the LPUART12 debug console
(confirmed as `/dev/ttyACM1`). Use a USB data cable to J53, with JP2/JP3 open;
JP7 must be open for the secondary/debug VCOM. Host device numbers may change;
verify the selected endpoint. Do not connect the FTDI cable to the conflicting
LPUART3/SD-power pins for this test.

Use the existing project environment (`cd production_test` then `uv sync
--locked`) for PySerial and, for managed runs, pymavlink. Commands below are run
from the repository root with that environment's Python, e.g.
`production_test/.venv/bin/python` on Linux. On the Ubuntu host, a terminal must
release the UART data port before the script opens it. Windows COM endpoints
are also accepted, but Windows/hardware qualification remains outstanding.

For test automation, use three separate steps. Run this complete sequence from
`production_test/` with the MAVLink control connection configured in `station.json`:

```sh
uv run python uut_command.py --command "prodtest uart start LPUART1"
uv run python uart_echo.py --port /dev/ttyACM0
uv run python uut_command.py --command "prodtest uart stop"
```

Start enables the device echo service: every byte received on LPUART1 RX is sent
back unchanged through LPUART1 TX. The host verification step sends binary blocks
and compares the returned bytes exactly. Without `--station`, `uart_echo.py`
leaves the echo service running; the final command stops it. The automation must
check startup success before verification and execute stop as a cleanup step even
if startup confirmation or verification fails. Fail the sequence if any step
fails, including cleanup. The commands above show the step order; a shell paste
alone does not implement that conditional execution or cleanup policy.

For a manual first test, start echo from the debug console or existing
USB/Ethernet MAVLink shell:

```sh
prodtest uart start LPUART1
```

Then on the host:

```sh
production_test/.venv/bin/python production_test/uart_echo.py --port /dev/ttyACM0
```

The defaults exchange 20 blocks of 1024 bytes at 115200, 8N1 without flow
control. Each block contains a changing sequence and deterministic binary data;
blocks of at least 264 bytes include all byte values, including NUL/CR/LF/XON/
XOFF/0xff. The script handles partial reads/writes, compares every byte, rejects
extra data and bounds each exchange by `--timeout` seconds (default 3). PASS
returns 0, test/dependency/I/O failure returns 1, argument errors return 2 and
interruption returns 130. In manual mode the service remains running afterward.
Use the control shell to finish:

```sh
prodtest uart stop
prodtest uart status
```

For automatic lifecycle control, supply a station JSON for the **separate
MAVLink control connection**, such as the existing Ethernet station configuration:

```sh
production_test/.venv/bin/python production_test/uart_echo.py \
  --port /dev/ttyACM0 --uart LPUART1 --station production_test/station.json
```

The script opens the data channel, requests echo startup using the tagged
protocol, checks the echoes, and attempts global stop in a finally block even
after a lost start acknowledgment or failed comparison. A stop failure prevents
PASS and requires checking device status. A data-port open failure does not
submit start or stop. Managed mode takes ownership of the global echo session;
do not run another UART controller concurrently. Host process termination or
control-link loss can prevent cleanup; use `prodtest uart stop` after recovery.
The MCU-Link raw UART VCOM channels are not MAVLink control endpoints.

Options include `--baud`, `--rounds`, `--block-size` (1..16384) and `--timeout`.
Choose a timeout sufficient for the payload and baud rate. Stop-and-wait blocks
check integrity and are not a sustained full-duplex throughput qualification.
The control/start acknowledgment confirms readiness, not hardware acceptance;
the new echo firmware and host script still require EVK board validation.

Host regression cases run without serial hardware/dependencies:

```sh
python3 -m unittest production_test.test_uart_echo
```

They also run in the standalone firmware host suite documented in
[`src/modules/prodtest/README.md`](../src/modules/prodtest/README.md#host-regression-checks).

## Runner overview

Stage 3 adds `uut_command.py`, the JSON entry point for the identity pilot.
The existing `run_command.py`, shell client and Stage 2 development scripts
retain their text/echo-marker behavior. See the Stage 3 instructions below.

Stage 5 adds configurable UDP/Ethernet transport to the same JSON entry point.
See [STAGE5.md](STAGE5.md) for Ethernet setup, commands and hardware qualification.
`udp_shell.py` shares the USB adapter's shell framing, readiness and target/device
filtering. It uses a nonblocking UDP socket pinned to the configured DUT IP/port,
propagates send errors and never reconnects or resends a submitted command.
USB remains the default when `transport` is omitted from existing configuration.

`usb_shell.py` adapts `MavlinkSerialPort` from the unchanged upstream
`mavlink_shell.py`. The upstream methods construct/fragment SERIAL_CONTROL
requests, decode shell text and release the shell. The adapter supplies a
pymavlink serial connection with automatic reconnection disabled, propagates
write errors, enforces production deadlines, filters the selected target/device
and checks shell readiness. It supplies its own constructor because the upstream
constructor enables reconnection and performs its own relative heartbeat wait.
No separate shell packet encoder/decoder is maintained in the adapter.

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

The project selects exactly **Python 3.15.0** in `.python-version` and
`requires-python`. uv downloads the interpreter if needed. `uv sync` recreates
an incompatible environment. The lockfile includes the selected Python version.

Dependencies are declared in `pyproject.toml`. The first `uv sync` generates
`uv.lock`; commit it alongside `pyproject.toml` and `.python-version`. On
production stations, copy the project including those files and run
`uv sync --locked` to install the locked dependencies. `requirements.txt`
is retained as a reference for the original copied dependency versions.

The JSON interface uses a separate Python process, with stdout/stderr and its
exit code captured by TestStand. The [Stage 4 qualification guide](STAGE4.md)
defines the external-consumer contract, expected-failure capture and remaining
Windows/EVK checks. Actual TestStand sequence implementation is outside scope.

## Stage 3 JSON runner: installation and validation

Copy this directory (including `uv.lock`, `pyproject.toml`, `.python-version`
and the Python sources) to any installation directory. Do not copy `.venv`;
create it on the destination. Run these commands inside that directory:

```sh
uv sync --locked
uv run --locked python --version
uv run --locked python -c "import serial; from pymavlink.dialects.v20 import common; print('USB dependencies OK')"
uv run --locked python -m unittest discover -s . -t .. -p 'test_*.py'
```

The version must be `Python 3.15.0`. The tests need no board. They cover the
actual runner, stable OS locks, persistent allocation/recovery/wrap, failed
state saves, strict framing/schema/limits, duplicate/conflicting replies,
deadline failures, single submission, target/device filtering and SERIAL_CONTROL
fragmentation. Linux additionally runs a relocated CLI against pyserial on a
pseudo-terminal with a simulated board and the real pymavlink codec. Windows
skips the POSIX pseudo-terminal and POSIX replace-fault cases; it exercises its
own OS locking/counter path through the other tests. Keep this directory named
`production_test` when running the repository tests, which import that package.

Python 3.15.0 and all four locked dependencies installed successfully in the
Linux execution container; `pymavlink==2.4.50` was built from its source package.
The Windows dependency plan resolves, but Windows installation and execution
must still be validated on Windows 11. If installation fails there, retain the
full error; do not silently change Python or dependency versions.

Create local configuration beside `uut_command.py` (it is ignored by Git):

```sh
cp station.example.json station.json
```

On PowerShell, use `Copy-Item station.example.json station.json`. Edit `port`
to the actual USB shell endpoint, such as `/dev/ttyACM2` or `COM3`. The example
port is not a default or discovery rule. Fixture selection belongs to TestStand.
The runner selects the PX4 heartbeat system/component on that endpoint, then
accepts only its device-10 SERIAL_CONTROL traffic. It never queries identity
automatically or reconnects after loss. This USB configuration never opens a
network endpoint; Ethernet requires explicit `"transport": "udp"` configuration.

The runner automatically creates its state directory and parent directories on
the first call. No manual folder creation or administrator privileges are needed
with the defaults:

- Ubuntu: `$XDG_STATE_HOME/rt1189-production-test` if `XDG_STATE_HOME` is an
  absolute path; otherwise `~/.local/state/rt1189-production-test`.
- Windows 11: `%LOCALAPPDATA%\rt1189\ProductionTest`, falling back to
  `<user-home>\AppData\Local\rt1189\ProductionTest` if `LOCALAPPDATA` is unset or
  is not absolute.

You may set `"state_dir"` to an absolute writable directory in `station.json`;
the runner creates this directory automatically too. Existing explicit settings
are preserved; directories/counters are not silently migrated. These defaults
replace the earlier `/var/lib` and `%PROGRAMDATA%` locations that could require
administrator setup. To use the new default, omit `state_dir` from the config.
If an existing override already matches the default, omitting it preserves the
same counter.

Run all station calls under one OS account so they share the counter and locks.
Different accounts have separate defaults; deployments requiring multiple
accounts to share one UUT must explicitly configure the same writable directory
and file permissions. Creation/access failures still produce `COUNTER_STATE_ERROR`
before command submission. Use a local filesystem supporting OS locks, atomic
replacement and flushes. Keep the source/virtual environment read-only
after installation if desired. Configuration is always resolved beside the
actual entry-point script, independent of the working directory.

With the Stage 2 firmware already flashed, wait for USB enumeration and close
other shell clients. Run from the installation directory:

```sh
uv run --locked python uut_command.py --command "prodtest ver" > result.json 2> diagnostics.txt
echo $?
cat result.json
```

On Windows PowerShell:

```powershell
uv run --locked python uut_command.py --command "prodtest ver" > result.json 2> diagnostics.txt
$LASTEXITCODE
Get-Content result.json
```

Expected: exit `0` and exactly one JSON line, for example:

```json
{"status":"OK","command_exit_code":null,"output":"PX4GUID: <actual-guid>\n"}
```

Compare the returned text with a separately requested manual `ver px4guid`.
The runner preserves opaque output and does not extract/accept a GUID.
Repeat the JSON invocation a few times. `diagnostics.txt` records the allocated
ID, wire command, selected target, phase and elapsed time; the state directory's
`counter.txt` stores the **next** four-digit lowercase hex ID plus LF. Each
invocation consumes an ID before connection/submission, including failures.
`--command` is forwarded generically: the runner does not maintain a list of
operation names or interpret operation arguments. It appends one request ID and
the configured execution timeout to the supplied command string, then uses the
same transport and result parser for every operation. For example:

```sh
uv run --locked python uut_command.py --command "prodtest pwm 1500"
uv run --locked python uut_command.py --command "prodtest pwm 0"
uv run --locked python uut_command.py --command "prodtest pwm off"
```

Override the execution timeout for one invocation with a separate script option:

```sh
uv run --locked python uut_command.py --command "prodtest pwm 2000" --timeout-ms 5000
```

`--timeout-ms` accepts a decimal integer from **1 to 4294967295 milliseconds**.
When omitted, the runner uses `exec_timeout_ms` from `station.json` (default
10000 ms). The override changes both the timeout appended to the wire command
and the host response deadline, which remains execution timeout plus
`response_margin_ms`. It does not change `connect_timeout_ms`, the response
margin, PWM output lifetime or the saved station configuration. Put this option
outside the quoted `--command`; the runner still supplies exactly one wire
timeout and request ID.

The first command becomes, for example,
`prodtest pwm 1500 --request-id 002a --timeout-ms 10000`. There are no Python
handlers per operation. Request IDs/timeouts embedded inside `--command`, malformed quoting,
shell operators, non-ASCII/control characters and overlong complete wire
commands are rejected before state/transport access. Application flags such as
`--diag` are forwarded; the firmware validates them. Leading/trailing spaces
are trimmed; internal whitespace and quoting are preserved.

The device must implement the tagged result protocol for the supplied command.
Updated firmware supports `prodtest ver` and `prodtest pwm <0..2000|off>`;
unsupported framed `prodtest` operations return `UNSUPPORTED_COMMAND`. Existing
manual commands such as `prodtest status` or `ver px4guid` do not gain tagged
results merely by passing them through this script: absent a correlated frame,
the runner reports `RESULT_TIMEOUT`. Use the general shell runner for those
commands. Rebuild/flash the updated firmware before using PWM through this API.

A successful PWM response reports the setting applied, not an electrical pass.
The setting remains active across shell disconnection until another PWM command
or reset. The request timeout bounds execution checks, not the output lifetime;
a timeout/lost response can leave the requested output applied. No rollback or
automatic resend is performed.

For repeated PWM on/off operation, run from this directory:

```sh
uv run --locked python test_pwm_loop.py --rounds 100
```

Each round sends `prodtest pwm 1500` followed by `prodtest pwm off`. The script
waits one second between commands, including between rounds, and ends with
`off`. Each command uses a fresh runner process and the existing station
configuration. It stops on an unexpected failure without retrying; failure or interruption
can leave PWM active. Expected-failure checks send the first command only.
Each call logs host launch/completion UTC timestamps with millisecond precision.
The requested and measured waits, start-to-start intervals and gaps from the
previous process completion are logged using a monotonic clock. These measure
host process timing, not the exact command arrival or PWM transition on the DUT.

Firmware status tokens are validated as 1–48 uppercase letters/digits/underscores
starting with a letter, rather than a per-operation status whitelist. `OK` still
requires a string output; other statuses require null output and a bounded
message. The JSON schema, request correlation and host process exit convention
remain unchanged.

For a relocation check, use the absolute `.venv/bin/python` (Windows:
`.venv\Scripts\python.exe`) and absolute `uut_command.py` paths from a different
working directory. The result/config/state behavior must remain the same.
TestStand should also call that explicit installed interpreter/script pair;
`uv` is an installation/development tool, not a required per-step launcher.

Disconnect USB before a call: expect exit `1`, one JSON failure and no command
submission. A missing port normally gives `CONNECT_ERROR` immediately; an open
but silent/unready port gives `CONNECT_TIMEOUT` under the shared 1000 ms
connection budget. An invalid command gives `INVALID_COMMAND` before state or
USB access. Reconnect, wait for enumeration and make a new explicit call.
These are user validation instructions; no hardware calls are run by the host
tests. Wider EVK fault/latency qualification remains Stage 4.

`station.json` allows only `port`, optional absolute `state_dir`, and these
positive uint32 millisecond values:

| Setting | Default | Scope |
| --- | ---: | --- |
| `connect_timeout_ms` | 1000 | Port open, heartbeat and shell prompt together |
| `exec_timeout_ms` | 10000 | Default firmware operation timeout; overridden per call by the script's `--timeout-ms` |
| `response_margin_ms` | 500 | Additional allowance for final response/prompt |

Deadlines are monotonic absolute times; traffic never extends them. Successful
calls return immediately after a complete matching result and subsequent prompt.
The default protocol allowances total 11.5 seconds. Python startup/import,
state I/O, OS scheduling and serial open/close add overhead; OS/filesystem calls
are not preempted, so this is not a guaranteed wall-clock process bound.
Measure it on each station before setting the external process timeout.

Every operational failure returns exit `1`, null output/child status and a
bounded `message`. API A omits the firmware ID/version. The parser rejects
duplicate keys, nonfinite numbers, invalid types/statuses and malformed matching
results. It ignores other valid IDs, accepts identical duplicate results and
rejects conflicting matches observed before the prompt boundary. It requires LF
to complete a result line, normalizes only ANSI CSI and the known `saluki>`
prefix, and never treats a prompt or echoed command as a result.

The raw payload limit is 4096 UTF-8 bytes. The encoded physical-line bound is
25088 bytes (six times the raw allowance plus 512 bytes for framing); this
implements Q07a's selected worst-case escaping allowance. The current firmware
identity frame is independently bounded to 512 bytes. Host diagnostics retain
8192 bytes with an explicit truncation notice and escape control characters on
stderr. Exceeding receive limits is a protocol failure, never partial success.

`uut.lock` protects the entire station transaction; `counter.lock` protects
allocation. Both locks are nonblocking and their files remain permanently in
place. A competing process returns `BUSY`. Counter updates use a same-directory
temporary file, flush/fsync, then atomic replacement (with directory fsync on
Linux; write-through replacement on Windows). Missing/invalid state initializes
at `0000`; `ffff` wraps to `0000`. Actual state/lock I/O failures return
`COUNTER_STATE_ERROR` without submission. Tests exercise these transitions in
isolated temporary state, so there is no need to modify live station state.

Every invocation submits at most once and closes USB/releases locks on exit.
`RESULT_TIMEOUT`/`LINK_LOST` after possible submission mean the outcome is
unknown; closing USB does not cancel firmware. TestStand owns any subsequent
action. There is no persistent recovery flag, result query or automatic retry.
Counter reuse follows the accepted Q05 assumptions; finite IDs do not prove
freshness after state loss. Stage 4 qualification and its completion gate are
documented in [STAGE4.md](STAGE4.md). Stage 5 Ethernet implementation was
subsequently authorized; its separate qualification is in [STAGE5.md](STAGE5.md).

## Legacy text runner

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

## PHY loopback (EVK) and final-product stubs

`prodtest phy` now has one reviewed working implementation for EVK ETH3/J31 and
two explicit, non-operational Salukini PHY slots. EVK device runs include passes
and intermittent receive CRC failures; hardware qualification remains pending.
Use the USB station configuration and disconnect all Ethernet cables for the test:

```sh
uv run --locked python uut_command.py --command "prodtest phy" --timeout-ms 10000
```

For repeated investigation on the same image, disconnect the Ethernet cable,
keep USB connected, and run from `production_test/`:

```sh
uv run --locked python phy_repeat.py --runs 100 --log phy-repeat-001.jsonl
```

`phy_repeat.py` calls `uut_command.run()` for every operation, reusing its
station lock, request IDs, response validation and configured response margin. It uses
the adjacent `station.json` by default; `--station <path>` selects another existing
station configuration. Each call has a 10000 ms firmware timeout including cleanup. It prints one
result per run and stops at the first device failure, connection/protocol error
or interruption, without retrying an uncertain operation. Exit code zero means
all requested runs returned firmware status `OK`; a failed run returns nonzero.

The required `--log` names a new file, never overwriting an existing capture.
Timestamped JSONL records contain the run index, complete diagnostic chunks
delivered by the shared command API (without its usual 8192-byte diagnostic-tail
limit), structured results and a final summary. Current firmware has removed the
temporary `PHYDBG` output; existing captures can still contain it.
Records are flushed as written; abrupt termination or log I/O failure can leave
a partial capture without a summary. This is diagnostic evidence, not proof
that the USB transport delivered every device log byte. No cable switching,
reboot, ping or firmware update is automated. Keep the existing image and supply
the capture containing the first failing run.

Host regression checks (no device required):

```sh
python3 -m unittest production_test.test_phy_repeat
```

Run that check from the repository root. It covers repeated success, stopping on
the first failure/timeout/interruption, complete diagnostic retention, existing
log protection and argument validation.

Run this from `production_test`, after setting the actual USB serial endpoint in
`station.json` as for other commands. Production automation uses USB; the runner
does not add a PHY-specific transport check or response-margin override. Firmware
reserves the final 1000 ms of its supplied timeout for cleanup; the host preserves
the configured `response_margin_ms`, as for other commands. This reserve adds no
fixed delay. The firmware runs all board-listed slots without a port selector.

EVK success requires identification, exact comparison of 32 frames through PHY
PCS loopback at programmed 1000/full, and verified restoration. PHY-only BIST/TDR
are reported unsupported. Salukini reports both slots as `NOT_IMPLEMENTED` and
returns failure, with no invented pin/address/interface mappings or hardware access.
Ethernet traffic through the shared EVK switch is interrupted during the test.
After restoration failure, reboot before another attempt.

Firmware build preparation, NuttX patches and their regression tests belong to
`Tools/prodtest/` in the firmware repository. See
[firmware build configuration](../src/modules/prodtest/README.md#build-and-board-configuration)
and [PHY contracts](../src/modules/prodtest/README.md#phy-diagnostics-prodtest-phy).
The host tools in this directory are not required by the firmware build.
