# Production-test identity, PWM, UART/CAN echo, EEPROM, SD card, RTC and sensor summary

## Internal hardware RTC (EVK and Salukini production images)

```sh
prodtest rtc set 1794214114
prodtest rtc get
prodtest rtc get --request-id 002f --timeout-ms 1000
```

These commands access the RT1189 **BBNSM** counter directly, independently of
the OS clock. `set` accepts decimal Unix UTC seconds from 0 through 4294967295
(the hardware's unsigned 32-bit seconds range), clears fractional seconds and
starts the counter. `get` performs no writes and prints, for example:

```text
RTC BBNSM: epoch_seconds=1794214114 running=1
```

`running=0` means the counter is stopped; reading it does not start it. A
successful set includes running-counter readback. Invalid input never accesses
hardware. Both commands support the existing tagged result protocol, including
optional diagnostics. They share production-operation ownership; overlapping
operations return `BUSY`. Manual requests have a 100 ms budget. Register polling
uses the monotonic HRT clock, independently of any wall-clock adjustment.

Set stops/programs/restarts the counter while preserving unrelated BBNSM control
fields. If stopping fails or the budget expires before programming, it attempts
to restore the previous enable state. After programming, it always attempts to
start the new time, including on timeout. Cleanup has a separate 10 ms budget;
this can exceed the requested deadline. `RTC_FAILED` or `EXEC_TIMEOUT` after set
can leave time changed or the counter stopped; inspect `prodtest rtc get`.
Only these commands may own BBNSM during testing; no concurrent firmware/core
may modify its counter or control register. No alarms, calibration, backup GPRs
or secure BBSM RTC are modified. There is no boot-time initialization or OS RTC
driver registration, and the counter is not stopped when the shell disconnects.

`system_time` remains enabled. NuttX `CONFIG_RTC` remains disabled, so its
`clock_settime()` path does not call `up_rtc_settime()`. To check independence:

1. Read `system_time get`, set a distinct epoch with `prodtest rtc set`, then
   read both clocks. The hardware clock should change while system time advances
   normally.
2. Set a different epoch with `system_time set`, then read both clocks again.
   BBNSM should continue from its prior time.
3. Read BBNSM several seconds apart and compare its elapsed seconds against the
   station's monotonic clock. Account for command latency and one-second output
   resolution. MAVLink time synchronization may independently adjust OS time.

Normal EVK power is sufficient for these tests; no battery is required. Retention
after main-power removal requires backup power on `VDD_BBSM_IN` (EVK J7/D9 path;
J7 is DNP in schematic SPF-50577 C4, sheet 5). A ticking counter alone does not
qualify Y1: the processor can fall back to its internal 32 kHz RC oscillator.
Reboot/backup retention, crystal accuracy and final-product hardware require
separate qualification. Register definitions/enable encodings follow
IMXRT1180RM Rev. 10, Chapter 25; fractional time uses 15 bits at 32.768 kHz.

### Planned final-product battery-backup test

The production objective is to verify the assembled product's battery-backup
path keeps the RTC running through main-power loss. Processor/crystal accuracy
qualification is outside this test's scope. The existing set/get pair is
sufficient; no additional firmware command is required.

1. Connect the backup battery and power the UUT normally. Run
   `prodtest rtc set <unix_epoch_seconds>` and require a successful result.
2. Run `prodtest rtc get`, require `running=1`, and record its `epoch_seconds`
   alongside the test station's monotonic time as the baseline.
3. Switch off all UUT main-power sources for a defined interval, leaving the
   backup battery connected. Ensure fixture/communication connections do not
   keep the UUT powered through another path.
4. Restore main power and wait for the UUT to boot and become reachable. Do not
   set or initialize the hardware RTC during startup or before the final read.
5. Run `prodtest rtc get` and record the result and station monotonic time.
   Require `running=1` and an RTC time increase consistent with the station's
   total elapsed time since the baseline, including power-off time, boot time
   and communication delays. Allow for command latency and one-second output
   resolution; `running=1` alone is not sufficient to pass.

Define the power-off duration and allowed elapsed-time difference in the station
test specification. The off interval must be long enough to distinguish a
counter that stopped while power was absent from one that kept counting within
that tolerance. Final-product execution of this sequence remains pending.

## SD card file-I/O test

The production image does not mount the SD card at startup. Run:

```text
prodtest sdcard
prodtest sdcard --request-id 002e --timeout-ms 3000
```

The test mounts the FAT-formatted card and checks for four-bit operation at
nominally 49.5 MHz before writing. The fixture card must support high-speed mode;
one-bit operation or fallback to 24.75 MHz fails. `bus_width` and `clock_hz`
report the controller settings; frequency is derived from the active root clock
and dividers, not electrically measured. A failure at `bus`, `bus_width` or
`bus_clock` stops before file writes and still attempts unmount.

It then writes a 65,537-byte pattern, flushes
and closes the file, then reopens it and verifies its size and every byte.
It repeats with the inverted pattern, deletes the test file and unmounts the
card. Success requires both comparisons and cleanup to succeed.

`/fs/microsd/prodtest_sdcard.tmp` is reserved scratch space. Each pass discards
any existing contents; repeated tests reuse the same filename. The test does
not format the card. Do not mount or use the card from another task during testing.

Automation receives one `@PT_RESULT` frame: `status=OK` with diagnostics in
`output`, or a failure status with diagnostics in `message`. The report identifies
the failing stage and error; `owned_file_left=1` means file removal was not
confirmed. A missing device reports `SD card not detected`.

The manual timeout is ten seconds; automation supplies its own timeout.
Blocking driver calls cannot be interrupted. This is a functional write/read
check, without a power-cycle retention check. Known driver issues are described
in `00-work-notes/sdcard-issue.md`.

Host regressions cover bus-setting rejection and the real USDHC adapter using
the checkout's register definitions, including divider decoding and clock-query
errors. These checks do not replace verification on the target.

## EEPROM writability test (EVK and Salukini production images)

```text
prodtest eeprom
prodtest eeprom --request-id 002d --timeout-ms 1000
```

Successful manual output makes both readback comparisons explicit:

```text
EEPROM: OK page=0x0fe0 bytes=30
pattern_readback: compared=30 mismatches=0
restore_readback: compared=30 mismatches=0
```

The compared counts come from the completed byte comparisons. This summary is
emitted only after both readbacks match, restoration succeeds and the deadline
check passes. Errors and timeouts retain their failure status and do not emit
these success counters. Tagged commands carry the same text in the JSON `output`
field, with newlines escaped, so each response remains a single result frame.

The command backs up the configured test page's logical data bytes, writes their
bitwise inverse, reads and compares every byte, then restores and verifies the
original contents. On the EVK this is 30 data bytes in the last physical page;
the existing PX4 driver supplies two CRC bytes in each 32-byte physical page.
A successful I2C write alone never
passes the test: a protected device may acknowledge without changing storage.
This verifies writability, not power-off retention or full-array coverage. It
does not drive WP or prove its electrical connection. EVK 24LC32A protection
covers the array; product 24LC64F protection covers only the upper quarter.

Each board's `src/eeprom_layout.h` supplies hardware geometry to its manifest,
PX4 EEPROM driver and test adapter. The shared application header
`src/modules/prodtest/eeprom_test_config.h` defines the test partition path and
reserved-page count. Production manifests and the test adapter consume that
header; normal manifests neither include it nor need its include directory.
Each board's `mtd.cpp` calculates parameter capacity for the selected profile:
total pages minus test pages for production, all pages for normal firmware.
The original parameter path remains defined in `mtd.cpp`. Capacity in bytes divided by physical page
size determines the page count; payload size is page size minus the configured
driver CRC overhead. The shared test receives the validated payload byte count
and physical offset from the adapter. Its 128-byte stack-buffer limit is a
software bound, not a chip-size assumption; invalid or oversized descriptors are
rejected before data I/O. The EVK is configured for its confirmed **32 kbit
24LC32A**, with **127 parameter pages plus one test page** in production firmware
and **all 128 pages for parameters** in normal firmware. Salukini is configured
for its specified **64 kbit 24LC64F**, with **255 parameter pages plus one test
page** in production and **all 256 pages for parameters** in normal firmware.
Its test result identifies physical page `0x1FE0` with the same 30-byte payload.
Driver-reported geometry is based on configuration and cannot detect
address aliasing caused by a wrong chip size. Do not configure this EVK as 64 kbit.

| Board / device capacity | Production parameters | Production test | Normal firmware parameters |
| --- | --- | --- | --- |
| Salukini / 64 kbit | First 255 pages (7650 data bytes) | Last page, physical `0x1FE0` | All 256 pages (7680 data bytes) |
| EVK / 32 kbit | First 127 pages (3810 data bytes) | Last page, physical `0x0FE0` | All 128 pages (3840 data bytes) |

Both boards compile the shared `eeprom.cpp` test engine and `eeprom_mtd.cpp`
adapter with `PRODTEST_EEPROM`; only layout data is board-specific. The adapter
was moved out of the EVK board directory to avoid duplicating its validation and
uncached access code. The original `/fs/mtd_params` literals stay in each board's
`mtd.cpp`. EVK EEPROM remains on bus 3 at `0x50`. Salukini's manifest now selects
bus 2 at `0x50`, matching U1102 and the I2C2 nets in schematic sheets 7 and 11.

**Salukini hardware bring-up remains outstanding.** Its inherited board pin-mux
still selects the EVK LPI2C2 pins AON15/AON16, whereas the product schematic
routes SDA/SCL to AON22/AON23. Those pins are also assigned to the inherited
LPSPI2 configuration. Resolving the complete SPI/I2C pin ownership and pin-mux is
a separate board bring-up step; EEPROM test integration and host compilation do
not establish usable Salukini hardware routing. No final board is available for
testing. This change does not alter EVK routing or silently relocate SPI devices.

Only `CONFIG_MODULES_PRODTEST` reserves a page. Normal firmware creates one
full-size parameter partition at the same starting address, with the same CRC
format; no erase or partition-table migration is needed to reclaim the page.
Saved BSON parameters end at their document length; a later save can use the
extra capacity. Returning a provisioned normal-firmware unit to the smaller
production layout requires exporting its parameters first: the saved document
may already extend into the test page. Back up existing units before changing
layouts, and verify preservation and reclaimed capacity on hardware.

The command finds the named test partition among initialized storage instances;
its bus/address comes from the board's storage manifest, with no duplicate
bus/address assumption in the test adapter. The test partition is selected by
its configured path and parameters by their `MTD_PARAMETERS` role. Parameter
paths, partition indices and the number of other partitions are not fixed.
`BIOC_PARTINFO` offsets/counts and logical geometries must agree with the
manifest-created sequential layout and fit inside the configured device. This
checks separation from every other partition and obtains the physical address
without assuming the test area is last. The EVK manifest still deliberately
reserves its final page; a consistent reordered layout is also supported.
Missing or duplicate test paths, overlapping partitions, or a test partition
marked as parameter storage are rejected before data I/O. The adapter accesses
the dedicated MTD partition directly,
bypassing FTL/BCH caches, and never opens the parameter path. The test area uses the existing
`MTD_CALDATA` manifest category solely to avoid extending the shared enum; it
contains no calibration data, and the test does not require that metadata label.
Parameter saves remain within their own partition;
the current EEPROM driver uses stack-local transfer buffers and controller-level
I2C transfer serialization. Background traffic can still add latency or cause a
reported timeout. Do not run generic MTD erase/rwtest commands, access the test
partition from another task, or change storage configuration while testing.
No autosave setting, parameter storage path, or WP state is changed by the test.

Overlapping EEPROM requests return `BUSY`. Manual requests have a one-second
budget; tagged requests use their supplied deadline. After any attempted pattern
write, restoration and an uncached readback are attempted even if the write
failed or the deadline expired. Cleanup completes before result output, so output
failure cannot skip cleanup. Driver calls are not preempted; this is not a hard
deadline guarantee. Power loss or forced task termination can prevent cleanup.
The original is stored only in RAM, and the test page must contain no operational
data. There is no boot-time test or additional startup write sequence.

`OK` means both comparisons passed within budget. `EEPROM_CONFIG_FAILED`,
`EEPROM_READ_FAILED`, `EEPROM_WRITE_FAILED`, and `EEPROM_VERIFY_FAILED` identify
the failing stage. `EEPROM_RESTORE_FAILED` takes precedence over all test errors
and timeouts; the page is not confirmed restored. A restored test that overran
returns `EXEC_TIMEOUT`. All failures return nonzero. Mismatches include the
physical page address, logical data offset, expected and actual bytes.

The unchanged driver's CRC recovery can rewrite an invalid page during a failed
read, and driver initialization can attempt a whole-device reset after failing
to validate the final page. A backup-read failure never passes the test. After a
restoration failure, recover the page before relying on parameter preservation
across reboot; an invalid final-page CRC can trigger that startup recovery.

Host regressions exercise the actual test engine with protected writes, partial
writes, read failures, compare failures, restoration failures, deadline expiry,
repeated calls and concurrent requests; variable payload lengths and invalid
descriptors; exact success comparison summaries and their absence on failures;
manual/tagged CLI output including escaped summary newlines; and the actual board manifest/adapter
against NuttX's real MTD headers for both capacities and production/normal profiles.
Adapter cases cover zero/one/multiple parameter partitions, different bus/address
values, changed parameter paths,
additional/reordered partitions, alternative test metadata labels, real-offset
validation, duplicate test names and invalid layouts. The board-neutral
`PRODTEST_EEPROM` flag enables CLI dispatch on both supported boards. Configuration
fixtures verify shared-source selection and each board's layout include directory.
Additional fixtures execute each board's real CMake configuration to check that
the policy include directory is added only in production builds. Both normal
manifests are also compiled and run without the prodtest header directory,
verifying a single full-capacity parameter partition with no test-policy imports.
Host board fixtures compile each real board manifest with the shared MTD adapter,
including native capacities and production/normal profiles. They check the
Salukini bus/address, 255+1 reservation and full 256-page normal layout separately
from the EVK's 127+1/128-page layout. These are Linux compilations, not ARM builds.
These fixtures do not prove physical capacity, WP wiring, NuttX timing or board
behavior. Run the complete standalone CMake/CTest suite described below. Assembly
acceptance requires normal/prodtest builds, successful writable-page behavior,
parameter isolation and repeated hardware tests. Power-off retention, deliberately
blocked writes and parameter preservation across production-to-product firmware
updates are outside the agreed acceptance scope.

## Debug-console text reversal

```sh
prodtest reversetext ABC123
# Output: 321CBA
```

`reversetext` accepts exactly one payload of 1..128 ASCII letters/digits. It
prints only the reversed payload plus a newline, with no additional background
task, UART ownership change, console takeover or log suppression. Invalid input
returns nonzero without a reversed response. The implementation uses bounded
stack storage and writes directly through stdio to avoid PX4 raw-log truncation;
its output lock does not prevent unrelated firmware traces from being inserted.
It is included for both EVK and Salukini and operates on the calling shell.
It does not support tagged request metadata or `--diag`.

The separate host [`debug_uart_test.py`](../../../production_test/debug_uart_test.py)
invokes it through the physical debug UART. It sends a fixed, versioned set of
320 unique 64-character alphanumeric payloads in file order: 20,480 payload
characters in each direction. No random generation or runtime candidate skipping
occurs. The checked-in `debug_uart_payloads.txt` set is hash-validated and each
reversal is checked against the entire echoed command to reject an echo-only
match. Canonical LF hashing permits equivalent Windows CRLF checkouts.

JSONL logging is disabled by default; `--log <new-file.jsonl>` enables capture of
all received bytes for issue analysis without overwriting existing files. The
host incrementally filters recognized ESC-based ANSI controls. Matcher version 2 first consumes the complete
device command echo and its terminating LF, then starts a separate ordered
subsequence matcher for the reversed response amid arbitrary additional text.
Command-echo characters never count toward the response. Device shell echo must
remain enabled. A contiguous subsequent `saluki>` at the start of a line (optional
leading whitespace) is required before advancing; scattered diagnostic letters
cannot satisfy the prompt. Inserted ordinary text inside a prompt causes a
conservative failure rather than a false synchronization. Match positions are
reset for every block; there are no automatic retries. Initial queued output is consumed (and captured when logging is enabled) without waiting for the
console to become quiet. Timeouts and raw receive limits bound synchronization
and each command exchange. Malformed/overlong controls fail with evidence.

This is a debug-console functional test, not exact binary integrity testing.
Unrelated text within the response can still mask some missing/corrupted response
characters under subsequence matching. Counters for nonmatching filtered bytes
include normal command echo, prompts and traces; they are not UART error counts.
An echo-only stream cannot pass the reviewed payloads. Normal diagnostics and
the interactive shell remain enabled, and there is no test service to stop.
See [host instructions](../../../production_test/README.md#debug-uart-functional-test)
for invocation and capture details. Firmware-build and EVK validation of this
new command/script remain required.

## UART echo

```sh
prodtest uart list
prodtest uart start LPUART1
prodtest uart status
prodtest uart stop
```

The EVK production image exposes **LPUART1**, device `/dev/ttyS1`, through
MCU-Link's primary VCOM at J53. In the confirmed host session it was
`/dev/ttyACM0`; the secondary VCOM `/dev/ttyACM1` carried the LPUART12 debug
console (`/dev/ttyS0`). Host device numbers may change. The user verified
board-to-host transmission using `echo UART1_CHECK > /dev/ttyS1`; this is not
hardware validation of the new echo service. No external FTDI cable is needed.
LPUART3's SD-power/shared-pin conflict excludes it from the test port table.

Names identify hardware peripherals, not ttyS indices. `uart_ports.cpp` holds
the board-specific allowlist, separate from the shared echo/lifecycle code.
The final Salukini profile deliberately reports zero reviewed UART test ports
until its physical mappings and ownership have been checked. Add the other six
product ports to the appropriate board table only after reviewing their pins,
driver/device numbering, clocks, voltage levels and competing services. No
per-port echo implementation is required. Do not expose a debug console or
an occupied UART merely because its driver is enabled. The selected port must
remain exclusively available to prodtest; other applications must not open it.

`start` defaults to 115200 baud, 8N1 with hardware/software flow control off.
Supported rates are 9600, 19200, 38400, 57600, 115200, 230400, 460800 and
921600; use `prodtest uart start LPUART1 --baud 57600` to select another.
These are selectable settings, not claims of hardware qualification at each rate.
Readiness is acknowledged only after the worker opens/configures/flushes the
port. A separate task then echoes arbitrary binary bytes, including NUL, CR/LF,
XON/XOFF and 0xff, without line processing, prefixes or test-UART diagnostics.
The host performs data comparison and decides pass/fail.

Only one echo task is active. Starting another reviewed port stops and cleans
up the old port before opening the new one; its final RX/TX counts appear in
the startup response. Invalid port names, baud rates or arguments leave the
active session untouched. Repeating start with the same port/settings preserves
the session and counters; changing settings restarts it. Concurrent UART control
requests return BUSY. A new-port startup failure after a successful stop leaves
the old port stopped; there is no automatic rollback/restart.

`stop` takes no port argument and is idempotent. Success means the worker has
closed its UART after restoring saved termios settings and has reached task exit;
status then reports `UART echo: stopped` and `Active port: none`. The last port,
baud, RX/TX counts and error numbers remain available. RX counts bytes read;
TX counts bytes accepted by write(), not delivery over the wire. Stop discards
pending test data, so finish the host comparison before stopping. A restoration,
flush or close failure latches an error and blocks new starts until reboot.
I/O failures terminate echo and retain their errno; a clean stop can acknowledge
cleanup afterward. Negative command outcomes return nonzero.

The control wait budget is two seconds, capped by a shorter framed deadline.
The worker uses nonblocking I/O, 20 ms poll intervals and a one-second TX
no-progress timeout. Driver setup/restoration calls are not forcibly preempted;
a control timeout can leave the task starting/stopping, and callers must check
status or retry stop. The implementation never reports stopped merely because a
timeout elapsed and never force-deletes a task. These are bounded software waits,
not a hard real-time qualification.

The worker opens its own UART after closing inherited standard descriptors in
its independent NuttX task group. It retains no MAVLink shell pipe endpoint,
does not print from the background task, and persists across shell disconnects.
Stop, switching ports or reboot ends the session. UART state belongs to this
service; `prodtest uart status`, not the legacy sensor `prodtest status`, checks it.

All four UART actions support the existing tagged result protocol, for example:

```sh
prodtest uart start LPUART1 --request-id 002c --timeout-ms 3000
prodtest uart stop --request-id 002d --timeout-ms 3000
```

The request deadline covers the control action, not the echo session lifetime.
Result statuses include OK, BUSY, INVALID_COMMAND, OPERATION_FAILED and
EXEC_TIMEOUT. A lost startup acknowledgment does not prove that echo failed to
start: issue stop and inspect status before abandoning a session.

For host verification, see [production_test/README.md](../../../production_test/README.md#uart-echo-verification).

`prodtest ver` calls `board_get_px4_guid_formated()` directly in the current
`prodtest` task. It uses the same public board identity API as `ver px4guid`.
It does not launch a nested `ver` task or use stdout capture, FIFOs, `waitpid()`,
child cancellation, retained child status or a child-cleanup recovery latch.

The caller supplies exactly `PX4_GUID_FORMAT_SIZE` bytes (currently 37), including
space for the NUL terminator. The board API returns a character count, not a
zero-for-success code. `prodtest` accepts only the expected 36-character result
with correct string termination. It prints the GUID only for a valid result.
Manual and protocol handlers share one GUID-read/validation helper. Its buffer
parameter is an array reference, preserving the exact required size at compile
time. Each handler retains its own formatting, deadline and diagnostic behavior.
Identity comparison and production acceptance remain the caller's responsibility.

## Firmware result protocol (Stage 2)

```text
prodtest ver --request-id 002a --timeout-ms 10000
@PT_RESULT {"v":1,"id":"002a","status":"OK","command_exit_code":null,"output":"PX4GUID: <board-guid>\n"}
```

The same framing also supports UART (above) and PWM, for example:

```text
prodtest pwm off --request-id 002b --timeout-ms 10000
@PT_RESULT {"v":1,"id":"002b","status":"OK","command_exit_code":null,"output":"4 PWM outputs restored to pre-test configuration"}
```

A shared parser removes request metadata before dispatching operation arguments.
The two metadata options may appear in either order and must each appear
exactly once.
IDs are exactly four lowercase hexadecimal digits. Timeouts are decimal integers
from 1 through 4294967295 milliseconds, with no sign, spaces or suffix. Both
options are required on the protocol path; no default is silently supplied.
Bare `prodtest ver` retains the manual output described below.

Each handled protocol request emits one compact JSON object after the literal
`@PT_RESULT ` tag, followed by LF, with no padding or diagnostic suffix. All
payload controls, quotes, backslashes and non-ASCII bytes are JSON escaped
(`\u000a` and `\n` both represent the payload's final newline). The GUID payload
is the complete `ver px4guid` text. `command_exit_code` is always JSON `null`:
there is no child process. `OK` returns zero; every operational failure returns
one. Failure responses have `output:null` and a fixed, bounded `message`.

| Status | Meaning |
| --- | --- |
| `OK` | The requested operation completed within the checked budget. GUID output passed API validation; PWM output describes the applied setting. Hardware acceptance remains with the caller. |
| `INVALID_COMMAND` | Invalid/missing/duplicate metadata or invalid operation arguments. The requested hardware operation was not started. |
| `UNSUPPORTED_COMMAND` | Valid metadata on an operation without a framed handler in this build. `ver`, `pwm`, `uart`, and EVK `can`/`eeprom` are supported. |
| `BUSY` | Framed operation ownership, PWM resources or UART control is busy. No work was queued. |
| `OPERATION_FAILED` | A PWM backend or UART lifecycle/I/O operation failed; the message includes error details. |
| `GUID_READ_FAILED` | The board API returned an invalid count or termination. This is a direct-API failure, with no fabricated child exit code. |
| `EXEC_TIMEOUT` | The operation deadline expired. GUID/PWM calls report checked overruns; UART control can leave a worker starting/stopping, requiring status/stop as described above. |

Malformed requests preserve a valid unique request ID when available. An absent,
invalid or duplicated ID is represented by JSON `null`; receivers must treat it
as an uncorrelatable rejection, never a matching success. Unknown operations
without protocol options retain ordinary CLI usage behavior. `prodtest status`
continues to accept trailing arguments as before and never becomes a protocol
operation, even if its arguments look like protocol options.

A shared PX4 atomic ownership flag serializes framed operations and legacy manual
identity reads in this flat firmware image. PWM also has its own ownership guard
shared with its manual CLI. Ownership lasts through result
emission and is released on every ordinary return. Rejected requests do not
wait to execute. A separate shared output mutex serializes complete protocol
frames across tasks, including their stdio flushes. This bypasses PX4's short
raw-log formatting buffer. Transmission may block on stdout and is outside the
operation budget; it does not establish an upper bound for USB result delivery.
Unrelated shell/task logging is outside this mutex's control.

The monotonic absolute deadline starts after metadata/operation selection, before
ownership acquisition. It is checked before dispatch and after the operation
returns. For GUID, the final check follows retrieval, validation and payload
construction. For PWM, it follows the shared PWM request handler; expiry does
not undo the applied output, and the error message makes this explicit. Deadline expiry takes
precedence over an invalid board result. No timer is reset, cancellation task
launched or cleanup allowance added. The selected i.MX RT API uses fixed-count
register reads and bounded formatting loops; no wait or child lifecycle exists.
**These checks detect an overrun when the direct call returns; they cannot
preempt that call or enforce a hard deadline against scheduler delays.** Target
worst-case timing, the larger protocol path's stack use, and the actual USB
result/prompt boundary still need verification on the rebuilt image. A hung API
cannot produce a timeout envelope. No hard real-time qualification is claimed.

Protocol requests collect no heap/stack diagnostics by default. With
`CONFIG_PRODTEST_LEAK_DIAGNOSTICS=y`, opt in using:

```text
prodtest ver --request-id 002a --timeout-ms 10000 --diag
```

`--diag` may appear anywhere among the outer options, at most once. It requires
both request metadata options; bare manual `prodtest ver` retains its automatic
diagnostics. A build with monitoring disabled returns `INVALID_COMMAND` with
`Diagnostics are disabled in this firmware build.` before reading the GUID.
Duplicates are malformed requests, also rejected before dispatch.

The JSON result remains unchanged. Following it, an acquired framed request
prints a separate line beginning `@PT_DIAG id=002a`, followed by the same comma-
separated shell/heap/stack fields documented below. The diagnostic line carries
no operational verdict. Malformed metadata, unsupported operations and requests rejected by the shared
ownership guard collect no diagnostic data. An acquired request reports
diagnostics even on operation failure or deadline expiry; this includes PWM
argument/backend rejections returned by its handler. The shared output mutex covers each complete
protocol or diagnostic line and its flush; other request lines may appear
between a result and its diagnostic, so correlate by ID.

Heap entry is sampled after ownership acquisition, before the dispatch deadline
check. Exit is sampled after result serialization and its stdio flush, before
diagnostic reporting. The stack watermark is then read while ownership is still
held: it includes the result serialization path and earlier collector calls,
but excludes subsequent diagnostic printing/flush and task exit. Heap and stack
observations include monitoring overhead and concurrent system activity; they
are not a leak or hard-deadline verdict. Diagnostic reporting follows the
result, outside the operation budget, and can add response latency. A caller
wanting these observations must wait for the diagnostic line or command prompt,
not close the connection immediately upon receiving the JSON result.

Stage 3's Python JSON runner is not implemented.

## Manual output

With development diagnostics disabled:

```text
PX4GUID: <board-guid>
prodtest ver: OK
```

An unexpected API return length, short string or missing terminator prints
`prodtest ver: GUID_READ_FAILED` without a GUID payload. The CLI returns zero for
`OK` and one for a read/format failure or unsupported command.

The former manual `command_exit_code`, `errno` and `resources_released` summary
fields remain removed: this operation has no child exit status or capture resources.
The manual form has no configurable operation deadline. The direct i.MX RT
implementation performs fixed register reads and bounded formatting; this does
not establish a measured worst-case time for console/USB delivery.

`prodtest status` retains its existing published-sensor summary, formatting and
return behavior: zero if any topic instance can be copied, otherwise one. Its
previous handling of trailing arguments is preserved. Development diagnostics
add a separate stack-summary line after the sensor rows. Identity accepts the
manual form and the explicit protocol options above. There is no generic
`exec`, listener dispatch or new sensor operation. The Python JSON runner
remains a later stage.

## Build configuration and shell lifecycle

The production board configurations are
`boards/ssrc/imxrt1180-evk/nuttx-config/prodtest/defconfig` and
`boards/ssrc/salukini/nuttx-config/prodtest/defconfig`. Each matches its own
board's `nuttx-config/nsh/defconfig` except for:

```text
CONFIG_FDCLONE_STDIO=y
```

The existing board-label selection automatically chooses the corresponding
file for `ssrc_imxrt1180-evk_prodtest` or `ssrc_salukini_prodtest`. The stdio
inheritance setting is scoped to the production-test variants. Both board
directories are Git submodules; preserve each configuration in its own board
repository when committing the complete implementation. See the
[runner build instructions](../../../production_test/README.md#firmware-targets-and-board-ownership)
for board ownership and qualification requirements.

The descriptor flag restricts task inheritance to stdin/stdout/stderr. This
prevents the MAVLink shell from inheriting the host-side writer of its own input
pipe, allowing EOF and shell exit when the host connection closes. Unlike a
local close-on-exec patch, this is a board-wide inheritance policy. The enabled
launchers were reviewed: MAVLink deliberately maps shell descriptors onto fd 0/1,
work queues in this flat image use pthreads, and the dataman worker initializes
its storage in its own task. Future code that needs descriptors above 2 must
account for this policy instead of assuming they are inherited.

The experimental `CONFIG_SCHED_HAVE_PARENT=y`, `CONFIG_SCHED_CHILD_STATUS=y` and
explicit `CONFIG_DEV_FIFO_SIZE=1024` additions were removed. Ordinary
`CONFIG_SCHED_WAITPID=y` remains from the base configuration; FIFO support and
its defaults remain available for other system users. No global FIFO disabling
is introduced. The earlier retention-suppression helper/calls and shell
close-on-exec experiment were removed; the common launchers are back to their
pre-experiment implementation.

Linking explicitly depends on `arch_version`, which supplies the board identity
API. The old capture executor's 8192-byte stack override remains removed.
The production-test command requests `STACK_MAIN 3072` to accommodate the bounded file
test and tagged serialization. The observed
usable stack is smaller because task setup, arguments and alignment consume part
of that allocation; the exact post-change headroom needs target measurement.
This changes only the `prodtest` task allocation.

Result serialization escapes strings directly into one bounded 512-byte response
buffer, removing the former 277-byte escaped-payload temporary. It uses no shared
scratch buffer or heap allocation. Every append reserves the NUL terminator;
assembly failure returns nonzero before any partial result is written. Existing
result fields and escaping are preserved. The host fixtures check maximum GUID
escaping, exact buffer capacity and overflow refusal, plus the explicit stack
allocation with monitoring enabled and disabled.

Historical observations, including the round-51 spawn failure and the earlier
200-cycle log review, are preserved in
[child-retention-errors.md](../../../00-work-notes/child-retention-errors.md).
Those board runs used the previous implementation and do not qualify the
refactored image.

## Direct PWM group hardware evaluation

`CONFIG_MODULES_PRODTEST=y` includes every implemented test, including PWM.
The module build entry point accepts only `PX4_BOARD=ssrc_salukini` or
`ssrc_imxrt1180-evk`; other products fail configuration with an explicit error.
There are no per-test enable flags. Development diagnostics remain separately
optional through `CONFIG_PRODTEST_LEAK_DIAGNOSTICS`.

The Salukini and RT1180 EVK production-test variants disable `pwm_out`,
`actuator_test`, DShot, commander and the control allocator.
`prodtest` links the low-level timer/GPIO support directly. No PWM test runs at
boot, and no PWM parameter reads, writes or EEPROM access are needed. The
existing startup still imports parameters for other modules; this change does
not remove that separate dependency.

Rebuild using `px4build salukini_prodtest` from `build-functions.txt` (or
`px4build imxrt1180-evk_prodtest`), then flash/reset the intended board. In a board
shell or QGroundControl MAVLink Console:

```sh
prodtest pwm 1000
prodtest pwm 1500
prodtest pwm 2000
prodtest pwm 0
prodtest pwm off
```

Run each command separately and observe every output. One command applies the
same pulse width and frequency to all board-configured PWM outputs: PWM1–PWM4
on EVK and PWM1–PWM12 on Salukini. EVK PWM5–PWM12 are not enabled. On EVK, PWM1,
PWM2, PWM3 and PWM4 are available at J45 pins 15, 13, 11 and 9 respectively, with
ground at pin 12 or 14. Hardware routing comes from `GPIO_FMU_PWMn`,
`GPIO_FMU_PWMn_GPIO` and the selected board's `timer_io_channels`/`io_timers`
tables; the application does not hardcode a pad, GPIO port, pin number or timer
instance. Success reports the number of controlled outputs.

| Argument | Behavior |
| --- | --- |
| Integer `1..2000` | Repeating high pulses of the requested width in microseconds |
| `0` | Disconnect PWM from all test pins and actively drive them low |
| `off` | Restore every saved pre-test pin and stopped timer configuration |

The command returns immediately. Its setting remains across shell task exits
and disconnects until another successful PWM command or reset. There is no
expiry or interactive wait. Invalid arguments (including extra arguments,
negative/fractional values and values above 2000) return nonzero without changing
the output. Concurrent PWM commands return `BUSY` instead of queuing. Hardware
failures return nonzero; an error after PWM programming begins attempts to leave
all owned pins low. Success reports configuration, not an electrical pass result.
The same PWM operation supports the tagged JSON interface through
`production_test/uut_command.py`. Python simply appends the common request
metadata; firmware uses one shared metadata parser and serializer. Manual
and framed PWM commands share validation, state, ownership and the hardware
adapter, without subprocess execution or console-output capture. The first
capture's debug lines stay outside the result frame. Existing identity result
fields and manual command output remain unchanged.

The request timeout is not a PWM duration. If execution returns after its
deadline, firmware reports `EXEC_TIMEOUT` but does not roll back an applied
setting. Readback/ownership failures report `OPERATION_FAILED`/`BUSY`; invalid
arguments report `INVALID_COMMAND`. The host never automatically resends.

The repetition frequency is generated at build time from
`src/drivers/pwm_out/module.yaml` (`pwm_timer_param.default`), currently 400 Hz.
At 400 Hz the period is approximately 2500 microseconds, so a 2000 microsecond
pulse leaves approximately 500 microseconds low. The underlying conversion uses
the board's configured counter frequency, with timer-tick quantization. Saved
`PWM_MAIN_*` parameters do not affect the test. YAML changes regenerate the
header; absent/ambiguous PWM defaults, non-PWM modes and nonpositive or noninteger
rates fail generation. The adapter checks counter capacity and requires low time
at the shared `PwmMaxPulseUs` limit at compile time. No YAML file is installed or
parsed on the board.

Before the first valid PWM command (including `0` or `off`) changes the pin, the
adapter captures its mux, pad, daisy selection, GPIO direction/output latch and
the timer configuration it will modify. It prints the saved configuration once
and keeps the structured data in static RAM shared by command tasks in this
flat image. Subsequent commands never replace the original snapshot, even after
`off`. Reboot discards it. `off` restores the configuration, including the GPIO
input/pull state when that was the original state; it need not actively hold the
pin at zero volts. No electrical level is inferred merely from a saved register.
Timer event history, counter phase and status flags are not restored. The PWM
peripheral clock remains enabled and the timer/channel stay reserved for this
test until reboot; shared clock routing established by board startup is unchanged.

The RT1189 adapter validates and reserves the entire configured group before
changing pins. It rejects externally allocated channels and already running or
enabled submodules. Partial allocation failures release resources acquired by
that attempt. A/B outputs share a submodule: its configuration is captured,
initialized and restored once, while both compare registers and output enables
are handled separately. PWM5/6 and PWM11/12 follow the board's B/A mapping.
Pins stay in GPIO-low mode while the period/compare registers are prepared.
All compares are written before updates are committed. Positive-to-positive
changes use buffered compare updates at each submodule's next full-cycle reload;
initial values load immediately before counters start. Edges and reload times
are not guaranteed to align across submodules or peripherals. A failure during
programming attempts to stop the whole group and drive every test pin low.
Unused submodules and unrelated GPIO bits are preserved. The shared
`io_timer_set_enable(false, ...)` path and its ignored-state issue are not used
or changed. Resource reservations remain until reboot.

Board qualification must cover repeated `0 -> 1000 -> 1500 -> 2000 -> 0 -> off`
sequences, first-command `0`/`off`, short pulse widths (especially 1 microsecond),
restart transitions, no unintended long pulses, held output after shell
disconnection, pre-test input/pull restoration, neighboring outputs and operation
when EEPROM parameter import fails. The host fixtures validate register intent
and command behavior, not physical pulse timing, GPIO voltage or NuttX timing.

## Optional development leak and stack monitoring

`CONFIG_PRODTEST_LEAK_DIAGNOSTICS` remains enabled by default on NuttX. Set this in
the selected board's `prodtest.px4board` (EVK or Salukini) and rebuild to remove
its source and output:

```text
CONFIG_PRODTEST_LEAK_DIAGNOSTICS=n
```

With monitoring enabled, output is of the following form (figures illustrative):

```text
PX4GUID: <board-guid>
prodtest ver: OK, shell_tasks=1, heap_free_bytes=123456, heap_largest_free_bytes=98765, heap_used_start_bytes=60000, heap_used_end_bytes=60000, heap_used_delta_bytes=0, heap_peak_used_bytes=65000, stack_size_bytes=2048, stack_used_bytes=768, stack_free_bytes=1280
```

The diagnostic suffix is also printed on `GUID_READ_FAILED`.

| Field | Meaning |
| --- | --- |
| `shell_tasks` | Live user tasks named exactly `mavlink_shell`, excluding pthreads and kernel threads |
| `heap_free_bytes` | User-heap free bytes at the exit snapshot (`mallinfo().fordblks`) |
| `heap_largest_free_bytes` | Largest free block at the exit snapshot (`mxordblk`) |
| `heap_used_start_bytes` | Allocator-reported used bytes at entry (`uordblks`) |
| `heap_used_end_bytes` | Allocator-reported used bytes at exit (`uordblks`) |
| `heap_used_delta_bytes` | Signed exit-minus-entry used bytes; positive, zero or negative |
| `heap_peak_used_bytes` | Allocator high-water mark since boot, read at exit (`usmblks`) |
| `stack_size_bytes` | Current `prodtest` task's adjusted allocated stack size (`adj_stack_size`) |
| `stack_used_bytes` | Estimated maximum stack usage so far, from NuttX stack coloration (`up_check_tcbstack()`) |
| `stack_free_bytes` | Allocated size minus high-water usage, saturated at zero |

Stack measurements use the same `CONFIG_PRODTEST_LEAK_DIAGNOSTICS` flag. They
require `CONFIG_STACK_COLORATION=y`, already enabled in both production-test
configurations. Without coloration, or if the current task's TCB cannot be found,
the output is `stack_monitoring=unavailable` instead of numeric stack fields.
No additional task is created. The measurement is made in the live command task,
so it remains available even though the task disappears when the command ends.

For `prodtest status`, the same stack fields are printed on a separate line:

```text
prodtest status: stack_size_bytes=2048, stack_used_bytes=768, stack_free_bytes=1280
```

Run both commands with diagnostics enabled, including `status` with real sensor
publishers. Record the smallest remaining headroom across repeated runs. The
watermark is an estimate for that invocation so far, not instantaneous free
stack or a worst-case guarantee. It includes earlier diagnostic calls but
excludes subsequent diagnostic printing and task exit. Interrupt stacks are
not measured. Diagnostic overhead can increase usage compared with the disabled
build. These observations do not impose a new pass/fail threshold or change the
command's return code. To remove all monitoring, set the existing flag to `n`.

There are exactly two heap snapshots for each accepted manual `prodtest ver`, including
read/format failures. Entry is immediately before GUID retrieval; exit is after
GUID retrieval/validation and any GUID payload output, before the result summary,
shell enumeration and diagnostic printing. The free/largest-block fields come
from that same exit snapshot. The diagnostic collector itself adds no explicit
heap allocation, persistent sample history, background task or polling loop.
When the option is disabled, both snapshots and all diagnostic output are
compiled out. `prodtest status` and unsupported commands collect no heap snapshots;
only `status` additionally reports stack usage when diagnostics are enabled.

The current shell is still alive during sampling, so one task is normal for one
active MAVLink connection; the next invocation can reveal an old surviving
shell. Other tasks may allocate/free concurrently. A positive delta is not proof
that this command leaked, and a zero delta cannot rule out all leaks. Initial
stdio allocation and normal concurrent work can affect the observations. They do
not change the command return code or establish a production PASS/FAIL verdict.

The peak includes startup and all activity using this heap, and is not reset for
each invocation. A larger temporary allocation can raise it even if freed before
the exit snapshot; an earlier larger peak can hide smaller peaks during later
commands. Entry/exit measurements exclude creation/destruction of the command's
own task and the surrounding shell connection. These heap statistics also do
not measure call-stack depth/high-water usage; the separate stack fields do.
Use repeated, otherwise identical
runs from a reset board when comparing builds or configurations.

The scheduler callback only counts tasks. Heap sampling and all printing occur
outside that callback's critical section; the sampler uses the existing NuttX
`mallinfo()` implementation and adds its traversal overhead to development runs.

Diagnostic output uses several short `PX4_INFO_RAW` writes followed by the
existing final newline. This preserves one physical result line while avoiding
the per-write `px4_log_raw()` formatting-buffer limit (`log_message_s::text`).
The 100-cycle log `production_test/prodtest-20261127-105659.log` exposed the
previous oversized-write bug: each row ended partway through
`heap_used_end_bytes=221`, omitting delta and peak. That was truncated text,
not a valid end measurement of 221 bytes. All visible shell/free/largest-block
and entry-used measurements were constant, but end/delta/peak could not be
assessed from that log. Rebuild and capture a fresh log to verify those fields.

## Production USB and Ethernet heartbeat

The EVK and Salukini production-test overlays select
`CONFIG_MAVLINK_SHELL_HEARTBEAT_RATE=10` (renamed from the USB-only option).
Each USB CDC-ACM and UDP MAVLink instance starts with a 10 Hz heartbeat,
including when USB is attached after boot or reattached
after a disconnect. The setting is applied during MAVLink initialization; the
existing `cdcacm_autostart` lifecycle is unchanged. This includes Ethernet and
simulator UDP instances. Other builds default to 1 Hz for USB and UDP unless
they override the option. Non-USB serial links retain their 1 Hz default.
The upstream Python shell client is unchanged. No separate configuration task,
readiness polling or post-start stream command is needed.

After rebuilding with `px4build imxrt1180-evk_prodtest` for the EVK, or
`px4build salukini_prodtest` for Salukini, and flashing the matching image, run
`mavlink status streams` on the debug UART. Confirm `HEARTBEAT 10.00 (10.000)`
for both USB and Ethernet instances. Repeat after reboot, with cables attached at
boot, attached after boot, and disconnected/reconnected. Verify the rate again
after a MAVLink instance restart. No manual
`mavlink stream` command should be needed. Also verify the JSON identity call
succeeds after reconnect. Runtime stream commands can override the rate until
the instance restarts.

## Host regression checks

From the repository root:

```sh
cmake -S src/modules/prodtest/test -B /tmp/prodtest-stage1-build
cmake --build /tmp/prodtest-stage1-build -j 4
ctest --test-dir /tmp/prodtest-stage1-build --output-on-failure
```

The suite contains 89 checks. Four RTC checks exercise the actual parser and
manual/tagged dispatch with diagnostics enabled/disabled, uint32 boundaries,
invalid input without hardware access, busy ownership, and hardware failures.
The actual BBNSM adapter runs against controlled MMIO/clock fixtures for split-read
rollover, unstable reads, set sequencing, unrelated-bit preservation, stopped
reads, stop/start failures, readback mismatch and restart after timeout. These
checks do not validate physical register access, clock accuracy or retention.
Configuration checks preserve `system_time` and disabled NuttX RTC synchronization.
Four SD checks cover the diagnostic, USDHC adapter
and manual/tagged dispatch as described above. Three reversetext checks exercise actual command
dispatch with diagnostics disabled/enabled, exact output, maximum sizing, invalid
arguments, 100 repeated calls and rejection of unsupported tagged requests. A
debug-UART Python check covers corpus identity/order and Windows line endings,
echo-only rejection, missing/corrupted reply prefixes after intact command echo
for all 320 payloads, echo/newline phase boundaries, disabled device echo, strict
line-prompt recognition, diagnostics inserted at every payload boundary, incremental
ANSI handling, block isolation, timeouts, receive limits, partial transfers,
capture evidence, verdicts and real PySerial/PTY I/O when installed. Eleven UART checks cover manual/framed dispatch with
diagnostics enabled/disabled, the actual echo engine over Linux PTYs, two-port
switching, raw binary/fragmented I/O, same-port idempotence, invalid requests
preserving a session, baud restart, startup/TX timeouts, concurrent control,
cleanup-before-exit ordering, termios restoration, 50 repeated start/echo/stop
cycles without descriptor growth, and injected spawn/open/setup/write/flush/restore/
close failures. Adapter checks exercise actual NuttX spawn arguments and stdio
release with controlled OS calls; mapping checks distinguish EVK from final
Salukini. Python cases test comparison, partial I/O, corruption/extra data/timeouts,
command failures and managed cleanup after a lost start acknowledgment. No board
is contacted by these checks. Three PWM protocol checks cover metadata stripping,
correlated success/failure results, invalid input without hardware access, busy
ownership, deadlines without automatic output rollback, diagnostics gating and
shared manual/framed state. A MAVLink HIL stream check compiles the actual
`HIL_ACTUATOR_CONTROLS` implementation without mixer headers and verifies motor
function-range flags and forwarded output data. The stream uses the constants
from `actuator_motors`, so a minimal build does not require the mixer library's
generated function enum or its flight parameter definitions. This does not
enable any actuator-control module. PWM checks cover real command dispatch,
strict argument bounds and no hardware access on invalid input, repeated calls,
concurrent-command rejection, backend errors, capture-once restoration (including
first-command zero/off), GPIO-low sequencing, counter conversion and buffered compare writes,
four- and twelve-output groups, A/B compare mapping, unused register preservation,
partial-allocation rollback and injected clock/compare/mux failures,
build-time YAML extraction, unconditional PWM source inclusion and driver-conflict
checks. Configuration fixtures accept both supported products and reject an
unsupported SSRC product and a different vendor with the same model name;
negative checks verify the intended error message. The
actual RT1189 adapter compiles against the real NuttX register/pinset headers;
its host builds also use `-nostdinc++` to catch dependencies on unavailable C++
standard-library headers. Only MMIO, clock, IRQ and allocation entry points are
fixtures. The board
configuration checks also require exclusive PWM ownership. These tests are
separate from the twelve existing identity/status/shell checks. Three additional `protocol_diag_*`
checks verify opt-in collection, duplicate/missing-option rejection, disabled-
build rejection without GUID access, signed heap changes, stack fields with and
without coloration, GUID failure/timeout reporting, no sampling on busy requests,
and result-before-diagnostic sampling order. All diagnostic writes are checked
against the target raw-log formatting limit. Three protocol checks exercise the real CLI
with diagnostics disabled, enabled, and enabled without stack coloration. They
cover 100 repeated framed results, exact fields and null child status, option
ordering, ID validation, duplicate/missing/unknown options, uint32 timeout limits,
unsupported operations, JSON escaping, direct API failures, deadline boundaries,
pre-dispatch expiry, reentrant overlap rejection, shared manual/protocol ownership
and ownership release after failures. Protocol output uses actual stdio, including
frames longer than the raw-log buffer; diagnostics never contaminate it.
The CLI tests compile against the real `px4_platform_common/atomic.h` rather
than the host C++ atomic library: this NuttX C++ library does not provide
`std::atomic_flag`. The original six checks remain. The suite compiles the actual CLI against controlled
board/topic fixtures, testing exact API buffer sizing, 100 repeated direct GUID
reads, malformed API results, published/unpublished sensor text and diagnostics
on/off. Task fixtures verify that pthreads and kernel threads are excluded from
the shell count. Monitoring tests verify exactly two correctly ordered heap snapshots,
exit-snapshot values, positive/zero/negative signed deltas, a persistent allocator
peak, and failure-path reporting without changing return codes. They also
verify stack size/high-water/headroom on successful and failed GUID reads and
published/unpublished status paths, zero-headroom saturation, missing TCBs and
builds with stack coloration disabled. They also
check each formatted write against the real `LogMessage.msg` text-buffer size,
so host printf behavior cannot hide target raw-log truncation. The shell regression compiles the real launcher and models the board's
stdio-only descriptor-cloning policy using Linux spawn file actions; it checks
100 shell EOF exits and stable parent descriptor counts, plus spawn failure.
Configuration checks execute the real PX4 module-discovery loop and module
CMakeLists with monitoring enabled/disabled and require the `arch_version`
dependency. Suite configuration also requires stdio-only cloning and no enabled
child-retention additions in the production defconfig.

These host checks do not emulate NuttX scheduling, directly read chip registers,
perform an ARM link or exercise USB. The removed subprocess executor and its
fault-injection suite are obsolete. Preserve their historical findings in the
work notes rather than retaining unused production code.

## Board verification and repeat-test script

Build using `px4build imxrt1180-evk_prodtest` for the EVK or
`px4build salukini_prodtest` for Salukini from the host shell where the function
from `build-functions.txt` is defined. Flash/reset the matching board and confirm the new
generated configuration enables `CONFIG_FDCLONE_STDIO` without parent/child
retention. Compare the GUID with `ver px4guid`, check `prodtest status`, and
repeat connections while watching shell/memory figures. Stack and timing
measurements on the new image remain target checks.

The Codex execution container currently lacks Docker access, the ARM compiler and
`kconfiglib`. Installing the build dependencies there is recommended for local
cross-build verification; the user's established host Docker builder supplies
its own environment. Saved artifacts from earlier builds are not evidence that
the changed sources were built.

The earlier repeat-test script's expected summary must change because the
child-process fields are gone. From the repository root, on the Ubuntu host
(close any other manual MAVLink shell first; use the correct serial port):

```bash
cd production_test
set -o pipefail
uv run python -u - /dev/ttyACM2 2>&1 <<'PY' | tee "prodtest-$(date +%Y%m%d-%H%M%S).log"
import sys
from run_command import run_command

rounds = 100
expected = "prodtest ver: OK"
for number in range(1, rounds + 1):
    print(f"\n--- Run {number}/{rounds} ---", flush=True)
    output = run_command("prodtest ver", port=sys.argv[1],
                         timeout=12, connect_timeout=1)
    print(output, flush=True)
    if not any(line == expected or line.startswith(expected + ", ")
               for line in output.splitlines()):
        raise SystemExit(f"FAILED on run {number}; stopping.")
print(f"\nAll {rounds} runs completed successfully.")
PY
```

The legacy runner still uses echo markers to establish shell completion. The
script additionally checks the firmware success line; it makes no acceptance
decision about the returned GUID. Each call opens and closes one connection.
No automatic retry is added. Stop for user verification before proceeding to
the next implementation stage.
## EVK CAN echo development

This implementation is **EVK only**, for CAN1 and CAN3. CAN2, final Salukini
CAN ports, CAN FD and transceiver S-pin control are outside this first version.
The EVK's factory S-pin pulldowns select normal operation. The fixed configuration is
Classical CAN at **1,000,000 bit/s**, standard 11-bit IDs, 80% sample point.
No automatic bitrate detection is used.

```
prodtest can start
prodtest can stop
```

Start prepares both ports together and reports `READY` only after successful
initialization of both. It returns to the shell while an independent worker
continues until stop/reboot or an I/O failure; shell disconnect does not stop it.
Repeated start preserves the worker and counters. Runtime bitrate changes are
unavailable. Extra arguments are rejected without changing a running session.
After stop, a new start opens fresh sockets and reuses the already activated controllers without resetting
the NuttX driver.

Request ID **0x600** on either port produces a response with the same length and
payload on **0x601 for CAN1**, **0x603 for CAN3**. Only standard Classical CAN
data frames of length 0..8 are accepted. Wrong IDs, RTR and extended frames do
not generate a response. Each port has one pending response; the host should
keep at most one outstanding request per port. No unsolicited messages are sent.
Controller-reported errors or receive overruns stop the service with an error.

Stop cooperatively exits the worker and closes both echo sockets. **Activated
CAN controllers stay up at the fixed bitrate until reboot and may ACK incoming
frames even with echo stopped.** Responses already queued in the driver may
finish transmitting after stop; stop does not flush or reset the hardware.
It prints per-port frame counts plus I/O and cleanup errno. TX counts
mean socket acceptance, not proof of physical delivery. Cleanup failure blocks
restart until reboot. A failed hardware activation also requires reboot; bus
errors/overruns retained by the original driver may require reboot to clear.
Stop reports a retained I/O failure as nonzero even after
successful cleanup. Controls have a three-second software wait budget (or an
earlier tagged deadline); timeouts may leave cleanup pending, so retry stop.
The worker retains no inherited shell descriptors. Driver calls are not
preempted; this is not a hard real-time timing guarantee.

Both commands support the tagged result protocol, for example:

```
prodtest can start --request-id 002a --timeout-ms 3000
```

Board registration order maps CAN1 to `can0`, CAN3 to `can1`. Only the EVK
production-test NuttX configuration enables them. CAN clock roots are 80 MHz
(PLL3 / 6). **NuttX is unchanged.** Board-local `can.c` selects the protocol
clock, enables the LPCG gates, and prepares both complete ECC RAM regions before
original-driver registration. Soft reset preserves the selected CTRL1 clock and
mailbox RAM (IMXRT1180RM 59.3.12/59.3.15). The board header supplies the missing
clock helper macros. A board-only linker wrapper for `imxrt_config_gpio` restores
the four CAN pinsets that the original driver stores in 32-bit fields; other
GPIO calls pass through unchanged. No mailbox, IRQ or frame-transfer driver is
copied or replaced. The wrapper is linked only when FlexCAN is configured.

The application verifies the board-configured bitrate/sample point rather than
setting them. First start activates each interface once and checks that hardware
left freeze/disable; later starts reuse it. Interfaces already up before our
first activation are rejected. Use a dedicated test image: other applications
must not change CAN interface state or configuration while this service is used.

The EVK ICM20649 DRDY assignment on AON18 is removed from the board GPIO init
list; that SPI device has no DRDY pin (polling). Keep factory R1344 fitted for
CAN3_TX and do not connect an external sensor interrupt to J47 pin 3. Other
external sensor wiring requirements are independent of this CAN test.

Regression coverage includes real service startup/cleanup/failure behavior,
payload echo and flag rejection, repeated starts and invalid arguments, independent port
response IDs, TX stall handling, manual/tagged dispatch, EVK-only source
selection, and the actual NuttX adapter with injected OS/driver calls. Adapter
regressions reject any interface-down request or repeated activation and cover
partial socket acquisition, foreign ownership, mismatched timing, hardware
activation/check failures and both-socket cleanup. The actual board preparation
is compiled against real RT118x register/pin headers with MMIO fixtures covering
complete RAM initialization, 64-bit pin restoration/pass-through, clock/reset/
freeze failures, registration ordering and readiness checks. These fixtures do
not execute the original driver or establish hardware timing. The
Python tests check paired responses, corruption, stale/duplicate/missing frames,
wrong wiring/flags, vendor discovery/selection, API arguments and cleanup.
The native shared-library fixture also exercises the actual ctypes/process CLI
path, decoding the observed ACK event and confirming both-port disable before
process exit. It makes native CloseDevice terminate abnormally to ensure that
unsafe SDK cleanup cannot be used; native crashes, configuration/cleanup errors
and Ctrl-C during a native call cannot yield PASS. The library is built in the
external CMake test directory and never accesses USB.
Run the complete suite using the existing CMake/CTest instructions above.
Passing these Linux fixtures does not qualify target timing or CAN hardware.
