# Production-test firmware

`prodtest` provides board identity, sensor status and hardware tests for the
RT1180 EVK and Salukini production images. Use USB for production automation.
Host setup, station configuration and Python tools are documented in
[production_test/README.md](../../../production_test/README.md).

## Build and board configuration

From the host shell with `build-functions.txt` loaded:

```sh
px4build imxrt1180-evk_prodtest
px4build salukini_prodtest
```

Build and flash the image for the attached board. `CONFIG_MODULES_PRODTEST=y`
includes the implemented tests; the module supports only `ssrc_imxrt1180-evk`
and `ssrc_salukini`. Board directories are Git submodules and their configuration
changes belong in their own repositories. Final-product hardware support must
be reviewed separately from EVK support.

Production profiles disable `pwm_out`, `actuator_test`, DShot, commander and the
control allocator so prodtest can own PWM hardware directly. The command task
requests a 3072-byte stack and links `arch_version` for the board identity API.
Actual stack headroom requires target measurement.

`CONFIG_FDCLONE_STDIO=y` limits task descriptor inheritance to stdin/stdout/stderr.
It lets a disconnected MAVLink shell receive EOF rather than retain the writer
of its own input pipe. Tasks needing descriptors above 2 must open or transfer
those resources explicitly. Workers must not retain shell pipe endpoints.

The two production Make targets invoke `Tools/prodtest/build_phy.py`. It checks
`Tools/prodtest/patches/netc-prodtest.json`, copies current tracked/unignored sources and
initialized submodules into `build/phy-<target>-*/sources`, then applies the
pinned NuttX patch there. The shared NuttX checkout and default builds are
unchanged. Primary artifacts, the version header and `prodtest-phy-build.json`
are copied to `build/<target>` for packaging. Builds consume additional disk
space; keep source files unchanged while the snapshot is prepared. Direct CMake
builds without preparation fail the PHY adapter's patch/configuration guard.

## Firmware result protocol

```text
prodtest ver --request-id 002a --timeout-ms 10000
@PT_RESULT {"v":1,"id":"002a","status":"OK","command_exit_code":null,"output":"PX4GUID: <board-guid>\n"}
```

Tagged handlers are `ver`, `pwm`, `uart`, `can` on EVK, `eeprom`, `sdcard`, `rtc`
and `phy`. `status` and `reversetext` are manual operations.

- Supply `--request-id` and `--timeout-ms` exactly once each, in either order.
  IDs are four lowercase hexadecimal digits. Timeouts are unsigned decimal
  integers from 1 through 4294967295 milliseconds.
- Each handled request emits one compact, escaped JSON object after
  `@PT_RESULT `, followed by LF. `command_exit_code` is always `null` because
  operations run directly in the command task.
- `OK` returns zero. Failures return nonzero with `output:null` and a bounded
  `message`. Invalid or duplicated IDs produce `id:null`, an uncorrelatable
  rejection. Operation sections describe additional failure statuses.
- `INVALID_COMMAND` rejects arguments/metadata; `UNSUPPORTED_COMMAND` identifies
  an unavailable framed handler; `BUSY` rejects overlapping ownership without
  queuing; `EXEC_TIMEOUT` identifies deadline exhaustion.

The monotonic deadline begins after argument selection and before ownership
acquisition. Operation-specific cleanup rules are documented below. Driver
calls and scheduling cannot be forcibly bounded by these cooperative checks.
A lost response does not prove that the operation was not executed; do not
resend automatically.

Ownership lasts through result emission. Complete result lines and their flushes
are serialized with an output mutex; unrelated firmware logging can interleave.
Serialization uses a bounded 512-byte buffer, and failure messages allow at most
160 UTF-8 bytes. Output transmission can block outside the operation budget,
so the deadline is not a guarantee of USB delivery time. The host runner uses
the station's shared response margin without PHY-specific overrides.

## Identity and sensor status

```sh
prodtest ver
prodtest status
```

`ver` calls `board_get_px4_guid_formated()` directly, using exactly
`PX4_GUID_FORMAT_SIZE` bytes. A valid result is the expected 36-character GUID
plus terminator; the API returns a character count. Success prints the GUID and
`prodtest ver: OK`; an invalid count/termination reports `GUID_READ_FAILED`
without printing a GUID. Manual identity reads have no configurable deadline.
Framed reads check the deadline after retrieval, validation and formatting;
expiry takes precedence over an invalid result. Compare identity at the station.

`status` prints the published-sensor summary and returns zero if any topic
instance can be copied, otherwise nonzero. It accepts trailing arguments and
never dispatches the result protocol. Optional diagnostics add a stack summary.

## PWM group test

```sh
prodtest pwm 1000
prodtest pwm 1500
prodtest pwm 2000
prodtest pwm 0
prodtest pwm off
```

One command controls all configured outputs: EVK PWM1–PWM4 or Salukini
PWM1–PWM12. EVK PWM1/2/3/4 are J45 pins 15/13/11/9, with ground at pin 12 or 14.
Routing comes from the board's `GPIO_FMU_PWMn`, GPIO alternatives and timer tables.

| Argument | Behavior |
| --- | --- |
| Integer `1..2000` | Repeating high pulses of that width in microseconds |
| `0` | Disconnect PWM and actively drive the test pins low |
| `off` | Restore the saved pre-test pin and stopped timer configuration |

Frequency comes from `pwm_timer_param.default` in
`src/drivers/pwm_out/module.yaml`, currently 400 Hz. Counter-tick quantization
applies. Saved PWM parameters do not affect the test. Invalid/ambiguous defaults,
non-PWM modes, unsupported rates or insufficient low time fail the build.

Settings persist across command exit and shell disconnect until another PWM
command or reset. Invalid arguments leave outputs unchanged; overlapping commands
return `BUSY`. A timeout reports an overrun without undoing an applied setting.
A programming failure attempts to stop the group and drive owned pins low.
Success reports configuration, not an electrical pass result.

Before the first valid command, including `0`/`off`, the adapter reserves the
whole group and saves mux, pad, daisy, GPIO latch/direction and affected timer
configuration. It rejects externally allocated channels and running/enabled
submodules. The snapshot is retained until reboot, including after `off`.
`off` can restore an input/pull configuration rather than a driven-low pin;
timer phase, event history and status flags are not restored. Peripheral clocks
and resource reservations remain until reboot.

A/B channels sharing a submodule are configured/restored together. All compares
are prepared before commit; positive-to-positive changes load at full-cycle
reload. Initial setup holds pins low. Edges need not align across submodules.
Unused submodules and unrelated GPIO bits are preserved.

Observe all outputs through repeated low/pulse/off transitions, first-command
`0`/`off`, minimum pulse width, disconnect persistence and pre-test restoration.
Host register checks do not qualify physical pulse timing or voltage.

## UART echo

```sh
prodtest uart list
prodtest uart start LPUART1 --baud 115200
prodtest uart status
prodtest uart stop
```

The EVK allowlist exposes LPUART1 (`/dev/ttyS1`) through MCU-Link primary VCOM at
J53. The secondary VCOM carries the LPUART12 debug console (`/dev/ttyS0`). Host
ACM numbering varies. LPUART3 is excluded because of shared-pin/SD-power ownership.
Salukini deliberately exposes no UART test ports until its mappings are reviewed.
`uart_ports.cpp` supplies the board table; hardware peripheral names are not tty
indices. Each allowed UART must remain exclusive to this service.

Defaults are 115200 baud, 8N1, without hardware/software flow control. Selectable
rates are 9600, 19200, 38400, 57600, 115200, 230400, 460800 and 921600; availability
does not imply qualification at each rate. Readiness follows open/configure/flush.
The worker echoes arbitrary binary bytes without line processing or diagnostic
text on the test UART. The host compares data and decides pass/fail.

Only one session runs. The same port/settings preserve its counters; changed
settings or another reviewed port stop and clean up the old session first.
Invalid input leaves the active session untouched. Failed replacement startup
does not restart the old session. Concurrent controls return `BUSY`.

`stop` is idempotent and succeeds only after restoring termios, flushing, closing
and worker exit. Status retains the last port, baud, byte counts and errors.
TX counts mean write acceptance, not physical delivery. Stop discards pending
data, so finish the host comparison first. Restoration/flush/close failure blocks
new starts until reboot. I/O failure terminates echo and retains its errno.

Control waits are limited to two seconds or an earlier tagged deadline. The
worker uses nonblocking I/O, 20 ms polls and a one-second TX no-progress timeout.
Driver calls are not preempted: a control timeout can leave startup/cleanup
pending. Inspect status or retry stop, including after a lost startup response.
The request deadline covers the control action, not session lifetime.

The worker opens its UART in its own task group after closing inherited standard
descriptors. It survives shell disconnect and ends on stop, replacement or reboot.
Host verification: [UART echo verification](../../../production_test/README.md#uart-echo-verification).

## EVK CAN echo

```sh
prodtest can start
prodtest can stop
```

EVK CAN1/CAN3 use Classical CAN at 1,000,000 bit/s, standard 11-bit IDs and an
80% sample point. CAN2, CAN FD, Salukini ports and transceiver S-pin control are
outside this implementation. Factory S-pin pulldowns select normal operation.

| Port | Interface | Request ID | Response ID |
| --- | --- | --- | --- |
| CAN1 | `can0` | `0x600` | `0x601` |
| CAN3 | `can1` | `0x600` | `0x603` |

Start reports `READY` after initializing both ports. The worker survives shell
disconnect; repeated start preserves counters. Each request echoes the same
0..8-byte payload. Other IDs, RTR and extended frames receive no response. Keep
at most one outstanding request per port. Errors/overruns stop the service.

Stop closes both echo sockets, but activated controllers remain up at the fixed
bitrate until reboot and may ACK frames. Queued responses can finish after stop.
TX counts mean socket acceptance. Retained I/O failure makes stop nonzero even
when cleanup succeeds. Cleanup or activation failure blocks restart until reboot;
retained driver bus errors may also require reboot. Controls wait up to three
seconds or an earlier tagged deadline; timeout can leave cleanup pending.

Use a dedicated image: no other application may change these interfaces.
The board adapter selects 80 MHz CAN clocks, initializes ECC RAM and registers
the original NuttX driver. A board-only GPIO wrapper preserves its 64-bit CAN
pinsets; no mailbox/IRQ/frame-transfer driver is replaced. Activation occurs
once; already-up foreign interfaces are rejected. The worker retains no shell
pipe descriptors.

Keep factory R1344 fitted for CAN3_TX. AON18/J47 pin 3 must not also carry an
external sensor interrupt during this test. Host setup and verification:
[EVK CAN echo development](../../../production_test/README.md#evk-can-echo-development-icp-das-i-7565m-fd).

## EEPROM writability

```sh
prodtest eeprom
prodtest eeprom --request-id 002d --timeout-ms 1000
```

The test backs up the reserved partition's data, writes its inverse, compares
every byte, then restores and verifies the original. Success requires both
comparisons within budget; an acknowledged write alone cannot pass. It checks
writability, not power-off retention, full-array coverage or WP wiring/control.

| Board / device | Production parameters | Reserved test page | Normal parameters |
| --- | --- | --- | --- |
| EVK / 32 kbit 24LC32A | 127 pages, 3810 data bytes | Physical `0x0FE0` | 128 pages, 3840 bytes |
| Salukini / 64 kbit 24LC64F | 255 pages, 7650 data bytes | Physical `0x1FE0` | 256 pages, 7680 bytes |

Each physical page has 30 logical data bytes plus two driver CRC bytes. The EVK
EEPROM is bus 3/address `0x50`; Salukini's manifest selects bus 2/address `0x50`.
24LC32A WP covers its array; 24LC64F WP covers only its upper quarter. Geometry
comes from configuration and cannot detect wrong-chip address aliasing.

Board `eeprom_layout.h` files define geometry. `eeprom_test_config.h` defines
the shared test partition path/reserved-page count; only production profiles
reserve it. The shared MTD adapter finds the partition by configured path and
parameters by role, validates geometry, physical offsets and separation from
all other partitions, then accesses the MTD partition without FTL/BCH caches.
Missing/duplicate paths, overlaps, parameter-role test partitions and invalid
payload sizes above the 128-byte buffer limit fail before data I/O. `MTD_CALDATA`
is only the manifest category; the test area contains no calibration data.

**Reserve this page exclusively for testing.** No other task may access it,
reconfigure storage or run generic MTD erase/rwtest commands concurrently. The
original contents are held only in RAM. After any attempted pattern write,
restoration/readback run even on timeout or write failure, before result output.
Power loss or forced termination can prevent restoration. Background parameter
traffic is confined to its partition but can add latency.

Manual requests have a one-second budget. Driver calls/cleanup are not preempted.
`EEPROM_CONFIG_FAILED`, `EEPROM_READ_FAILED`, `EEPROM_WRITE_FAILED` and
`EEPROM_VERIFY_FAILED` identify test failures. `EEPROM_RESTORE_FAILED` takes
precedence over every other error; recover the page before relying on parameter
preservation. A restored overrun returns `EXEC_TIMEOUT`. Mismatches identify the
physical page, logical byte offset, expected and actual data. Success reports
pattern and restoration comparison counts.

Normal firmware uses the full parameter area with the same starting address and
CRC format. Export parameters before changing a provisioned normal image back
to the smaller production layout: its BSON document may occupy the test page.
Back up existing units and verify parameter preservation when changing layouts.
The driver can rewrite CRC-invalid pages during reads and attempt whole-device
recovery during initialization; a backup-read failure never passes the test.

**Salukini EEPROM hardware routing is not qualified.** Its inherited LPI2C2 pinmux
uses AON15/AON16, while the product schematic uses AON22/AON23, which also conflict
with inherited LPSPI2 assignments. Resolve board pin ownership before hardware use.

## SD card file-I/O

```sh
prodtest sdcard
prodtest sdcard --request-id 002e --timeout-ms 3000
```

Use an unmounted FAT-formatted fixture card supporting high-speed mode. The test
requires four-bit operation at nominally 49.5 MHz; one-bit mode or 24.75 MHz
fallback fails before file writes. Reported speed comes from controller/root
clock settings, not an electrical measurement.

The test mounts the card, writes a 65,537-byte pattern, flushes/closes/reopens it,
checks size and every byte, then repeats with the inverse. Success requires file
deletion and unmount. `/fs/microsd/prodtest_sdcard.tmp` is reserved scratch space:
existing contents are discarded. The command does not format the card. Other
tasks must not mount/use it during the test; production startup leaves it unmounted.

The report identifies stage/error; `owned_file_left=1` means deletion was not
confirmed. A missing device reports `SD card not detected`. Manual timeout is
ten seconds; tagged requests supply their own. Blocking calls are not preempted.
This does not test power-off retention. See
[SD driver issues](../../../00-work-notes/sdcard-issue.md) for known limitations.

## Internal hardware RTC

```sh
prodtest rtc set 1794214114
prodtest rtc get
```

These commands access the RT1189 BBNSM counter independently of OS time. `set`
accepts decimal Unix UTC seconds `0..4294967295`, clears fractional seconds and
starts the counter with readback. `get` performs no writes and reports
`epoch_seconds` and `running`. Reading a stopped counter does not start it.
Invalid input never accesses hardware. Both commands support tagged results;
manual requests have a 100 ms budget.

Set stops/programs/restarts while preserving unrelated BBNSM controls. Failure
before programming attempts to restore the prior enable state; after programming
it always attempts to start the new time, including on timeout. Cleanup has a
separate 10 ms budget and can exceed the requested deadline. A failed/timed-out
set can leave time changed or the counter stopped; inspect `rtc get`. Other
firmware/cores must not modify BBNSM concurrently. No alarm, calibration, backup
GPR or secure BBSM RTC state is changed; there is no boot-time initialization.

`system_time` is enabled and NuttX `CONFIG_RTC` is disabled. Setting either clock
should leave the other advancing independently. Compare reads several seconds
apart against station monotonic time, allowing command latency and one-second
resolution. MAVLink synchronization may independently adjust OS time.

A ticking counter does not qualify the external crystal: the processor can use
its internal 32 kHz RC oscillator. Accuracy and final-product hardware require
separate qualification. Register behavior follows IMXRT1180RM Chapter 25.

### Battery-backup test

1. Connect backup power and power the UUT normally. Set time successfully.
2. Record `rtc get` with `running=1` and the station's monotonic time.
3. Remove all main power for the station-defined interval, leaving backup power
   connected. Prevent fixture/communication wiring from back-powering the UUT.
4. Restore main power and boot without setting/initializing BBNSM.
5. Require `running=1` and an RTC increase matching total station elapsed time,
   including power-off/boot/communication time, within the defined tolerance.

The off interval must distinguish a stopped counter within that tolerance;
`running=1` alone cannot pass. Retention needs backup power on `VDD_BBSM_IN`
(EVK J7/D9 path; J7 is DNP in SPF-50577 C4 sheet 5). Final-product execution
and crystal accuracy remain unqualified.

## Debug-console text reversal

```sh
prodtest reversetext ABC123
```

Accepts one payload of 1..128 ASCII letters/digits and prints its reversal plus
newline through the calling shell. It changes no UART ownership, starts no
worker and suppresses no logs. Invalid input returns nonzero. Tagged metadata
and `--diag` are unsupported.

The host [debug UART tool](../../../production_test/README.md#debug-uart-functional-test)
sends the fixed 320-by-64-character corpus, verifies its hash and reversals,
filters ANSI controls, consumes full command echo before matching responses,
and requires a contiguous line-start shell prompt. Device shell echo must stay
on. Timeouts/receive limits bound exchanges; no automatic retry is performed.
Optional JSONL logs use new files. This is a functional text check: inserted
ordinary diagnostic text can mask some response corruption. Use raw UART echo
for exact binary comparisons.

## PHY diagnostics (`prodtest phy`)

```sh
prodtest phy
```

Execute over USB with Ethernet cables disconnected. The command tests every
board-owned slot without a port selector and temporarily interrupts normal NETC
traffic, including other enabled switch ports.

| Board | Slots | Implementation |
| --- | --- | --- |
| EVK | ETH3/J31, RTL8211FDI U34, switch port 3/PHY address 7 | Identity, PCS loopback at 1000/full, 32 frame comparisons and restoration |
| Salukini | PHY1/PHY2, planned DP83867ISRGZ | `NOT_IMPLEMENTED`; no assumed address/interface/reset mapping or hardware access |

Other EVK PHYs are outside the reviewed list. EVK PHY-only BIST/TDR report
`UNSUPPORTED`. Final Salukini identity, loopback, BIST and TDR remain stubs.

The timeout includes testing and cleanup; manual calls use ten seconds total.
Testing stops one second before the supplied deadline to reserve cleanup time.
Budgets with no test time left return `EXEC_TIMEOUT` before PHY access. Readiness
waits are limited to 500 ms and frame waits to 100 ms, both capped by the test
deadline. The driver lease uses the total deadline, capped at ten seconds, with
no extra allowance. Late otherwise-successful cleanup reports `stage=cleanup`.
Restoration still runs on failure/timeout. Driver calls, locks and watchdog
scheduling can overrun cooperative deadlines; these are not hard timing bounds.

Frames cover six patterns at 60/128/512/1514 bytes plus eight maximum-length
walking-one patterns. Lengths include the Ethernet header and exclude FCS. Run
tokens and corpus IDs distinguish frames. Every run uses the same complete
corpus order. Exact length/data comparison, all 32 frames, no new MAC errors and
verified restoration are required. No corrupt frame is retried.

`stage=cable-connected,err=-16` means external link is up; disconnect and wait
for link down. Other setup busy stages identify reset, existing loopback,
power-down or isolation. `stage=loopback-MAC-RX,err=-84` reports a new MAC receive
error, including FCS corruption. Prior counter values do not fail a new session.
Restoration failure quarantines the network path and requires reboot.

| File | Responsibility |
| --- | --- |
| `phy.cpp` | Sequencing, deadlines, corpus and comparison |
| Board `src/prodtest_phy.cpp` | Reviewed slot list and bindings |
| `phy_rtl8211f.cpp` | Identity, ALDPS disable, BMCR `4140` PCS loopback and readiness |
| `phy_dp83867.cpp` | Explicit `-ENOSYS` placeholder |
| `phy_nuttx.cpp` | Production-patched NETC lease/register/frame API |
| `Tools/prodtest/patches/netc-prodtest.patch` | Driver ownership, isolation, restoration and PHY reset error propagation |

The driver excludes ordinary stack TX/RX, PHY ioctls and interface up/down during
the lease. The application selects controller/port; PHY addressing comes from
the normal driver's initialized port state, including address-scan resolution.
Test packets use real DMA. Switch membership is restricted to CPU and
ETH3 with forced flooding/no learning; MAC-local loopback is disabled. Clause-22
writes are journaled and read back during restoration. Lost callers are recovered
by the link worker; uncertain restoration disables the path. This lease supports
the EVK paged-Clause-22 switch path, not a generic DP83867 MMD/SGMII binding.
Diagnostic code stays in `imxrt_netc.c` alongside its private state and DMA
routines, guarded by `CONFIG_IMXRT_NETC_PRODTEST`.

PHY initialization preserves the original EEE settings and strapped RGMII
delays. The patch also propagates PHY reset failures instead of continuing
initialization.

**Known EVK limitation:** intermittent receive CRC failures remain. The EVK
mechanism is sufficient for this development phase,
including error detection and restoration; it does not qualify final Salukini
hardware. Internal loopback does not verify analog traces, transformers,
protection components, connector solder joints or physical cable performance.

## Optional development diagnostics

`CONFIG_PRODTEST_LEAK_DIAGNOSTICS` controls heap/stack/shell observations. Disable
it with `CONFIG_PRODTEST_LEAK_DIAGNOSTICS=n` in the board's `prodtest.px4board`.
When enabled, manual `ver` adds diagnostics and `status` adds a stack line.
Tagged requests opt in with `--diag`; it requires both metadata options and is
rejected before dispatch when unavailable. Results remain unchanged; a separate
`@PT_DIAG id=<id>` line follows and has no operational verdict. Busy/malformed
requests collect nothing. Correlate result and diagnostic lines by ID.

| Fields | Meaning |
| --- | --- |
| `shell_tasks` | Live user tasks named `mavlink_shell`, excluding pthreads/kernel threads |
| `heap_free_bytes`, `heap_largest_free_bytes` | Exit-snapshot free bytes/largest block |
| `heap_used_start_bytes`, `heap_used_end_bytes`, `heap_used_delta_bytes` | Used bytes at entry/exit and signed difference |
| `heap_peak_used_bytes` | Allocator peak since boot, not reset per command |
| `stack_size_bytes`, `stack_used_bytes`, `stack_free_bytes` | Adjusted allocation, coloration high-water usage and remaining headroom |

Manual identity collects two heap snapshots around GUID retrieval/validation and
payload output, before its summary. Tagged requests sample entry after ownership
and exit after result serialization/flush. Stack sampling includes work completed
so far, excluding later diagnostic printing/task exit; interrupt stacks are not
measured. Without stack coloration or a current TCB, report
`stack_monitoring=unavailable`. `status` collects no heap snapshots.

One shell task is normal for an active connection. Concurrent allocations,
initial stdio setup, allocator peaks and instrumentation affect observations.
Neither zero delta nor a positive delta proves absence/presence of a leak. Stack
watermarks are not worst-case guarantees. Diagnostics follow the tagged result,
outside its operation budget; wait for them or the shell prompt before closing.

## Production USB and Ethernet heartbeat

`CONFIG_MAVLINK_SHELL_HEARTBEAT_RATE=10` sets the initial USB CDC-ACM and UDP
heartbeat rate to 10 Hz, including late attachment and reconnection. Other
builds default to 1 Hz unless configured otherwise; non-USB serial retains its
1 Hz default. Runtime stream commands can override the rate until restart.
Check `mavlink status streams` after boot, reconnect and instance restart. No
manual stream command is required for the configured default.

## Host regression checks

From the repository root:

```sh
cmake -S src/modules/prodtest/test -B /tmp/prodtest-stage1-build
cmake --build /tmp/prodtest-stage1-build -j 4
ctest --test-dir /tmp/prodtest-stage1-build --output-on-failure
```

The suite compiles actual implementation sources with controlled fixtures:

- CLI metadata/results, identity, sensor status, serialization, ownership and
  diagnostics with monitoring/coloration enabled and disabled.
- Shell EOF/descriptor cleanup under the board's stdio-cloning policy.
- PWM generation, board mappings, register intent and restoration.
- UART/CAN lifecycle, binary transfer, failures, deadlines and cleanup.
- EEPROM engine/MTD geometry, partition isolation, both capacities and profiles.
- SD/RTC adapters, input validation, register sequencing and failure recovery.
- PHY board lists/stubs, readiness, comparison, time budgeting, MAC errors,
  lease expiry, journaling, reset failures and failed-restoration quarantine.
- Build staging, source preservation, patch guards and production Make entry points
  through `Tools/prodtest/test_build_phy.py`, independently of the host tools.

Cases and configuration fixtures are registered in `test/CMakeLists.txt`. Python
runner/transport/hardware-tool checks and their dependencies are documented in
[production_test/README.md](../../../production_test/README.md).

Keep generated files outside the source tree. Run the complete suite after
implementation/configuration changes, and distinguish host results from ARM
builds and device checks. Host tests do not establish electrical behavior,
NuttX timing, target memory stability, USB reliability or final-board routing.
Build/flash the matching image and perform the relevant board checks separately.
