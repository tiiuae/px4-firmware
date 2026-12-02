# Production-test GUID and sensor summary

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

The two options may appear in either order and must each appear exactly once.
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
| `OK` | A complete, correctly sized/terminated board API result was obtained within the checked budget. TestStand evaluates the identity. |
| `INVALID_COMMAND` | Missing, duplicate, invalid or unknown options, or extra positional arguments; board API was not called. |
| `UNSUPPORTED_COMMAND` | Well-formed protocol options on an operation other than `ver`; board API was not called. |
| `BUSY` | Another manual or protocol identity invocation owns the operation. No work was queued or started. |
| `GUID_READ_FAILED` | The board API returned an invalid count or termination. This is a direct-API failure, with no fabricated child exit code. |
| `EXEC_TIMEOUT` | The deadline expired before dispatch, or the direct call/validation returned at or after the deadline. No child or capture resources remain. |

Malformed requests preserve a valid unique request ID when available. An absent,
invalid or duplicated ID is represented by JSON `null`; receivers must treat it
as an uncorrelatable rejection, never a matching success. Unknown operations
without protocol options retain ordinary CLI usage behavior. `prodtest status`
continues to accept trailing arguments as before and never becomes a protocol
operation, even if its arguments look like protocol options.

A shared PX4 atomic ownership flag prevents overlapping identity reads in this flat
firmware image, including legacy manual reads. Ownership lasts through result
emission and is released on every ordinary return. Rejected requests do not
wait to execute. A separate shared output mutex serializes complete protocol
frames across tasks, including their stdio flushes. This bypasses PX4's short
raw-log formatting buffer. Transmission may block on stdout and is outside the
operation budget; it does not establish an upper bound for USB result delivery.
Unrelated shell/task logging is outside this mutex's control.

The monotonic absolute deadline starts after valid request parsing, before
ownership acquisition. It is checked before calling the board API and after
GUID retrieval, validation and payload construction. Deadline expiry takes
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

The JSON result remains unchanged. Following it, an acquired identity request
prints a separate line beginning `@PT_DIAG id=002a`, followed by the same comma-
separated shell/heap/stack fields documented below. The diagnostic line carries
no operational verdict. Malformed, unsupported and busy requests collect and
print no diagnostic data. An acquired request reports diagnostics even on GUID
failure or deadline expiry. The shared output mutex covers each complete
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
The production-test command now explicitly requests `STACK_MAIN 3072`, increasing
its allocation by 1024 bytes over the former 2048-byte default. The observed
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

The suite now contains twelve checks. Three additional `protocol_diag_*`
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
