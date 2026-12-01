# Stage 4 reference

[Return to the checklist](STAGE4.md).

## Existing evidence

Current evidence (2026-12-01): Python 3.15.0 locked installation and **59/59**
Python tests pass in Docker/Linux; the firmware host suite passes **12/12**.
A copied CLI invoked from another working directory returns one `CONNECT_ERROR`
JSON with exit 1 for a nonexistent port (94.0 ms whole-process in one sample),
persists next ID `0001` and releases ownership. This does not measure live USB
loss. Prior user-supplied Ubuntu/EVK evidence records 100 successful calls,
198.3 ms mean and 212.2 ms p95 whole-process time. Windows 11/TestStand execution
and the remaining live qualification checks below are pending. No timing
parameters were changed and no new firmware image was built for this work.

## External consumer contract

Install using the locked Python 3.15.0 project as described in
[README.md](README.md#stage-3-json-runner-installation-and-validation).
Launch a fresh process for each requested action, using absolute installed paths:

```text
<installation>/.venv/Scripts/python.exe <installation>/uut_command.py --command "prodtest ver"
```

On Ubuntu use `.venv/bin/python`. Pass arguments as separate process arguments;
no activation or per-action `uv` launch is required. Configuration comes from
`station.json` beside the actual script, independent of the working directory.
TestStand selects the fixture/UUT and runs under the station's shared OS account.
Capture stdout, stderr and process exit separately. Preserve the streams and
host whole-process elapsed time with the test record. Stderr is diagnostic text,
not an acceptance interface.

An operationally successful exchange requires exit 0 and exactly one valid JSON
object on one stdout line, containing only:

```json
{"status":"OK","command_exit_code":null,"output":"PX4GUID: <actual-guid>\n"}
```

The external consumer must reject malformed JSON, duplicate keys, extra/missing
fields, nonfinite values, unexpected types, contradictory status/exit codes and
missing/multiple results. For this identity operation the child exit code is
always null. Wire IDs and protocol version are absent from this interface.

TestStand checks the single operational `status`, then parses the GUID text and
compares it with its own acceptance requirements. Require a complete
`PX4GUID: <guid>\n` record and validate the GUID against the selected board's
identity format/reference; do not accept empty or arbitrary output just because
transport returned `OK`. Do not add a separate top-level production verdict.
Do not query identity automatically for other steps. A manual reference read is
an explicitly requested qualification action, not part of every runner call.

Operational failures have exit 1, null output/child status and a nonempty bounded
`message`, for example:

```json
{"status":"RESULT_TIMEOUT","command_exit_code":null,"output":null,"message":"No complete matching result and subsequent shell prompt; outcome unknown; no automatic resend."}
```

`CONNECT_ERROR`/`CONNECT_TIMEOUT` indicate failure before submission. `BUSY`
means ownership was unavailable; there is no queue. `RESULT_TIMEOUT`/`LINK_LOST`
after possible submission leave the operation outcome unknown. Protocol/version
failures, firmware errors and invalid/missing process output cannot become a
production PASS. TestStand decides recovery and any later explicit request;
neither the runner nor the qualification harness retries a failed call.

The central parameters remain Q04 in
[implementation-plan.md](../00-work-notes/implementation-plan.md): 1000 ms shared
connection budget, 10000 ms firmware budget, 500 ms response margin. These total
11.5 s of protocol allowance, not a guaranteed process runtime bound. Imports,
state I/O, serial open/close and OS scheduling add overhead and cannot be
preempted by those timers. Choose the external caller timeout after station
measurement; allow delivery of the final error JSON. The harness's 20 s default
is only a development guard, not a selected TestStand timeout. If that guard
kills Python, treat the test as failed with potentially unknown firmware outcome.

## Capture installed-entry-point and latency evidence

Use the installed interpreter for both the harness and the child. From a working
directory outside the installation, run (PowerShell example):

```powershell
& 'C:\station\production_test\.venv\Scripts\python.exe' 'C:\station\production_test\test_stage3_usb.py' --entrypoint 'C:\station\production_test\uut_command.py' --rounds 100 --label stage4-windows-connected --log stage4-windows-connected.log
$LASTEXITCODE
```

Ubuntu equivalent, replacing `/path/to` with the actual installation:

```sh
/path/to/production_test/.venv/bin/python /path/to/production_test/test_stage3_usb.py --entrypoint /path/to/production_test/uut_command.py --rounds 100 --label stage4-ubuntu-connected --log stage4-ubuntu-connected.log
echo $?
```

The historical filename is retained for compatibility. The harness captures each
child's actual stdout, stderr and exit; it reports first-call, mean, median, p95
and maximum time, plus host-minus-runner overhead estimates. That difference
includes startup/imports, shutdown, pipe capture and scheduling; it is not a
precise interpreter-startup measurement. It verifies stable opaque output, not
GUID acceptance. Label the board/image, host OS, Python version, USB heartbeat
rate and whether invoked directly or from TestStand in the evidence record.
Do not infer native TestStand performance from a standalone PowerShell run.

For a known missing port, keep the same explicit port configured and disconnect
USB before invoking once:

```powershell
& 'C:\station\production_test\.venv\Scripts\python.exe' 'C:\station\production_test\test_stage3_usb.py' --rounds 1 --expect-status CONNECT_ERROR --label stage4-missing-port --log stage4-missing-port.log
```

Use the corresponding Ubuntu paths on Ubuntu. Expected failures require
`--rounds 1`; the harness exits 0 only when the expected failure's JSON, process
exit and diagnostic timing agree. This means the fault check passed, not the
UUT. Unexpected status, timeout or changed output stops the harness immediately.
Logs refuse overwrite. Do not run other shell clients during a JSON transaction.

## Qualification matrix and remaining evidence

Run the locked regression suite on both OSes first:

```text
<installed-python> -m unittest discover -s <installation>/production_test -t <installation> -p test_*.py
```

Here `<installation>` is the parent of the directory named `production_test`.
Tests use isolated temporary state; never delete/edit the live station counter
to create a fault. Windows skips POSIX-only fixtures. Record test counts/skips.

| Check | Procedure and required evidence |
| --- | --- |
| Installed CLI/relocation | Launch from another working directory; capture one JSON, stderr, exit, next saved counter and correct config selection. Run 100 sequential connected calls with the harness. Compare GUID with a separately requested manual `ver px4guid`. |
| Missing port | Disconnected before invocation: one `CONNECT_ERROR`, exit 1, no submission; record process/internal elapsed time. Reconnect, wait for enumeration, then make one new explicit successful request. |
| Silent/unready endpoint | Use a controlled open serial endpoint with no PX4 heartbeat/prompt. Expect `CONNECT_TIMEOUT` near the 1000 ms connection budget plus measured process/OS overhead, without spending the firmware budget. A nonexistent port tests a different path. Automated readiness fixtures cover this without hardware. |
| USB loss after submission | Checklist step 6 runs `StationTests.test_failure_consumes_id_without_resend` with a simulated transport. It checks runner exceptions/statuses, at most one submission, closure and lock release; it does not launch the CLI or qualify physical USB. Record physical mid-call loss as pending. If a separate live trial becomes practical, retain CLI stdout/stderr/exit: loss before completion should yield `LINK_LOST` or `RESULT_TIMEOUT`, exit 1 and null output without resend. An `OK` received before unplugging does not exercise that fault. |
| Wrong/malformed result | Host fixtures inject unrelated IDs, malformed JSON/IDs, truncation and conflicting matching replies. A wrong valid ID alone times out; malformed/uncorrelatable results fail protocol validation. None may produce success. Do not add firmware injection commands. |
| Busy | Separate-process station-lock contention must yield `BUSY` before USB/counter allocation; firmware `BUSY` is preserved by the runner. Regression fixtures cover both. Record native Windows locking results; do not race shell clients to manufacture overlap. |
| State recovery/wrap | Isolated host fixtures run missing/corrupt state and `ffff` then `0000` through actual request construction/exchange, checking one submission and durable next ID. Missing/corrupt state restarts at `0000`; reuse can collide with stale traffic. These tests do not prove freshness after state loss. |
| Manual status | Close JSON/shell clients, open the EVK shell, run `prodtest status` and retain its text/return behavior. Also capture the explicitly requested reference GUID. Close the shell before further JSON calls. |
| Windows/TestStand timing | On Windows 11 install the locked Python/dependencies, run regressions and fault/100-call checks. Measure the same explicit process invocation through TestStand 2026 Q3 when available, including capture/shutdown overhead. Record any caller timeout selection separately from Python/firmware parameters. |
| Image provenance | Record flashed firmware build/revision and heartbeat stream rates. Confirm the production USB default on boot, late attachment and reconnection; saved source settings alone are not board evidence. |

Completion requires the above evidence, an external-consumer review confirming
that errors/unknown outcomes cannot be accepted, and user review. Where real
fault timing cannot be reproduced, retain deterministic fixture results and
explicitly record the hardware limitation. No parameter tuning is justified by
container simulations. Stage 5 remains separately authorized work.
