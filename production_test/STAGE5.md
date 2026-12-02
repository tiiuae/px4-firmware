# Stage 5: UDP/Ethernet identity runner

The user verified the manual Ethernet shell and a tagged `prodtest ver` result
with ID `002a`, status `OK` and GUID
`0011000000000000000059ed66281d44c27b`. This qualifies that manual path on the
running image. Stage 5 was subsequently accepted by the user on the supplied
Ubuntu/EVK Ethernet runs, fault/recovery observations, power-cycle heartbeat
output and USB recheck. See the latest evidence and explicit **not tested** list
in [implementation-status.md](../00-work-notes/implementation-status.md).
The checklist below describes verification procedures; acceptance does not imply
that every listed procedure was performed.

## Station configuration and execution

Use the same locked Python 3.15.0 project installation described in README.md.
The implementation uses Python sockets and supports Windows 11; native Windows
installation, socket behavior and execution remain unverified until a station
is available. The runner itself does not require firmware changes. The subsequent
shared heartbeat change selects `CONFIG_MAVLINK_SHELL_HEARTBEAT_RATE=10` for USB
and UDP in both `imxrt1180-evk_prodtest` and `salukini_prodtest`. For EVK
development, rebuild with `px4build imxrt1180-evk_prodtest`; retain
`px4build salukini_prodtest` for Salukini. See the
[firmware build instructions](README.md#firmware-targets-and-board-ownership).
Flash through the matching board's verified workflow to make the Ethernet
10 Hz rate persistent. The earlier EVK evidence used the Salukini configuration;
the new EVK target requires its own regression record.
Other builds default to 1 Hz; non-USB serial links retain 1 Hz. Preserve the
running image's version/hash in hardware evidence.

Configure the host Ethernet interface as **192.168.202.254/24**. The host bind
address/port must be **192.168.202.254:14540** for the current firmware; the runner
rejects other bind endpoints. The checked-in board startup sends to that address
and uses DUT UDP source port **14541**. Allow inbound UDP 14540 on the Ethernet
interface in the host firewall. Close other MAVLink shells or applications using
that endpoint before running the production CLI.

From `production_test`, preserve any existing local `station.json` settings,
then copy/edit [station.ethernet.example.json](station.ethernet.example.json) as
`station.json`. On Ubuntu:

```sh
cp station.ethernet.example.json station.json
```

On Windows PowerShell:

```powershell
Copy-Item station.ethernet.example.json station.json
```

Confirm `dut_ip` against the DUT's `netconfig get_ipv4` output and `dut_port`
against `mavlink status`; the example uses `192.168.202.1:14541`. Both fields are
required, numeric and configurable. Only packets from that exact peer enter the
MAVLink parser. The first autopilot heartbeat from that peer selects the MAVLink
system/component; only that target's device-10 SERIAL_CONTROL text is accepted.
No GUID query occurs during connection. The fixture still presents one DUT.

Keep the same `state_dir` (or omit it to use the same account default) when
switching USB/Ethernet so both share station ownership and counter state.
Concurrent calls return `BUSY`; the UDP socket does not enable shared binding.

Run the same command on Ubuntu or Windows:

```sh
uv run --locked python uut_command.py --command "prodtest ver" > result.json 2> diagnostics.txt
```

Expect one JSON object with `status=OK`, null `command_exit_code`, GUID text in
`output`, and process exit 0. Operational errors give exit 1 and null output;
TestStand retains acceptance ownership. Defaults remain 1000 ms connection,
10000 ms operation and 500 ms result margin. No TCP support is added here.

To return to USB, use `station.example.json`, set `transport` to `usb`, configure
the actual `/dev/...` or `COM...` port, and remove `dut_ip`/`dut_port`. Existing
USB configurations with no `transport` field continue to work.

## Host regression checks

From the repository root, using the installed production-test environment:

```sh
production_test/.venv/bin/python -m unittest discover -s production_test -t . -p 'test_*.py'
```

Or run from `production_test` on either station OS:

```sh
uv run --locked python -m unittest discover -s . -t .. -p 'test_*.py'
```

UDP tests use localhost sockets and the actual pymavlink codec with a simulated
DUT. They cover peer/system/component/device filtering, repeated sessions,
release, bind conflict, configuration validation, send failure, missing heartbeat,
silent result loss and malformed results. Faults never trigger command resends.
USB and shared runner regressions remain part of the complete Python suite.
These tests do not establish EVK or Windows runtime behavior.

## Hardware qualification checklist

Record firmware provenance, host OS/Python/dependencies, configured addresses,
physical Ethernet port/cabling, stdout, stderr and process exit for each check.
Keep manual shell clients closed while running the CLI. These checks exercise
communication, not Ethernet electrical compliance, link speed or duplex acceptance.

1. **Installed runner and repeated sessions.** Invoke the real installed CLI from
   another working directory and compare its GUID with the manual reference.
   Then run 100 sequential actions, each in a fresh process/socket, using:

   ```sh
   uv run --locked python test_stage3_usb.py --rounds 100 --label stage5-ethernet --log stage5-connected.log
   ```

   The harness filename is historical; it invokes the configured JSON runner
   for either transport. Require one valid JSON result and exit 0 per action,
   consistent GUIDs, and no bind/ownership failures. It stops on an unexpected
   result rather than retrying. Confirm counter progression in diagnostics.

2. **Execution time.** Retain the harness's whole-process and runner-internal
   min/mean/median/p95/max timings. Whole-process time includes interpreter and
   dependency startup, connection/readiness, exchange and teardown; internal
   timing excludes interpreter startup and final output. Compare the same action
   with existing USB evidence under comparable conditions, recording setup
   differences. Formal TCP/UDP/USB comparison belongs to Stage 6. Host measurements
   do not establish NuttX hard real-time bounds or TestStand process overhead.

3. **No link before startup.** Disconnect Ethernet, invoke one action and retain
   the error, elapsed time and exit code. With no heartbeat and no OS socket
   error, expect `CONNECT_TIMEOUT` around the connection budget plus process
   overhead; immediate OS errors may instead produce `CONNECT_ERROR`. No identity
   command should be submitted. Reconnect and launch a new, explicit action;
   it must return the same GUID without stale output or a retained host socket.

4. **Cable loss during an action.** Start one action and interrupt Ethernet after
   submission but before its complete result. Expect `RESULT_TIMEOUT` for silent
   packet loss or `LINK_LOST` for an OS-reported error, exit 1, null output and an
   unknown outcome with no automatic resend. GUID reads may finish before a
   person can unplug the cable; an `OK` result obtained before disconnection
   does not verify this fault. Use controlled packet interruption when available,
   or record the live mid-call case as unverified. Simulated tests supply separate
   deterministic evidence without claiming a physical cable-loss observation.

5. **Recovery and device lifecycle.** After a failure, reconnect and issue a new
   explicit action. Verify a fresh request ID, correct GUID and no duplicate
   execution. Check first connection after DUT boot, Ethernet connected late,
   repeated disconnect/reconnect, and manual `prodtest status` after closing the
   runner. On the rebuilt shared-heartbeat image, verify `mavlink status streams`
   reports 10 Hz for USB and Ethernet after boot and instance restart, without
   manual stream commands. A UDP timeout does not cancel firmware work; only run the next action
   when fixture/device readiness permits it.

6. **USB preservation and Windows follow-up.** Restore the USB configuration and
   verify a successful runner call and manual status. When Windows 11 becomes
   available, install locked dependencies, run native host regressions and repeat
   the Ethernet success/fault/recovery checks, including firewall and exclusive
   binding behavior. TestStand invocation overhead/consumer validation also
   remain pending. Do not treat Linux results as Windows qualification.

Record passes, failures and unverified cases separately. Stop for user review
after Stage 5; do not begin Stage 6 analysis automatically.
