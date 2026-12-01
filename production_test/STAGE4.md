# Stage 4 checklist

**Do the Ubuntu checklist now. Leave the Windows/TestStand checklist pending
until that station is available.** Save the logs and mark the boxes as you go.
Stage 4 is complete after both checklists and the final review are done.

**Review status:** Ubuntu steps 1–6 are checked and their logs have been
reviewed: 59 tests passed; 100 identity reads passed (198.3 ms mean, 211.1 ms
p95); disconnected startup and reconnect passed. Simulated loss passed;
physical mid-call USB loss remains unverified. Windows/TestStand and final
review below remain pending.

## Do now — Ubuntu host and EVK

Run the commands on the Ubuntu host, starting inside `production_test`.
Use the existing Stage 2-capable firmware. This stage requires no firmware
changes. Close other USB shell clients before running the JSON commands.

- [x] **1. Prepare and run automated checks.** Confirm `station.json` has the
  actual USB port. Run:

  ```sh
  uv sync --locked
  stage4_dir="$PWD"
  "$stage4_dir/.venv/bin/python" --version
  "$stage4_dir/.venv/bin/python" -m unittest discover -s . -t .. -p 'test_*.py' > stage4-tests.log 2>&1
  echo $?
  ```

  Expected: Python **3.15.0**, test exit **0**, and `OK` at the end of
  `stage4-tests.log`. These tests cover malformed/wrong results, busy ownership,
  missing/corrupt state and counter wrap. Do not edit the live counter.

- [x] **2. Save the manual reference.** In the EVK shell, run `ver px4guid`,
  `prodtest status` and `mavlink status streams`. Save their output as
  `stage4-manual.txt`. Confirm status is usable and USB heartbeat is **10 Hz**
  while Ethernet heartbeat is **1 Hz** on the original Stage 4 image. The later
  shared heartbeat setting selects **10 Hz for both USB and Ethernet** in new
  production-test builds; use that expectation when qualifying the new image.
  Record the flashed image/revision.
  Close the shell afterward.

- [x] **3. Check 100 reads from another working directory.** In the same host
  terminal used for step 1, run:

  ```sh
  cd /tmp
  "$stage4_dir/.venv/bin/python" "$stage4_dir/test_stage3_usb.py" --entrypoint "$stage4_dir/uut_command.py" --rounds 100 --label stage4-ubuntu-connected --log "$stage4_dir/stage4-connected.log"
  echo $?
  ```

  Expected: harness exit **0**, 100 successful reads, unchanged GUID matching
  step 2. The log captures JSON, stderr, child exit and latency statistics.

- [x] **4. Check disconnected startup.** Unplug EVK USB, then run:

  ```sh
  "$stage4_dir/.venv/bin/python" "$stage4_dir/test_stage3_usb.py" --rounds 1 --expect-status CONNECT_ERROR --log "$stage4_dir/stage4-disconnected.log"
  echo $?
  ```

  Expected: child exit **1**, JSON `CONNECT_ERROR`, null output; harness exit
  **0** means the expected fault was observed. Record elapsed time. It should
  fail promptly without waiting through the 10-second execution budget.

- [x] **5. Check recovery.** Reconnect USB, wait for enumeration, confirm the
  configured port still matches, then run:

  ```sh
  "$stage4_dir/.venv/bin/python" "$stage4_dir/test_stage3_usb.py" --rounds 1 --log "$stage4_dir/stage4-reconnected.log"
  echo $?
  ```

  Expected: exit **0** and the same GUID. Check the **10 Hz** USB heartbeat
  after boot with cable attached, late attachment and reconnection; save the
  stream output with the manual record. Close the shell between checks.

- [x] **6. Run the simulated connection-loss test.** No board or cable timing
  is needed. In the same terminal, run this from any working directory:

  ```sh
  PYTHONPATH="$stage4_dir/.." "$stage4_dir/.venv/bin/python" -m unittest -v production_test.test_uut_command.StationTests.test_failure_consumes_id_without_resend > "$stage4_dir/stage4-loss-fixture.log" 2>&1
  echo $?
  ```

  Expected: unittest exit **0** and `OK` in `stage4-loss-fixture.log`. The test
  injects transport errors during write/read and a missing response, checking
  `LINK_LOST`/`RESULT_TIMEOUT`, at most one submission, connection closure and
  lock release. It also checks connection-open/readiness failures.

  This is a runner unit test with a simulated transport; it does not launch
  the JSON CLI or disconnect physical USB. After it passes, record
  **“automated loss test passed; physical mid-call USB loss remains pending.”**
  Manual unplugging during the short GUID read is not required by this step.

Logs refuse overwrite: choose a new filename when repeating a check.
Send the saved logs and any failed/pending boxes for review. The [contract and background](STAGE4-reference.md) are reference material;
they are not additional Ubuntu work.

## Do later — Windows 11 / TestStand 2026 Q3

- [ ] Install the copied project using `uv sync --locked`; confirm Python
  **3.15.0**, configure the actual `COM...` port, and run the automated suite.
  Save its result and skipped-test count.
- [ ] Repeat Ubuntu steps **2–6** with the Windows interpreter. Use the
  [PowerShell capture commands](STAGE4-reference.md#capture-installed-entry-point-and-latency-evidence).
  Save separate Windows logs, including a call from another working directory.
- [ ] Measure the installed process invocation through TestStand: capture
  stdout, stderr, exit and whole-process time for successful and failing calls.
  Choose the external timeout from those measurements. TestStand sequence
  implementation is outside this stage's Python/firmware scope.

## Final review

- [ ] Confirm the external consumer accepts only exit **0** plus a valid
  `status=OK` JSON, then parses/compares the GUID itself. Errors, invalid/missing
  JSON and unknown outcomes must never become production PASS.
- [ ] Record all evidence and any unreproduced hardware faults. Obtain user
  review before marking Stage 4 qualified. **Stop; do not begin Stage 5.**

