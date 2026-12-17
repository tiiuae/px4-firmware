"""Stage 3 regression tests using the real runner with controlled USB fixtures.

Run from repository root: python -m unittest production_test.test_uut_command
"""

import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

from production_test import station_state as state
from production_test import uut_command as uut


def frame(identity="0000", **changes):
    value = {"v": 1, "id": identity, "status": "OK", "command_exit_code": None,
             "output": "PX4GUID: fixture\n"}
    value.update(changes)
    return uut.TAG + json.dumps(value, separators=(",", ":")) + "\n"


class ProtocolTests(unittest.TestCase):
    def reader(self):
        return uut.ResultReader("0000", uut.Diagnostics())

    def test_fragmented_real_shell_layout_and_identical_duplicates(self):
        transcript = ("saluki> prodtest ver --request-id 0000\r\n"
                      "unrelated @PT_RESULT {}\n"
                      " \x1b[Ksaluki> \x1b[K" + frame() + frame()
                      + "saluki> \x1b[K")
        for size in (1, 2, 7, 70, len(transcript)):
            with self.subTest(size=size):
                reader = self.reader()
                for start in range(0, len(transcript), size):
                    reader.feed(transcript[start:start + size])
                self.assertTrue(reader.complete)
                self.assertEqual(reader.result, {"status": "OK", "command_exit_code": None,
                                                 "output": "PX4GUID: fixture\n"})

    def test_prompt_and_result_are_both_required(self):
        reader = self.reader()
        reader.feed("saluki>")
        self.assertFalse(reader.complete)
        reader.feed("\n" + frame())
        self.assertFalse(reader.complete)
        reader.feed("saluki>")
        self.assertTrue(reader.complete)

    def test_other_ids_and_embedded_tags_ignored(self):
        reader = self.reader()
        reader.feed("echo " + frame() + frame("ffff") + "saluki>")
        self.assertIsNone(reader.result)
        self.assertFalse(reader.complete)
        reader.feed("\n" + frame() + "saluki>")
        self.assertTrue(reader.complete)

    def test_conflicting_results(self):
        reader = self.reader()
        with self.assertRaisesRegex(uut.RunnerError, "Conflicting"):
            reader.feed(frame() + frame(output="other") + "saluki>")

    def test_strict_schema_and_json(self):
        invalid = ["{}", "[]", '{"id":"0000","id":"0000"}',
                   frame(v=True)[len(uut.TAG):], frame(command_exit_code=0)[len(uut.TAG):],
                   frame(output=None)[len(uut.TAG):], frame(extra=1)[len(uut.TAG):],
                   frame(status="MYSTERY")[len(uut.TAG):], frame(id=None)[len(uut.TAG):],
                   frame(output="\ud800")[len(uut.TAG):],
                   frame(output="a" * 4097)[len(uut.TAG):],
                   frame(status="GUID_READ_FAILED", output=None)[len(uut.TAG):],
                   frame(status="BUSY", output=None, message="x" * 161)[len(uut.TAG):],
                   '{"id":"0000","v":NaN}', '{"id":"0000","v":Infinity}',
                   '{"id":"0000","v":1e999}', '{"id":"0000"} trailing']
        for raw in invalid:
            with self.subTest(raw=raw[:120]), self.assertRaises(uut.RunnerError) as caught:
                uut.validate_result(uut.TAG + raw, "0000")
            self.assertEqual(caught.exception.status, "PROTOCOL_ERROR")

    def test_version_and_failure(self):
        with self.assertRaises(uut.RunnerError) as caught:
            uut.validate_result(frame(v=2).strip(), "0000")
        self.assertEqual(caught.exception.status, "UNSUPPORTED_VERSION")
        result = uut.validate_result(frame(status="GUID_READ_FAILED", output=None,
                                           message="Invalid API count").strip(), "0000")
        self.assertEqual(result, uut.failure("GUID_READ_FAILED", "Invalid API count"))

    def test_device_status_is_not_a_command_specific_whitelist(self):
        result = uut.validate_result(frame(status="DEVICE_TEST_FAILED", output=None,
                                           message="Device-defined failure").strip(), "0000")
        self.assertEqual(result, uut.failure("DEVICE_TEST_FAILED", "Device-defined failure"))
        for token in ("", "lowercase", "bad status", "A" * 49):
            with self.subTest(token=token), self.assertRaises(uut.RunnerError):
                uut.validate_result(frame(status=token, output=None, message="failure").strip(), "0000")

    def test_size_limits_and_incomplete_result(self):
        reader = self.reader()
        reader.feed(frame(output="\x01" * 4096) + "saluki>")
        self.assertTrue(reader.complete)
        reader = self.reader()
        with self.assertRaises(uut.RunnerError):
            reader.feed("x" * (uut.MAX_RESULT_LINE_BYTES + 1))
        reader = self.reader()
        reader.feed(frame()[:-1])
        self.assertIsNone(reader.result)


class StationTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.directory = Path(self.temporary.name)
        self.config = self.directory / "station.json"
        self.config.write_text(json.dumps({"port": "COM3", "state_dir": str(self.directory),
                                          "connect_timeout_ms": 25, "exec_timeout_ms": 25,
                                          "response_margin_ms": 10}), encoding="utf-8")
        self.diagnostics = uut.Diagnostics()

    def allocate(self):
        return state.allocate_id(self.directory, self.diagnostics.add)

    def test_default_state_locations(self):
        for environment, expected in (({}, "/home/operator/.local/state/rt1189-production-test"),
                ({"XDG_STATE_HOME": "/station/state"}, "/station/state/rt1189-production-test"),
                ({"XDG_STATE_HOME": "relative"}, "/home/operator/.local/state/rt1189-production-test")):
            with self.subTest(environment=environment):
                # Pure Windows paths below can be checked on either OS. POSIX
                # path selection runs on its own platform, as config validation does.
                if os.name != "nt":
                    self.assertEqual(uut.default_state_dir("linux", environment, "/home/operator"), expected)
        for environment in ({}, {"LOCALAPPDATA": ""}, {"LOCALAPPDATA": "relative"}):
            self.assertEqual(uut.default_state_dir("win32", environment, r"C:\Users\operator"),
                             r"C:\Users\operator\AppData\Local\rt1189\ProductionTest")
        self.assertEqual(uut.default_state_dir("win32", {"LOCALAPPDATA": r"D:\LocalData"},
                                              r"C:\Users\operator"),
                         r"D:\LocalData\rt1189\ProductionTest")

    def test_default_directory_is_created_on_first_call(self):
        self.config.write_text(json.dumps({"port": "COM3"}), encoding="utf-8")
        expected = Path(uut.default_state_dir(sys.platform, {}, self.directory))
        self.directory = expected  # The transport fixture checks saved state here.
        self.assertFalse(expected.exists())
        with patch.dict(os.environ, {}, clear=True), patch.object(uut.Path, "home", return_value=Path(self.temporary.name)):
            result = uut.run("prodtest ver", self.config, self.diagnostics,
                             self.fake(frame() + "saluki>"))
        self.assertEqual(result["status"], "OK")
        self.assertEqual((expected / "counter.txt").read_bytes(), b"0001\n")
        self.assertTrue((expected / "uut.lock").is_file())
        self.assertTrue((expected / "counter.lock").is_file())

    def test_explicit_directory_is_created_and_preserved(self):
        expected = self.directory / "custom" / "station-state"
        config = json.loads(self.config.read_text(encoding="utf-8"))
        config["state_dir"] = str(expected)
        self.config.write_text(json.dumps(config), encoding="utf-8")
        self.directory = expected
        for identity in ("0000", "0001"):
            result = uut.run("prodtest ver", self.config, self.diagnostics,
                             self.fake(frame(identity) + "saluki>"))
            self.assertEqual(result["status"], "OK")
        self.assertEqual((expected / "counter.txt").read_bytes(), b"0002\n")

    def test_missing_corrupt_wrap_and_oversize_state(self):
        self.assertEqual(self.allocate(), "0000")
        self.assertEqual(self.allocate(), "0001")
        path = self.directory / "counter.txt"
        path.write_bytes(b"ffff\n")
        self.assertEqual(self.allocate(), "ffff")
        self.assertEqual(self.allocate(), "0000")
        for raw in (b"bad", b"FFFF\n", b"0000\nextra", b"0000", b"\xff"):
            path.write_bytes(raw)
            self.assertEqual(self.allocate(), "0000")
            self.assertEqual(path.read_bytes(), b"0001\n")

    @unittest.skipIf(os.name == "nt", "POSIX replace fault; Windows uses MoveFileExW")
    def test_failed_save_does_not_submit_or_destroy_previous_state(self):
        self.allocate()
        with patch.object(state.os, "replace", side_effect=OSError("fixture replace failure")):
            with self.assertRaises(uut.RunnerError) as caught:
                uut.run("prodtest ver", self.config, self.diagnostics, self.fake())
        self.assertEqual(caught.exception.status, "COUNTER_STATE_ERROR")
        self.assertEqual((self.directory / "counter.txt").read_bytes(), b"0001\n")
        self.assertFalse(list(self.directory.glob(".counter-*")))
        self.assertFalse(self.opened)

    def test_process_lock_contention_and_release_after_exit(self):
        script = ("import sys; from pathlib import Path; "
                  "from production_test.station_state import station_lock; "
                  "lock=station_lock(Path(sys.argv[1])); lock.__enter__(); "
                  "print('locked',flush=True); sys.stdin.readline()")
        with subprocess.Popen([sys.executable, "-c", script, str(self.directory / "uut.lock")],
                              cwd=Path(__file__).resolve().parent.parent,
                              stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) as child:
            self.assertEqual(child.stdout.readline().strip(), "locked")
            try:
                with self.assertRaises(uut.RunnerError) as caught:
                    uut.run("prodtest ver", self.config, self.diagnostics, self.fake())
                self.assertEqual(caught.exception.status, "BUSY")
                self.assertFalse(self.opened)
                self.assertFalse((self.directory / "counter.txt").exists())
            finally:
                child.communicate("release\n", timeout=5)
        with state.station_lock(self.directory / "uut.lock"):
            pass
        self.assertTrue((self.directory / "uut.lock").exists())

    def test_counter_persists_between_processes(self):
        script = ("import sys; from production_test.station_state import allocate_id; "
                  "print(allocate_id(sys.argv[1], lambda text: None))")
        for expected in ("0000", "0001", "0002"):
            result = subprocess.run([sys.executable, "-c", script, str(self.directory)],
                                    cwd=Path(__file__).resolve().parent.parent,
                                    capture_output=True, text=True, timeout=5, check=True)
            self.assertEqual(result.stdout.strip(), expected)

    def fake(self, reply=None, error_phase=None):
        test = self
        self.opened = False
        self.closed = False
        self.writes = []
        class Transport:
            def __init__(self, port, deadline, diagnostic):
                test.opened = True
                self.reply = reply
                if error_phase == "open":
                    raise OSError("Port unavailable")

            def ready(self, deadline):
                if error_phase == "ready":
                    raise TimeoutError("No heartbeat")

            def write(self, wire, deadline):
                test.writes.append(wire)
                # State is durable before the submission begins.
                test.assertTrue((test.directory / "counter.txt").exists())
                if error_phase == "write":
                    raise OSError("Disconnected during write")

            def read(self, deadline):
                if error_phase == "read":
                    raise OSError("USB disconnected")
                if self.reply is not None:
                    data, self.reply = self.reply, None
                    return data
                time.sleep(0.001)
                return ""

            def close(self):
                test.closed = True
        return Transport

    def test_one_submission_normalization_and_released_resources(self):
        result = uut.run("prodtest ver", self.config, self.diagnostics,
                         self.fake(frame() + "saluki>"))
        self.assertEqual(result["status"], "OK")
        self.assertEqual(self.writes, ["prodtest ver --request-id 0000 --timeout-ms 25\n"])
        self.assertTrue(self.closed)
        self.assertNotIn("id", result)
        self.assertNotIn("v", result)
        with state.station_lock(self.directory / "uut.lock"):
            pass

    def test_phy_preserves_configured_transport_and_response_margin(self):
        for transport in ("usb", "udp"):
            for margin in (500, 2500):
                with self.subTest(transport=transport, margin=margin), tempfile.TemporaryDirectory() as directory:
                    config = {"transport": transport, "exec_timeout_ms": 10000,
                              "response_margin_ms": margin, "state_dir": directory}
                    with patch.object(uut, "load_config", return_value=config), \
                         patch.object(uut, "exchange", return_value="done") as exchange:
                        self.assertEqual(uut.run("prodtest phy", "/unused", uut.Diagnostics()), "done")
                        self.assertEqual(exchange.call_args.args[1]["transport"], transport)
                        self.assertEqual(exchange.call_args.args[1]["response_margin_ms"], margin)

    def test_timeout_override_sets_wire_and_response_deadline_without_saving(self):
        original = self.config.read_bytes()
        base = self.fake(frame() + "saluki>")
        deadlines = {}
        class Transport(base):
            def ready(self, deadline):
                deadlines["connect"] = deadline
                return super().ready(deadline)

            def write(self, wire, deadline):
                deadlines["write"] = deadline
                return super().write(wire, deadline)

            def read(self, deadline):
                deadlines["read"] = deadline
                return super().read(deadline)

        with patch.object(uut.time, "monotonic", return_value=100.0):
            result = uut.run("prodtest pwm off", self.config, self.diagnostics, Transport, timeout_ms=5000)
        self.assertEqual(result["status"], "OK")
        self.assertEqual(self.writes, ["prodtest pwm off --request-id 0000 --timeout-ms 5000\n"])
        self.assertAlmostEqual(deadlines["connect"], 100.025)
        self.assertAlmostEqual(deadlines["write"], 105.010)
        self.assertEqual(deadlines["write"], deadlines["read"])
        self.assertEqual(self.config.read_bytes(), original)
        uut.run("prodtest pwm off", self.config, self.diagnostics, self.fake(frame("0001") + "saluki>"))
        self.assertEqual(self.writes, ["prodtest pwm off --request-id 0001 --timeout-ms 25\n"])

    def test_overridden_deadline_is_enforced_even_for_a_complete_late_result(self):
        clock = [100.0]
        base = self.fake(frame() + "saluki>")
        class Transport(base):
            def read(self, deadline):
                clock[0] = 100.014  # 3 ms execution + 10 ms margin has expired.
                return super().read(deadline)
        with patch.object(uut.time, "monotonic", side_effect=lambda: clock[0]):
            with self.assertRaises(uut.RunnerError) as caught:
                uut.run("prodtest pwm 1500", self.config, self.diagnostics, Transport, timeout_ms=3)
        self.assertEqual(caught.exception.status, "RESULT_TIMEOUT")
        self.assertEqual(self.writes, ["prodtest pwm 1500 --request-id 0000 --timeout-ms 3\n"])
        self.assertTrue(self.closed)

    def test_timeout_override_bounds_and_invalid_values_before_state_access(self):
        for value in (0, -1, 0x100000000, True, 1.5, "5000"):
            with self.subTest(value=value), self.assertRaises(uut.RunnerError) as caught:
                uut.run("prodtest pwm off", self.config, self.diagnostics, self.fake(), timeout_ms=value)
            self.assertEqual(caught.exception.status, "INVALID_COMMAND")
            self.assertFalse(self.opened)
            self.assertFalse((self.directory / "counter.txt").exists())
        for number, value in enumerate((1, 0xffffffff)):
            uut.run("prodtest pwm off", self.config, self.diagnostics,
                    self.fake(frame(f"{number:04x}") + "saluki>"), timeout_ms=value)
            self.assertEqual(self.writes, [f"prodtest pwm off --request-id {number:04x} --timeout-ms {value}\n"])

    def test_cli_timeout_override_and_validation(self):
        result = {"status": "OK", "command_exit_code": None, "output": "opaque"}
        with patch.object(uut, "run", return_value=result) as run, patch("sys.stdout", io.StringIO()), patch("sys.stderr", io.StringIO()):
            self.assertEqual(uut.main(["--command", "prodtest pwm off", "--timeout-ms", "5000"]), 0)
        self.assertEqual(run.call_args.args[0], "prodtest pwm off")
        self.assertEqual(run.call_args.kwargs["timeout_ms"], 5000)
        for value in ("0", "-1", "+1", "1.5", "1e3", "4294967296", ""):
            stdout = io.StringIO()
            with patch.object(uut, "run") as run, patch("sys.stdout", stdout), patch("sys.stderr", io.StringIO()):
                self.assertEqual(uut.main(["--command", "prodtest pwm off", "--timeout-ms", value]), 1)
                run.assert_not_called()
            self.assertEqual(json.loads(stdout.getvalue())["status"], "INVALID_COMMAND")

    def test_commands_are_forwarded_generically_with_one_metadata_pair(self):
        commands = ["prodtest pwm off", "prodtest pwm 0", "prodtest pwm 1500",
                    "prodtest pwm 999999", "prodtest status", "ver px4guid",
                    'future_module  inspect --label "bench one" --diag']
        for number, command in enumerate(commands):
            identity = f"{number:04x}"
            with self.subTest(command=command):
                result = uut.run(command, self.config, self.diagnostics,
                                 self.fake(frame(identity, output="device result") + "saluki>"))
                self.assertEqual(result["output"], "device result")
                self.assertEqual(self.writes, [f"{command} --request-id {identity} --timeout-ms 25\n"])
                self.assertTrue(self.closed)

    def test_unsupported_operation_is_decided_by_device(self):
        result = uut.run("prodtest future --channel 5", self.config, self.diagnostics,
                         self.fake(frame(status="UNSUPPORTED_COMMAND", output=None,
                                         message="Not implemented on this device") + "saluki>"))
        self.assertEqual(result, uut.failure("UNSUPPORTED_COMMAND", "Not implemented on this device"))
        self.assertEqual(self.writes, ["prodtest future --channel 5 --request-id 0000 --timeout-ms 25\n"])
        self.assertTrue(self.closed)

    def test_generic_command_format_and_complete_wire_limit(self):
        wire = uut.build_command('  future\tcommand "a b"  ', "002a", 100)
        self.assertEqual(wire, 'future\tcommand "a b" --request-id 002a --timeout-ms 100\n')
        suffix = " --request-id 002a --timeout-ms 100"
        command = "x" * (uut.MAX_WIRE_COMMAND_BYTES - len(suffix))
        self.assertEqual(len(uut.build_command(command, "002a", 100).rstrip("\n")), uut.MAX_WIRE_COMMAND_BYTES)
        with self.assertRaises(uut.RunnerError):
            uut.build_command(command + "x", "002a", 100)

    def test_wire_limit_uses_configured_timeout_before_allocating(self):
        suffix = " --request-id 0000 --timeout-ms 25"
        command = "x" * (uut.MAX_WIRE_COMMAND_BYTES - len(suffix))
        result = uut.run(command, self.config, self.diagnostics, self.fake(frame() + "saluki>"))
        self.assertEqual(result["status"], "OK")
        self.assertEqual(len(self.writes[0].rstrip("\n")), uut.MAX_WIRE_COMMAND_BYTES)
        with self.assertRaises(uut.RunnerError) as caught:
            uut.run(command + "x", self.config, self.diagnostics, self.fake())
        self.assertEqual(caught.exception.status, "INVALID_COMMAND")
        self.assertFalse(self.opened)
        self.assertEqual((self.directory / "counter.txt").read_bytes(), b"0001\n")

    def test_state_recovery_and_wrap_through_actual_exchange(self):
        path = self.directory / "counter.txt"
        for saved, identity, next_id in ((None, "0000", b"0001\n"),
                                        (b"corrupt", "0000", b"0001\n"),
                                        (b"ffff\n", "ffff", b"0000\n"),
                                        (b"0000\n", "0000", b"0001\n")):
            with self.subTest(saved=saved):
                if saved is not None:
                    path.write_bytes(saved)
                result = uut.run("prodtest ver", self.config, self.diagnostics,
                                 self.fake(frame(identity) + "saluki>"))
                self.assertEqual(result["status"], "OK")
                self.assertEqual(len(self.writes), 1)
                self.assertIn(f"--request-id {identity} ", self.writes[0])
                self.assertEqual(path.read_bytes(), next_id)
                self.assertTrue(self.closed)

    def test_firmware_busy_is_preserved_and_does_not_queue_or_resend(self):
        result = uut.run("prodtest ver", self.config, self.diagnostics,
                         self.fake(frame(status="BUSY", output=None,
                                         message="Operation already active") + "saluki>"))
        self.assertEqual(result, uut.failure("BUSY", "Operation already active"))
        self.assertEqual(len(self.writes), 1)
        self.assertTrue(self.closed)
        with state.station_lock(self.directory / "uut.lock"):
            pass

    def test_failure_consumes_id_without_resend(self):
        for phase, expected in (("open", "CONNECT_ERROR"), ("ready", "CONNECT_TIMEOUT"),
                                ("write", "LINK_LOST"), ("read", "LINK_LOST"),
                                (None, "RESULT_TIMEOUT")):
            with self.subTest(phase=phase):
                with self.assertRaises(uut.RunnerError) as caught:
                    uut.run("prodtest ver", self.config, self.diagnostics,
                            self.fake(error_phase=phase))
                self.assertEqual(caught.exception.status, expected)
                self.assertLessEqual(len(self.writes), 1)
                self.assertEqual(self.closed, phase != "open")
                with state.station_lock(self.directory / "uut.lock"):
                    pass
        self.assertEqual((self.directory / "counter.txt").read_bytes(), b"0005\n")

    def test_malformed_or_wrong_id_never_succeeds(self):
        for reply, expected in ((frame("ffff") + "saluki>", "RESULT_TIMEOUT"),
                                (uut.TAG + "{bad}\nsaluki>", "PROTOCOL_ERROR"),
                                (frame()[:-1], "RESULT_TIMEOUT"),
                                ("saluki>", "RESULT_TIMEOUT")):
            with self.subTest(expected=expected), self.assertRaises(uut.RunnerError) as caught:
                uut.run("prodtest ver", self.config, self.diagnostics, self.fake(reply))
            self.assertEqual(caught.exception.status, expected)
            self.assertEqual(len(self.writes), 1)
            self.assertTrue(self.closed)

    def test_late_complete_result_cannot_bypass_absolute_deadline(self):
        base = self.fake(frame() + "saluki>")
        class SlowTransport(base):
            def read(self, deadline):
                time.sleep(0.04)
                return super().read(deadline)
        with self.assertRaises(uut.RunnerError) as caught:
            uut.run("prodtest ver", self.config, self.diagnostics, SlowTransport)
        self.assertEqual(caught.exception.status, "RESULT_TIMEOUT")
        self.assertTrue(self.closed)
        self.assertEqual(len(self.writes), 1)

    def test_invalid_commands_never_open_or_allocate(self):
        for command in ("", " \t ", "prodtest ver\n", "prodtest ver\0", "prodtest pwm 0\r",
                        "prodtest ver --request-id 0000", "prodtest pwm 0 --timeout-ms=10",
                        "prodtest pwm off --request-id=0000", 'future "unterminated',
                        "prodtest ver; reboot", "é" * 300, '""', None):
            with self.subTest(command=command), self.assertRaises(uut.RunnerError) as caught:
                uut.run(command, self.config, self.diagnostics, self.fake())
            self.assertEqual(caught.exception.status, "INVALID_COMMAND")
            self.assertFalse(self.opened)
            self.assertFalse((self.directory / "counter.txt").exists())

    def test_configuration_validation(self):
        for config in ({"port": "udp:localhost:14540"}, {"port": "COM3", "exec_timeout_ms": True},
                       {"port": "COM3", "state_dir": "relative"}, {"port": "COM3", "typo": 1}):
            self.config.write_text(json.dumps(config), encoding="utf-8")
            with self.assertRaises(uut.RunnerError) as caught:
                uut.load_config(self.config)
            self.assertEqual(caught.exception.status, "CONFIG_ERROR")

    def test_cli_one_json_and_exit_mapping(self):
        for result in ({"status": "OK", "command_exit_code": None, "output": "opaque"},
                       uut.failure("RESULT_TIMEOUT", "unknown")):
            stdout, stderr = io.StringIO(), io.StringIO()
            with patch.object(uut, "run", return_value=result) as run, patch("sys.stdout", stdout), patch("sys.stderr", stderr):
                code = uut.main(["--command", "prodtest ver"])
            self.assertEqual(code, int(result["status"] != "OK"))
            self.assertEqual(json.loads(stdout.getvalue()), result)
            self.assertEqual(len(stdout.getvalue().splitlines()), 1)
            self.assertEqual(run.call_args.args[1], Path(uut.__file__).resolve().with_name("station.json"))
        for argv in ([], ["--bogus"], ["--command", "prodtest ver", "--request-id", "0000"]):
            stdout = io.StringIO()
            with patch("sys.stdout", stdout), patch("sys.stderr", io.StringIO()):
                self.assertEqual(uut.main(argv), 1)
            self.assertEqual(json.loads(stdout.getvalue())["status"], "INVALID_COMMAND")

    def test_diagnostics_bounded_and_truncation_explicit(self):
        self.diagnostics.add("x" * 50000)
        self.assertEqual(len(self.diagnostics.data), uut.MAX_DIAGNOSTIC_BYTES)
        with patch("sys.stderr", io.StringIO()) as stderr:
            self.diagnostics.emit()
        self.assertIn("truncated", stderr.getvalue())


if __name__ == "__main__":
    unittest.main()
