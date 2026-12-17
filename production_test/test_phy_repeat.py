"""PHY repeat runner checks; no device or optional transport dependencies needed."""

from contextlib import redirect_stdout, redirect_stderr
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from production_test import phy_repeat as phy


class PhyRepeatTests(unittest.TestCase):
    def invoke(self, effects, runs=3):
        stream = io.StringIO()
        with patch.object(phy.uut_command, "run", side_effect=effects) as command:
            with redirect_stdout(io.StringIO()):
                rc = phy.repeat(Path("station.json"), runs, stream)
        return rc, [json.loads(line) for line in stream.getvalue().splitlines()], command

    def test_all_pass_and_shared_api_arguments(self):
        result = {"status": "OK", "command_exit_code": None, "output": "loop=PASS"}
        rc, records, command = self.invoke([result] * 3)
        self.assertEqual(rc, 0)
        self.assertEqual(command.call_count, 3)
        for call in command.call_args_list:
            self.assertEqual(call.args[:2], ("prodtest phy", Path("station.json")))
            self.assertEqual(call.kwargs, {"timeout_ms": 10000})
        self.assertEqual(records[-1]["passed"], 3)
        self.assertEqual(records[-1]["status"], "PASS")

    def test_first_device_failure_stops_without_retry(self):
        ok = {"status": "OK", "output": "loop=PASS"}
        failed = phy.uut_command.failure("PHY_FAILED", "loopback-MAC-RX,err=-84")
        rc, records, command = self.invoke([ok, failed, ok])
        self.assertEqual(rc, 1)
        self.assertEqual(command.call_count, 2)
        self.assertEqual(records[-2]["result"], failed)
        self.assertEqual(records[-1]["passed"], 1)
        self.assertEqual(records[-1]["attempted"], 2)

    def test_transport_timeout_import_and_interrupt_stop(self):
        for error, status in ((phy.uut_command.RunnerError("RESULT_TIMEOUT", "unknown"), "RESULT_TIMEOUT"),
                              (ImportError("pymavlink"), "CONFIG_ERROR"),
                              (KeyboardInterrupt(), "LINK_LOST")):
            with self.subTest(status=status):
                rc, records, command = self.invoke([error])
                self.assertEqual(rc, 1)
                self.assertEqual(command.call_count, 1)
                self.assertEqual(records[-2]["result"]["status"], status)
                self.assertEqual(records[-1]["status"], "FAIL")

    def test_full_trace_retained_beyond_diagnostic_tail(self):
        trace = "PHYDBG begin\n" + "x" * 12000 + "\nPHYDBG end"
        def command(name, station, diagnostics, **kwargs):
            diagnostics.add(trace)
            return {"status": "PHY_FAILED", "output": None, "message": "CRC"}
        rc, records, _ = self.invoke(command)
        self.assertEqual(rc, 1)
        self.assertEqual(records[2]["event"], "diagnostic")
        self.assertEqual(records[2]["text"], trace)
        self.assertEqual(records[2]["run"], 1)

    def test_existing_log_is_never_overwritten_or_submitted(self):
        with tempfile.TemporaryDirectory() as directory:
            log = Path(directory) / "capture.jsonl"
            log.write_text("existing")
            with patch.object(phy.uut_command, "run") as command, redirect_stderr(io.StringIO()):
                self.assertEqual(phy.main(["--log", str(log)]), 1)
                command.assert_not_called()
            self.assertEqual(log.read_text(), "existing")

    def test_invalid_run_count_never_submits(self):
        for count in ("0", "-1", "abc"):
            with self.subTest(count=count), patch.object(phy.uut_command, "run") as command:
                with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                    phy.main(["--runs", count, "--log", "unused.jsonl"])
                command.assert_not_called()


if __name__ == "__main__":
    unittest.main()
