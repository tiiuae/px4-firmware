"""PWM loop harness regressions; no USB or third-party packages."""

import io
import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

from production_test import test_pwm_loop as smoke


def response(output="opaque fixture output\n", stderr="status=OK elapsed_ms=120.0\n", code=0):
    result = {"status": "OK", "command_exit_code": None, "output": output}
    return subprocess.CompletedProcess([], code, json.dumps(result) + "\n", stderr)


class RepeatedCliTests(unittest.TestCase):
    def setUp(self):
        self.sleep = self.enterContext(patch.object(smoke.time, "sleep"))

    def run_main(self, args, **run_options):
        stdout, stderr = io.StringIO(), io.StringIO()
        with (patch.object(smoke.subprocess, "run", **run_options) as run,
              patch("sys.stdout", stdout), patch("sys.stderr", stderr)):
            code = smoke.main(args)
        return code, stdout.getvalue(), stderr.getvalue(), run

    def test_batch_uses_actual_entrypoint_once_per_sample_and_summarizes(self):
        code, stdout, stderr, run = self.run_main(["--rounds", "3", "--label", "heartbeat-1hz"],
                                                 return_value=response())
        self.assertEqual(code, 0, stderr)
        self.assertEqual(run.call_count, 6)
        for index, call in enumerate(run.call_args_list):
            self.assertEqual(call.args[0], [smoke.sys.executable, str(smoke.ENTRYPOINT),
                                            "--command", smoke.PWM_COMMANDS[index % 2]])
            self.assertEqual(call.kwargs["timeout"], 20)
            self.assertFalse(call.kwargs["check"])
        self.assertIn("heartbeat-1hz", stdout)
        self.assertIn("PASS command 6/6: prodtest pwm off", stdout)
        self.assertEqual(self.sleep.call_count, 5)
        self.sleep.assert_called_with(1)
        self.assertIn("Runner internal elapsed: n=6", stdout)
        self.assertIn("Subsequent runner internal elapsed: n=5", stdout)
        self.assertIn("First call:", stdout)

    def test_single_sample_and_log(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "batch.log"
            code, stdout, stderr, run = self.run_main(["--rounds", "1", "--log", str(path)],
                                                     return_value=response())
            self.assertEqual(code, 0, stderr)
            self.assertEqual(path.read_text(encoding="utf-8"), stdout)
            self.assertEqual(run.call_count, 2)
            self.assertIn("Subsequent", stdout)
            code, _, stderr, run = self.run_main(["--log", str(path)], return_value=response())
            self.assertEqual(code, 1)
            run.assert_not_called()
            self.assertIn("no calls made", stderr)

    def test_commands_alternate_with_one_second_between_calls(self):
        events = []

        def execute(command, **kwargs):
            events.append(command[-1])
            return response(command[-1])

        self.sleep.side_effect = lambda seconds: events.append(("wait", seconds))
        code, stdout, stderr, run = self.run_main(["--rounds", "2"], side_effect=execute)
        self.assertEqual(code, 0, stderr)
        self.assertEqual(events, ["prodtest pwm 1500", ("wait", 1), "prodtest pwm off",
                                  ("wait", 1), "prodtest pwm 1500", ("wait", 1), "prodtest pwm off"])
        self.assertEqual(run.call_count, 4)
        self.assertIn("No electrical acceptance decision made", stdout)

    def test_off_failure_stops_before_another_cycle(self):
        failed = subprocess.CompletedProcess([], 1, json.dumps({
            "status": "OPERATION_FAILED", "command_exit_code": None,
            "output": None, "message": "restore failed"}) + "\n", "status=OPERATION_FAILED elapsed_ms=25.0\n")
        code, _, stderr, run = self.run_main(["--rounds", "100"],
                                            side_effect=[response("on"), failed])
        self.assertEqual(code, 1)
        self.assertEqual(run.call_count, 2)
        self.sleep.assert_called_once_with(1)
        self.assertIn("stopped without retry", stderr)

    def test_command_timestamps_and_monotonic_wait_measurement(self):
        # On: 200 ms; logging: 100 ms; wait: 1000 ms; preparation: 100 ms;
        # off: 200 ms. The completion-to-start gap includes logging/preparation.
        with patch.object(smoke.time, "monotonic", side_effect=[10, 10.2, 10.3, 11.3, 11.4, 11.6]):
            code, stdout, stderr, run = self.run_main(["--rounds", "1"], return_value=response())
        self.assertEqual(code, 0, stderr)
        self.assertEqual(run.call_count, 2)
        self.sleep.assert_called_once_with(1)
        self.assertEqual(stdout.count("Host launch UTC:"), 2)
        self.assertEqual(stdout.count("Host completion UTC:"), 2)
        self.assertIn("Inter-command wait: requested=1000 ms measured=1000.0 ms", stdout)
        self.assertIn("Host start-to-start interval: 1400.0 ms", stdout)
        self.assertIn("Host previous completion-to-start gap: 1200.0 ms", stdout)
        self.assertEqual(stdout.count("Host process elapsed: 200.0 ms"), 2)

    def test_failure_result_stops_without_retry(self):
        failed = subprocess.CompletedProcess([], 1, json.dumps({
            "status": "CONNECT_ERROR", "command_exit_code": None,
            "output": None, "message": "USB absent"}) + "\n", "status=CONNECT_ERROR elapsed_ms=25.0\n")
        code, stdout, stderr, run = self.run_main(["--rounds", "100"], return_value=failed)
        self.assertEqual(code, 1)
        run.assert_called_once()
        self.assertIn("CONNECT_ERROR", stdout)
        self.assertIn("stopped without retry", stderr)
        self.assertNotIn("PASS:", stdout)

    def test_changed_output_for_same_command_stops_at_third_call(self):
        code, _, stderr, run = self.run_main(["--rounds", "100"],
                                            side_effect=[response("on"), response("off"), response("changed")])
        self.assertEqual(code, 1)
        self.assertEqual(run.call_count, 3)
        self.assertIn("Output changed", stderr)

    def test_expected_failure_is_single_shot_with_strict_exit_and_payload(self):
        value = {"status": "LINK_LOST", "command_exit_code": None,
                 "output": None, "message": "outcome unknown"}
        diagnostic = "status=LINK_LOST elapsed_ms=25.0\n"
        failed = subprocess.CompletedProcess([], 1, json.dumps(value) + "\n", diagnostic)
        code, stdout, stderr, run = self.run_main(
            ["--rounds", "1", "--expect-status", "LINK_LOST"], return_value=failed)
        self.assertEqual(code, 0, stderr)
        run.assert_called_once()
        self.assertIn("no production PASS implied", stdout)
        self.assertIn("Process overhead estimate", stdout)
        for changes, exit_code in (({}, 0), ({"output": "partial"}, 1),
                                    ({"message": ""}, 1), ({"message": "x" * 513}, 1),
                                    ({"command_exit_code": 0}, 1), ({"status": "OK"}, 1)):
            with self.subTest(changes=changes, exit_code=exit_code), self.assertRaises(ValueError):
                smoke.check_response(json.dumps(value | changes), diagnostic, exit_code, "LINK_LOST")
        code, _, _, run = self.run_main(
            ["--rounds", "1", "--expect-status", "CONNECT_TIMEOUT"], return_value=failed)
        self.assertEqual(code, 1)
        run.assert_called_once()

    def test_timeout_logs_partial_response_and_never_resends(self):
        timeout = subprocess.TimeoutExpired(["fixture"], 0.1, output=b'{"status":', stderr=b"partial diagnostic")
        code, stdout, stderr, run = self.run_main(["--rounds", "100", "--process-timeout", "0.1"],
                                                 side_effect=timeout)
        self.assertEqual(code, 1)
        run.assert_called_once()
        self.assertIn("Partial stdout", stdout)
        self.assertIn("partial diagnostic", stdout)
        self.assertIn("outcome may be unknown", stderr)

    def test_invalid_cli_result_is_not_success(self):
        valid = response()
        invalid = ["", valid.stdout + valid.stdout, "\n" + valid.stdout,
                   '{"status":"OK","status":"OK"}',
                   json.dumps({"status": "OK", "command_exit_code": 0, "output": "text"}),
                   json.dumps({"status": "OK", "command_exit_code": None, "output": None}),
                   json.dumps({"status": "OK", "command_exit_code": None, "output": "text", "v": 1})]
        for text in invalid:
            with self.subTest(text=text), self.assertRaises(ValueError):
                smoke.check_response(text, valid.stderr, 0)
        for stderr in ("", "status=OK elapsed_ms=nan\n", valid.stderr * 2,
                       "status=LINK_LOST elapsed_ms=1.0\n"):
            with self.subTest(stderr=stderr), self.assertRaises(ValueError):
                smoke.check_response(valid.stdout, stderr, 0)
        with self.assertRaises(ValueError):
            smoke.check_response(valid.stdout, valid.stderr, 1)

    def test_invalid_arguments_never_launch_a_process(self):
        for args in (["--rounds", "0"], ["--rounds", "60001"],
                     ["--expect-status", "LINK_LOST"],
                     ["--process-timeout", "0"], ["--process-timeout", "nan"]):
            with self.subTest(args=args), patch.object(smoke.subprocess, "run") as run, patch("sys.stderr", io.StringIO()):
                with self.assertRaises(SystemExit) as caught:
                    smoke.main(args)
                self.assertEqual(caught.exception.code, 2)
                run.assert_not_called()

    def test_statistics(self):
        self.assertEqual(smoke.timing_summary([400, 100, 300, 200]),
                         "n=4 min=100.0 mean=250.0 median=250.0 p95=400.0 max=400.0 ms")

    def test_real_fresh_processes_with_a_controlled_cli_fixture(self):
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            entrypoint = directory / "uut_command.py"
            entrypoint.write_text(
                "import json, os, sys\n"
                "from pathlib import Path\n"
                "assert sys.argv[1] == '--command'\n"
                "assert sys.argv[2] in ('prodtest pwm 1500', 'prodtest pwm off')\n"
                "with Path(__file__).with_name('calls.txt').open('a') as log:\n"
                "    print(os.getpid(), file=log)\n"
                "print(json.dumps({'status':'OK','command_exit_code':None,'output':sys.argv[2]}))\n"
                "print('status=OK elapsed_ms=0.1', file=sys.stderr)\n", encoding="utf-8")
            stdout = io.StringIO()
            with patch("sys.stdout", stdout):
                self.assertEqual(smoke.main(["--rounds", "2", "--entrypoint", str(entrypoint)]), 0)
            calls = (directory / "calls.txt").read_text().splitlines()
            self.assertEqual(len(calls), 4)
            self.assertNotEqual(calls[0], calls[1])
            self.assertIn("PASS command 4/4: prodtest pwm off", stdout.getvalue())


if __name__ == "__main__":
    unittest.main()
