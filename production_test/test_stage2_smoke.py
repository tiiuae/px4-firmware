"""Stage 2 development-script regressions; no USB or third-party packages."""

import io
import json
import unittest
from unittest.mock import patch

from production_test import test_stage2_usb as smoke


def diagnostic_line(request_id):
    return (f"@PT_DIAG id={request_id}, shell_tasks=1, heap_free_bytes=10000, "
            "heap_largest_free_bytes=9000, heap_used_start_bytes=1000, "
            "heap_used_end_bytes=1000, heap_used_delta_bytes=0, heap_peak_used_bytes=1200, "
            "stack_size_bytes=1936, stack_used_bytes=1000, stack_free_bytes=936\n")


class SmokeTests(unittest.TestCase):
    def test_complete_run_with_and_without_prompt_prefixes(self):
        identity = "PX4GUID: 0011000000000000000059ed66281d44c27b\n"
        for prefix, diag in (("", False), ("saluki> ", False), ("saluki> saluki> ", False),
                             ("saluki> ", True)):
            with self.subTest(prefix=prefix, diag=diag):
                responses = [identity, identity + "prodtest ver: OK, shell_tasks=1\n",
                             "".join(f"{topic} : not published\n" for topic in
                                     ("sensor_accel", "sensor_gyro", "sensor_mag", "sensor_baro"))]
                outcomes = [("fff0", "OK"), ("fff1", "INVALID_COMMAND"),
                            ("fff2", "INVALID_COMMAND"), ("fff3", "INVALID_COMMAND"),
                            ("fff4", "INVALID_COMMAND"), (None, "INVALID_COMMAND"),
                            (None, "INVALID_COMMAND"), ("fff8", "UNSUPPORTED_COMMAND"),
                            ("0000", "OK"), ("0001", "OK")]
                for request_id, status in outcomes:
                    result = dict(v=1, id=request_id, status=status,
                                  command_exit_code=None, output=identity if status == "OK" else None)
                    if status != "OK":
                        result["message"] = "Rejected."
                    text = '@PT_RESULT ' + json.dumps(result) + '\n'
                    if diag and status == "OK":
                        text += diagnostic_line(request_id)
                    responses.append(text)
                # NSH can prefix every output line with a prompt, and uses CRLF.
                responses = ['\r\n'.join(prefix + line for line in text.splitlines())
                             + '\r\nsaluki>' for text in responses]
                stdout, stderr = io.StringIO(), io.StringIO()
                with patch.object(smoke, "run_command", side_effect=responses) as run, \
                        patch("sys.argv", ["smoke", "--port", "fixture", "--rounds", "2"] + (["--diag"] if diag else [])), \
                        patch("sys.stdout", stdout), patch("sys.stderr", stderr):
                    self.assertEqual(smoke.main(), 0, stderr.getvalue())
                self.assertEqual(run.call_count, 13)
                for call in run.call_args_list:
                    command = call.args[0]
                    self.assertEqual(command.endswith(" --diag"), diag and (
                        "--request-id fff0" in command or "--request-id 000" in command))
                self.assertIn("PASS: Stage 2 USB smoke checks completed.", stdout.getvalue())

    def test_diagnostic_validation(self):
        line = diagnostic_line("0001")
        smoke.check_diagnostics(line, "0001")
        smoke.check_diagnostics(line.replace("stack_size_bytes=1936, stack_used_bytes=1000, stack_free_bytes=936",
                                             "stack_monitoring=unavailable"), "0001")
        smoke.check_diagnostics(line.replace("heap_used_delta_bytes=0", "heap_used_delta_bytes=-64"), "0001")
        for bad in ("", line + line, line.replace("id=0001", "id=0002"),
                    line.replace(", heap_peak_used_bytes=1200", ""),
                    line.replace("heap_used_delta_bytes=0", "heap_used_delta_bytes=oops")):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                smoke.check_diagnostics(bad, "0001")

    def test_tag_inside_echo_or_log_is_not_a_result(self):
        for text in ('prodtest ver --request-id 0000 @PT_RESULT {}\n',
                     'log: @PT_RESULT {}\n'):
            with self.subTest(text=text), self.assertRaisesRegex(ValueError, "exactly one tagged result"):
                smoke.check_result(text, "0000", "OK", "PX4GUID: example\n")


if __name__ == "__main__":
    unittest.main()
