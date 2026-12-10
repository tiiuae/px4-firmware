"""Exercise the complete CLI/ctypes/process path with an injected native SDK.

CTest builds the shared fixture outside the source tree and supplies its path.
The fixture cannot access USB, and exits abnormally if native close is called.
"""
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest


@unittest.skipUnless(os.environ.get("ICP_SDK_FIXTURE"), "run through prodtest CTest for native fixture")
class NativeTests(unittest.TestCase):
    def run_cli(self, fault=None, extra=()):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "trace.txt"
            environment = dict(os.environ, ICP_FIXTURE_TRACE=str(path), ICP_FIXTURE_FAULT=fault or "")
            result = subprocess.run(
                [sys.executable, "-m", "production_test.can_echo", "--library", environment["ICP_SDK_FIXTURE"],
                 "--rounds", "1", "--timeout", ".1", *extra],
                env=environment, capture_output=True, text=True, timeout=15,
                cwd=Path(__file__).resolve().parents[1])
            trace = path.read_text() if path.exists() else ""
        self.assertNotIn("UNSAFE_CLOSE", trace)
        return result, trace

    def test_pass_requires_safe_shutdown(self):
        result, trace = self.run_cli()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("PASS: CAN1 12 frames; CAN3 12 frames", result.stdout)
        self.assertTrue(trace.endswith("disable 1\ndisable 2\n"), trace)

    def test_reported_ack_event_is_decoded_and_cleaned_up(self):
        result, trace = self.run_cli("event")
        self.assertEqual(result.returncode, 1, result.stderr)
        self.assertNotIn("PASS:", result.stdout)
        for text in ("ACK error", "status=0x0000075B", "TEC=96", "REC=0", "warning=True"):
            self.assertIn(text, result.stderr)
        self.assertNotIn("unexpected response", result.stderr)
        self.assertTrue(trace.endswith("disable 1\ndisable 2\n"), trace)

    def test_native_crash_is_a_failed_test(self):
        result, _ = self.run_cli("crash")
        self.assertEqual(result.returncode, 1, result.stderr)
        self.assertIn("SDK worker terminated unexpectedly", result.stderr)
        self.assertIn("cleanup failed", result.stderr)
        self.assertNotIn("PASS:", result.stdout)

    def test_partial_configuration_still_disables_both_ports(self):
        result, trace = self.run_cli("configure")
        self.assertEqual(result.returncode, 1, result.stderr)
        self.assertNotIn("PASS:", result.stdout)
        self.assertTrue(trace.endswith("disable 1\ndisable 2\n"), trace)

    def test_cleanup_error_prevents_pass(self):
        result, trace = self.run_cli("cleanup")
        self.assertEqual(result.returncode, 1, result.stderr)
        self.assertIn("cleanup failed", result.stderr)
        self.assertNotIn("PASS:", result.stdout)
        self.assertTrue(trace.endswith("disable 1\ndisable 2\n"), trace)

    def test_list_does_not_change_ports(self):
        result, trace = self.run_cli(extra=("--list",))
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("BID=0x62CFA9CB", result.stdout)
        self.assertEqual(trace, "")

    def test_ctrl_c_during_native_call_still_disables_both_ports(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "trace.txt"
            environment = dict(os.environ, ICP_FIXTURE_TRACE=str(path), ICP_FIXTURE_FAULT="slow")
            process = subprocess.Popen(
                [sys.executable, "-m", "production_test.can_echo", "--library", environment["ICP_SDK_FIXTURE"],
                 "--rounds", "1"], env=environment, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                text=True, cwd=Path(__file__).resolve().parents[1])
            try:
                deadline = time.monotonic() + 5
                while not path.exists() or "receive 1" not in path.read_text():
                    self.assertIsNone(process.poll(), "CLI exited before receive")
                    self.assertLess(time.monotonic(), deadline, "native receive was not reached")
                    time.sleep(.005)
                process.send_signal(signal.SIGINT)
                output, errors = process.communicate(timeout=10)
                self.assertEqual(process.returncode, 130, errors)
                self.assertNotIn("PASS:", output)
                trace = path.read_text()
                self.assertNotIn("UNSAFE_CLOSE", trace)
                self.assertTrue(trace.endswith("disable 1\ndisable 2\n"), trace)
            finally:
                if process.poll() is None:
                    process.kill()
                process.communicate(timeout=5)


if __name__ == "__main__":
    unittest.main()
