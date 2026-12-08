"""Deterministic console fixtures for the insertion-tolerant debug UART test."""

from argparse import Namespace
from contextlib import redirect_stderr, redirect_stdout
import io
import json
import os
import string
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from production_test import debug_uart_test as debug


class Clock:
    def __init__(self):
        self.value = 0

    def __call__(self):
        self.value += 0.001
        return self.value


class Console:
    """Model command echo separately from reversetext results and background logs."""

    def __init__(self, *, reply=True, prompt=True, gap=None, damage=False, short_writes=True, echo=True):
        self.pending = bytearray(b"boot message\r\n")
        self.input = bytearray()
        self.sent = bytearray()
        self.read_bytes = bytearray()
        self.commands = []
        self.closed = False
        self.reply, self.prompt, self.gap = reply, prompt, gap
        self.damage, self.short_writes = damage, short_writes
        self.echo = echo

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.closed = True

    @property
    def in_waiting(self):
        return len(self.pending)

    def write(self, data):
        data = bytes(data[:5] if self.short_writes else data)
        self.sent.extend(data)
        self.input.extend(data)
        while b"\n" in self.input:
            line, _, remaining = self.input.partition(b"\n")
            self.input = bytearray(remaining)
            if line:
                self.commands.append(bytes(line))
                if self.echo:
                    self.pending.extend(line + b"\r\n")
                assert line.startswith(debug.COMMAND)
                response = bytes(line[len(debug.COMMAND):])[::-1]
                if self.damage:
                    response = b"!" * len(response)
                if self.gap is not None:
                    response = response[:self.gap] + b"\x1b[31m[WARN inserted]\x1b[0m\r\n" + response[self.gap:]
                if self.reply:
                    self.pending.extend(response + b"\r\n")
            if not line or self.prompt:
                self.pending.extend(b"saluki> \x1b[K")
        return len(data)

    def read(self, size):
        # Fragment escape sequences, commands, data and prompts across reads.
        count = min(size, 7)
        result = bytes(self.pending[:count])
        del self.pending[:count]
        self.read_bytes.extend(result)
        return result


class DebugUartTests(unittest.TestCase):
    def args(self, **overrides):
        values = dict(port="fixture", baud=115200, blocks=2, timeout=1.0, max_receive_bytes=65536)
        values.update(overrides)
        return Namespace(**values)

    def execute(self, port, **overrides):
        events = []
        def record(event, **fields):
            events.append({"event": event, **fields})
        with patch.object(debug.time, "monotonic", side_effect=Clock()):
            summary = debug.run(self.args(**overrides), record, lambda **_: port)
        return summary, events

    def test_fixed_corpus_is_identical_unique_and_unambiguous(self):
        corpus = debug.load_payloads()
        self.assertEqual(corpus, debug.load_payloads())
        self.assertEqual(len(corpus), 320)
        self.assertEqual(sum(map(len, corpus)), 20480)
        self.assertEqual(set(b"".join(corpus)), set(string.ascii_letters.encode() + string.digits.encode()))
        for value in corpus:
            self.assertFalse(debug.is_subsequence(value[::-1], debug.COMMAND + value + b"\r\n"))
        with patch.object(Path, "read_bytes", return_value=b"changed\n"), self.assertRaisesRegex(ValueError, "hash mismatch"):
            debug.load_payloads()
        crlf = debug.CORPUS_PATH.read_bytes().replace(b"\n", b"\r\n")
        with patch.object(Path, "read_bytes", return_value=crlf):
            self.assertEqual(debug.load_payloads(), corpus)

    def test_fragments_partial_writes_and_complete_raw_capture(self):
        port = Console()
        summary, events = self.execute(port)
        self.assertEqual(summary["payload_bytes_each_direction"], 128)
        self.assertEqual(summary["blocks"], 2)
        self.assertTrue(port.closed)
        self.assertEqual(port.commands, [debug.COMMAND + value for value in debug.load_payloads()[:2]])
        captured = b"".join(bytes.fromhex(event["data_hex"]) for event in events if event["event"] == "rx")
        self.assertEqual(captured, port.read_bytes)
        self.assertGreater(summary["nonmatching_filtered_bytes"], 0)

    def test_diagnostics_at_every_payload_boundary(self):
        for gap in range(65):
            with self.subTest(gap=gap):
                self.assertEqual(self.execute(Console(gap=gap), blocks=1)[0]["blocks"], 1)

    def test_every_character_can_have_inserted_text(self):
        payload = debug.load_payloads()[0]
        value = payload[::-1]
        matcher = debug.ResponseMatcher(value)
        for byte in debug.COMMAND + payload + b"\n":
            matcher.feed(b"[log]\r\n" + bytes([byte]))
        self.assertEqual(matcher.phase, "response")
        self.assertEqual(matcher.position, 0)
        for byte in value:
            matcher.feed(b"[log]\r\n" + bytes([byte]))
        matcher.feed(b"\r\n[log]\r\n")
        for byte in debug.PROMPT:
            matcher.feed(bytes([byte]))
        self.assertTrue(matcher.complete)

    def test_command_echo_alone_and_corruption_do_not_pass(self):
        for port in (Console(reply=False), Console(damage=True)):
            with self.subTest(port=port), self.assertRaisesRegex(debug.TestFailure, "block 1/2: timeout"):
                self.execute(port)
            self.assertTrue(port.closed)

    def test_command_echo_cannot_supply_a_missing_or_corrupted_reply_prefix(self):
        # Replay the structure seen in debug-uart-20261208-075443-491435.jsonl.
        # The old matcher accepted both mutants for all 320 captured payloads.
        for payload in debug.load_payloads():
            expected = payload[::-1]
            for damaged in (expected[1:], b"!" + expected[1:]):
                matcher = debug.ResponseMatcher(expected)
                matcher.feed(b" " + debug.COMMAND + payload + b"\r\n" + damaged + b"\r\n" + debug.PROMPT)
                self.assertFalse(matcher.complete, f"accepted damaged reply for {payload!r}")

    def test_diagnostic_letters_cannot_be_combined_into_a_prompt(self):
        payload = debug.load_payloads()[0]
        matcher = debug.ResponseMatcher(payload[::-1])
        matcher.feed(debug.COMMAND + payload + b"\r\n" + payload[::-1] + b"\r\nstatus: link up; kernel info >")
        self.assertFalse(matcher.complete)

    def test_echo_newline_is_required_before_any_response_credit(self):
        payload = debug.load_payloads()[0]
        matcher = debug.ResponseMatcher(payload[::-1])
        matcher.feed(debug.COMMAND + payload)
        self.assertEqual(matcher.phase, "command_echo")
        self.assertEqual(matcher.position, 0)
        matcher.feed(b"\r")
        self.assertEqual(matcher.phase, "command_echo")
        matcher.feed(b"\n")
        self.assertEqual(matcher.phase, "response")
        self.assertEqual(matcher.position, 0)
        matcher.feed(payload[::-1] + b"\r\nsaluki>")
        self.assertTrue(matcher.complete)

    def test_prompt_is_contiguous_and_anchored_but_may_span_reads(self):
        payload = debug.load_payloads()[0]
        prefix = debug.COMMAND + payload + b"\r\n" + payload[::-1]
        for bad in (b"\r\nprefix saluki>", b"\r\nsalu[log]ki>", b"saluki>"):
            matcher = debug.ResponseMatcher(payload[::-1])
            matcher.feed(prefix + bad)
            self.assertFalse(matcher.complete)
        matcher = debug.ResponseMatcher(payload[::-1])
        wire = prefix + b"\r\nstatus: link up; kernel info >\r\n \tsaluki>"
        for byte in wire:
            matcher.feed(bytes([byte]))
        self.assertTrue(matcher.complete)
        self.assertEqual(matcher.skipped, len(wire) - len(payload) - len(debug.PROMPT))

    def test_disabled_shell_echo_fails_with_phase_evidence(self):
        events = []
        port = Console(echo=False)
        with patch.object(debug.time, "monotonic", side_effect=Clock()), \
                self.assertRaisesRegex(debug.TestFailure, "phase=command_echo"):
            debug.run(self.args(blocks=1), lambda event, **fields: events.append((event, fields)), lambda **_: port)
        incomplete = next(fields for event, fields in events if event == "incomplete")
        self.assertEqual(incomplete["phase"], "command_echo")
        self.assertEqual(incomplete["matched"], 0)
        self.assertTrue(port.closed)

    def test_missing_prompt_fails_and_matchers_do_not_share_state(self):
        with self.assertRaisesRegex(debug.TestFailure, "prompt matched"):
            self.execute(Console(prompt=False))
        value = debug.load_payloads()[0][::-1]
        first, second = debug.ResponseMatcher(value), debug.ResponseMatcher(value)
        for matcher in (first, second):
            matcher.feed(debug.COMMAND + value[::-1] + b"\n")
        first.feed(value[:32])
        self.assertEqual(first.position, 32)
        second.feed(value[32:] + debug.PROMPT)
        self.assertFalse(first.complete)
        self.assertFalse(second.complete)

    def test_receive_limit_and_zero_progress_write(self):
        with self.assertRaisesRegex(debug.TestFailure, "receive limit"):
            self.execute(Console(), max_receive_bytes=32)
        port = Console()
        port.write = lambda _: 0
        with self.assertRaisesRegex(debug.TestFailure, "no progress"):
            self.execute(port)
        self.assertTrue(port.closed)

    def test_incremental_ansi_filter(self):
        wire = b"a\x1b[Kb\x1b[31mc\x1b[0md\x1b]title\x07e\x1b]other\x1b\\f\x1b(Bg\x1bPstring\x1b\\h"
        for size in (1, 2, 7, len(wire)):
            ansi = debug.AnsiFilter()
            result = b"".join(ansi.feed(wire[i:i + size]) for i in range(0, len(wire), size))
            self.assertEqual(result, b"abcdefgh")
            self.assertEqual(ansi.state, "text")
        for wire in (b"\x1b[\x00", b"\x1b]" + b"x" * 1024):
            with self.assertRaises(debug.TestFailure):
                debug.AnsiFilter().feed(wire)

    def test_repeat_runs_send_exactly_the_same_bytes(self):
        first, second = Console(), Console()
        self.execute(first)
        self.execute(second)
        self.assertEqual(first.sent, second.sent)

    def test_synchronization_does_not_require_a_quiet_console(self):
        class ChattyConsole(Console):
            def read(self, size):
                if not self.pending:
                    self.pending.extend(b"continuous diagnostic output\r\n")
                return super().read(size)
        self.assertEqual(self.execute(ChattyConsole(), blocks=1)[0]["blocks"], 1)

    def test_cli_logging_disabled_by_default_on_pass_failure_and_interrupt(self):
        summary = {"blocks": 1, "payload_bytes_each_direction": 64, "received_bytes": 200,
                   "nonmatching_filtered_bytes": 129}
        for error, expected_exit in ((None, 0), (debug.TestFailure("timeout"), 1),
                                     (KeyboardInterrupt(), 130)):
            def execute(args, record):
                record("rx", data_hex="616263", text="abc")
                if error is not None:
                    raise error
                return summary
            with self.subTest(error=error), patch.object(debug, "run", side_effect=execute), \
                    patch.object(Path, "open", side_effect=AssertionError("Unexpected file creation")) as opened, \
                    redirect_stdout(io.StringIO()) as out, redirect_stderr(io.StringIO()):
                self.assertEqual(debug.main(["--port", "fixture", "--blocks", "1"]), expected_exit)
                opened.assert_not_called()
                self.assertNotIn("Capture:", out.getvalue())
                if expected_exit == 0:
                    self.assertIn("PASS:", out.getvalue())

    def test_cli_capture_results_and_does_not_overwrite(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "capture.jsonl"
            summary = {"blocks": 1, "payload_bytes_each_direction": 64, "received_bytes": 200,
                       "nonmatching_filtered_bytes": 129}
            with patch.object(debug, "run", return_value=summary), redirect_stdout(io.StringIO()) as out:
                self.assertEqual(debug.main(["--port", "fixture", "--blocks", "1", "--log", str(path)]), 0)
            self.assertIn("PASS:", out.getvalue())
            events = [json.loads(line) for line in path.read_text().splitlines()]
            self.assertEqual(events[0]["corpus_sha256"], debug.CORPUS_SHA256)
            self.assertEqual(events[0]["matcher_version"], 2)
            self.assertEqual(events[-1]["event"], "pass")
            original = path.read_bytes()
            with redirect_stderr(io.StringIO()):
                self.assertEqual(debug.main(["--port", "fixture", "--log", str(path)]), 1)
            self.assertEqual(path.read_bytes(), original)

    def test_invalid_cli_and_failure_verdict(self):
        for extra in (("--blocks", "321"), ("--blocks", "0"), ("--timeout", "nan"), ("--max-receive-bytes", "0")):
            with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                debug.main(["--port", "fixture", *extra])
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "failure.jsonl"
            with patch.object(debug, "run", side_effect=debug.TestFailure("timeout")), \
                    redirect_stderr(io.StringIO()), redirect_stdout(io.StringIO()):
                self.assertEqual(debug.main(["--port", "fixture", "--log", str(path)]), 1)
            self.assertEqual(json.loads(path.read_text().splitlines()[-1])["event"], "fail")

    @unittest.skipUnless(os.name == "posix", "Linux pseudo-terminal serial-backend check")
    def test_pyserial_console_backend(self):
        try:
            import serial
        except ImportError:
            self.skipTest("PySerial not installed")
        import pty
        import select
        import threading
        master, slave = pty.openpty()
        stop = threading.Event()
        errors = []
        def server():
            command = bytearray()
            try:
                while not stop.is_set():
                    if not select.select([master], [], [], 0.01)[0]:
                        continue
                    command.extend(os.read(master, 256))
                    while b"\n" in command:
                        line, _, rest = command.partition(b"\n")
                        command = bytearray(rest)
                        response = b""
                        if line:
                            response = line + b"\r\n" + bytes(line[len(debug.COMMAND):])[::-1] + b"\r\n"
                        response += b"saluki> \x1b[K"
                        while response:
                            sent = os.write(master, response[:11])
                            response = response[sent:]
            except BaseException as exc:
                errors.append(exc)
        thread = threading.Thread(target=server)
        thread.start()
        try:
            summary = debug.run(self.args(port=os.ttyname(slave)), lambda *a, **k: None, serial.Serial)
            self.assertEqual(summary["blocks"], 2)
        finally:
            stop.set()
            thread.join(timeout=2)
            os.close(slave)
            os.close(master)
        self.assertFalse(thread.is_alive())
        self.assertEqual(errors, [])


if __name__ == "__main__":
    unittest.main()
