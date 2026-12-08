"""Host verifier regression cases; no serial hardware or third-party imports."""

from argparse import Namespace
from contextlib import redirect_stderr
import io
import os
from pathlib import Path
import unittest
from unittest.mock import patch

from production_test import uart_echo as uart


class Port:
    def __init__(self, *, corrupt=False, duplicate=False, silent=False):
        self.data = bytearray()
        self.corrupt, self.duplicate, self.silent = corrupt, duplicate, silent
        self.closed = False
        self.writes = bytearray()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.closed = True

    def reset_input_buffer(self):
        self.data.clear()

    def write(self, data):
        data = bytes(data[:17])  # Partial host writes are legal.
        self.writes.extend(data)
        if not self.silent:
            self.data.extend(bytes([data[0] ^ 1]) + data[1:] if self.corrupt else data)
            if self.duplicate:
                self.data.extend(b"extra")
        return len(data)

    def read(self, size):
        count = min(size, 13)  # Deliberately fragmented echo reads.
        result = bytes(self.data[:count])
        del self.data[:count]
        return result


class UartEchoTests(unittest.TestCase):
    def args(self, **overrides):
        args = dict(port="fixture", uart="LPUART1", baud=115200, rounds=3,
                    block_size=513, timeout=1.0, station=None)
        args.update(overrides)
        return Namespace(**args)

    def test_patterns_and_fragmented_binary_echo(self):
        port = Port()
        kwargs = {}
        def factory(**settings):
            kwargs.update(settings)
            return port
        self.assertEqual(uart.run(self.args(), factory), 1539)
        self.assertTrue(port.closed)
        self.assertFalse(kwargs["rtscts"])
        self.assertFalse(kwargs["xonxoff"])
        self.assertEqual(kwargs["bytesize"], 8)
        self.assertEqual(kwargs["parity"], "N")
        self.assertEqual(set(uart.payload(0, 513)), set(range(256)))
        self.assertNotEqual(uart.payload(0, 513), uart.payload(1, 513))

    def test_mismatch_and_duplicate_rejected(self):
        for port in (Port(corrupt=True), Port(duplicate=True)):
            with self.subTest(port=port), self.assertRaises(RuntimeError):
                uart.run(self.args(), lambda **_: port)
            self.assertTrue(port.closed)

    def test_timeout_and_zero_write(self):
        port = Port(silent=True)
        with patch.object(uart.time, "monotonic", side_effect=[0, 0, 2]), self.assertRaises(TimeoutError):
            uart.verify_block(port, b"x", 1)
        port.write = lambda _: 0
        with self.assertRaisesRegex(OSError, "no progress"):
            uart.verify_block(port, b"x", 1)

    def test_managed_success_and_cleanup_on_lost_start_ack(self):
        for lose_ack in (False, True):
            calls = []
            def control(command, station):
                calls.append(command)
                self.assertEqual(station, Path("station.json"))
                if command.startswith("prodtest uart start") and lose_ack:
                    raise TimeoutError("start acknowledgment lost")
                return "UART echo: stopped\nActive port: none"
            port = Port()
            if lose_ack:
                with self.assertRaises(TimeoutError):
                    uart.run(self.args(station=Path("station.json")), lambda **_: port, control)
            else:
                uart.run(self.args(station=Path("station.json")), lambda **_: port, control)
            self.assertEqual(calls, ["prodtest uart start LPUART1 --baud 115200", "prodtest uart stop"])
            self.assertTrue(port.closed)

    def test_managed_failure_and_stop_failure_do_not_pass(self):
        for bad_echo, bad_stop in ((True, False), (False, True), (True, True)):
            calls = []
            def control(command, _):
                calls.append(command)
                if command.endswith("stop"):
                    if bad_stop:
                        raise RuntimeError("stop failed")
                    return "UART echo: stopped\nActive port: none"
                return "ready"
            with redirect_stderr(io.StringIO()), self.assertRaises(RuntimeError):
                uart.run(self.args(station=Path("station.json")),
                         lambda **_: Port(corrupt=bad_echo), control)
            self.assertEqual(calls[-1], "prodtest uart stop")

    def test_open_failure_does_not_stop_someone_elses_session(self):
        def factory(**_):
            raise OSError("port unavailable")
        with patch.object(uart, "control_command") as control, self.assertRaises(OSError):
            uart.run(self.args(station=Path("station.json")), factory, control)
        control.assert_not_called()

    def test_cli_reports_verdict_and_manual_cleanup_instruction(self):
        with patch.object(uart, "run", return_value=20480), patch("sys.stdout", new_callable=io.StringIO) as out:
            self.assertEqual(uart.main(["--port", "/dev/ttyACM0"]), 0)
            self.assertIn("PASS:", out.getvalue())
            self.assertIn("prodtest uart stop", out.getvalue())
        with patch.object(uart, "run", side_effect=ValueError("mismatch")), redirect_stderr(io.StringIO()):
            self.assertEqual(uart.main(["--port", "COM5"]), 1)

    def test_invalid_cli_rejected(self):
        for extra in (("--baud", "123"), ("--rounds", "0"), ("--timeout", "nan"),
                      ("--block-size", "99999"), ("--uart", "LPUART1;reboot")):
            with self.subTest(extra=extra), redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                uart.main(["--port", "fixture", *extra])

    @unittest.skipUnless(os.name == "posix", "Linux PTY serial-backend check")
    def test_pyserial_backend_with_real_pty(self):
        try:
            import serial
        except ImportError:
            self.skipTest("PySerial not installed; pure host fixtures still run")
        import pty
        import select
        import threading
        master, slave = pty.openpty()
        stop = threading.Event()
        errors = []

        def echo():
            try:
                while not stop.is_set():
                    if select.select([master], [], [], 0.01)[0]:
                        data = os.read(master, 127)
                        while data:
                            written = os.write(master, data[:19])
                            data = data[written:]
            except BaseException as exc:
                errors.append(exc)

        thread = threading.Thread(target=echo)
        thread.start()
        try:
            args = self.args(port=os.ttyname(slave))
            self.assertEqual(uart.run(args, serial.Serial), 1539)
        finally:
            stop.set()
            thread.join(timeout=2)
            os.close(slave)
            os.close(master)
        self.assertFalse(thread.is_alive())
        self.assertEqual(errors, [])


if __name__ == "__main__":
    unittest.main()
