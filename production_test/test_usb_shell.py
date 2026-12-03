"""Real pymavlink codec and pyserial boundary tests; no DUT required."""

import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

import serial
from pymavlink.dialects.v20 import common as mav

from production_test.usb_shell import UsbShell
from production_test.mavlink_shell import MavlinkSerialPort
from production_test.uut_command import Diagnostics, RunnerError, exchange


def heartbeat(sender):
    return mav.MAVLink_heartbeat_message(mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_PX4,
                                         0, 0, 0, 3).pack(sender)


def shell_packets(sender, text, device=10):
    raw = text.encode("ascii")
    return b"".join(mav.MAVLink_serial_control_message(device, mav.SERIAL_CONTROL_FLAG_REPLY,
                    0, 0, len(block), list(block) + [0] * (70 - len(block))).pack(sender)
                    for offset in range(0, len(raw), 70) for block in (raw[offset:offset + 70],))


class SerialFixture:
    def __init__(self, *args, **kwargs):
        self.source = mav.MAVLink(None, srcSystem=1, srcComponent=1)
        self.foreign = mav.MAVLink(None, srcSystem=2, srcComponent=1)
        self.decoder = mav.MAVLink(None)
        self.pending = bytearray(heartbeat(self.source))
        self.closed = False
        self.messages = []
        self.commands = []
        self.line = ""

    @property
    def in_waiting(self):
        return len(self.pending)

    def inWaiting(self):
        return self.in_waiting

    def read(self, size):
        raw = bytes(self.pending[:size])
        del self.pending[:size]
        return raw

    def write(self, raw):
        for message in self.decoder.parse_buffer(raw) or []:
            self.messages.append(message)
            if message.get_type() != "SERIAL_CONTROL" or message.count == 0:
                continue
            self.line += bytes(message.data[:message.count]).decode("ascii")
            while "\n" in self.line:
                line, self.line = self.line.split("\n", 1)
                self.commands.append(line)
                if not line:
                    text = "saluki> \x1b[K"
                else:
                    identity = re.search(r"--request-id ([0-9a-f]{4})", line).group(1)
                    text = '@PT_RESULT ' + json.dumps({"v": 1, "id": identity, "status": "OK",
                            "command_exit_code": None, "output": "opaque fixture output\n"}) + '\nsaluki> '
                    # These packets must never reach the protocol parser.
                    self.pending.extend(shell_packets(self.foreign, "@PT_RESULT {bad}\n"))
                    self.pending.extend(shell_packets(self.source, "@PT_RESULT {bad}\n", device=9))
                self.pending.extend(shell_packets(self.source, text))
        return len(raw)

    def close(self):
        self.closed = True


class UsbTests(unittest.TestCase):
    def test_non_identity_commands_use_the_same_real_codec_exchange(self):
        for command in ("prodtest pwm off", "prodtest pwm 1500", "future_module inspect --channel 3"):
            with self.subTest(command=command):
                wire = SerialFixture()
                with patch.object(serial, "Serial", return_value=wire):
                    result = exchange(command, {"port": "COM3", "connect_timeout_ms": 100,
                                               "exec_timeout_ms": 100, "response_margin_ms": 50},
                                      "002a", Diagnostics())
                self.assertEqual(result["status"], "OK")
                self.assertEqual(wire.commands, ["", f"{command} --request-id 002a --timeout-ms 100"])
                self.assertTrue(wire.closed)

    def test_upstream_shell_methods_are_used(self):
        wire = SerialFixture()
        original_write = MavlinkSerialPort.write
        original_receive = MavlinkSerialPort._recv
        original_close = MavlinkSerialPort.close
        with (patch.object(serial, "Serial", return_value=wire),
              patch.object(MavlinkSerialPort, "write", autospec=True, side_effect=original_write) as write,
              patch.object(MavlinkSerialPort, "_recv", autospec=True, side_effect=original_receive) as receive,
              patch.object(MavlinkSerialPort, "close", autospec=True, side_effect=original_close) as close):
            result = exchange("prodtest ver", {"port": "COM3", "connect_timeout_ms": 100,
                               "exec_timeout_ms": 100, "response_margin_ms": 50},
                              "002a", Diagnostics())
        self.assertEqual(result["status"], "OK")
        self.assertEqual(write.call_count, 2)  # Readiness newline, then one request.
        self.assertGreater(receive.call_count, 0)
        close.assert_called_once()

    def test_real_codec_exchange_filters_target_and_device_and_releases_shell(self):
        wire = SerialFixture()
        diagnostics = Diagnostics()
        with patch.object(serial, "Serial", return_value=wire) as factory:
            result = exchange("prodtest ver", {"port": "COM3", "connect_timeout_ms": 100,
                               "exec_timeout_ms": 100, "response_margin_ms": 50},
                              "002a", diagnostics)
        self.assertEqual(result["status"], "OK")
        self.assertEqual(result["output"], "opaque fixture output\n")
        self.assertTrue(wire.closed)
        factory.assert_called_once()
        self.assertEqual(factory.call_args.args[0], "COM3")
        self.assertEqual(wire.commands, ["", "prodtest ver --request-id 002a --timeout-ms 100"])
        messages = [m for m in wire.messages if m.get_type() == "SERIAL_CONTROL"]
        self.assertTrue(all(m.device == 10 for m in messages))
        self.assertEqual(messages[-1].count, 0)
        self.assertEqual(messages[-1].flags, 0)

    def test_fragmentation_and_no_reconnect_on_partial_write(self):
        wire = SerialFixture()
        with patch.object(serial, "Serial", return_value=wire):
            shell = UsbShell("COM3", time.monotonic() + 1, lambda text: None)
        self.assertFalse(shell.mav.autoreconnect)
        shell.ready(time.monotonic() + 1)
        shell.write("x" * 150, time.monotonic() + 1)
        messages = [m for m in wire.messages if m.get_type() == "SERIAL_CONTROL" and m.count]
        self.assertEqual([m.count for m in messages[-3:]], [70, 70, 10])
        with patch.object(wire, "write", return_value=0):
            with self.assertRaisesRegex(OSError, "Partial"):
                shell.write("x", time.monotonic() + 1)
        with patch.object(wire, "write", side_effect=serial.SerialTimeoutException()):
            with self.assertRaises(TimeoutError):
                shell.write("x", time.monotonic() + 1)
        shell.close()
        self.assertTrue(wire.closed)

    def test_disconnect_in_multiframe_write_stops_without_reconnect(self):
        wire = SerialFixture()
        with patch.object(serial, "Serial", return_value=wire) as factory:
            shell = UsbShell("COM3", time.monotonic() + 1, lambda text: None)
            shell.ready(time.monotonic() + 1)
            with (patch.object(shell.mav, "reset") as reconnect,
                  patch.object(wire, "write", side_effect=serial.SerialException("USB lost")) as write):
                with self.assertRaisesRegex(OSError, "USB lost"):
                    shell.write("x" * 150, time.monotonic() + 1)
                write.assert_called_once()
                reconnect.assert_not_called()
            shell.close()
        factory.assert_called_once()
        self.assertTrue(wire.closed)

    def test_initial_write_failure_closes_port_without_reconnect(self):
        wire = SerialFixture()
        with (patch.object(serial, "Serial", return_value=wire) as factory,
              patch.object(wire, "write", side_effect=serial.SerialException("USB lost")) as write):
            with self.assertRaisesRegex(OSError, "USB lost"):
                UsbShell("COM3", time.monotonic() + 1, lambda text: None)
        factory.assert_called_once()
        write.assert_called_once()
        self.assertTrue(wire.closed)

    def test_read_disconnect_returns_link_lost_without_resubmission(self):
        wire = SerialFixture()
        original_read = wire.read

        def read(size):
            if any(wire.commands):
                raise serial.SerialException("USB read lost")
            return original_read(size)

        with (patch.object(serial, "Serial", return_value=wire) as factory,
              patch.object(wire, "read", side_effect=read)):
            with self.assertRaises(RunnerError) as caught:
                exchange("prodtest ver", {"port": "COM3", "connect_timeout_ms": 100,
                          "exec_timeout_ms": 100, "response_margin_ms": 50},
                         "002a", Diagnostics())
        self.assertEqual(caught.exception.status, "LINK_LOST")
        self.assertEqual(wire.commands, ["", "prodtest ver --request-id 002a --timeout-ms 100"])
        factory.assert_called_once()
        self.assertTrue(wire.closed)

    def test_expired_deadline_closes_without_release_write(self):
        wire = SerialFixture()
        with patch.object(serial, "Serial", return_value=wire):
            shell = UsbShell("COM3", time.monotonic() + 1, lambda text: None)
        shell.ready(time.monotonic() + 1)
        shell.deadline = time.monotonic() - 1
        with patch.object(wire, "write") as write:
            shell.close()
        write.assert_not_called()
        self.assertTrue(wire.closed)

    def test_no_heartbeat_and_shell_readiness_use_connection_deadline(self):
        for heartbeat_present in (False, True):
            wire = SerialFixture()
            if not heartbeat_present:
                wire.pending.clear()
            # Suppress outgoing packet responses to model an unready shell.
            with patch.object(wire, "write", side_effect=lambda data: len(data)), patch.object(serial, "Serial", return_value=wire):
                started = time.monotonic()
                shell = UsbShell("COM3", started + 0.03, lambda text: None)
                try:
                    with self.assertRaises(TimeoutError):
                        shell.ready(started + 0.03)
                    self.assertLess(time.monotonic() - started, 0.25)
                finally:
                    shell.close()
                self.assertTrue(wire.closed)

    @unittest.skipIf(os.name == "nt", "POSIX pseudo-terminal test; codec tests run on both systems")
    def test_relocated_cli_process_with_real_serial_and_json_stdout(self):
        import pty
        import select
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            installed = directory / "installed"
            installed.mkdir()
            for name in ("uut_command.py", "station_state.py", "usb_shell.py", "mavlink_shell.py"):
                shutil.copyfile(Path(__file__).with_name(name), installed / name)
            master, slave = pty.openpty()
            self.addCleanup(os.close, master)
            self.addCleanup(os.close, slave)
            (installed / "station.json").write_text(json.dumps({
                "port": os.ttyname(slave), "state_dir": str(directory / "state"),
                "connect_timeout_ms": 500}), encoding="utf-8")
            stop = threading.Event()
            commands, errors = [], []

            def board():
                encoder = mav.MAVLink(None, srcSystem=1, srcComponent=1)
                decoder = mav.MAVLink(None)
                decoder.robust_parsing = True
                line = ""
                try:
                    while not stop.is_set():
                        os.write(master, heartbeat(encoder))
                        if not select.select([master], [], [], 0.02)[0]:
                            continue
                        for message in decoder.parse_buffer(os.read(master, 4096)) or []:
                            if message.get_type() != "SERIAL_CONTROL" or message.count == 0:
                                continue
                            line += bytes(message.data[:message.count]).decode("ascii")
                            while "\n" in line:
                                command, line = line.split("\n", 1)
                                if not command:
                                    text = "saluki> "
                                else:
                                    commands.append(command)
                                    identity = re.search(r"--request-id ([0-9a-f]{4})", command).group(1)
                                    text = '@PT_RESULT ' + json.dumps({"v": 1, "id": identity,
                                        "status": "OK", "command_exit_code": None,
                                        "output": "unparsed board text\n"}) + "\nsaluki> "
                                os.write(master, shell_packets(encoder, text))
                except Exception as exc:
                    errors.append(exc)

            thread = threading.Thread(target=board, daemon=True)
            thread.start()
            try:
                result = subprocess.run([sys.executable, str(installed / "uut_command.py"),
                                         "--command", "prodtest ver"], cwd=directory,
                                        capture_output=True, text=True, timeout=5)
            finally:
                stop.set()
                thread.join(timeout=2)
            self.assertFalse(errors)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual(json.loads(result.stdout), {"status": "OK", "command_exit_code": None,
                                                        "output": "unparsed board text\n"})
            self.assertEqual(len(result.stdout.splitlines()), 1)
            self.assertEqual(commands, ["prodtest ver --request-id 0000 --timeout-ms 10000"])
            self.assertEqual((directory / "state" / "counter.txt").read_text(), "0001\n")


if __name__ == "__main__":
    unittest.main()
