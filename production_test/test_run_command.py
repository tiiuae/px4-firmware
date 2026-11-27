"""Transport simulations; no USB hardware or third-party packages required."""

import importlib
import io
import sys
import types
import unittest
from unittest.mock import MagicMock, patch

from production_test.run_command import _read_command_response, main, run_command


class CommandTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        serial = types.ModuleType("serial")
        serial.Serial = MagicMock()
        serial.SerialException = type("SerialException", (Exception,), {})
        serial.tools = types.ModuleType("serial.tools")
        serial.tools.list_ports = types.ModuleType("serial.tools.list_ports")
        serial.tools.list_ports.comports = MagicMock()
        pymavlink = types.ModuleType("pymavlink")
        pymavlink.mavutil = MagicMock()
        modules = {"serial": serial, "serial.tools": serial.tools,
                   "serial.tools.list_ports": serial.tools.list_ports,
                   "pymavlink": pymavlink}
        module_patch = patch.dict(sys.modules, modules)
        module_patch.start()
        cls.addClassCleanup(module_patch.stop)
        cls.comm = importlib.import_module("production_test.saluki_comm")
        cls.shell = importlib.import_module("production_test.mavlink_shell")

    def setUp(self):
        self.wire = MagicMock()
        self.wire.wait_heartbeat.return_value = object()
        self.responses = []
        self.no_command_reply = False
        self.startup_prompts = 1
        self.pending_input = ""

        def send(device, flags, timeout, baud, count, data):
            if count:
                self.pending_input += bytes(data[:count]).decode("ascii")
                while "\n" in self.pending_input:
                    command, self.pending_input = self.pending_input.split("\n", 1)
                    if not command:
                        text = "saluki>" * self.startup_prompts
                    elif self.no_command_reply:
                        continue
                    elif command.startswith("echo "):
                        # Include NSH's input echo; it must not be mistaken for
                        # the marker printed when the echo command executes.
                        text = command + "\r\n" + command[5:] + "\r\nsaluki>"
                    else:
                        text = "firmware version output\nsaluki>"
                    self.responses.append(types.SimpleNamespace(
                        data=list(text.encode("ascii")), count=len(text)))

        self.wire.mav.serial_control_send.side_effect = send
        self.wire.recv_match.side_effect = lambda **kw: (
            self.responses.pop(0) if self.responses else None)
        self.connection_patch = patch.object(
            self.shell.mavutil, "mavlink_connection", return_value=self.wire)
        self.connection_patch.start()
        self.addCleanup(self.connection_patch.stop)

        class Port:
            vid = 0x16C0
            pid = 0x05E1
            serial_number = "0"

            def __getitem__(self, index):
                return ("COM3", "DUT", "USB")[index]

        self.ports_patch = patch.object(
            self.comm.serial.tools.list_ports, "comports", return_value=[Port()])
        self.ports_patch.start()
        self.addCleanup(self.ports_patch.stop)

    def test_usb_command_and_release(self):
        output = run_command("ver all")
        self.assertIn("firmware version output", output)
        self.assertTrue(output.endswith("saluki>"))
        self.shell.mavutil.mavlink_connection.assert_called_once_with(
            "COM3", autoreconnect=True, baud=57600)
        self.wire.mav.serial_control_send.assert_any_call(10, 0, 0, 0, 0, [0] * 70)
        self.wire.close.assert_called_once()

    def test_explicit_port_does_not_require_serial_zero(self):
        self.comm.serial.tools.list_ports.comports.return_value[0].serial_number = "unique-id"
        output = run_command("ver all", port="COM3")
        self.assertIn("firmware version output", output)

    def test_delayed_startup_prompt_is_not_command_completion(self):
        # One prompt satisfies synchronization; the next remains buffered and
        # used to make run_command return before reading the command output.
        self.startup_prompts = 2
        output = run_command("ver all")
        self.assertIn("firmware version output", output)
        self.assertNotIn("__pt_", output)
        self.assertTrue(output.endswith("saluki>"))

    def test_heartbeat_timeout_closes_port(self):
        self.wire.wait_heartbeat.return_value = None
        with self.assertRaisesRegex(TimeoutError, "heartbeat"):
            run_command("ver all", connect_timeout=0.05)
        self.wire.close.assert_called_once()
        self.assertGreater(self.wire.wait_heartbeat.call_args.kwargs["timeout"], 0)

    def test_missing_device_times_out(self):
        self.comm.serial.tools.list_ports.comports.return_value = []
        with self.assertRaisesRegex(TimeoutError, "Connection timeout"):
            run_command("ver all", connect_timeout=0.01)
        self.shell.mavutil.mavlink_connection.assert_not_called()

    def test_command_timeout_closes_port(self):
        self.no_command_reply = True
        with self.assertRaisesRegex(TimeoutError, "Command timed out"):
            run_command("ver all", timeout=0.01)
        self.wire.close.assert_called_once()

    def test_uart_command(self):
        uart = MagicMock()
        uart.read.return_value = b"s"
        uart.read_until.return_value = b"saluki>"
        responses = []

        def write(data):
            for command in data.decode("ascii").splitlines():
                if command.startswith("echo "):
                    responses.append((command[5:] + "\r\nsaluki>").encode("ascii"))
                elif command:
                    responses.append(b"version\nsaluki>")

        uart.write.side_effect = write
        uart.read_all.side_effect = lambda: responses.pop(0) if responses else b""
        with patch.object(self.comm, "Serial", return_value=uart):
            output = run_command("ver all", conn="uart", port="COM4")
        self.assertIn("version", output)
        self.assertTrue(output.endswith("saluki>"))
        self.assertTrue(any(b"\nver all\n" in call.args[0] for call in uart.write.call_args_list))
        uart.close.assert_called_once()

    def test_cli_output_and_timeout_exit_code(self):
        stdout, stderr = io.StringIO(), io.StringIO()
        with patch("sys.stdout", stdout), patch("sys.stderr", stderr):
            code = main(["--command", "ver all"])
        self.assertEqual(code, 0)
        self.assertIn("firmware version output", stdout.getvalue())
        self.assertNotIn("Connecting", stdout.getvalue())
        self.assertIn("Connecting", stderr.getvalue())
        self.no_command_reply = True
        with patch("sys.stderr", io.StringIO()):
            self.assertEqual(main(["--command", "ver all", "--timeout", "0.01"]), 2)

    def test_invalid_arguments(self):
        for options in ({"command": "ver all\nreboot"},
                        {"command": ""}, {"command": "ver all", "timeout": 0},
                        {"command": "ver all", "conn": "uart"},
                        {"command": "ver all", "port": "COM3", "usbid": "1,2,0"}):
            with self.subTest(options=options), self.assertRaises(ValueError):
                run_command(**options)


class FramingTests(unittest.TestCase):
    def test_px4_ansi_prompt_transcript(self):
        token = "560611082ebd40c29d7a6c6029f16ece"
        start, end = "__pt_start_" + token, "__pt_end_" + token
        transcript = (
            " \x1b[Ksaluki> \x1b[Kecho " + start + "\n"
            "ver all\necho " + end + "\n" + start + "\n"
            "saluki> \x1b[KHW arch: SSRC_SALUKINI\n"
            "HW type: Salukini00\n"
            "PX4 version: 1.17.0 0 (17891328)\n"
            "OS: NuttX\n"
            "MCU: i.MX RT1189 r??, rev. ?\n"
            "saluki> \x1b[K" + end + "\nsaluki> \x1b[K"
        )
        # Also split the escape immediately before the end marker across reads.
        split = transcript.index("\x1b[K" + end) + 2
        for chunks in ([transcript], [transcript[:split], transcript[split:]]):
            with self.subTest(chunks=len(chunks)):
                comm = MagicMock()
                pending = iter(chunks)
                comm.read_all.side_effect = lambda: next(pending, "")
                output = _read_command_response(comm, start, end, "saluki>", 0.05)
                self.assertIn("HW arch: SSRC_SALUKINI", output)
                self.assertIn("MCU: i.MX RT1189 r??, rev. ?", output)
                self.assertTrue(output.endswith("saluki>"))
                self.assertNotIn("\x1b", output)
                self.assertNotIn("__pt_", output)

    def test_split_markers_and_echoes(self):
        comm = MagicMock()
        comm.read_all.side_effect = [
            " saluki>echo START\r\necho END\r\n",  # input echo is not execution
            " saluki>\r\nSTA", "RT\r\nsaluki>ver all\r\nversion data\r\n",
            "saluki>echo END\r\nEN", "D\r\n sal", "uki>",
        ]
        output = _read_command_response(comm, "START", "END", "saluki>", 1)
        self.assertIn("version data", output)
        self.assertNotIn("START", output)
        self.assertNotIn("END", output)
        self.assertTrue(output.endswith("saluki>"))

    def test_prompt_without_executed_end_marker_times_out(self):
        comm = MagicMock()
        comm.read_all.side_effect = ["START\nversion\nsaluki>echo END\n"] + [""] * 10
        with self.assertRaisesRegex(TimeoutError, "Command timed out"):
            _read_command_response(comm, "START", "END", "saluki>", 0.02)

    def test_end_marker_without_final_prompt_times_out(self):
        comm = MagicMock()
        comm.read_all.side_effect = ["START\nversion\nEND\n"] + [""] * 10
        with self.assertRaisesRegex(TimeoutError, "Command timed out"):
            _read_command_response(comm, "START", "END", "saluki>", 0.02)


if __name__ == "__main__":
    unittest.main()
