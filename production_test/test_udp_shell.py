"""Real UDP sockets and pymavlink codec, with a controlled loopback DUT."""

import json
from pathlib import Path
import socket
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

from pymavlink.dialects.v20 import common as mav

from production_test.test_usb_shell import SerialFixture, heartbeat, shell_packets
from production_test.udp_shell import UdpShell
from production_test.uut_command import Diagnostics, RunnerError, exchange, load_config


class UdpTests(unittest.TestCase):
    def fixture(self, mode="ok"):
        board = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        board.bind(("127.0.0.1", 0))
        board.settimeout(0.02)
        foreign = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        foreign.bind(("127.0.0.1", 0))
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        probe.bind(("127.0.0.1", 0))
        local = probe.getsockname()
        probe.close()
        wire = SerialFixture()
        stop = threading.Event()
        errors = []

        def serve():
            try:
                while not stop.is_set():
                    try:
                        raw, address = board.recvfrom(65535)
                    except socket.timeout:
                        continue
                    wire.write(raw)
                    if mode == "no_heartbeat":
                        wire.pending.clear()
                        continue
                    # A different UDP source with the same MAVLink IDs must
                    # never inject malformed protocol text into the receiver.
                    foreign.sendto(shell_packets(wire.source, "@PT_RESULT {bad}\nsaluki> "), address)
                    if any(wire.commands) and mode == "loss":
                        wire.pending.clear()
                        continue
                    if any(wire.commands) and mode == "malformed":
                        wire.pending = bytearray(shell_packets(wire.source, "@PT_RESULT {bad}\nsaluki> "))
                    if wire.pending:
                        board.sendto(bytes(wire.pending), address)
                        wire.pending.clear()
                    board.sendto(heartbeat(wire.source), address)
            except Exception as exc:
                errors.append(exc)

        thread = threading.Thread(target=serve, daemon=True)
        thread.start()

        def cleanup():
            stop.set()
            thread.join(timeout=2)
            board.close()
            foreign.close()
            self.assertFalse(thread.is_alive())
            self.assertFalse(errors)

        self.addCleanup(cleanup)
        config = {"transport": "udp", "port": f"udpin:{local[0]}:{local[1]}",
                  "dut_ip": board.getsockname()[0], "dut_port": board.getsockname()[1],
                  "connect_timeout_ms": 200, "exec_timeout_ms": 100, "response_margin_ms": 50}
        return config, wire

    def test_real_udp_exchange_filters_peers_targets_devices_and_releases(self):
        config, wire = self.fixture()
        result = exchange("prodtest ver", config, "002a", Diagnostics())
        self.assertEqual(result["output"], "opaque fixture output\n")
        self.assertEqual(wire.commands, ["", "prodtest ver --request-id 002a --timeout-ms 100"])
        # A new call rebinds the same port and executes exactly one more action.
        self.assertEqual(exchange("prodtest ver", config, "002b", Diagnostics())["status"], "OK")
        self.assertEqual(sum(bool(command) for command in wire.commands), 2)
        self.assertEqual(exchange("prodtest pwm off", config, "002c", Diagnostics())["status"], "OK")
        self.assertEqual(wire.commands[-1], "prodtest pwm off --request-id 002c --timeout-ms 100")
        deadline = time.monotonic() + 0.2
        while time.monotonic() < deadline and wire.messages[-1].get_type() != "SERIAL_CONTROL":
            time.sleep(0.001)
        self.assertTrue(any(message.get_type() == "SERIAL_CONTROL" and message.count == 0
                            and message.flags == 0 for message in wire.messages))

    def test_failure_paths_never_resubmit(self):
        for mode, status, count in (("no_heartbeat", "CONNECT_TIMEOUT", 0),
                                    ("loss", "RESULT_TIMEOUT", 1),
                                    ("malformed", "PROTOCOL_ERROR", 1)):
            with self.subTest(mode=mode):
                config, wire = self.fixture(mode)
                started = time.monotonic()
                with self.assertRaises(RunnerError) as caught:
                    exchange("prodtest ver", config, "002a", Diagnostics())
                self.assertEqual(caught.exception.status, status)
                self.assertLess(time.monotonic() - started, 1)
                self.assertEqual(sum(bool(command) for command in wire.commands), count)

    def test_bind_conflict_and_send_failure_close_without_retry(self):
        config, _ = self.fixture()
        endpoint = config["port"]
        peer = (config["dut_ip"], config["dut_port"])
        shell = UdpShell(endpoint, time.monotonic() + 1, lambda text: None, peer=peer)
        try:
            with self.assertRaises(OSError):
                UdpShell(endpoint, time.monotonic() + 1, lambda text: None, peer=peer)
            with patch.object(shell.mav, "port") as port:
                port.send.side_effect = OSError("network unavailable")
                with self.assertRaisesRegex(OSError, "network unavailable"):
                    shell.write("prodtest ver\n", time.monotonic() + 1)
                port.send.assert_called_once()
            shell.deadline = time.monotonic() - 1
        finally:
            shell.close()
        self.assertEqual(shell.mav.port.fileno(), -1)

    def test_configuration_requires_exact_host_and_explicit_peer(self):
        good = {"transport": "udp", "port": "udpin:192.168.202.254:14540",
                "dut_ip": "192.168.202.1", "dut_port": 14541}
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "station.json"
            path.write_text(json.dumps(good), encoding="utf-8")
            self.assertEqual(load_config(path)["transport"], "udp")
            for changes in ({"port": "udpin:0.0.0.0:14540"}, {"dut_ip": "hostname"},
                            {"dut_ip": "224.0.0.1"}, {"dut_ip": "0.0.0.0"},
                            {"dut_port": True}, {"dut_port": 0}, {"transport": "tcp"},
                            {"dut_port": None}, {"dut_ip": None}):
                path.write_text(json.dumps(good | changes), encoding="utf-8")
                with self.subTest(changes=changes), self.assertRaises(RunnerError) as caught:
                    load_config(path)
                self.assertEqual(caught.exception.status, "CONFIG_ERROR")


if __name__ == "__main__":
    unittest.main()
