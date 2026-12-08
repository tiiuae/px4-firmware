"""Protocol and cleanup checks for repeated MAVLink shell lifecycle requests."""

from argparse import Namespace
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from production_test import mavlink_shell_churn as churn


class Message:
    device, flags = 10, 1

    def __init__(self, data=b"saluki> ", system=1):
        self.data, self.count, self.system = data, len(data), system

    def get_srcSystem(self):
        return self.system

    def get_srcComponent(self):
        return 1


class Link:
    def __init__(self):
        self.mav = self
        self.controls = []
        self.pending = []
        self.closed = False
        self.reply = True

    def heartbeat_send(self, *args):
        pass

    def wait_heartbeat(self, **kwargs):
        return Message()

    def serial_control_send(self, device, flags, timeout, baud, count, data):
        self.controls.append((device, flags, count, bytes(data)))
        if count and self.reply:
            self.pending += [Message(b"saluki>", system=2), Message(b"\r\nsa"),
                             Message(b"luki> \x1b[K")]

    def recv_match(self, **kwargs):
        return self.pending.pop(0) if self.pending else None

    def close(self):
        self.closed = True


class ChurnTests(unittest.TestCase):
    def execute(self, link, **overrides):
        values = dict(endpoint="fixture", duration=0.15, timeout=0.05)
        values.update(overrides)
        constants = SimpleNamespace(SERIAL_CONTROL_DEV_SHELL=10,
                                    SERIAL_CONTROL_FLAG_EXCLUSIVE=4,
                                    SERIAL_CONTROL_FLAG_RESPOND=2,
                                    SERIAL_CONTROL_FLAG_REPLY=1,
                                    MAV_TYPE_GENERIC=0, MAV_AUTOPILOT_INVALID=8)
        module = SimpleNamespace(mavlink=constants, mavlink_connection=lambda *a, **k: link)
        tick = 0

        def clock():
            nonlocal tick
            tick += 0.001
            return tick

        events = []
        with patch.object(churn.time, "monotonic", side_effect=clock):
            result = churn.run(Namespace(**values), lambda event, **k: events.append((event, k)), module)
        return result, events

    def test_repeated_starts_confirm_prompt_then_release_on_one_connection(self):
        link = Link()
        result, events = self.execute(link)
        self.assertGreater(result["cycles"], 1)
        self.assertEqual(len(link.controls), result["cycles"] * 2)
        for start, stop in zip(link.controls[::2], link.controls[1::2]):
            self.assertEqual(start, (10, 6, 1, b"\n" + bytes(69)))
            self.assertEqual(stop, (10, 0, 0, bytes(70)))
        self.assertTrue(link.closed)
        self.assertEqual(sum(event == "cycle" for event, _ in events), result["cycles"])

    def test_timeout_releases_shell_and_transport(self):
        link = Link()
        link.reply = False
        with self.assertRaisesRegex(TimeoutError, "no shell prompt"):
            self.execute(link)
        self.assertEqual([entry[1] for entry in link.controls], [6, 0])
        self.assertTrue(link.closed)

    def test_interruption_releases_shell_and_transport(self):
        link = Link()
        with patch.object(link, "recv_match", side_effect=KeyboardInterrupt):
            with self.assertRaises(KeyboardInterrupt):
                self.execute(link)
        self.assertEqual([entry[1] for entry in link.controls], [6, 0])
        self.assertTrue(link.closed)

    def test_heartbeat_timeout_closes_without_creating_shell(self):
        link = Link()
        with patch.object(link, "wait_heartbeat", return_value=None):
            with self.assertRaisesRegex(TimeoutError, "heartbeat"):
                self.execute(link)
        self.assertEqual(link.controls, [])
        self.assertTrue(link.closed)


if __name__ == "__main__":
    unittest.main()
