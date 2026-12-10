"""Hardware-free tests of the real frame checker and vendor ctypes adapter."""
import ctypes as C
from dataclasses import replace
import unittest

from .can_echo import PATTERNS, verify
from .icp_can import Adapter, CanError, Frame


class Clock:
    def __init__(self):
        self.now = 0

    def __call__(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class Echo:
    def __init__(self, fault=None):
        self.queues = {1: [], 2: []}
        self.fault = fault
        self.sent = []

    def send(self, port, frame):
        self.sent.append((port, frame))
        reply = replace(frame, identifier=0x601 if port == 1 else 0x603)
        if self.fault == "missing" and port == 2:
            return
        if self.fault == "corrupt":
            reply = replace(reply, data=reply.data[:-1] + bytes([reply.data[-1] ^ 1]))
        if self.fault == "swapped":
            reply = replace(reply, identifier=0x603 if port == 1 else 0x601)
        if self.fault == "local_echo":
            reply = frame
        if self.fault == "event":
            reply = replace(reply, kind=1)
        if self.fault == "extended":
            reply = replace(reply, mode=1)
        if self.fault == "stale":
            reply = replace(reply, data=b"old!" + reply.data[4:])
        self.queues[port].append(reply)
        if self.fault == "duplicate":
            self.queues[port].append(reply)

    def receive(self, port):
        return self.queues[port].pop(0) if self.queues[port] else None


class Function:
    def __init__(self, body):
        self.body = body

    def __call__(self, *args):
        return self.body(*args)


class API:
    def __init__(self):
        self.calls = []
        self.fail = None
        self.count = 1

    def __getattr__(self, name):
        def call(*args):
            self.calls.append((name, args))
            if name == self.fail:
                return 0x10100
            if name == "CANFD_ListDevice":
                for i in range(min(self.count, 8)):
                    args[0][i], args[1][i] = 0x20C, 0x62CFA9CB + i
                return self.count
            if name == "CANFD_OpenDevice":
                C.cast(args[0], C.POINTER(C.c_uint16))[0] = 5
            if name == "CANFD_GetCANRxMsg":
                return 0x10102
            return 0
        result = Function(call)
        setattr(self, name, result)
        return result


class CheckerTests(unittest.TestCase):
    def run_check(self, adapter, rounds=1):
        clock = Clock()
        return verify(adapter, rounds=rounds, timeout=.003, token=b"test",
                      clock=clock, sleep=clock.sleep)

    def test_both_channels_and_exact_payloads(self):
        adapter = Echo()
        self.assertEqual(self.run_check(adapter), {1: len(PATTERNS), 2: len(PATTERNS)})
        self.assertEqual([port for port, _ in adapter.sent], [1, 2] * len(PATTERNS))
        self.assertEqual(len({f.data for p, f in adapter.sent if p == 1}), len(PATTERNS))
        self.assertTrue(all(f.identifier == 0x600 and len(f.data) == 8 for _, f in adapter.sent))

    def test_failures_never_pass(self):
        for fault in ("missing", "corrupt", "swapped", "local_echo", "event", "extended", "stale", "duplicate"):
            with self.subTest(fault=fault), self.assertRaises(CanError):
                self.run_check(Echo(fault))

    def test_invalid_limits(self):
        for rounds, timeout in ((0, 1), (1001, 1), (1, 0), (1, float("nan"))):
            with self.assertRaises(ValueError):
                verify(Echo(), rounds=rounds, timeout=timeout)

    def test_correct_but_late_frame_fails(self):
        clock = Clock()

        class Late(Echo):
            def receive(self, port):
                clock.sleep(.010)
                return super().receive(port)

        with self.assertRaisesRegex(CanError, "timeout"):
            verify(Late(), rounds=1, timeout=.003, token=b"test", clock=clock, sleep=clock.sleep)


class BindingTests(unittest.TestCase):
    def test_discovery_uses_list_count_and_bounded_selection(self):
        api = API()
        adapter = Adapter(api=api)
        self.assertEqual(adapter.discover(), [(0x20C, 0x62CFA9CB)])
        api.count = 2
        with self.assertRaises(CanError):
            adapter.open()
        adapter.open(0x62CFA9CC)
        self.assertEqual(adapter.device, 5)
        adapter.close()
        api.count = 9
        with self.assertRaises(CanError):
            adapter.discover()

    def test_configure_both_channels_and_cleanup_on_partial_failure(self):
        api = API()
        adapter = Adapter(api=api)
        adapter.open()
        api.fail = "CANFD_SetCANADBaudRate"
        with self.assertRaises(CanError):
            adapter.configure()
        api.fail = "CANFD_SetCANOPMode"
        with self.assertRaisesRegex(CanError, "cleanup"):
            adapter.close()
        self.assertIsNone(adapter.device)
        self.assertEqual(api.calls[-1][0], "CANFD_CloseDevice")
        self.assertTrue(any(name == "CANFD_SetCANOPMode" and args[1] == 2
                            for name, args in api.calls))

    def test_normal_configuration_and_nonblocking_no_data(self):
        api = API()
        adapter = Adapter(api=api)
        adapter.open()
        adapter.configure()
        self.assertEqual([args[1] for name, args in api.calls if name == "CANFD_SetCANADBaudRate"], [1, 2])
        self.assertIsNone(adapter.receive(1))
        adapter.send(2, Frame(0x600, bytes(range(8))))
        name, args = api.calls[-1]
        self.assertEqual(name, "CANFD_SetCANTxMsg")
        self.assertEqual(args[:7], (5, 2, 0, 0x600, 0, 0, 8))
        self.assertEqual(bytes(args[7][:8]), bytes(range(8)))
        self.assertEqual(api.CANFD_OpenDevice.argtypes[2], C.c_uint32)
        self.assertEqual(api.CANFD_GetCANRxMsg.argtypes[4], C.POINTER(C.c_uint32))
        adapter.close()


if __name__ == "__main__":
    unittest.main()
