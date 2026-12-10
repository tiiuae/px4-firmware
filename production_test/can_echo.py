"""Development verification: ICP CAN1 -> EVK CAN1, ICP CAN2 -> EVK CAN3.

Start `prodtest can start` separately. This tool neither opens a control shell
nor starts/stops UUT firmware. It always exercises both adapter channels.
"""

import argparse
import math
import secrets
import sys
import time

try:
    from .icp_can import Adapter, CanError, Frame
except ImportError:
    from icp_can import Adapter, CanError, Frame


REQUEST_ID = 0x600
RESPONSES = {1: 0x601, 2: 0x603}
UUT_PORTS = {1: 1, 2: 3}
PATTERNS = (0x00, 0xFF, 0x55, 0xAA) + tuple(1 << bit for bit in range(8))


def verify(adapter, *, rounds=10, timeout=1.0, token=None, clock=time.monotonic,
           sleep=time.sleep):
    """Check paired 8-byte requests, with at most one outstanding per channel.

    Each payload has a fresh 4-byte run token, a 2-byte sequence and two fixed
    pattern bytes. Reject all unexpected traffic instead of discarding it until
    something matches. A trailing observation window catches extra responses.
    """
    if not 1 <= rounds <= 1000 or not math.isfinite(timeout) or timeout <= 0:
        raise ValueError("rounds must be 1..1000 and timeout must be finite and positive")
    token = secrets.token_bytes(4) if token is None else token
    if len(token) != 4:
        raise ValueError("run token must contain four bytes")
    counts = {1: 0, 2: 0}
    sequence = 0
    for _ in range(rounds):
        for pattern in PATTERNS:
            data = token + sequence.to_bytes(2, "big") + bytes((pattern, pattern ^ 0xFF))
            deadlines = {}
            for port in RESPONSES:
                adapter.send(port, Frame(REQUEST_ID, data))
                deadlines[port] = clock() + timeout
            pending = set(RESPONSES)
            while pending:
                for port in RESPONSES:
                    frame = adapter.receive(port)
                    if port in pending and clock() >= deadlines[port]:
                        raise CanError(f"Adapter CAN{port}/UUT CAN{UUT_PORTS[port]}: "
                                       f"timeout at sequence {sequence}")
                    if frame is not None:
                        expected = Frame(RESPONSES[port], data)
                        if port not in pending or frame != expected:
                            raise CanError(f"Adapter CAN{port}/UUT CAN{UUT_PORTS[port]}: "
                                           f"unexpected response {frame}; expected {expected}")
                        pending.remove(port)
                        counts[port] += 1
                if pending:
                    sleep(0.001)
            sequence += 1
    end = clock() + timeout
    while clock() < end:
        for port in RESPONSES:
            if adapter.receive(port) is not None:
                raise CanError(f"Adapter CAN{port}: extra response after final exchange")
        sleep(0.001)
    return counts


def integer(value):
    number = int(value, 16 if value.lower().startswith("0x") else 10)
    if not 0 <= number <= 0xFFFFFFFF:
        raise argparse.ArgumentTypeError("BID must fit uint32")
    return number


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--library", help="path to architecture-matched vendor .so")
    parser.add_argument("--bid", type=integer, help="adapter BID (decimal or 0xHEX)")
    parser.add_argument("--list", action="store_true", help="list adapters without changing CAN settings")
    parser.add_argument("--rounds", type=int, default=10, help="12 paired patterns per round (default: 10)")
    parser.add_argument("--timeout", type=float, default=1.0, help="response deadline in seconds")
    args = parser.parse_args(argv)
    if not 1 <= args.rounds <= 1000 or not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--rounds must be 1..1000; --timeout must be finite and positive")
    adapter = None
    result = 0
    try:
        adapter = Adapter(args.library)
        if args.list:
            for pid, bid in adapter.discover():
                print(f"I-7565M-FD PID=0x{pid:04X} BID=0x{bid:08X}")
        else:
            bid = adapter.open(args.bid)
            print(f"Adapter BID=0x{bid:08X}; Classical CAN, 1000000 bit/s")
            print("Wiring: adapter CAN1 -> UUT CAN1; adapter CAN2 -> UUT CAN3")
            adapter.configure()
            counts = verify(adapter, rounds=args.rounds, timeout=args.timeout)
    except (CanError, OSError, AttributeError) as exc:
        print(f"FAIL: {exc}", file=sys.stderr)
        result = 1
    except KeyboardInterrupt:
        print("Interrupted", file=sys.stderr)
        result = 130
    finally:
        if adapter is not None:
            try:
                adapter.close()
            except CanError as exc:
                print(f"FAIL: {exc}", file=sys.stderr)
                result = result or 1
    if result == 0 and not args.list:
        print(f"PASS: CAN1 {counts[1]} frames; CAN3 {counts[2]} frames; exact payload matches")
    return result


if __name__ == "__main__":
    raise SystemExit(main())
