#!/usr/bin/env python3
"""Run one PX4 shell command via MAVLink USB or a UART console."""

import argparse
from contextlib import redirect_stdout
import math
import re
import sys
import time
import uuid


_ANSI_CSI = re.compile(r"\x1b\[[0-?]*[ -/]*[@-~]")


def _read_command_response(comm, start, end, prompt, timeout):
    """Read actual marker output, ignoring echoes and unrelated shell prompts."""
    # With input echo disabled, NSH may print the marker immediately after its
    # prompt. Accept that prefix, while rejecting an echoed 'echo <marker>'.
    prefix = r"(?:^|\n)(?:[ \t]*" + re.escape(prompt) + r"[ \t]*)*"
    start_line = re.compile(prefix + re.escape(start) + r"\r?\n")
    end_line = re.compile(prefix + re.escape(end) + r"\r?\n")
    deadline = time.monotonic() + timeout
    received = ""
    while time.monotonic() < deadline:
        received += comm.read_all()
        # NSH emits clear-line/color sequences around prompts. Normalize the
        # accumulated stream so sequences split across packets are handled too.
        plain = _ANSI_CSI.sub("", received)
        begin = start_line.search(plain)
        if begin is not None:
            output = plain[begin.end():]
            finish = end_line.search(output)
            if finish is not None:
                tail = output[finish.end():]
                prompt_pos = tail.find(prompt)
                if prompt_pos >= 0:
                    # NSH may echo 'echo <end>' preceded by its own prompt.
                    # Remove that internal command from the returned transcript.
                    body = "".join(line for line in output[:finish.start()].splitlines(True)
                                   if end not in line)
                    if body and not body.endswith(("\n", "\r")):
                        body += "\n"
                    return body + tail[:prompt_pos + len(prompt)]
        time.sleep(0.01)
    raise TimeoutError("Command timed out; partial output: " + repr(received))


def run_command(command, conn="mavlink", usbid=None, port=None,
                prompt="saluki>", timeout=10.0, connect_timeout=50.0):
    """Return console output, including the final prompt, or raise an exception.

    Suitable for TestStand's Python adapter. Echo markers identify this command's
    completion; the caller must still decide whether the production test passed.
    """
    if not command.strip() or any(c in command for c in "\r\n\x00"):
        raise ValueError("Provide one nonempty command without newlines or NUL")
    if not command.isascii():
        raise ValueError("Commands must contain only ASCII characters")
    if not prompt:
        raise ValueError("The shell prompt must not be empty")
    if any(not math.isfinite(t) or t <= 0 for t in (timeout, connect_timeout)):
        raise ValueError("Timeouts must be finite positive numbers")
    if conn not in ("mavlink", "uart"):
        raise ValueError("Connection must be 'mavlink' or 'uart'")
    if conn == "uart" and (not port or usbid):
        raise ValueError("UART requires --port and does not use --usbid")
    if port and usbid:
        raise ValueError("Specify either port or USB ID, not both")

    # Send this Python runner's dependency diagnostics and connection progress
    # to local stderr. The CLI prints the captured DUT console response to local
    # stdout for TestStand.
    with redirect_stdout(sys.stderr):
        if __package__:
            from .saluki_comm import SalukiCommMavlink, SalukiCommSerial
        else:
            from saluki_comm import SalukiCommMavlink, SalukiCommSerial

        if conn == "mavlink":
            comm = SalukiCommMavlink(
                port, usbid if usbid is not None else (None if port else "0x16C0,0x05E1,0"),
                False, connect_timeout=connect_timeout,
            )
        else:
            comm = SalukiCommSerial(port, False)

        try:
            comm.connect(timeout=connect_timeout)
            comm.timeout = timeout
            if conn == "mavlink":
                comm.mavlink.mav.port.write_timeout = timeout
            else:
                comm.serial.write_timeout = timeout
            comm.reset_input_buffer()
            comm.write("\n")
            response = comm.read_until(prompt)
            if not response.endswith(prompt):
                raise TimeoutError("PX4 shell did not respond: " + repr(response))

            token = uuid.uuid4().hex
            start, end = "__pt_start_" + token, "__pt_end_" + token
            # A delayed startup prompt can arrive after the command is sent.
            # Only output between the two executed echo commands belongs to
            # this invocation. Echoed input does not match a marker-only line.
            comm.write("echo " + start + "\n" + command + "\necho " + end + "\n")
            return _read_command_response(comm, start, end, prompt, timeout)
        finally:
            # Preserve a command failure if cleanup also fails.
            failed = sys.exc_info()[0] is not None
            try:
                comm.close()
            except Exception as exc:
                if not failed:
                    raise
                print("Connection cleanup failed: " + str(exc), file=sys.stderr)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--command", required=True, help="PX4 shell command, e.g. 'ver all'")
    parser.add_argument("--conn", choices=("mavlink", "uart"), default="mavlink")
    device = parser.add_mutually_exclusive_group()
    device.add_argument("--usbid", help="VID,PID,SERIAL (default for MAVLink: 0x16C0,0x05E1,0)")
    device.add_argument("--port", help="Explicit serial port, e.g. COM3 or /dev/ttyACM0")
    parser.add_argument("--prompt", default="saluki>")
    parser.add_argument("--timeout", type=float, default=10.0, help="Seconds per shell response")
    parser.add_argument("--connect-timeout", type=float, default=50.0,
                        help="Seconds for device discovery and heartbeat (or UART response)")
    args = parser.parse_args(argv)
    try:
        response = run_command(**vars(args))
    except TimeoutError as exc:
        print(str(exc), file=sys.stderr)
        return 2
    except Exception as exc:
        print(str(exc), file=sys.stderr)
        return 1
    print(response, end="" if response.endswith("\n") else "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
