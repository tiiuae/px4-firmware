"""Production adapter for the unchanged upstream MavlinkSerialPort client.

The upstream class owns shell packet construction, fragmentation, text decoding
and release. This adapter supplies deadline-aware serial I/O, receive filtering
and readiness without using its reconnect-enabled constructor.
"""

import time

import serial
from pymavlink import mavutil

if __package__:
    from .mavlink_shell import MavlinkSerialPort
else:
    from mavlink_shell import MavlinkSerialPort


class _ProductionSerial(mavutil.mavserial):
    """Use pymavlink's serial transport with explicit write failure reporting."""
    def __init__(self, endpoint, owner):
        self.owner = owner
        try:
            super().__init__(endpoint, baud=57600, autoreconnect=False,
                             source_system=255, source_component=190)
        except BaseException:
            if getattr(self, "port", None) is not None:
                self.port.close()
            raise

    def write(self, data):
        # mavserial.write normally catches serial errors and can reconnect.
        # Report partial/failed writes instead; never retry any encoded packet.
        self.port.write_timeout = self.owner.remaining(self.owner.deadline)
        try:
            written = self.port.write(bytes(data))
        except serial.SerialTimeoutException as exc:
            raise TimeoutError("USB serial write deadline expired; submission outcome unknown") from exc
        if written != len(data):
            raise OSError("Partial serial write; submission outcome unknown")
        return written

    def recv_match(self, **kwargs):
        # MavlinkSerialPort._recv requests one nonempty SERIAL_CONTROL message.
        # Supply one poll with production filtering; its read() decodes the text.
        message = self.owner.receive(self.owner.deadline)
        if (message is not None and message.get_type() == "SERIAL_CONTROL"
                and (message.get_srcSystem(), message.get_srcComponent()) == self.owner.target
                and message.device == self.owner.port and 0 < message.count <= 70):
            return message
        return None


class UsbShell(MavlinkSerialPort):
    def __init__(self, endpoint, deadline, diagnostic):
        # Initialize the upstream shell's state, but supply our own connection:
        # its constructor enables reconnect and performs a relative heartbeat
        # wait before production filtering/deadline handling could be installed.
        self.baudrate = 57600
        self._debug = 0
        self.buf = ""
        self.port = 10
        self.diagnostic = diagnostic
        self.target = None
        self.deadline = deadline
        self.next_heartbeat = 0
        self.mav = None
        try:
            self.remaining(deadline)
            self.mav = _ProductionSerial(endpoint, self)
            self.heartbeat()
        except BaseException:
            if self.mav is not None:
                self.mav.close()
            raise

    @staticmethod
    def remaining(deadline):
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError("USB shell deadline expired")
        return remaining

    def write(self, data, deadline):
        self.deadline = deadline
        self.remaining(deadline)
        if data:
            # Upstream owns SERIAL_CONTROL flags, padding and fragmentation.
            super().write(data)

    def heartbeat(self):
        self.mav.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,
                                   mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        self.next_heartbeat = time.monotonic() + 1

    def receive(self, deadline):
        self.deadline = deadline
        self.remaining(deadline)
        if time.monotonic() >= self.next_heartbeat:
            self.heartbeat()
        # pymavlink owns MAVLink version detection and packet parsing.
        message = self.mav.recv_msg()
        if message is None:
            time.sleep(min(0.01, self.remaining(deadline)))
        return message

    def ready(self, deadline):
        # The explicit USB endpoint owns target selection; do not query GUID.
        while self.target is None:
            message = self.receive(deadline)
            if (message is not None and message.get_type() == "HEARTBEAT"
                    and message.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID):
                self.target = (message.get_srcSystem(), message.get_srcComponent())
                self.diagnostic(f"selected heartbeat target={self.target}")
        self.write("\n", deadline)
        # Use the same bounded line handling as the result path, including ANSI
        # sequences split across packets and repeated prompt prefixes.
        if __package__:
            from .uut_command import ANSI, PREFIX, MAX_RESULT_LINE_BYTES
        else:
            from uut_command import ANSI, PREFIX, MAX_RESULT_LINE_BYTES
        pending = ""
        while True:
            pending += self.read(deadline)
            pending = pending.rsplit("\n", 1)[-1]
            if len(pending) > MAX_RESULT_LINE_BYTES:
                raise OSError("Shell readiness line exceeds receive limit")
            if PREFIX.fullmatch(ANSI.sub("", pending)):
                return

    def read(self, deadline):
        self.deadline = deadline
        self.remaining(deadline)
        return super().read(4096)

    def close(self):
        if self.target is not None and time.monotonic() < self.deadline:
            # Reuse upstream release and its unconditional connection close.
            super().close()
        else:
            # No post-deadline write allowance. Closing does not cancel firmware.
            self.mav.close()
