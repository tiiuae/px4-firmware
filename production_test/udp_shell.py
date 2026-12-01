"""Deadline-aware UDP shell using the existing MAVLink shell and real codec."""

import socket

from pymavlink import mavutil

if __package__:
    from .usb_shell import UsbShell, _ShellReceive
else:
    from usb_shell import UsbShell, _ShellReceive


class _ProductionUdp(_ShellReceive, mavutil.mavudp):
    def __init__(self, endpoint, owner, peer):
        self.owner = owner
        self.port = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            # Exclusive binding: never share production traffic with another
            # shell client. SO_REUSEADDR on Windows would permit port hijacking.
            if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
                self.port.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
            host, port = endpoint.removeprefix("udpin:").split(":")
            self.port.bind((host, int(port)))
            self.port.setblocking(False)
            # Pin both source IP and source port in the OS. Unrelated peers
            # cannot select a target or receive the submitted shell command.
            self.port.connect(peer)
            mavutil.mavfile.__init__(self, self.port.fileno(), endpoint,
                                    source_system=255, source_component=190)
        except BaseException:
            self.port.close()
            raise

    def recv(self, n=None):
        try:
            return self.port.recv(65535)
        except BlockingIOError:
            return b""

    def write(self, data):
        self.owner.remaining(self.owner.deadline)
        # Unlike mavudp.write, report send failures; never retry a packet.
        written = self.port.send(bytes(data))
        if written != len(data):
            raise OSError("Partial UDP send; submission outcome unknown")
        return written


class UdpShell(UsbShell):
    """Share shell framing, readiness, target filtering and cleanup with USB."""
    def __init__(self, endpoint, deadline, diagnostic, *, peer):
        self.peer = peer
        super().__init__(endpoint, deadline, diagnostic)

    def open_connection(self, endpoint):
        return _ProductionUdp(endpoint, self, self.peer)
