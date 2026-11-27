#!/usr/bin/env python3
############################################################################
#
#   Copyright (c) 2023 Technology Innovation Institute. All rights reserved.
#
############################################################################

import sys
import time

try:
    from serial import Serial, SerialException
    import serial.tools.list_ports
except ImportError as e:
    print(F"Failed to import pyserial: {str(e)}\n")
    print("You may need to install it with:")
    print("    pip3 install --user pyserial\n")
    raise ImportError("Install pyserial in the Python environment used by TestStand") from e

try:
    from pymavlink import mavutil
except ImportError as e:
    print(F"Failed to import pymavlink: {str(e)}\n")
    print("You may need to install it with:")
    print("    pip3 install --user pymavlink\n")
    raise ImportError("Install pymavlink in the Python environment used by TestStand") from e

if __package__:
    from .mavlink_shell import MavlinkSerialPort
else:
    from mavlink_shell import MavlinkSerialPort

class SalukiComm():
    def __init__(self, verbose):
        self.verbose = verbose
        self._timeout = 0

    @property
    def timeout(self):
        return self._timeout

    @timeout.setter
    def timeout(self, value):
        self._timeout = value

    def write(self, writeStr):
        return None

    def read_until(self, untilStr):
        return ""

    def read_all(self):
        return ""

    def reset_input_buffer(self):
        return None

    def reboot(self):
        return None

    def list_serial_ports(self):
        print("Available serial ports:")
        for port_info in serial.tools.list_ports.comports():
            self.print_portinfo(port_info)

    def print_portinfo(self, portInfo):
        print("\nPort info:")
        print(F"    port_info[0]:   '{portInfo[0]}'")
        print(F"    port_info[1]:   '{portInfo[1]}'")
        print(F"    port_info[2]:   '{portInfo[2]}'")
        print(F"    port_info.vid:  '0x{portInfo.vid:04x}'")
        print(F"    port_info.pid:  '0x{portInfo.pid:04x}'")
        print(F"    port_info.sn:   '{portInfo.serial_number}'")

class SalukiCommSerial(SalukiComm):
    def __init__(self, port, verbose):
        super().__init__(verbose)

        if not port:
            raise ValueError("ERROR: No UART port specified")

        self.port = port
        self.serial = None

    @property
    def timeout(self):
        if self.serial:
            return self.serial.timeout
        else:
            return self._timeout

    @timeout.setter
    def timeout(self, value):
        if self.serial:
            self.serial.timeout = value
        else:
            self._timeout = value

    def connect(self, timeout):
        try:
            self.serial = Serial(port=self.port, baudrate=115200, timeout=timeout, write_timeout=timeout)
            print(F"Successully connected to {self.port}.")
        except Exception as exp:
            print(exp)
            print(F"Serial error! Check trace cable and that there are no other sessions open. ({self.port})")
            raise

        try:
            deadline = time.monotonic() + timeout
            self.serial.write("\n".encode("utf-8"))
            b = self.serial.read(1)
            # Ignore '\xff'
            while b == b'\xff':
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("UART console connection timeout")
                self.serial.timeout = remaining
                b = self.serial.read(1)
            if b == b'':
                # No bytes received, Saluki powered off or trace disconnected
                raise ConnectionError("Failed to connect to Saluki. Check power and trace cables.")

        except Exception as exp:
            print(exp)
            print(F"PX4 console connect error!")
            raise

    def write(self, writeStr):
        return self.serial.write(writeStr.encode("utf-8"))

    def close(self):
        if self.serial is not None:
            self.serial.close()

    def read_until(self, untilStr):
        res = self.serial.read_until(untilStr.encode()).decode("utf-8", "replace")
        return res

    def read_all(self):
        res = self.serial.read_all().decode("utf-8", "replace")
        return res

    def reset_input_buffer(self):
        return self.serial.reset_input_buffer()

    def reboot(self):
        self.write("reboot -b -c\n")

    def reboot_px4(self):
        self.write("reboot\n")

class SalukiCommMavlink(SalukiComm):
    MAVLINK_CONN_TIMEOUT = 50
    READ_BUFFER = 4096

    PX4_USB_SERIAL = "0"

    def __init__(self, port, usbid, verbose, connect_timeout=50):
        super().__init__(verbose)
        self.connect_timeout = connect_timeout

        if not port and not usbid:
            raise ValueError(F"ERROR: MAVlink port not defined")

        self.port = port
        self.usbid = None
        self.devnum = None
        self.baudrate = None
        self.mavlink = None

        self.readBuf = ""

        if usbid:
            try:
                self.usbid = usbid.split(',')
                if len(self.usbid) != 3:
                    raise ValueError(F"ERROR: Invalid USB ID format, expected 'VID,PID,SERIAL'")
                # VID and PID are integers in pyserial port info. Serial number datatype is string.
                self.usbid[0] = int(self.usbid[0], 0)
                self.usbid[1] = int(self.usbid[1], 0)
            except Exception as exc:
                print(F"ERROR: Invalid USB ID")
                raise

    def detectMavlinkPort(self):
        # Linux:
        #    port_info[0]: '/dev/ttyACM1'
        #    port_info[1]: 'SSRC Saluki v2.0'
        #    port_info[2]: 'USB VID:PID=16C0:05E1 SER=0101 LOCATION=7-1.4.4:1.0'
        #    port_info.vid: 0x16C0
        #    port_info.pid: 0x05E1
        #    port_info.serial_number: '1010'
        # Windows:
        #    port_info[0]: 'COM3'
        #    port_info[1]: 'USB Serial Device (COM3)'
        #    port_info[2]: 'USB VID:PID=16C0:05E1 SER=0101'
        #    port_info.vid: 0x16C0
        #    port_info.pid: 0x05E1
        #    port_info.serial_number: '1010'
        for portInfo in list(serial.tools.list_ports.comports()):
            if self.usbid:
                if portInfo.vid == self.usbid[0] and portInfo.pid == self.usbid[1] and portInfo.serial_number == self.usbid[2]:
                    self.port = portInfo[0]
                    if self.verbose:
                        self.print_portinfo(portInfo)
                    return True
            else:
                if self.port == portInfo[0]:
                    if self.verbose:
                        self.print_portinfo(portInfo)
                    return True

        return None

    def connect(self, timeout, devnum=10, baudrate=57600):
        self.close()
        self._connect_deadline = time.monotonic() + self.connect_timeout
        self.timeout = timeout
        self.devnum = devnum
        self.baudrate = baudrate

        self.mavlink = None

        if not self.detectMavlinkPort():
            # Assuming device is power off. Waiting the port to appear
            print("Waiting for device...")
            while not self.detectMavlinkPort():
                if time.monotonic() >= self._connect_deadline:
                    raise TimeoutError("Connection timeout")
                time.sleep(0.2)

            print("Device connected.")

        self.connectMavlink()

    def reconnect(self):
        if self.usbid:
            self.port = None

        self.connect(self.timeout, self.devnum, self.baudrate)

    def connectMavlink(self):
        print("Connecting MAVLink...")
        while not self.mavlink:
            try:
                remaining = self._connect_deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("MAVLink connection timeout")

                self.mavlink = MavlinkSerialPort(self.port, self.baudrate, devnum=self.devnum, debug=0,
                                               heartbeat_timeout=remaining)
                self.mavlink.mav.port.write_timeout = self.timeout
            except SerialException as exc:
                time.sleep(0.1)

        print("MAVLink connected")

    def close(self):
        if self.mavlink is not None:
            connection, self.mavlink = self.mavlink, None
            connection.close()

    def reset_input_buffer(self):
        self.mavlink.read(SalukiCommMavlink.READ_BUFFER)
        self.readBuf = ""

    def write(self, writeStr):
        # echo written commands to input buffer to be visible in the log
        self.readBuf += writeStr
        return self.mavlink.write(writeStr)

    def read_until(self, untilStr):
        timerStart = time.monotonic()
        buf = ""

        while time.monotonic() - timerStart < self.timeout:
            buf += self.read_all()

            findPos = buf.find(untilStr)
            if findPos > -1:
                # store remaining log (if any)
                self.readBuf += buf[findPos + len(untilStr):]

                # include also searched string to results
                buf = buf[:findPos + (len(untilStr))]
                return buf

            time.sleep(0.01)

        # timeout, return received data
        return buf

    def read_all(self):
        buf = ""
        # add remaining read data from write() / read_until()
        if len(self.readBuf) > 0:
            buf += self.readBuf
            self.readBuf = ""

        return buf + self.mavlink.read(SalukiCommMavlink.READ_BUFFER)

    def reboot(self):
        # Reboot to bootloader and continue boot
        self.write("reboot -b -c\n")

    def reboot_px4(self):
        self.write("reboot\n")
