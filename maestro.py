"""Minimal Pololu Maestro driver (compact serial protocol over USB).

The Maestro must be in "USB Dual Port" serial mode (set once in the Maestro
Control Center). The command port then appears as /dev/ttyACM0 on the Pi.
"""
import time

import serial


class Maestro:
    def __init__(self, port="/dev/ttyACM0", timeout=0.5):
        self.ser = serial.Serial(port, baudrate=115200, timeout=timeout)

    def _send(self, *data):
        self.ser.write(bytes(data))

    @staticmethod
    def _split(value):
        value = int(value)
        return value & 0x7F, (value >> 7) & 0x7F

    def set_target(self, channel, microseconds):
        """Move a servo. 0 stops sending pulses (servo goes limp)."""
        lo, hi = self._split(round(microseconds * 4))
        self._send(0x84, channel, lo, hi)

    def set_speed(self, channel, speed):
        lo, hi = self._split(speed)
        self._send(0x87, channel, lo, hi)

    def set_accel(self, channel, accel):
        lo, hi = self._split(accel)
        self._send(0x89, channel, lo, hi)

    def get_position(self, channel):
        self._send(0x90, channel)
        data = self.ser.read(2)
        if len(data) != 2:
            raise IOError("No reply from Maestro")
        return (data[0] | (data[1] << 8)) / 4.0

    def moving(self):
        """True while any servo with a speed/accel limit is still moving."""
        self._send(0x93)
        data = self.ser.read(1)
        return bool(data and data[0])

    def get_errors(self):
        self._send(0xA1)
        data = self.ser.read(2)
        return (data[0] | (data[1] << 8)) if len(data) == 2 else None

    def close(self):
        self.ser.close()


class FakeMaestro:
    """Stand-in for dry runs: records commands instead of moving servos."""

    def __init__(self, verbose=False):
        self.verbose = verbose
        self.targets = {}
        self.commands = 0

    def set_target(self, channel, microseconds):
        self.targets[channel] = microseconds
        self.commands += 1
        if self.verbose:
            print(f"  ch{channel} -> {microseconds:.0f} us")

    def set_speed(self, channel, speed):
        pass

    def set_accel(self, channel, accel):
        pass

    def get_position(self, channel):
        return self.targets.get(channel, 0)

    def moving(self):
        return False

    def get_errors(self):
        return 0

    def close(self):
        pass
