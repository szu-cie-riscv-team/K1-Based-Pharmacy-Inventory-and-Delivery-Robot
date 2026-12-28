"""USB raw-frame subset adapted from YbImuSerialLib.py; see UPSTREAM.md."""

import math
import struct


class RawImuParser:
    """Keep a partial frame and return only the latest new gyro sample per read."""

    def __init__(self):
        self._buffer = bytearray()

    def feed(self, data):
        self._buffer.extend(data)
        latest = None
        while self._buffer:
            start = self._buffer.find(b'\x7e\x23')
            if start < 0:
                # A final 0x7e may be the start of a fragmented header.
                self._buffer[:] = self._buffer[-1:] if self._buffer[-1] == 0x7e else b''
                break
            del self._buffer[:start]
            if len(self._buffer) < 3:
                break
            length = self._buffer[2]  # Total length, including header and checksum.
            if length < 5 or length > 40:
                del self._buffer[0]
                continue
            if len(self._buffer) < length:
                break
            frame = self._buffer[:length]
            if sum(frame[:-1]) & 0xff != frame[-1]:
                del self._buffer[0]
                continue
            del self._buffer[:length]
            if frame[3] == 0x04 and length == 23:
                # Payload: accel[3], gyro[3], mag[3], all little-endian int16.
                ratio = (2000.0 / 32767.0) * (math.pi / 180.0)
                latest = tuple(value * ratio for value in struct.unpack_from('<hhh', frame, 10))
        return latest
