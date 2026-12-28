"""Check the archived raw protocol, resynchronization and latest-frame contract."""

import math
import struct

import pytest

from imu_ros2_device.usb_protocol import RawImuParser


def raw_frame(gyro=(100, -200, 300)):
    payload = struct.pack('<9h', 0, 0, 0, *gyro, 0, 0, 0)
    frame = b'\x7e\x23\x17\x04' + payload
    return frame + bytes([sum(frame) & 0xff])


def test_raw_units_fragmentation_and_repeated_values():
    parser = RawImuParser()
    frame = raw_frame()
    assert parser.feed(b'noise\x7e') is None
    assert parser.feed(frame[1:7]) is None
    result = parser.feed(frame[7:])
    ratio = 2000.0 / 32767.0 * math.pi / 180.0
    assert result == pytest.approx((100 * ratio, -200 * ratio, 300 * ratio))
    assert parser.feed(b'') is None
    assert parser.feed(frame) == result


def test_batch_uses_latest_and_keeps_partial_tail():
    parser = RawImuParser()
    first = raw_frame((0, 0, 100))
    second = raw_frame((0, 0, 200))
    latest = RawImuParser().feed(second)
    assert parser.feed(first + second + first[:10]) == latest
    assert parser.feed(first[10:]) == RawImuParser().feed(first)


def test_rejects_checksum_wrong_raw_length_and_other_reports():
    parser = RawImuParser()
    bad_checksum = bytearray(raw_frame())
    bad_checksum[-1] ^= 1
    short_raw = b'\x7e\x23\x07\x04\x00\x00'
    short_raw += bytes([sum(short_raw) & 0xff])
    other = b'\x7e\x23\x05\x01'
    other += bytes([sum(other) & 0xff])
    assert parser.feed(bytes(bad_checksum) + short_raw + other) is None
    assert parser.feed(b'\x7e\x23\xff' + raw_frame()) is not None
