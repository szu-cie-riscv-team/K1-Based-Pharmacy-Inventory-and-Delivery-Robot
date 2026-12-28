"""No serial port required. Extended frames and legacy layouts share the prefix."""

import struct
import unittest

from arm_debugger.client import Request
from arm_debugger.protocol import ARM_TARGET, BT, MCU, ArmResult, ArmStatus, Command, Frame, Parser
from serial_frames import decode
from test_offline import arm_result


class CarryWire(unittest.TestCase):
    def test_status_extension(self):
        self.assertFalse(ArmStatus.decode(bytes(48)).extended)
        status = ArmStatus.decode(bytes(48) + bytes((1, 2)))
        self.assertTrue(status.extended)
        self.assertEqual((status.posture, status.holding), (1, 2))
        for raw in [bytes(49), bytes(48) + bytes((1, 3))]:
            with self.assertRaises(ValueError):
                ArmStatus.decode(raw)

    def test_event_pairing(self):
        for cmd, bits in enumerate((3, 15, 15, 12, 12, 12, 15, 15, 12, 15, 15, 3, 15, 15, 0), 11):
            req = Request(Command(cmd), 255, BT, (), 0, extended=True, initial_holding=2)
            hand = 2 if bits in (0, 3) else 3
            data = struct.pack("<I8BfB", 200, 255, cmd, BT, 2, 20, 21, hand, 0, 1, bits)
            req.demo = decode(Frame(MCU, ARM_TARGET, 0x83, 1, data))
            self.assertFalse(req.paired())
            raw = arm_result(tick=200, seq=255, cmd=cmd, src=BT, code=3)
            req.terminal = ArmResult.decode(Parser().feed(raw)[0].payload)
            self.assertTrue(req.demo_completed())
            req.demo["events"] ^= 1
            self.assertFalse(req.demo_completed())
            req.demo["tick_ms"] -= 1
            self.assertFalse(req.paired())

    def test_servo_layout(self):
        payload = bytes(4) + b"".join(
            struct.pack("<4B2H2B", i, 33, 75, 0, 512, 513, 255, i) for i in range(1, 7)
        )
        rows = decode(Frame(MCU, ARM_TARGET, 0x84, 0, payload))["servos"]
        self.assertEqual((rows[-1]["id"], rows[-1]["load_raw"]), (6, 513))
        with self.assertRaises(ValueError):
            decode(Frame(MCU, ARM_TARGET, 0x84, 0, bytes(64)))
