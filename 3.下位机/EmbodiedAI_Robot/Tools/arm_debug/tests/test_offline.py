"""Offline tests for Tools/arm_debug. No serial port, no repository mutation.

Run from the repo root::

    python -B -m unittest discover -s Tools/arm_debug/tests -v

Covers protocol encode/decode, CRC, all fourteen combo commands x BT/HOST, the two
payload shapes, sequence wraparound, exact lengths, little-endian floats, TCP vs
release independence, parser reassembly (fragmentation/sticky/leading residue/
CRC error), cargo state and planning, and the client's
single-frame + correlation + DEMO-postcondition behaviour with a fake transport.
"""

import io
import os
import struct
import sys
import threading
import time
import unittest
from collections import deque
from contextlib import redirect_stdout
from pathlib import Path

HERE = Path(__file__).resolve().parent
for candidate in (HERE.parent, Path(os.environ.get("ARM_DEBUG_ROOT", "") or ".")):
    if (candidate / "arm_debugger" / "protocol.py").exists():
        sys.path.insert(0, str(candidate))
        break
else:
    raise SystemExit("arm_debug package not found; run from Tools/arm_debug/tests")

from arm_debugger import business  # noqa: E402
from arm_debugger.client import ArmClient, ArmError  # noqa: E402
from arm_debugger.protocol import (  # noqa: E402
    ARM_TARGET,
    BT,
    HOST,
    LIFT_TARGET,
    MCU,
    Command,
    Frame,
    Parser,
    ResultCode,
    command_payload,
    crc8,
)

# ARM_TASK_IDLE is 3 (after INIT/ENABLE_TORQUE/HOME); not zero.
ARM_TASK_IDLE = 3


def mcu_frame(target, command, payload, sequence=0):
    return Frame(MCU, target, command, sequence, payload).encode()


def arm_status(
    tick=1000,
    state=ARM_TASK_IDLE,
    busy=0,
    fault=0,
    active_cmd=0,
    active_src=0,
    active_seq=0,
    xyz=(0.0, 0.0, 0.2),
    target=(0.0, 0.0, 0.2),
    gripper=0.0031,
    target_gripper=0.0,
    fault_flags=0,
):
    payload = struct.pack(
        "<I8B8fI",
        tick,
        state,
        0,
        busy,
        fault,
        active_cmd,
        active_src,
        active_seq,
        0,
        *xyz,
        *target,
        gripper,
        target_gripper,
        fault_flags,
    )
    return mcu_frame(ARM_TARGET, 0x80, payload)


def arm_motion(
    tick=1000,
    state=3,
    seq=0,
    feedback=0x1F,
    joints=(0, 0, 0, 0, 0),
    target_joints=(0, 0, 0, 0, 0),
    roll=0.0,
    pitch=0.0,
    progress=1.0,
    err=0.0,
):
    payload = struct.pack(
        "<I4B14f",
        tick,
        1,
        state,
        seq,
        feedback,
        *joints,
        *target_joints,
        roll,
        pitch,
        progress,
        err,
    )
    return mcu_frame(ARM_TARGET, 0x82, payload)


def arm_result(
    tick=1000,
    seq=0,
    cmd=0x0B,
    src=BT,
    code=ResultCode.COMPLETED,
    reason=0,
    fault=0,
    state_after=ARM_TASK_IDLE,
    requested=(0.31, 0.0, -0.04),
    requested_gripper=0.0,
    accepted=(0.31, 0.0, -0.04),
    accepted_gripper=0.0,
    current=(0.31, 0.0, -0.04),
    current_gripper=0.0,
):
    payload = struct.pack(
        "<I8B12f",
        tick,
        seq,
        cmd,
        src,
        code,
        reason,
        fault,
        state_after,
        0,
        *requested,
        requested_gripper,
        *accepted,
        accepted_gripper,
        *current,
        current_gripper,
    )
    return mcu_frame(ARM_TARGET, 0x81, payload)


def arm_demo(
    tick=1000,
    seq=0,
    cmd=0x0B,
    src=BT,
    state=2,
    step=6,
    step_count=7,
    holding=2,
    reason=0,
    progress=1.0,
):
    payload = struct.pack(
        "<I8Bf", tick, seq, cmd, src, state, step, step_count, holding, reason, progress
    )
    return mcu_frame(ARM_TARGET, 0x83, payload)


def lift_status(homed=1, busy=0, fault=0, current=0.24, target=0.24):
    payload = struct.pack("<4B2f", homed, busy, fault, 0, current, target)
    return mcu_frame(LIFT_TARGET, 0x80, payload)


def chassis_status(tick=1000, state=0, block=0):
    payload = struct.pack("<I4B6f", tick, state, 0, block, 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    return mcu_frame(1, 0x80, payload)


class FakeTransport:
    """Records writes; feeds injected RX bytes to the client's reader thread."""

    def __init__(self):
        self.writes = []
        self.rx = deque()
        self.cond = threading.Condition()

    def read(self):
        with self.cond:
            self.cond.wait_for(lambda: self.rx, timeout=0.02)
            return self.rx.popleft() if self.rx else b""

    def write(self, data):
        self.writes.append(data)
        return len(data)

    def close(self):
        pass

    def inject(self, data):
        with self.cond:
            self.rx.append(data)
            self.cond.notify_all()


def make_client(transport, source=BT):
    c = ArmClient(transport, source, status_age=5.0)
    return c


class TestCrc(unittest.TestCase):
    def test_known_vector(self):
        # CRC-8/ATM standard check value; matches STM32 alg_crc8_atm and K1 crc8_atm.
        self.assertEqual(crc8(b"123456789"), 0xF4)
        self.assertEqual(crc8(b"\x00"), 0x00)

    def test_frame_roundtrip(self):
        f = Frame(BT, ARM_TARGET, Command.TOP_PICK_HOLD, 0x21, b"\x00" * 16)
        raw = f.encode()
        self.assertEqual(raw[:2], b"\xa5\x5a")
        parsed = Parser().feed(raw)
        self.assertEqual(len(parsed), 1)
        self.assertEqual(parsed[0].command, Command.TOP_PICK_HOLD)
        self.assertEqual(parsed[0].source, BT)
        self.assertEqual(parsed[0].target, ARM_TARGET)
        self.assertEqual(parsed[0].sequence, 0x21)


class TestComboPayload(unittest.TestCase):
    TCP_CMDS = [
        "TOP_PICK_HOLD",
        "TOP_PICK_PLACE_LEFT",
        "TOP_PICK_PLACE_RIGHT",
        "TOP_PLACE_FROM_HOLD",
        "TOP_PLACE_FROM_LEFT",
        "TOP_PLACE_FROM_RIGHT",
        "FRONT_PLACE_FROM_HOLD",
        "FRONT_PLACE_FROM_LEFT",
        "FRONT_PLACE_FROM_RIGHT",
        "FRONT_PICK_HOLD",
        "FRONT_PICK_PLACE_LEFT",
        "FRONT_PICK_PLACE_RIGHT",
    ]
    TRAVEL_CMDS = ["PLACE_LEFT", "PLACE_RIGHT"]

    def test_tcp_payload_16_bytes(self):
        for name in self.TCP_CMDS:
            p = command_payload(Command[name], (0.31, 0.0, -0.04, 0.24))
            self.assertEqual(len(p), 16, name)
            got = struct.unpack("<4f", p)
            for a, b in zip(got, (0.31, 0.0, -0.04, 0.24), strict=True):
                self.assertAlmostEqual(a, b, places=6)

    def test_travel_payload_4_bytes(self):
        for name in self.TRAVEL_CMDS:
            p = command_payload(Command[name], (0.24,))
            self.assertEqual(len(p), 4, name)
            self.assertAlmostEqual(struct.unpack("<f", p)[0], 0.24, places=6)

    def test_exact_frame_lengths(self):
        tcp = Frame(
            BT,
            ARM_TARGET,
            Command.TOP_PICK_HOLD,
            0,
            command_payload(Command.TOP_PICK_HOLD, (0.31, 0, -0.04, 0.24)),
        ).encode()
        self.assertEqual(len(tcp), 24)
        travel = Frame(
            HOST, ARM_TARGET, Command.PLACE_LEFT, 0, command_payload(Command.PLACE_LEFT, (0.24,))
        ).encode()
        self.assertEqual(len(travel), 12)

    def test_all_fourteen_commands_both_sources(self):
        for name in self.TCP_CMDS + self.TRAVEL_CMDS:
            cmd = Command[name]
            vals = (0.31, 0, -0.04, 0.24) if name in self.TCP_CMDS else (0.24,)
            for src in (BT, HOST):
                raw = Frame(src, ARM_TARGET, cmd, 0x2A, command_payload(cmd, vals)).encode()
                parsed = Parser().feed(raw)
                self.assertEqual(len(parsed), 1)
                self.assertEqual(parsed[0].source, src)
                self.assertEqual(parsed[0].command, cmd)

    def test_sequence_wraparound(self):
        f = Frame(
            BT, ARM_TARGET, Command.PLACE_LEFT, 0xFF, command_payload(Command.PLACE_LEFT, (0.24,))
        )
        self.assertEqual(Parser().feed(f.encode())[0].sequence, 0xFF)
        self.assertEqual((0xFF + 1) & 0xFF, 0x00)

    def test_reject_wrong_arity(self):
        with self.assertRaises(ValueError):
            command_payload(Command.TOP_PICK_HOLD, (0.31, 0.0, -0.04))
        with self.assertRaises(ValueError):
            command_payload(Command.PLACE_LEFT, (0.31, 0.0, -0.04, 0.24))

    def test_tcp_vs_release_independent(self):
        a = command_payload(Command.TOP_PICK_HOLD, (0.31, 0, -0.04, 0.24))
        b = command_payload(Command.TOP_PLACE_FROM_HOLD, (0.25, 0.1, -0.02, 0.24))
        self.assertNotEqual(a, b)
        for a_val, b_val in zip(struct.unpack("<3f", a[:12]), (0.31, 0.0, -0.04), strict=True):
            self.assertAlmostEqual(a_val, b_val, places=6)
        for a_val, b_val in zip(struct.unpack("<3f", b[:12]), (0.25, 0.1, -0.02), strict=True):
            self.assertAlmostEqual(a_val, b_val, places=6)


class TestParser(unittest.TestCase):
    def test_fragmentation(self):
        raw = Frame(
            BT, ARM_TARGET, Command.PLACE_LEFT, 1, command_payload(Command.PLACE_LEFT, (0.24,))
        ).encode()
        p = Parser()
        self.assertEqual(p.feed(raw[:3]), [])
        self.assertEqual(len(p.feed(raw[3:])), 1)

    def test_sticky_concatenation(self):
        a = Frame(
            BT, ARM_TARGET, Command.PLACE_LEFT, 1, command_payload(Command.PLACE_LEFT, (0.24,))
        ).encode()
        b = Frame(
            BT, ARM_TARGET, Command.PLACE_RIGHT, 2, command_payload(Command.PLACE_RIGHT, (0.25,))
        ).encode()
        self.assertEqual(
            [f.command for f in Parser().feed(a + b)], [Command.PLACE_LEFT, Command.PLACE_RIGHT]
        )

    def test_leading_residue(self):
        raw = Frame(
            BT, ARM_TARGET, Command.PLACE_LEFT, 1, command_payload(Command.PLACE_LEFT, (0.24,))
        ).encode()
        self.assertEqual(Parser().feed(b"\xde\xad" + raw)[0].command, Command.PLACE_LEFT)

    def test_crc_error_skipped(self):
        raw = bytearray(
            Frame(
                BT, ARM_TARGET, Command.PLACE_LEFT, 1, command_payload(Command.PLACE_LEFT, (0.24,))
            ).encode()
        )
        raw[-1] ^= 0xFF
        self.assertEqual(Parser().feed(bytes(raw)), [])


class TestCargo(unittest.TestCase):
    def setUp(self):
        self.output = io.StringIO()
        redirect = redirect_stdout(self.output)
        redirect.__enter__()
        self.addCleanup(redirect.__exit__, None, None, None)
        self.cargo = business.Cargo()
        self.cargo.confirm(["empty"])

    def test_top_pick_allows_store(self):
        self.cargo.require("top-pick")
        self.cargo.finish("top-pick")
        self.cargo.require("place-right")
        self.cargo.require("place-left")

    def test_no_fictitious_hold(self):
        for cmd in ("place-right", "place-left", "carry", "release"):
            self.cargo.require(cmd)
            self.assertFalse(self.cargo.confirmed_held)
        self.cargo.confirm(["held", "?", "?"])
        self.assertFalse(self.cargo.confirmed_held)

    def test_unknown_slot_is_optional(self):
        self.cargo.confirm(["empty", "?", "empty"])
        self.cargo.require("top-right")
        self.cargo.require("top-left")
        self.assertEqual(self.cargo.left, "?")

    def test_tray_unknown_after_release(self):
        self.cargo.finish("top-right")
        self.assertEqual(self.cargo.right, "?")
        self.cargo.require("release-right")
        self.assertEqual(self.cargo.right, "?")

    def test_empty_test_keeps_slots(self):
        self.cargo.confirm(["empty", "loaded", "empty"])
        self.cargo.require("test-right")
        self.cargo.finish("test-right")
        self.cargo.require("release-left")

    def test_recorded_occupied_tray_is_display_only(self):
        self.cargo.confirm(["empty", "loaded", "empty"])
        for cmd in ("top-left", "front-left", "test-left"):
            self.cargo.require(cmd)
        self.assertEqual(self.cargo.left, "loaded")
        self.assertEqual("", self.output.getvalue())

    def test_release_from_hand(self):
        self.cargo.confirm(["held", "empty", "loaded"])
        self.cargo.require("release")
        self.cargo.require("release-right")
        self.cargo.finish("top-pick")
        self.cargo.confirm(["empty"])
        self.cargo.require("front-release")
        with self.assertRaises(ArmError):
            self.cargo.require("release-right")

    def test_release_right(self):
        self.cargo.confirm(["empty", "empty", "loaded"])
        self.cargo.require("release-right")
        self.cargo.finish("release-right")
        self.assertEqual(self.cargo.right, "?")

    def test_release_left(self):
        self.cargo.confirm(["empty", "loaded", "empty"])
        self.cargo.require("release-left")
        self.cargo.finish("release-left")
        self.assertEqual(self.cargo.left, "?")


class TestPlan(unittest.TestCase):
    def setUp(self):
        self.config = business.Config()

    def test_top_pick_single_step(self):
        tcp = (0.30, 0.0, -0.04)
        (step,) = business.plan(self.config, "top-pick", tcp)
        self.assertEqual(step.command, Command.TOP_PICK_HOLD)
        self.assertEqual(step.values, tcp)

    def test_place_left_travel_only(self):
        (step,) = business.plan(self.config, "place-left")
        self.assertEqual((step.command, step.values), (Command.PLACE_LEFT, ()))

    def test_top_pick_default_target(self):
        (step,) = business.plan(self.config, "top-pick")
        self.assertEqual(step.values, tuple(self.config.profiles["top"]["target_xyz"]))
        self.assertEqual(len(command_payload(step.command, (*step.values, 0.24))), 16)

    def test_front_requires_calibration(self):
        self.config.front_pick_enabled = False
        with self.assertRaises(ValueError):
            business.plan(self.config, "front-pick", (0.31, 0, -0.04))


class TestOverTemperature(unittest.TestCase):
    def setUp(self):
        self.transport = FakeTransport()
        self.client = make_client(self.transport)
        self.addCleanup(self.client.close)

    def report(self, tick, flags=1, *, prefix=b""):
        tick &= 0xFFFFFFFF
        self.transport.inject(
            lift_status()
            + chassis_status(tick=tick)
            + arm_motion(tick=tick)
            + prefix
            + arm_status(tick=tick, fault_flags=flags)
        )
        with self.client.condition:
            self.assertTrue(
                self.client.condition.wait_for(
                    lambda: self.client.status and self.client.status.tick_ms == tick, timeout=1
                )
            )

    def test_tick_wrap_and_confirmation_across_chains(self):
        start = 0xFFFFFF00
        with self.assertLogs("arm_debugger.client", level="WARNING") as logs:
            self.report(start)
            self.assertEqual(self.client.snapshot().fault_flags, 1)
            self.client.begin_chain()
            self.report(start + 4999)
            self.client.begin_chain()
            self.report(start + 5000)
        self.assertEqual(len(logs.output), 1)
        with self.assertRaisesRegex(ArmError, "fault=0x1"):
            self.client.platform()
        with self.assertRaises(ArmError):
            self.client.execute(Command.GRIP)
        self.assertFalse(self.transport.writes)
        self.report(start + 5050, flags=0)
        # A normal frame must not revive the interrupted chain.
        with self.assertRaisesRegex(ArmError, "fault=0x1"):
            self.client.platform()
        self.client.begin_chain()

    def test_normal_frame_resets_timer_even_inside_one_read(self):
        with self.assertLogs("arm_debugger.client", level="WARNING") as logs:
            self.report(0)
            self.client.begin_chain()
            self.report(5000, prefix=arm_status(tick=4999))
            self.report(9999)
            self.client.platform()
            self.report(10000)
        self.assertEqual(len(logs.output), 2)
        with self.assertRaisesRegex(ArmError, "fault=0x1"):
            self.client.platform()

    def test_transient_mixed_fault_still_latches(self):
        self.report(1000, flags=0)
        self.client.begin_chain()
        with self.assertLogs("arm_debugger.client", level="WARNING"):
            self.report(1100, flags=0, prefix=arm_status(tick=1050, fault_flags=3))
        with self.assertRaisesRegex(ArmError, "fault=0x3"):
            self.client.platform()

    def test_over_temp_never_masks_expired_feedback(self):
        with self.assertLogs("arm_debugger.client", level="WARNING"):
            self.report(1000)
        self.client.begin_chain()
        with self.client.condition:
            self.client.status_received = 0
            with self.assertRaisesRegex(ArmError, "ARM反馈缺失或过期"):
                self.client.platform()

    def test_five_seconds_during_motion_interrupts_without_auto_stop_or_retry(self):
        self.report(1000, flags=0)
        self.client.begin_chain()

        def reply(data):
            self.transport.writes.append(data)
            self.transport.inject(
                arm_status(tick=1050, fault_flags=1)
                + arm_status(tick=6050, fault_flags=1)
                + arm_status(tick=6100)
            )

        self.transport.write = reply
        with (
            self.assertLogs("arm_debugger.client", level="WARNING"),
            self.assertRaisesRegex(ArmError, "fault=0x1"),
        ):
            self.client.execute(Command.MOVE_POSE, (0.29, 0, 0.09, 0.8, 0.55), timeout=1)
        self.assertIsNotNone(self.client.unresolved)
        with self.assertRaisesRegex(ArmError, "unresolved"):
            self.client.execute(Command.GRIP)
        self.assertEqual(len(self.transport.writes), 1)


class TestClientCombo(unittest.TestCase):
    def _prime(self, client, t, tick=1000):
        t.inject(lift_status(current=0.24, target=0.24))
        t.inject(chassis_status(tick=tick))
        t.inject(arm_status(tick=tick))
        t.inject(arm_motion(tick=tick))
        for _ in range(50):
            if client.lift.status and client.status and client.motion and client.chassis:
                break
            time.sleep(0.01)

    def _respond(self, t, tick, cmd=Command.TOP_PICK_HOLD, src=BT, seq=0):
        t.inject(arm_result(tick=tick, cmd=cmd, src=src, seq=seq, code=ResultCode.ACCEPTED))
        t.inject(arm_result(tick=tick + 1, cmd=cmd, src=src, seq=seq, code=ResultCode.COMPLETED))
        t.inject(
            arm_demo(
                tick=tick + 1, cmd=cmd, src=src, seq=seq, state=2, step=6, step_count=7, holding=2
            )
        )
        t.inject(arm_status(tick=tick + 1))

    def test_missing_and_expired_reports_block_motion(self):
        transport = FakeTransport()
        client = make_client(transport)
        self.addCleanup(client.close)
        for snapshot in (client.snapshot, client.motion_snapshot, client.lift.snapshot):
            with self.assertRaises(ArmError):
                snapshot(timeout=0)
        self._prime(client, transport)
        for owner, field, label in (
            (client, "status_received", "ARM"),
            (client, "motion_received", "MOTION"),
            (client, "chassis_received", "底盘"),
            (client.lift, "received", "升降"),
        ):
            with self.subTest(label=label):
                stamp = getattr(owner, field)
                for invalid in (0, stamp - client.status_age - 1):
                    setattr(owner, field, invalid)
                    with self.assertRaisesRegex(ArmError, label):
                        client.platform()
                setattr(owner, field, stamp)
        self.assertFalse(transport.writes)

    def test_platform_rejects_unsafe_binary_feedback_before_first_step(self):
        from arm_debugger import bench
        from arm_debugger.sequences import Config

        config = Config()
        route = bench.plan(config, "front-pick")
        for arm, motion, lift, chassis, error in (
            ({"busy": 1}, {}, {}, {}, "忙"),
            ({"active_src": HOST}, {}, {}, {}, "控制权"),
            ({"fault": 1}, {}, {}, {}, "机械臂互锁"),
            ({"fault_flags": 2}, {}, {}, {}, "机械臂互锁"),
            ({"fault_flags": 3}, {}, {}, {}, "机械臂互锁"),
            ({"fault_flags": 1, "fault": 1}, {}, {}, {}, "机械臂互锁"),
            ({"fault_flags": 1}, {"feedback": 0x1E}, {}, {}, "feedback"),
            ({}, {"feedback": 0x1E}, {}, {}, "feedback"),
            ({}, {}, {"homed": 0}, {}, "homed"),
            ({}, {}, {"busy": 1}, {}, "busy"),
            ({}, {}, {"fault": 1}, {}, "fault"),
            ({}, {}, {"current": 0.5}, {}, "越界"),
            ({}, {}, {}, {"state": 1}, "底盘互锁"),
            ({}, {}, {}, {"block": 1}, "block"),
        ):
            with self.subTest(arm=arm, motion=motion, lift=lift, chassis=chassis):
                transport = FakeTransport()
                client = make_client(transport)
                self.addCleanup(client.close)
                transport.inject(
                    arm_status(**arm)
                    + arm_motion(**motion)
                    + lift_status(**lift)
                    + chassis_status(**chassis)
                )
                session = bench.Bench(config, client, business.Cargo())
                with redirect_stdout(io.StringIO()):
                    session.select(route, ())
                    with self.assertRaisesRegex(ArmError, error):
                        session.advance(False)
                self.assertFalse(transport.writes)

    def test_wrong_command_stale_and_duplicate_results_cannot_override_grip_empty(self):
        transport = FakeTransport()
        client = make_client(transport)
        self.addCleanup(client.close)
        self._prime(client, transport)
        seq = (client.sequence + 1) & 0xFF

        def reply(data):
            transport.writes.append(data)
            transport.inject(
                arm_result(tick=1100, cmd=Command.GRIPPER, seq=seq)
                + arm_result(tick=1000, cmd=Command.GRIP, seq=seq)
                + arm_result(tick=1101, cmd=Command.GRIP, seq=seq, code=ResultCode.FAILED, reason=9)
                + arm_result(tick=1102, cmd=Command.GRIP, seq=seq)
            )

        transport.write = reply
        with self.assertRaisesRegex(ArmError, "reason=9"):
            client.execute(Command.GRIP, timeout=1)
        self.assertEqual(len(transport.writes), 1)
        self.assertEqual(client.history[-1].terminal.code, ResultCode.FAILED)

    def test_one_combo_one_frame(self):
        t = FakeTransport()
        client = make_client(t)
        self.addCleanup(client.close)
        self._prime(client, t)
        client.guard_z = 0.24
        client.motion_snapshot()
        client.lift.snapshot()

        def run():
            try:
                client.execute(Command.TOP_PICK_HOLD, (0.31, 0.0, -0.04), timeout=5)
            except Exception as exc:  # noqa: BLE001
                self._exc = exc

        thread = threading.Thread(target=run)
        thread.start()
        for _ in range(200):
            if t.writes:
                break
            time.sleep(0.01)
        self.assertEqual(len(t.writes), 1, "combo command must produce exactly one write")
        raw = t.writes[0]
        self.assertEqual(raw[:5], bytes((0xA5, 0x5A, BT, ARM_TARGET, Command.TOP_PICK_HOLD)))
        self.assertEqual(raw[6], 16)
        self._respond(t, tick=1100, cmd=Command.TOP_PICK_HOLD, src=BT, seq=raw[5])
        deadline = time.monotonic() + 5
        while thread.is_alive() and time.monotonic() < deadline:
            t.inject(arm_status(tick=1200))
            time.sleep(0.05)
        thread.join(timeout=5)
        if getattr(self, "_exc", None):
            raise self._exc
        self.assertEqual(len(t.writes), 1, "no extra frames after success")

    def test_wrong_sequence_ignored(self):
        t = FakeTransport()
        client = make_client(t)
        self.addCleanup(client.close)
        self._prime(client, t)
        client.guard_z = 0.24

        def run():
            try:
                client.execute(Command.PLACE_LEFT, (), timeout=2)
            except Exception as exc:  # noqa: BLE001
                self._exc = exc

        thread = threading.Thread(target=run)
        thread.start()
        for _ in range(200):
            if t.writes:
                break
            time.sleep(0.01)
        seq = t.writes[0][5]
        t.inject(
            arm_result(
                tick=1100,
                cmd=Command.PLACE_LEFT,
                src=BT,
                seq=(seq + 1) & 0xFF,
                code=ResultCode.COMPLETED,
            )
        )
        time.sleep(0.1)
        thread.join(timeout=2)
        self.assertIsInstance(getattr(self, "_exc", None), ArmError)

    def test_wrong_source_ignored(self):
        t = FakeTransport()
        client = make_client(t)
        self.addCleanup(client.close)
        self._prime(client, t)
        client.guard_z = 0.24

        def run():
            try:
                client.execute(Command.PLACE_LEFT, (), timeout=2)
            except Exception as exc:  # noqa: BLE001
                self._exc = exc

        thread = threading.Thread(target=run)
        thread.start()
        for _ in range(200):
            if t.writes:
                break
            time.sleep(0.01)
        seq = t.writes[0][5]
        # A result from the wrong source must never resolve a BT-session request.
        t.inject(
            arm_result(
                tick=1100, cmd=Command.PLACE_LEFT, src=HOST, seq=seq, code=ResultCode.COMPLETED
            )
        )
        time.sleep(0.1)
        thread.join(timeout=2)
        self.assertIsInstance(getattr(self, "_exc", None), ArmError)

    def test_direct_reject(self):
        t = FakeTransport()
        client = make_client(t)
        self.addCleanup(client.close)
        self._prime(client, t)
        client.guard_z = 0.24

        def run():
            try:
                client.execute(Command.TOP_PICK_HOLD, (0.31, 0.0, -0.04), timeout=3)
            except Exception as exc:  # noqa: BLE001
                self._exc = exc

        thread = threading.Thread(target=run)
        thread.start()
        for _ in range(200):
            if t.writes:
                break
            time.sleep(0.01)
        self.assertEqual(len(t.writes), 1)
        seq = t.writes[0][5]
        t.inject(
            arm_result(
                tick=1100,
                cmd=Command.TOP_PICK_HOLD,
                src=BT,
                seq=seq,
                code=ResultCode.REJECTED,
                reason=1,
            )
        )
        thread.join(timeout=3)
        self.assertIsInstance(getattr(self, "_exc", None), ArmError)
        self.assertEqual(len(t.writes), 1, "reject must not emit extra frames")


if __name__ == "__main__":
    unittest.main(verbosity=2)
