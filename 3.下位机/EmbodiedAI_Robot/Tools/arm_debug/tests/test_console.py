"""Console regression tests. No serial device or virtual port is opened."""

import io
import json
import math
import struct
import tempfile
import time
import unittest
from contextlib import redirect_stdout
from functools import partial
from pathlib import Path
from unittest.mock import patch

from test_offline import arm_demo, arm_motion, arm_result, arm_status, chassis_status, lift_status

from arm_debugger import bench, business, cli
from arm_debugger.client import ArmClient, ArmError
from arm_debugger.protocol import ARM_TARGET, BT, HOST, Command, LiftCommand, Parser, ResultCode
from arm_debugger.sequences import Config


def synthetic_pick(data):
    """Fictitious values for offline tests only. Never export to the project."""
    data["profiles"]["front_pick"].update(calibrated=True, target_xyz=[0.36, 0.01, 0.04])
    for key, xyz in {
        "ready": [0.23, 0, 0.17],
        "approach": [0.31, 0.01, 0.04],
        "contact": [0.36, 0.01, 0.04],
        "retract": [0.29, 0.01, 0.04],
        "carry": [0.22, 0, 0.14],
    }.items():
        data["actions"]["front_pick." + key].pop("offset_pose", None)
        data["actions"]["front_pick." + key]["pose"] = [*xyz, math.pi / 2, 0]
    data["actions"]["front_pick.open"]["angle_rad"] = 1.2
    return data


class ConsoleTests(unittest.TestCase):
    def setUp(self):
        self.cfg = Config()
        self.cargo = business.Cargo()
        output = redirect_stdout(io.StringIO())
        self.output = output.__enter__()
        self.addCleanup(output.__exit__, None, None, None)

    def parse(self, command):
        return cli.parse(command.split(), self.cfg)

    def execute_tray(self, client, side):
        session = bench.Bench(self.cfg, client, self.cargo)
        session.select(self.parse("preview test-" + side).route, ())
        session.advance(True)

    def test_queries_and_manual(self):
        for name in ("status", "motion", "monitor 2", "lift status", "j1"):
            self.assertTrue(self.parse(name).read_only)
        self.assertEqual(self.parse("lift stop").lift, LiftCommand.STOP)
        self.assertEqual(self.parse("lift z 0.2").values, (0.2,))
        self.assertEqual(self.parse("arm home").steps[0].command, Command.HOME)
        self.assertEqual(self.parse("open").steps[0].values, (1.3,))
        self.assertEqual(self.parse("grip").steps[0].command, Command.GRIP)
        self.assertEqual(self.parse("j1 .2 --rad").steps[0].values, (0.2, 1))
        angles = self.parse("joints 30 -55 56 80.16 85.69").steps[0].values
        self.assertAlmostEqual(angles[0], math.pi / 6)
        self.assertAlmostEqual(angles[1], math.radians(-55))
        self.assertEqual(angles[-1], 1)

    def test_bad_arguments_and_preview_never_open(self):
        with (
            patch.object(cli, "SerialTransport") as serial,
            patch.object(cli, "validate_bluetooth_port") as port,
        ):
            for line in (
                "top-pick nan 0 0",
                "top-pick .2 0",
                "top-right",
                "test-right",
                "lift z 90",
                "select fetch",
                "run side-pick",
                "place-right 0 0 0",
                "front-left",
                "test-right 1 2 3",
                "joints 1 2",
                "grip 1",
                "arm run top-right",
                "status extra",
                "j1 --rad",
            ):
                with self.subTest(line=line):
                    self.assertEqual(cli.main(["--port", "COM6", *line.split()]), 1)
            self.assertEqual(cli.main(["preview", "test-right"]), 0)
            self.assertEqual(cli.main(["preview", "top-pick", "0.30", "0", "-0.04"]), 0)
            serial.assert_not_called()
            port.assert_not_called()

    def test_override_does_not_persist(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "bench.json"
            data = self.cfg.data
            data["profiles"]["top"]["target_xyz"][0] = 0.28
            data["profiles"]["release"]["target_xyz"][0] = 0.29
            path.write_text(json.dumps(data), encoding="utf-8")
            self.cfg = Config(path)
            self.assertEqual(self.parse("fw top-left").steps[0].values[0], 0.28)
            self.assertEqual(
                self.parse("fw top-pick-place-left --target .30 0 -.04").steps[0].values[0], 0.30
            )
            self.assertEqual(self.parse("fw release-right").steps[0].values[0], 0.29)
            self.assertEqual(self.parse("fw top-pick").steps[0].values[0], 0.28)
            self.assertEqual(json.loads(path.read_text(encoding="utf-8")), data)

    def test_cargo(self):
        self.cargo.require("test-right")
        cli.local(self.parse("cargo empty empty loaded"), self.cargo)
        cli.local(self.parse("cargo"), self.cargo)
        self.assertIn("手 empty  左 empty  右 loaded", self.output.getvalue())
        self.cargo.require("release-right")
        for action in ("test-right", "place-left", "release-left", "top-right", "carry"):
            self.cargo.require(action)
        self.assertNotIn("记录为", self.output.getvalue())
        self.cargo.finish("release-right")
        self.assertEqual(self.cargo.right, "?")
        self.cargo.finish("top-pick")
        self.cargo.require("place-left")
        with self.assertRaises(ArmError):
            self.cargo.require("test-right")

    def test_main_fw_without_notes_and_firmware_rejection(self):
        for mode, result in ((None, 0), ("reject", 1)):
            port = Reports(mode=mode)
            with patch.object(cli, "SerialTransport", return_value=port):
                self.assertEqual(
                    cli.main(["--port", "unused", "--link", "host", "fw-legacy", "front-release"]), result
                )
            self.assertEqual([f.command for f in port.frames], [Command.FRONT_PLACE_FROM_HOLD])
            self.assertEqual(port.frames[0].payload, struct.pack("<4f", 0.358, 0, 0.092, 0.2017))

    def test_confirmed_demo_hold_survives_notes(self):
        port = Reports()
        client = ArmClient(port, BT)
        self.addCleanup(client.close)
        cli.dispatch(self.parse("fw-legacy front-pick"), client, self.cargo)
        self.cargo.confirm(["empty"])
        self.assertTrue(self.cargo.confirmed_held)
        with self.assertRaises(ArmError):
            cli.dispatch(self.parse("fw-legacy top-left"), client, self.cargo)
        cli.dispatch(self.parse("fw-legacy front-release"), client, self.cargo)
        self.assertFalse(self.cargo.confirmed_held)
        self.assertEqual([f.command for f in port.frames], [0x16, 0x13])

    def test_interrupted_fw_holding_blocks_new_pick_despite_notes(self):
        port = Reports(failure=True)
        client = ArmClient(port, BT)
        self.addCleanup(client.close)
        with self.assertRaisesRegex(ArmError, "reason=16"):
            cli.dispatch(self.parse("fw-legacy front-pick"), client, self.cargo)
        self.assertTrue(self.cargo.confirmed_held)
        self.cargo.confirm(["empty"])
        with self.assertRaisesRegex(ArmError, "确认持物"):
            cli.dispatch(self.parse("fw-legacy top-pick"), client, self.cargo)
        self.assertEqual([f.command for f in port.frames], [0x16])

    def test_fw_hold_stop_requires_verified_demo(self):
        for invalid in (False, True):
            port = Reports(bad_count=invalid)
            client = ArmClient(port, BT)
            self.addCleanup(client.close)
            cargo = business.Cargo()
            with patch.object(client, "_wait_reached", side_effect=ArmError("stale")):
                with self.assertRaisesRegex(ArmError, "DEMO" if invalid else "stale"):
                    cli.dispatch(self.parse("fw-legacy front-pick"), client, cargo)
            cli.dispatch(self.parse("stop"), client, cargo)
            self.assertIsNone(client.unresolved)
            self.assertEqual(cargo.confirmed_held, not invalid)
            self.assertEqual([f.command for f in port.frames], [0x16, 0])

    def test_tray_rejects_missing_slow_descent(self):
        self.cfg.actions["top.place_left_down"]["speed_scale"] = 1
        with self.assertRaises(ValueError):
            bench.validate_routes(self.cfg)

    def test_tray_commands_and_wait(self):
        for side, sign in (("left", 1), ("right", -1)):
            port = Reports()
            client = ArmClient(port, BT)
            self.addCleanup(client.close)
            self.cargo.confirm(["empty"])
            with patch("builtins.input", side_effect=AssertionError("unexpected prompt")):
                self.execute_tray(client, side)
            self.assertEqual([s.command for s in port.frames], [3, 10, 8, 8, 8, 4, 8, 8, 10])
            self.assertTrue(all(s.target == ARM_TARGET for s in port.frames))
            _, y, z, _, _, speed = struct.unpack("<6f", port.frames[4].payload)
            self.assertAlmostEqual(y, sign * 0.0928)
            self.assertAlmostEqual(z, -0.0215)
            self.assertAlmostEqual(speed, 1 / 6)
            self.assertGreaterEqual(port.times[6] - port.times[5], 0.30)
            self.assertFalse(self.cargo.confirmed_held)
            self.assertIn("top.place_", self.output.getvalue())

    def test_compound_frames(self):
        for source in (BT, HOST):
            port = Reports()
            client = ArmClient(port, source)
            self.addCleanup(client.close)
            for name, command in business.COMBOS.items():
                with self.subTest(source=source, name=name):
                    self.cargo = business.Cargo()
                    pick = name in ("front-pick", "front-left", "front-right")
                    line = "fw-legacy " + name + (" .34 .02 .08" if pick else "")
                    cli.dispatch(self.parse(line), client, self.cargo)
                    f = port.frames[-1]
                    if pick:
                        self.assertEqual(f.payload[:12], struct.pack("<3f", 0.34, 0.02, 0.08))
                    self.assertEqual((f.source, f.command), (source, command))
                    self.assertAlmostEqual(struct.unpack("<f", f.payload[-4:])[0], 0.2017)
                    self.assertEqual(len(f.payload), 4 if name.startswith("place-") else 16)
            self.assertEqual(len(port.frames), 14)

    def test_point_and_preview(self):
        with patch.object(cli, "SerialTransport") as port:
            self.assertEqual(
                cli.main(["preview", "point", "front_place.insert", ".43", ".01", ".045"]), 0
            )
            self.assertEqual(cli.main(["preview", "front-place-from-right"]), 0)
            self.assertIn("19 步，18 条基础指令", self.output.getvalue())
            port.assert_not_called()
        step = self.parse("point front_place.insert .43 .01 .045").steps[0]
        self.assertEqual(step.command, Command.MOVE_LINEAR)
        self.assertAlmostEqual(step.values[2], 0.050)
        self.assertEqual(self.parse("point front_place.open").steps[0].values, (1.1,))
        self.assertEqual(self.parse("point top.place_left_down").steps[0].values[-1], 1 / 6)
        for text in ("point grip", "point stop", "point top.safe 0 0 0", "point settle"):
            with self.assertRaises(ValueError):
                self.parse(text)

    def test_named_point_is_one_guarded_command(self):
        port = Reports()
        client = ArmClient(port, HOST)
        self.addCleanup(client.close)
        cli.dispatch(self.parse("point front_place.open"), client, self.cargo)
        self.assertEqual([f.command for f in port.frames], [Command.GRIPPER])
        self.assertEqual(self.cargo.hand, "empty")
        self.assertIsNone(client.guard_z)
        with self.assertRaisesRegex(ArmError, "组合命令"):
            business.run(client, self.cargo, "front-pick", self.parse("preview test-left").steps)
        self.assertEqual(len(port.frames), 1)

    def test_reject_before_motion_preserves_cargo(self):
        port = Reports(mode="reject")
        client = ArmClient(port, BT)
        self.addCleanup(client.close)
        self.cargo.confirm(["empty", "loaded", "empty"])
        with self.assertRaisesRegex(ArmError, "reason=7"):
            cli.dispatch(self.parse("fw-legacy front-release-left"), client, self.cargo)
        self.assertEqual((self.cargo.hand, self.cargo.left), ("empty", "loaded"))
        self.assertIsNone(client.unresolved)
        self.assertEqual(len(port.frames), 1)

    def test_after_accept_timeout_blocks_next_motion(self):
        port = Reports(mode="accepted_only")
        client = ArmClient(port, HOST)
        self.addCleanup(client.close)
        client.begin_chain()
        with self.assertRaisesRegex(ArmError, "accepted=True"):
            client.execute(Command.FRONT_PLACE_FROM_HOLD, (0.41, 0, 0.05), timeout=0.2)
        self.assertIsNotNone(client.unresolved)
        with self.assertRaisesRegex(ArmError, "unresolved"):
            client.execute(Command.GRIP)
        self.assertEqual(len(port.frames), 1)

    def test_missing_terminal_detail_blocks_motion(self):
        port = Reports(mode="result_only")
        client = ArmClient(port, BT)
        self.addCleanup(client.close)
        client.begin_chain()
        with self.assertRaisesRegex(ArmError, "Missing terminal DEMO"):
            client.execute(Command.FRONT_PLACE_FROM_HOLD, (0.41, 0, 0.05), timeout=0.2)
        self.assertIsNotNone(client.unresolved)
        self.assertEqual(len(port.frames), 1)

    def test_grip_empty_does_not_retry_or_release(self):
        port = Reports(mode="empty")
        client = ArmClient(port, HOST)
        self.addCleanup(client.close)
        self.cargo.confirm(["empty"])
        with patch.object(
            Path, "read_text", return_value=json.dumps(synthetic_pick(self.cfg.firmware.data))
        ):
            self.cfg = Config()
        with self.assertRaisesRegex(ArmError, "reason=9"):
            cli.dispatch(self.parse("fw-legacy front-left"), client, self.cargo)
        self.assertIn("夹持 step=4", self.output.getvalue())
        self.assertEqual(self.cargo.hand, "empty")
        self.assertFalse(self.cargo.confirmed_held)
        self.assertEqual([f.command for f in port.frames], [0x17])

    def test_short_over_temp_allows_ready_motion_and_reached_checks(self):
        port = Reports()
        with (
            self.assertLogs("arm_debugger.client", level="WARNING") as logs,
            patch(__name__ + ".arm_status", partial(arm_status, fault_flags=1)),
        ):
            client = ArmClient(port, BT)
            try:
                cli.dispatch(self.parse("ready"), client, self.cargo)
                self.assertEqual(client.snapshot().fault_flags, 1)
            finally:
                client.close()
        self.assertEqual(len(logs.output), 1)
        self.assertEqual([frame.command for frame in port.frames], [Command.MOVE_POSE])

    def test_platform_transient_latched(self):
        port = Reports(drift=True)
        client = ArmClient(port, BT)
        self.addCleanup(client.close)
        self.cargo.confirm(["empty"])
        with self.assertRaisesRegex(ArmError, "偏移超限"):
            self.execute_tray(client, "right")
        self.assertEqual(len(port.frames), 1)
        self.assertIsNotNone(client.guard_failure)
        self.assertGreater(client.peak_dz, 0.003)
        self.assertIsNone(client.guard_z)

    def test_reason_16_after_release(self):
        port = Reports(failure=True, drift=True)
        client = ArmClient(port, BT)
        self.addCleanup(client.close)
        self.cargo.confirm(["held", "empty", "empty"])
        with self.assertRaisesRegex(ArmError, "reason=16"):
            cli.dispatch(self.parse("fw-legacy place-right"), client, self.cargo)
        self.assertIn("等待落稳 step=6", self.output.getvalue())
        self.assertEqual(self.cargo.hand, "empty")
        self.assertFalse(self.cargo.confirmed_held)
        self.assertEqual(len(port.frames), 1)
        port.drift = port.failure = False
        cli.dispatch(self.parse("j1 30"), client, self.cargo)
        self.assertEqual(port.frames[-1].command, Command.MOVE_J1)

    def test_invalid_terminal_detail(self):
        port = Reports(bad_count=True)
        client = ArmClient(port, BT)
        self.addCleanup(client.close)
        self.cargo.confirm(["empty"])
        with self.assertRaisesRegex(ArmError, "DEMO"):
            cli.dispatch(self.parse("fw-legacy top-pick"), client, self.cargo)
        self.assertIsNotNone(client.unresolved)
        self.cargo.confirm(["empty"])
        with self.assertRaises(ArmError):
            self.execute_tray(client, "right")
        self.assertEqual(len(port.frames), 1)

    def test_read_only_and_eof(self):
        for command in (["status"], ["motion"], ["lift", "status"], []):
            port = Reports()
            with (
                patch.object(cli, "SerialTransport", return_value=port) as serial,
                patch("builtins.input", side_effect=EOFError),
            ):
                self.assertEqual(cli.main(["--port", "unused", "--link", "host", *command]), 0)
                self.assertEqual(serial.call_args.kwargs["read_only"], bool(command))
                self.assertFalse(port.frames)


class Reports:
    """Feed binary response fixtures to the reader thread, including fresh post-result ticks."""

    def __init__(self, *, drift=False, failure=False, bad_count=False, mode=None):
        self.mode = mode
        self.frames = []
        self.times = []
        self.tick = 1000
        self.pending = None
        self.seq = 0
        self.xyz = (0.24, 0, 0.18)
        self.joints = (0, 0, 0, 0, 0)
        self.angle = 0
        self.drift = drift
        self.failure = failure
        self.bad_count = bad_count

    def close(self):
        pass

    def write(self, data):
        (f,) = Parser().feed(data)
        self.frames.append(f)
        self.times.append(time.monotonic())
        self.pending = f

    def read(self):
        time.sleep(0.005)
        self.tick += 10
        if self.pending:
            f = self.pending
            self.pending = None
            self.seq = f.sequence
            cmd = f.command
            args = struct.unpack(f"<{len(f.payload) // 4}f", f.payload)
            if cmd == Command.MOVE_J1:
                self.joints = (args[0], 0, 0, 0, 0)
            if cmd == Command.GRIPPER:
                self.angle = args[0]
            if len(args) >= 3:
                self.xyz = args[:3]
            key = dict(tick=self.tick, seq=self.seq, cmd=cmd, src=f.source)
            data = arm_result(
                **key, code=ResultCode.ACCEPTED, requested=self.xyz, requested_gripper=self.angle
            )
            if self.mode == "reject":
                return arm_result(**key, code=ResultCode.REJECTED, reason=7, requested=self.xyz)
            if self.mode == "accepted_only":
                return data
            if self.mode == "empty":
                data += arm_demo(
                    **key, state=3, step=4, step_count=17, holding=1, reason=9, progress=4 / 17
                )
                return data + arm_result(
                    **key, code=ResultCode.FAILED, reason=9, requested=self.xyz
                )
            if self.drift:
                data += lift_status(current=0.2057) + lift_status(current=0.2017)
            if cmd >= 11 and self.mode != "result_only":
                n = (7, 16, 16, 10, 10, 8, 17, 17, 8, 18, 18, 7, 17, 17)[cmd - 11] + int(
                    self.bad_count
                )
                data += arm_demo(
                    **key,
                    state=3 if self.failure else 2,
                    step=6 if self.failure else n - 1,
                    step_count=n,
                    holding=2 if cmd in (11, 22) else 3,
                    reason=16 if self.failure else 0,
                )
            return data + arm_result(
                **key,
                code=ResultCode.FAILED if self.failure else ResultCode.COMPLETED,
                reason=16 if self.failure else 0,
                requested=self.xyz,
                accepted=self.xyz,
                requested_gripper=self.angle,
                accepted_gripper=self.angle,
            )
        return (
            arm_status(
                tick=self.tick,
                xyz=self.xyz,
                target=self.xyz,
                gripper=self.angle,
                target_gripper=self.angle,
            )
            + arm_motion(
                tick=self.tick, seq=self.seq, joints=self.joints, target_joints=self.joints
            )
            + chassis_status(tick=self.tick)
            + lift_status(current=0.2017, target=0.2)
        )
