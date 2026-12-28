"""Offline profile/firmware contract. Synthetic calibration stays in memory."""

import json
import math
import struct
import unittest
from pathlib import Path
from unittest.mock import patch

from test_console import synthetic_pick

import export_demo_profile
import fake_mcu
import serial_frames
from arm_debugger import business, cli
from arm_debugger.client import DEMO_PHASES
from arm_debugger.protocol import Command
from arm_debugger.sequences import Config


class FrontProfiles(unittest.TestCase):
    def setUp(self):
        self.data = synthetic_pick(Config().firmware.data)

    def profile(self):
        return patch.object(Path, "read_text", return_value=json.dumps(self.data))

    def legacy_pick(self):
        self.data = Config().firmware.data
        self.data["profiles"]["front_pick"]["target_xyz"] = None
        for key, dx in (("approach", -0.04), ("contact", 0), ("retract", -0.04)):
            row = self.data["actions"]["front_pick." + key]
            row["offset_pose"] = [dx, 0, 0, *row.pop("pose")[3:]]
        mock = self.profile()
        mock.start()
        self.addCleanup(mock.stop)
        return Config()

    def test_observation_required_for_legacy_front_pick(self):
        config = self.legacy_pick()
        self.assertIsNone(config.profiles["front_pick"]["target_xyz"])
        for name in ("front-pick", "front-left", "front-right"):
            for args in ([], ["0", "0", "0"]):
                with self.assertRaises(ValueError):
                    cli.parse(["preview", name, *args], config)
        for key in ("approach", "contact", "retract"):
            with self.assertRaises(ValueError):
                cli.parse(["point", "front_pick." + key], config)
        with self.assertRaises(ValueError):
            config.plan("front-pick")
        with self.assertRaises(ValueError):
            serial_frames.generate("host", 0.24, front_pick_target=(0, 0, 0))
        frames = dict(serial_frames.generate("host", 0.24))
        self.assertEqual(len(frames), 14)
        self.assertFalse(any(name.startswith("FRONT_PICK") for name in frames))

    def test_offset_rows_expand_only_at_requested_tcp(self):
        config = self.legacy_pick()
        header = export_demo_profile.render()
        self.assertIn("ARM_DEMO_FRONT_PICK_ENABLED 1U", header)
        self.assertIn("ARM_DEMO_FRONT_PICK_REFERENCE_XYZ {0.0f, 0.0f, 0.0f}", header)
        rows = header.split("arm_demo_front_pick_actions[] = {")[1].split("};")[0]
        self.assertEqual(rows.count("1U, {-0.04f,"), 2)
        self.assertIn("MOVE_LINEAR, 1U, {0.0f, 0.0f, 0.0f,", rows)
        for tcp in ((0.32, 0.01, 0.06), (0.34, -0.02, 0.08)):
            steps = config.plan("front-pick", tcp)
            self.assertEqual(len(steps), 7)
            for i in (0, 6):
                self.assertEqual(steps[i].values, (0.24, 0, 0.18, math.pi / 2, 0))
            self.assertEqual(steps[1].values, (1.3,))
            for i in (2, 3, 5):
                self.assertAlmostEqual(steps[i].values[0], tcp[0] - (0 if i == 3 else 0.04))
                self.assertEqual(steps[i].values[1:5], (*tcp[1:], math.pi / 2, 0))
            for i in (3, 5):
                self.assertEqual(steps[i].command, Command.MOVE_LINEAR)
            frames = dict(serial_frames.generate("bt", 0.24, front_pick_target=tcp))
            self.assertEqual(len(frames), 17)
            for name in ("FRONT_PICK_HOLD", "FRONT_PICK_PLACE_LEFT", "FRONT_PICK_PLACE_RIGHT"):
                self.assertEqual(frames[name].payload, struct.pack("<4f", *tcp, 0.24))
        with self.assertRaises(ValueError):
            business.plan(config, "front-pick")

    def test_front_defaults_overrides_and_fixed_segments(self):
        config = Config().firmware
        reference = (0.358, 0, 0.092)
        frames = dict(serial_frames.generate("bt", 0.24))
        self.assertEqual(len(frames), 17)
        offsets = {
            "front_pick.approach": (-0.040, 0),
            "front_pick.contact": (0, 0),
            "front_pick.retract": (-0.040, 0),
            "front_place.approach": (-0.070, 0.005),
            "front_place.insert": (0, 0.005),
            "front_place.down": (0, 0),
            "front_place.retreat": (-0.070, 0),
        }
        for name, count in (
            ("front-pick", 7),
            ("front-left", 17),
            ("front-right", 17),
            ("front-release", 8),
            ("front-release-left", 18),
            ("front-release-right", 18),
        ):
            default = cli.parse(["preview", name], config).route
            self.assertEqual(default.target, reference)
            self.assertEqual(len(default.steps), count)
            cmd = business.COMBOS[name]
            self.assertEqual(frames[cmd.name].payload, struct.pack("<4f", *reference, 0.24))
            self.assertEqual(cli.parse(["fw", name], config).steps[0].values, reference)
            for tcp in (
                reference,
                (0.355, 0.012, 0.094),
                (0.353, -0.015, 0.087),
                (0.363, 0.015, 0.097),
                (0.34, -0.02, 0.08),
            ):
                with self.subTest(name=name, tcp=tcp):
                    args = [name, *map(str, tcp)]
                    route = cli.parse(["preview", *args], config).route
                    self.assertEqual(route.target, tcp)
                    fw = cli.parse(["fw", *args], config).steps
                    self.assertEqual([(s.command, s.values) for s in fw], [(cmd, tcp)])
                    for step, base in zip(route.steps, default.steps, strict=True):
                        if step.name not in offsets:
                            self.assertEqual(step, base)
                            continue
                        dx, dz = offsets[step.name]
                        self.assertAlmostEqual(step.values[0], tcp[0] + dx)
                        self.assertEqual(step.values[1], tcp[1])
                        self.assertAlmostEqual(step.values[2], tcp[2] + dz)
                        self.assertEqual(step.values[3:5], (math.pi / 2, 0))
                        if step.command == Command.MOVE_LINEAR:
                            speed = 0.2 if step.name == "front_place.down" else 1.0
                            self.assertEqual(step.values[5], speed)
                    self.assertEqual(cli.parse(["preview", name], config).route, default)

    def test_absolute_front_reference_integrity(self):
        header = export_demo_profile.render(check_only=True)
        for key in ("PICK", "PLACE"):
            self.assertIn(f"ARM_DEMO_FRONT_{key}_REFERENCE_XYZ {{0.358f, 0.0f, 0.092f}}", header)
        for profile in ("front_pick", "front_place"):
            with (
                patch.dict(self.data["profiles"][profile], target_xyz=[0.35, 0, 0.09]),
                self.profile(),
            ):
                with self.assertRaisesRegex(ValueError, "reference"):
                    Config()

    def test_invalid_front_coordinates(self):
        config = Config()
        for name in ("front-pick", "front-release"):
            for coords in ("nan 0 0", "0.35 inf 0", "0.35 0", "2 0 0"):
                for mode in ("preview", "fw"):
                    with self.assertRaises(ValueError):
                        cli.parse([mode, name, *coords.split()], config)

    def test_front_region_covers_all_translated_poses(self):
        config = Config().firmware
        header = export_demo_profile.render(check_only=True)
        self.assertIn("ARM_DEMO_FRONT_PICK_TCP_MIN {0.139247f, -0.3f, -0.10552f}", header)
        self.assertIn("ARM_DEMO_FRONT_PICK_TCP_MAX {0.364979f, 0.3f, 0.440926f}", header)
        for tcp in ((0.13, 0, 0.1), (0.365, 0, 0.1), (0.34, -0.301, 0.1), (0.34, 0, 0.441)):
            with self.subTest(tcp=tcp):
                with self.assertRaises(ValueError):
                    business.plan(config, "front-right", tcp)
                with self.assertRaises(ValueError):
                    config.action("front_pick.approach", tcp)
                with self.assertRaises(ValueError):
                    serial_frames.generate("host", 0.24, front_pick_target=tcp)
        with self.profile():
            synthetic = Config()
            self.assertAlmostEqual(synthetic.front_pick_bounds[0][0], 0.099247 + 0.07)
        for key, value in (("pose_min_xyz", [0.25, 0, 0]), ("pose_max_xyz", [0.36, 0.3, -0.1])):
            with patch.dict(self.data["profiles"]["front_pick"], {key: value}), self.profile():
                with self.assertRaises(ValueError):
                    Config()

    def test_unconfirmed_even_with_complete_coordinates(self):
        self.data["profiles"]["front_pick"]["calibrated"] = False
        with self.profile(), patch.object(cli, "SerialTransport") as port:
            config = Config()
            header = export_demo_profile.render()
            self.assertIn("ARM_DEMO_FRONT_PICK_ENABLED 0U", header)
            self.assertNotIn("arm_demo_front_pick_actions", header)
            self.assertNotIn("FRONT_PICK_HOLD", dict(serial_frames.generate("bt", 0.24)))
            with self.assertRaises(ValueError):
                serial_frames.generate("host", 0.24, front_pick_target=(0.36, 0, 0.05))
            for name in ("front-pick", "front-left", "front-right"):
                for coords in ([], [".4", "0", ".04"]):
                    with self.assertRaisesRegex(ValueError, "未标定"):
                        cli.parse(["preview", name, *coords], config, "legacy.yaml")
            port.assert_not_called()

    def test_calibrated_exports_two_separate_anchors(self):
        with self.profile():
            header = export_demo_profile.render()
            config = Config()
        self.assertIn("ARM_DEMO_FRONT_PICK_ENABLED 1U", header)
        self.assertIn("ARM_DEMO_FRONT_PICK_REFERENCE_XYZ {0.36f, 0.01f, 0.04f}", header)
        self.assertIn("ARM_DEMO_FRONT_PLACE_REFERENCE_XYZ {0.358f, 0.0f, 0.092f}", header)
        self.assertIn("ARM_DEMO_TRAY_RETRIEVE_STEPS 10U", header)
        pick = header.split("arm_demo_front_pick_actions[] = {")[1].split("};")[0]
        self.assertEqual(pick.count("MOVE_LINEAR, 1U"), 2)
        self.assertEqual(pick.count("MOVE_POSE, 1U"), 1)
        self.assertEqual(pick.count("CTRL_ARM_CMD_GRIP,"), 1)
        self.assertIn("1.2f", pick)
        self.assertEqual(business.plan(config, "front-left")[0].values, (0.36, 0.01, 0.04))
        self.assertEqual(business.plan(config, "front-release")[0].values, (0.358, 0, 0.092))
        self.assertEqual(
            config.action("front_pick.ready", (0.45, 0, 0.01)), config.action("front_pick.ready")
        )
        self.assertAlmostEqual(config.action("front_pick.retract", (0.35, 0, 0.03)).values[0], 0.28)

    def test_four_independent_overrides_and_wrapping_seq(self):
        targets = ((0.28, 0, 0.01), (0.29, 0, 0.02), (0.40, 0, 0.03), (0.35, 0, 0.04))
        with self.profile():
            frames = dict(serial_frames.generate("host", 0.24, targets[0], 255, *targets[1:]))
        self.assertEqual(len(frames), 17)
        self.assertEqual(len({f.sequence for f in frames.values()}), 17)
        for name, point in zip(
            (
                "TOP_PICK_HOLD",
                "TOP_PLACE_FROM_LEFT",
                "FRONT_PLACE_FROM_RIGHT",
                "FRONT_PICK_PLACE_LEFT",
            ),
            targets,
            strict=True,
        ):
            self.assertEqual(frames[name].payload, struct.pack("<4f", *point, 0.24))

    def test_fake_mcu_frames_without_opening_any_port(self):
        from arm_debugger.protocol import BT, HOST, Parser

        for src in (BT, HOST):
            for cmd in range(0x0B, 0x19):
                self.assertIn(cmd, fake_mcu.COMBO)
                self.assertEqual(cmd in fake_mcu.TCP_CMDS, cmd not in (14, 15))
                holding = 2 if cmd in (11, 22) else 3
                raw = fake_mcu.arm_demo(2001, 255, cmd, src, holding)
                demo = serial_frames.decode(Parser().feed(raw)[0])
                self.assertEqual(demo["request_sequence"], 255)
                self.assertEqual(demo["request_source"], src)
                self.assertEqual(demo["request_command"], cmd)
                self.assertEqual(demo["holding"], holding)
                self.assertEqual(demo["step"] + 1, demo["step_count"])

    def test_steps_at_handoffs(self):
        self.assertEqual(
            DEMO_PHASES[Command.FRONT_PICK_PLACE_RIGHT][6:9],
            ("持物安全位", "转入顶抓安全位", "侧转"),
        )
        self.assertEqual(
            DEMO_PHASES[Command.FRONT_PLACE_FROM_LEFT][9:12],
            ("返回准备位", "侧向安全位", "正放接近"),
        )
        self.assertEqual(DEMO_PHASES[Command.TOP_PLACE_FROM_LEFT][10], "前方悬停")

    def test_no_cross_reference_or_invalid_path(self):
        for name, field, value in (
            ("front_pick.contact", "relative_to", "front_place"),
            ("front_pick.retract", "pose", [0.38, 0.01, 0.04, 1.57, 0]),
            ("front_pick.open", "angle_rad", None),
            ("front_pick.ready", "pose", [0] * 5),
            ("front_pick.contact", "speed_scale", 0),
            ("front_place.insert", "command", "move_pose"),
            ("front_place.down", "relative_to", "front_pick"),
            ("top.place_left_hover", "relative_to", "top"),
            ("top.retrieve_right_hover", "relative_to", "release"),
        ):
            with self.subTest(name=name, field=field):
                with patch.dict(self.data["actions"][name], {field: value}), self.profile():
                    with self.assertRaises(ValueError):
                        export_demo_profile.render()
