"""Exercise the interactive PC sequencer with binary feedback, never a serial port."""

import io
import json
import struct
import tempfile
import unittest
from argparse import Namespace
from contextlib import redirect_stdout
from pathlib import Path
from unittest.mock import patch

from test_console import Reports
from test_offline import mcu_frame

from arm_debugger import bench, business, cli
from arm_debugger.client import DEMO_COUNTS, ArmClient, ArmError
from arm_debugger.protocol import (
    ARM_TARGET,
    BT,
    LIFT_TARGET,
    LiftCommand,
    Parser,
    ResultCode,
)
from arm_debugger.sequences import DEFAULT_CONFIG


class BenchTests(unittest.TestCase):
    def setUp(self):
        self.out = io.StringIO()
        redirect = redirect_stdout(self.out)
        redirect.__enter__()
        self.addCleanup(redirect.__exit__, None, None, None)
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name) / "profiles.json"
        # Keep exercising the original MCU step counts and v1 reload rules.
        self.data = bench.load_config(DEFAULT_CONFIG).firmware.data
        self.save()
        self.cfg = bench.load_config(self.path)
        self.port = Reports()
        self.client = ArmClient(self.port, BT)
        self.addCleanup(self.client.close)
        self.cargo = business.Cargo()
        self.session = bench.Bench(self.cfg, self.client, self.cargo)

    def save(self):
        self.path.write_text(json.dumps(self.data), encoding="utf-8")

    def select(self, command="top-pick"):
        op = cli.parse(["preview", *command.split()], self.session.config)
        self.session.select(op.route, op.values)

    def shell(self, *lines):
        with patch("builtins.input", side_effect=[*lines, "exit"]):
            cli.shell(
                self.cfg,
                self.client,
                self.cargo,
                Namespace(timeout=None, front_yaml=None, lift_timeout=1),
            )

    def test_all_fourteen_pc_routes(self):
        for name, cmd in business.COMBOS.items():
            with self.subTest(name=name):
                # Each route starts in an independent session with no declarations.
                self.session.cargo = self.cargo = business.Cargo()
                self.select(name)
                plan = self.session.selected
                self.assertEqual(len(plan.steps), DEMO_COUNTS[cmd])
                offset = len(self.port.frames)
                self.session.advance(True)
                frames = self.port.frames[offset:]
                self.assertTrue(all(f.command <= 10 and f.target == ARM_TARGET for f in frames))
                self.assertEqual(
                    [f.command for f in frames],
                    [a.command for a in plan.steps if a.command is not None],
                )
                self.assertIsNone(self.client.guard_z)
                self.assertIsNone(self.session.selected)
                self.assertEqual(
                    self.cargo.hand, "held" if name in ("front-pick", "top-pick") else "empty"
                )

    def test_unknown_cargo_all_routes_step_and_reselect(self):
        self.assertEqual(self.cargo.describe(), "手 ?  左 ?  右 ?")
        for name in self.cfg.routes:
            with self.subTest(name=name):
                self.cargo = self.session.cargo = business.Cargo()
                self.select(name)
                route = self.session.selected
                if name in business.TESTS:
                    self.assertEqual(len(route.steps), 10)
                before = len(self.port.frames)
                self.session.advance(False)
                self.assertEqual(len(self.port.frames), before + 1)
                self.assertEqual(self.port.frames[-1].command, route.steps[0].command)
                self.assertEqual((self.cargo.left, self.cargo.right), ("?", "?"))
                self.assertFalse(self.cargo.confirmed_held)

    def test_manual_setup_then_step_without_cargo(self):
        self.shell("ready", "open", "close", "gripper 0.6", "preview top-pick", "step")
        self.assertEqual([f.command for f in self.port.frames], [3, 4, 4, 4, 4])
        self.assertIn("已完成 1/7", self.out.getvalue())
        self.assertFalse(self.cargo.confirmed_held)

    def test_real_grip_interlocks_survive_manual_notes_cancel_and_reload(self):
        self.shell(
            "grip",
            "cargo empty",
            "cancel",
            "reload",
            "preview top-pick",
            "step",
            "preview test-right",
            "run",
            "fw front-release-left",
            "home",
            "close",
            "grip",
            "disable-torque",
            "gripper 0.5",
            "point front_pick.open",
        )
        self.assertTrue(self.cargo.confirmed_held)
        self.assertEqual([f.command for f in self.port.frames], [7])
        self.shell("open", "preview front-pick", "step")
        self.assertFalse(self.cargo.confirmed_held)
        self.assertEqual([f.command for f in self.port.frames], [7, 4, 3])

    def test_pc_grip_survives_reselection_until_release(self):
        self.shell("preview front-pick", *["step"] * 5, "preview front-right", "step")
        self.assertTrue(self.cargo.confirmed_held)
        self.assertEqual([f.command for f in self.port.frames], [3, 4, 3, 8, 7])
        self.shell("preview front-release", "run")
        self.assertFalse(self.cargo.confirmed_held)
        self.assertEqual(self.cargo.hand, "empty")

    def test_front_reload_after_approach(self):
        self.select("front-pick")
        for _ in range(3):
            self.session.advance(False)
        self.data["actions"]["front_pick.contact"]["speed_scale"] = 0.5
        self.save()
        self.session.reload()
        self.assertEqual(self.session.index, 3)
        self.session.advance(False)
        self.assertEqual([f.command for f in self.port.frames], [3, 4, 3, 8])
        self.assertEqual(
            self.port.frames[-1].payload,
            struct.pack("<6f", 0.358, 0, 0.092, 1.5707963267948966, 0, 0.5),
        )

    def test_explicit_target_does_not_hide_changed_reference(self):
        self.select("front-pick .355 .012 .094")
        self.session.advance(False)
        self.data["profiles"]["front_pick"]["target_xyz"][0] = 0.357
        for key in ("approach", "contact", "retract"):
            self.data["actions"]["front_pick." + key]["pose"][0] -= 0.001
        self.save()
        with self.assertRaisesRegex(ValueError, "目标基准"):
            self.session.reload()
        self.assertEqual(len(self.port.frames), 1)

    def test_reload_after_three_steps_and_run(self):
        self.select("top-pick .305 0 -.04")
        for _ in range(3):
            self.session.advance(False)
        self.assertEqual([f.command for f in self.port.frames], [4, 3, 3])
        ref = self.client.guard_z
        self.data["actions"]["top.pick_down"]["speed_scale"] = 0.4
        self.save()
        self.session.reload()
        self.assertEqual(len(self.port.frames), 3)
        self.assertEqual(self.session.index, 3)
        self.assertEqual(self.client.guard_z, ref)
        self.assertNotEqual(self.cfg.version, self.session.config.version)
        self.session.advance(True)
        self.assertEqual([f.command for f in self.port.frames], [4, 3, 3, 8, 7, 8, 3])
        args = struct.unpack("<6f", self.port.frames[3].payload)
        self.assertAlmostEqual(args[0], 0.305)
        self.assertAlmostEqual(args[-1], 0.4)
        self.assertIn("更新 4 top.pick_down", self.out.getvalue())
        with self.assertRaises(ArmError):
            self.session.advance(True)

    def test_reload_keeps_progress_and_blocks_after_bad_file(self):
        self.select()
        self.session.advance(False)
        self.path.write_text("{", encoding="utf-8")
        with self.assertRaises(ValueError):
            self.session.reload()
        with self.assertRaises(ArmError):
            self.session.advance(True)
        self.assertIs(self.session.config, self.cfg)
        self.data["actions"]["open"]["angle_rad"] = 1.2
        self.save()
        with self.assertRaisesRegex(ValueError, "已执行"):
            self.session.reload()
        self.assertEqual(len(self.port.frames), 1)
        self.assertEqual(self.session.index, 1)
        self.data["actions"]["open"]["angle_rad"] = 1.3
        self.save()
        self.session.reload()
        self.session.advance(False)
        self.assertEqual([f.command for f in self.port.frames], [4, 3])

    def test_idle_reload_updates_manual_and_settings(self):
        self.data["actions"]["close_angle"]["angle_rad"] = 0.1
        self.data["settings"]["command_timeout_s"] = 9
        self.save()
        self.shell("reload", "close", "run")
        self.assertEqual(len(self.port.frames), 1)
        self.assertAlmostEqual(struct.unpack("<f", self.port.frames[0].payload)[0], 0.1)
        self.assertEqual(self.client.timeout, 9)
        self.assertEqual(self.cargo.hand, "?")

    def test_real_shell_reload_and_resume_from_four(self):
        self.data["actions"]["top.pick_down"]["pose"][2] = -0.035
        self.save()
        self.shell("preview top-pick", "step", "step", "step", "reload", "step", "run")
        self.assertEqual([f.command for f in self.port.frames], [4, 3, 3, 8, 7, 8, 3])
        self.assertAlmostEqual(struct.unpack("<6f", self.port.frames[3].payload)[2], -0.035)
        self.assertIn("已完成 3/7", self.out.getvalue())
        self.assertIn("已确认夹持", self.out.getvalue())

    def test_rejected_reload_keeps_stop_available(self):
        self.path.write_text("{", encoding="utf-8")
        self.shell("preview top-pick", "step", "reload", "run", "point top.safe", "stop")
        self.assertEqual([f.command for f in self.port.frames], [4, 0])
        self.assertIn("重载未成功", self.out.getvalue())
        self.assertIsNone(self.client.guard_z)

    def test_reload_cannot_move_target_or_weaken_checks_mid_plan(self):
        self.select()
        self.session.advance(False)
        for section, changes in (
            (self.data["profiles"]["top"], {"target_xyz": [0.29, 0, -0.04]}),
            (self.data["settings"], {"status_max_age_s": 20}),
        ):
            with patch.dict(section, changes):
                self.save()
                with self.assertRaisesRegex(ValueError, "已执行"):
                    self.session.reload()
        self.assertEqual(len(self.port.frames), 1)
        self.assertEqual(self.client.status_age, 0.5)

    def test_grip_before_pause_changes_cargo_without_restarting(self):
        self.select()
        for _ in range(5):
            self.session.advance(False)
        self.assertEqual(self.cargo.hand, "held")
        self.data["actions"]["top.pick_lift"]["speed_scale"] = 0.6
        self.save()
        self.session.reload()
        self.session.advance(True)
        self.assertEqual([f.command for f in self.port.frames], [4, 3, 3, 8, 7, 8, 3])
        self.assertAlmostEqual(struct.unpack("<6f", self.port.frames[5].payload)[-1], 0.6)

    def test_reload_does_not_clear_latched_drift(self):
        self.select()
        self.session.advance(False)
        with self.client.condition:
            self.client.guard_failure = "升降偏移超限"
        with self.assertRaisesRegex(ArmError, "偏移"):
            self.session.reload()
        self.assertEqual(len(self.port.frames), 1)

    def test_pause_detects_external_change(self):
        self.select()
        self.session.advance(False)
        self.port.angle = 0.0
        with self.client.condition:
            self.assertTrue(
                self.client.condition.wait_for(lambda: self.client.status.gripper == 0.0, timeout=1)
            )
        with self.assertRaisesRegex(ArmError, "反馈变化"):
            self.session.advance(True)
        self.assertIsNone(self.session.selected)
        self.assertEqual(len(self.port.frames), 1)

    def test_no_replay_after_grip_failure(self):
        self.select()
        for _ in range(4):
            self.session.advance(False)
        self.port.mode = "empty"
        with self.assertRaisesRegex(ArmError, "reason=9"):
            self.session.advance(True)
        self.assertIsNone(self.session.selected)
        self.assertEqual(self.cargo.hand, "?")
        self.assertEqual([f.command for f in self.port.frames], [4, 3, 3, 8, 7])
        with self.assertRaises(ArmError):
            self.session.advance(True)

        self.port.mode = None
        self.shell("preview front-pick", "step", "cargo ? ? ?", "step")
        self.assertEqual([f.command for f in self.port.frames[5:]], [3, 4])
        self.assertNotIn("上次动作异常", self.out.getvalue())

    def test_stop_preserves_grip_completed_before_feedback_timeout(self):
        with patch.object(self.client, "_wait_reached", side_effect=ArmError("stale")):
            self.shell("grip")
        self.assertIsNotNone(self.client.unresolved)
        self.shell("ready", "lift home", "stop", "ready")
        self.assertIsNone(self.client.unresolved)
        self.assertTrue(self.cargo.confirmed_held)
        self.shell("cargo empty", "preview top-pick", "step")
        self.assertEqual([f.command for f in self.port.frames], [7, 0, 3])

    def test_unresolved_blocks_resume_and_reload(self):
        self.data["actions"]["open"]["timeout_s"] = 0.15
        self.save()
        self.session.reload()
        self.port.mode = "accepted_only"
        self.select()
        with self.assertRaisesRegex(ArmError, "timeout"):
            self.session.advance(False)
        with self.assertRaises(ArmError):
            self.session.reload()
        self.cargo.confirm(["empty"])
        self.select()
        with self.assertRaises(ArmError):
            self.session.advance(True)
        self.assertIsNotNone(self.client.unresolved)
        self.assertEqual(len(self.port.frames), 1)

    def test_inert_preview_and_removed_shortcuts(self):
        self.shell(
            "list",
            "list points",
            "help",
            "preview top-pick",
            "status",
            "cancel",
            "run",
            "top-pick",
            "run top-pick",
            "step top-pick",
            "preview top-pick",
            "preview front-left",
            "preview front-left nan 0 0",
            "step",
        )
        self.assertFalse(self.port.frames)
        self.assertIn("top.pick_down", self.out.getvalue())
        self.assertIn("请先 preview", self.out.getvalue())

    def test_manual_command_invalidates_plan(self):
        self.shell("preview top-pick", "step", "status", "step", "open", "run")
        self.assertEqual([f.command for f in self.port.frames], [4, 3, 4])
        self.assertIn("已清除原序列", self.out.getvalue())

    def test_claw_and_home_manual(self):
        self.port.joints = (0, -1, 1, 1.4, 1.5)
        self.shell("home", "ready", "open", "close", "gripper 0.4", "grip", "stop")
        self.assertEqual([f.command for f in self.port.frames], [1, 3, 4, 4, 4, 7, 0])
        self.assertEqual(self.cargo.hand, "held")

    def test_lift_manual_and_cancel(self):
        def reply(data):
            self.port.frames.extend(cli_parser.feed(data))
            f = self.port.frames[-1]
            payload = struct.pack(
                "<6B", f.sequence, f.command, f.source, ResultCode.COMPLETED, 0, 0
            )
            self.client.lift.feed(cli_parser.feed(mcu_frame(LIFT_TARGET, 0x81, payload))[0])

        cli_parser = Parser()
        with patch.object(self.port, "write", side_effect=reply):
            self.shell("preview top-pick", "lift home", "run", "lift 0.20", "lift stop")
        self.assertEqual(
            [f.command for f in self.port.frames],
            [LiftCommand.HOME, LiftCommand.MOVE_Z, LiftCommand.STOP],
        )
        self.assertTrue(all(f.target == LIFT_TARGET for f in self.port.frames))
        self.assertAlmostEqual(struct.unpack("<f", self.port.frames[1].payload)[0], 0.20)

    def test_tray_wait_and_bridges(self):
        self.select("front-release-left")
        steps = self.session.selected.steps
        self.assertEqual([s.name for s in steps[9:11]], ["top.safe", "side.safe"])
        self.assertEqual(steps[15].seconds, 0.3)
        self.select("front-right .31 0 .05")
        self.assertEqual(
            [s.name for s in self.session.selected.steps[6:9]],
            ["front_pick.carry", "top.safe", "top.place_right_turn"],
        )
        self.assertFalse(self.port.frames)

    def test_invalid_route_and_unsafe_action_rejected(self):
        for key, value in (
            ("top-left", ["top-pick", "top-place-right"]),
            ("front-release-right", ["front-place-from-hold"]),
            ("test-left", ["home"]),
            ("top-pick", ["disable_torque"]),
        ):
            with self.subTest(key=key), patch.dict(self.data["routes"], {key: value}):
                self.save()
                with self.assertRaises(ValueError):
                    self.session.reload()
        self.assertFalse(self.port.frames)
