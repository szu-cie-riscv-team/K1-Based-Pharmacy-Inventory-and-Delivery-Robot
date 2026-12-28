import io
import json
import math
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from unittest.mock import patch

from test_console import Reports

import export_demo_profile
from arm_debugger import bench, business, cli
from arm_debugger.client import ArmClient, ArmError
from arm_debugger.protocol import BT
from arm_debugger.sequences import DEFAULT_CONFIG


class CarryTests(unittest.TestCase):
    def test_default_and_firmware_are_isolated(self):
        c = bench.load_config(DEFAULT_CONFIG)
        self.assertEqual(c.action("common.carry").values, (0.165, 0, 0.06, 0, math.pi / 2))
        with redirect_stdout(io.StringIO()) as output, patch.object(cli, "SerialTransport") as port:
            self.assertEqual(cli.main(["preview", "ready"]), 0)
            self.assertIn("common.carry", output.getvalue())
            port.assert_not_called()
            for name in ("front-pick", "front-release"):
                route = cli.parse(["preview", name], c).route
                self.assertEqual(route.target, (0.43, 0, 0.04))
                self.assertEqual(len(route.steps), 10)
                fw = cli.parse(["fw", name], c).steps
                self.assertEqual(fw[0].values, route.target)
                legacy = cli.parse(["fw-legacy", name], c).steps
                self.assertEqual(legacy[0].values, (0.358, 0, 0.092))
        with self.assertRaisesRegex(ValueError, "禁止导出"):
            export_demo_profile.render()

    def test_single_file_reload(self):
        with tempfile.TemporaryDirectory() as folder, redirect_stdout(io.StringIO()):
            path = Path(folder) / "profiles.json"
            data = json.loads(DEFAULT_CONFIG.read_text(encoding="utf-8"))
            path.write_text(json.dumps(data), encoding="utf-8")
            c = bench.load_config(path)
            port = Reports()
            client = ArmClient(port, BT)
            self.addCleanup(client.close)
            session = bench.Bench(c, client, business.Cargo())
            session.select(bench.plan(c, "front-pick"), ())
            session.advance(False)
            data["carry"]["distance_set"] = "standard"
            data["actions"]["front_pick.open"]["angle_rad"] = 1.2
            path.write_text(json.dumps(data), encoding="utf-8")
            session.reload()
            self.assertEqual(session.selected.steps[1].values, (1.2,))
            self.assertAlmostEqual(session.selected.steps[7].values[0], 0.37)
            data["carry"]["carry_xz"][0] = 0.16
            path.write_text(json.dumps(data), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "已执行步骤"):
                session.reload()
            with self.assertRaises(ArmError):
                session.advance(False)
            self.assertEqual(len(port.frames), 1)

    def test_grip_failure_stops_before_lift(self):
        c = bench.load_config(DEFAULT_CONFIG)
        port = Reports()
        client = ArmClient(port, BT)
        self.addCleanup(client.close)
        session = bench.Bench(c, client, business.Cargo())
        with redirect_stdout(io.StringIO()):
            session.select(bench.plan(c, "front-left"), ())
            for _ in range(5):
                session.advance(False)
            port.mode = "empty"
            with self.assertRaisesRegex(ArmError, "reason=9"):
                session.advance(True)
        self.assertIsNone(session.selected)
        self.assertFalse(session.cargo.confirmed_held)
        self.assertEqual([f.command for f in port.frames], [3, 4, 3, 3, 8, 7])

    def test_interrupted_retract_preserves_grip_without_cargo_prompt(self):
        c = bench.load_config(DEFAULT_CONFIG)
        port = Reports()
        client = ArmClient(port, BT)
        self.addCleanup(client.close)
        session = bench.Bench(c, client, business.Cargo())
        with redirect_stdout(io.StringIO()) as output:
            session.select(bench.plan(c, "front-left"), ())
            for _ in range(7):
                session.advance(False)
            with patch.object(client, "_wait_reached", side_effect=ArmError("stale")):
                with self.assertRaisesRegex(ArmError, "stale"):
                    session.advance(False)
            self.assertIsNotNone(client.unresolved)
            self.assertIsNone(session.selected)
            cli.dispatch(cli.parse(["stop"], c), client, session.cargo)
            self.assertTrue(session.cargo.confirmed_held)
            with self.assertRaisesRegex(ArmError, "确认持物"):
                cli.dispatch(cli.parse(["home"], c), client, session.cargo)
            session.select(bench.plan(c, "front-release"), ())
            session.advance(False)
        self.assertEqual([f.command for f in port.frames[-3:]], [8, 0, 3])
        self.assertNotIn("需核实", output.getvalue())

    def test_routes(self):
        c = bench.load_config(DEFAULT_CONFIG)
        self.assertEqual(business.plan(c, "ready"), business.plan(c, "carry"))
        for side in ("left", "right"):
            pick = bench.plan(c, "front-" + side).steps
            place = bench.plan(c, "front-release-" + side).steps
            self.assertEqual((len(pick), len(place)), (19, 19))
            self.assertEqual(pick[6].name, "front_pick.lift")
            self.assertEqual(pick[10:], bench.plan(c, "top-" + side).steps[7:])
            self.assertEqual(place[:10], bench.plan(c, "release-" + side).steps[:10])
            self.assertEqual(place[9].name, "common.return")
        with self.assertRaises(ValueError):
            bench.plan(c, "front-pick", (0.45, 0, 0.04))
