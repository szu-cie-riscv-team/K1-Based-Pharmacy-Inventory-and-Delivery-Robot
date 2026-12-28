"""Check the current MCU/host wire contract and generated demo configuration.

No serial ports, ROS nodes, build outputs or project-local caches are created.
"""

import argparse
import json
import math
import re
import struct
import sys
from copy import deepcopy
from pathlib import Path
from unittest.mock import patch

sys.dont_write_bytecode = True
ROOT = Path(__file__).resolve().parents[1]
HOST = ROOT.parents[1] / "2.上位机" / "源码文件"
sys.path.insert(0, str(ROOT / "Tools/arm_debug"))

import export_demo_profile  # noqa: E402
from arm_debugger.protocol import CONSTANTS, DEMO_SPECS, Command, Frame, Parser, crc8  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", type=Path, default=HOST, help="上位机源码文件目录（包含 ros2_ws/src）")
    parser.add_argument("--require-front", action="store_true", help="Require all six K1 front commands")
    parser.add_argument("--mcu-only", action="store_true", help="Only check the MCU and PC")
    args = parser.parse_args()
    if args.mcu_only and args.require_front:
        parser.error("--mcu-only cannot be combined with K1 checks")
    header = export_demo_profile.CARRY_HEADER
    assert header.read_text(encoding="utf-8") == export_demo_profile.render_carry(), (
        "stale MCU demo table"
    )
    assert "checkpoint" not in header.read_text(encoding="utf-8"), "PC checkpoint leaked into MCU"
    assert crc8(b"123456789") == 0xF4
    from arm_debugger.business import COMBOS
    from arm_debugger.client import DEMO_COUNTS
    from arm_debugger.protocol import command_payload
    from arm_debugger.sequences import Config

    config = Config(export_demo_profile.PROFILE)
    assert command_payload(Command.CARRY, (0.2,)) == struct.pack("<f", 0.2)
    for name, cmd in COMBOS.items():
        steps = config.route_names(name)
        assert steps[0] == "common.carry" and steps[-1] in ("common.carry", "common.return")
    # Also validate legacy PC decoding independently of the active firmware table.
    config = config.firmware or config
    profiles = config.data
    for path in export_demo_profile.PROFILE.parent.glob("*.json"):
        if path != export_demo_profile.PROFILE:
            Config(path)
    for sequence, command in (
        ("top-pick", Command.TOP_PICK_HOLD),
        ("top-place-from-hold", Command.TOP_PLACE_FROM_HOLD),
        ("top-place-from-left", Command.TOP_PLACE_FROM_LEFT),
        ("top-place-from-right", Command.TOP_PLACE_FROM_RIGHT),
        ("front-place-from-hold", Command.FRONT_PLACE_FROM_HOLD),
        ("front-pick", Command.FRONT_PICK_HOLD),
    ):
        if command == Command.FRONT_PICK_HOLD and not config.front_pick_enabled:
            continue
        steps = [s for s in config.table_steps(sequence) if not s.internal]
        assert len(steps) == DEMO_COUNTS[command], f"stale PC step mapping: {sequence}"
    for side, command in (("left", Command.PLACE_LEFT), ("right", Command.PLACE_RIGHT)):
        steps = [s for s in config.plan("top-place-" + side) if not s.internal]
        assert 1 + len(steps) == DEMO_COUNTS[command], f"stale {side} tray mapping"
    commands = {Command[name] for name in DEMO_SPECS}
    assert set(COMBOS.values()) == set(DEMO_COUNTS) == commands == set(range(0x0B, 0x19))
    for command in commands:
        place_only = command in (Command.PLACE_LEFT, Command.PLACE_RIGHT)
        values = (0.2,) if place_only else (0.30, 0.01, 0.04, 0.2)
        payload = command_payload(command, values)
        assert payload == struct.pack("<f" if place_only else "<4f", *values)
        frame = Frame(2, 2, command, 231, payload)
        wire = frame.encode()
        assert len(wire) == (12 if place_only else 24) and wire[6] == len(payload)
        parser = Parser()
        assert parser.feed(wire[:5]) == []
        assert parser.feed(wire[5:]) == [frame]
        bad = bytearray(wire)
        bad[-1] ^= 0xFF
        assert Parser().feed(bytes(bad) + wire) == [frame]
    import serial_frames

    generated = dict(
        serial_frames.generate(
            "bt", 0.24, target=(0.30, 0.0, -0.04), release_target=(0.305, 0.005, -0.035)
        )
    )
    enabled = profiles["profiles"]["front_pick"]["calibrated"]
    has_default = enabled and profiles["profiles"]["front_pick"]["target_xyz"] is not None
    assert len(generated) == (17 if has_default else 14)
    if enabled:
        sample = (0.30, 0.01, 0.04)
        explicit = dict(serial_frames.generate("bt", 0.24, front_pick_target=sample))
        assert len(explicit) == 17
        for name, (profile, _) in DEMO_SPECS.items():
            if profile == "front_pick":
                assert explicit[name].payload == struct.pack("<4f", *sample, 0.24)
    for name, (profile, _) in DEMO_SPECS.items():
        if profile == "front_pick" and not has_default:
            assert name not in generated
        elif profile in ("front_pick", "front_place"):
            assert generated[name].payload == struct.pack(
                "<4f", *profiles["profiles"][profile]["target_xyz"], 0.24
            )
    assert serial_frames.DEMO_COMMANDS == frozenset(range(0x0B, 0x1A))
    assert generated["GRIPPER_OPEN"].payload == struct.pack(
        "<f", profiles["actions"]["open"]["angle_rad"]
    )
    tuned = deepcopy(profiles)
    tuned["actions"]["open"]["angle_rad"] = 0.9
    with patch.object(serial_frames, "PROFILE") as profile_file:
        profile_file.read_text.return_value = json.dumps(tuned)
        tuned_frames = dict(serial_frames.generate("bt", 0.24))
        assert profile_file.read_text.call_count == 1, (
            "frame generation mixed profile snapshots"
        )
    assert tuned_frames["GRIPPER_OPEN"].payload == struct.pack("<f", 0.9), (
        "gripper helper ignored the canonical open angle"
    )
    for name in ("TOP_PLACE_FROM_HOLD", "TOP_PLACE_FROM_LEFT", "TOP_PLACE_FROM_RIGHT"):
        assert generated[name].payload == struct.pack("<4f", 0.305, 0.005, -0.035, 0.24)
    assert generated["TOP_PICK_HOLD"].payload == struct.pack(
        "<4f", 0.30, 0.0, -0.04, 0.24
    )
    for command, count in {
        0x0B: 7,
        0x0C: 16,
        0x0D: 16,
        0x0E: 10,
        0x0F: 10,
        0x10: 8,
        0x11: 17,
        0x12: 17,
        0x13: 8,
        0x14: 18,
        0x15: 18,
        0x16: 7,
        0x17: 17,
        0x18: 17,
    }.items():
        assert DEMO_COUNTS[command] == count
        holding = 2 if command in (0x0B, 0x16) else 3
        payload = serial_frames.DEMO_STATUS.pack(
            1000,
            41,
            command,
            CONSTANTS["CTRL_SRC_BT"],
            2,
            count - 1,
            count,
            holding,
            0,
            1.0,
        )
        frame = Frame(
            CONSTANTS["CTRL_SRC_MCU"],
            CONSTANTS["CTRL_TARGET_ARM"],
            CONSTANTS["CTRL_ARM_RPT_DEMO"],
            5,
            payload,
        )
        decoded = serial_frames.decode(Parser().feed(frame.encode())[0])
        assert decoded["kind"] == "ARM_DEMO" and decoded["request_command"] == command
        assert decoded["step_count"] == count and decoded["holding"] == holding
        bad = bytearray(payload)
        bad[8] = count
        try:
            serial_frames.decode(
                Frame(frame.source, frame.target, frame.command, 5, bytes(bad))
            )
        except ValueError:
            pass
        else:
            raise AssertionError(
                f"accepted out-of-range DEMO step for CMD {command:02X}"
            )
    assert "check_lift" not in header.read_text(encoding="utf-8"), (
        "PC-only guard leaked into MCU"
    )
    for sequence, count in (
        ("front-place-from-hold", 8),
        ("top-place-from-hold", 8),
        ("top-place-from-left", 17),
        ("top-place-from-right", 17),
    ):
        names = profiles["sequences"][sequence]
        actions = [
            profiles["actions"][name]
            for name in names
            if profiles["actions"][name]["command"] not in ("checkpoint", "check_lift")
        ]
        assert len(actions) == count, sequence
        for action in actions:
            if "relative_to" in action:
                assert action["relative_to"] == ("front_place" if sequence.startswith("front-") else "release"), (
                    "platform point translated by release target"
                )
    assert (
        profiles["profiles"]["release"]["target_xyz"]
        == profiles["actions"]["release.down"]["pose"][:3]
    )
    for name in ("top.pick_approach", "top.pick_down", "top.pick_lift"):
        assert abs(math.pi / 2 - profiles["actions"][name]["pose"][4]) < 1e-6
    print("PASS: MCU/PC 15 commands, CRC, payloads, generated profile and DEMO bounds")
    print("Front pick calibration:", "enabled" if enabled else "DISABLED")
    if not args.mcu_only:
        if not (args.host / "ros2_ws/src").is_dir():
            raise SystemExit("上位机源码目录不存在: " + str(args.host))
        check_k1(args.host, args.require_front, profiles)


def check_k1(host, require_front, profiles):
    src = host / "ros2_ws/src"
    comm = src / "k1muse_communication"
    header = (comm / "include/k1muse_communication/protocol.hpp").read_text(encoding="utf-8")
    node = (comm / "src/stm32_communication_node.cpp").read_text(encoding="utf-8")
    proto_cpp = (comm / "src/protocol.cpp").read_text(encoding="utf-8")
    action = (src / "k1muse_interfaces/action/ArmCommand.action").read_text(encoding="utf-8")
    constants = dict(re.findall(r"constexpr uint8_t (\w+)\s*=\s*(0x[\da-fA-F]+|\d+);", header))
    goals = dict(re.findall(r"^uint8 (\w+)\s*=\s*(\d+)\s*$", action, re.M))
    for key, expected in (
        ("kArmStatus", CONSTANTS["CTRL_ARM_RPT_STATUS"]),
        ("kArmResult", CONSTANTS["CTRL_ARM_RPT_RESULT"]),
        ("kArmExecution", CONSTANTS["CTRL_ARM_RPT_DEMO"]),
        ("kArmServo", CONSTANTS["CTRL_ARM_RPT_SERVO"]),
    ):
        assert key in constants and int(constants[key], 0) == expected, key
    for name in (*DEMO_SPECS, "CARRY"):
        key = "kArm" + name.title().replace("_", "")
        assert key in constants and int(constants[key], 0) == Command[name], key
        assert name in goals and int(goals[name]) == Command[name], name
    assert "protocol::is_combo(goal.command)" in node
    assert "protocol::make_arm_execution(" in node
    assert "make_arm_execution(" in proto_cpp
    config = (src / "k1muse_manager/config/fetch.default.yaml").read_text(encoding="utf-8")
    grasp = config.split("\ngrasp:\n", 1)[1]
    top_match = re.search(r"\n  top:\n(.*?)(?=\n[a-z_]+:|\Z)", grasp, re.S)
    assert top_match, "missing top profile"
    top = top_match.group(1)
    value = re.search(r"preferred_tcp_xyz:\s*(\[[^\]]+\])", top)
    assert value and json.loads(value.group(1)) == profiles["profiles"]["top"]["target_xyz"], (
        "K1 top preferred_tcp_xyz mismatch"
    )
    poses_match = re.search(r"\n    poses:\n(.*?)(?=\n    [a-z_]+:|\Z)", top, re.S)
    ready = poses_match and re.search(r"^\s+ready:\s*(\[[^\]]+\])", poses_match.group(1), re.M)
    assert ready and json.loads(ready.group(1)) == profiles["actions"]["top.safe"]["pose"], (
        "K1 top ready pose mismatch"
    )
    if require_front:
        assert "FRONT_PICK_HOLD" in goals and "FRONT_PLACE_FROM_HOLD" in goals
    print("PASS: 15 shared K1 commands and top profile")

if __name__ == "__main__":
    main()
