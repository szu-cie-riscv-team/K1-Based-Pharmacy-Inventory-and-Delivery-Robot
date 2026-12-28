"""Generate/decode HEX for a serial assistant; never opens a serial port."""

import argparse
import json
import math
import re
import struct
import sys
from dataclasses import asdict
from pathlib import Path

sys.dont_write_bytecode = True

from arm_debugger.protocol import (  # noqa: E402
    ARM_TARGET,
    BT,
    CONSTANTS,
    DEMO_SPECS,
    HOST,
    LIFT_LIMITS,
    LIFT_TARGET,
    MCU,
    ArmResult,
    ArmStatus,
    Command,
    Frame,
    LiftResult,
    LiftStatus,
    Parser,
    command_payload,
)
from arm_debugger.sequences import Config  # noqa: E402

PROFILE = Path(__file__).with_name("profiles.json")
DEMO_COMMANDS = frozenset(CONSTANTS["CTRL_ARM_CMD_" + name] for name in (*DEMO_SPECS, "CARRY"))
DEMO_STATUS = struct.Struct("<I8Bf")


def byte_value(text):
    value = int(text, 0)
    if not 0 <= value <= 255:
        raise argparse.ArgumentTypeError("SEQ must be 0..255")
    return value


def generate(
    source,
    lift_z,
    target=None,
    sequence=0x21,
    release_target=None,
    front_place_target=None,
    front_pick_target=None,
):
    if source not in ("host", "bt"):
        raise ValueError("source must be host or bt")
    if (
        not math.isfinite(lift_z)
        or not LIFT_LIMITS["LIFT_Z_MIN_M"] <= lift_z <= LIFT_LIMITS["LIFT_Z_MAX_M"]
    ):
        raise ValueError(
            f"expected lift travel must be {LIFT_LIMITS['LIFT_Z_MIN_M']:g}..{LIFT_LIMITS['LIFT_Z_MAX_M']:g} m"
        )
    if not 0 <= sequence <= 255:
        raise ValueError("SEQ must be 0..255")
    config = Config(PROFILE)
    # Combination frames always target the frozen MCU, never the PC planner.
    config = config.firmware or config
    data = config.data
    targets = {}
    for key, override in (
        ("top", target),
        ("release", release_target),
        ("front_place", front_place_target),
        ("front_pick", front_pick_target),
    ):
        if key == "front_pick":
            if override is None and (
                not config.front_pick_enabled or config.profiles[key]["target_xyz"] is None
            ):
                continue
            targets[key] = config.front_pick_target(override)
            continue
        targets[key] = config.profiles[key]["target_xyz"] if override is None else override
    for profile, xyz in targets.items():
        if len(xyz) != 3 or not all(math.isfinite(value) for value in xyz):
            raise ValueError(f"{profile} target must contain three finite TCP coordinates")
    src = HOST if source == "host" else BT
    frames = []
    for name, (profile, offset) in DEMO_SPECS.items():
        if profile == "front_pick" and profile not in targets:
            continue
        payload = command_payload(
            Command[name], (lift_z,) if profile is None else (*targets[profile], lift_z)
        )
        frames.append(
            (
                name,
                Frame(
                    src,
                    ARM_TARGET,
                    CONSTANTS["CTRL_ARM_CMD_" + name],
                    (sequence + offset) & 0xFF,
                    payload,
                ),
            )
        )
    # Preserve the existing printed order and helper SEQ slots, including wraparound.
    frames[3:3] = [
        ("ARM_STOP", Frame(src, ARM_TARGET, CONSTANTS["CTRL_ARM_CMD_STOP"], (sequence + 3) & 0xFF)),
        (
            "GRIPPER_OPEN",
            Frame(
                src,
                ARM_TARGET,
                CONSTANTS["CTRL_ARM_CMD_GRIPPER"],
                (sequence + 4) & 0xFF,
                command_payload(Command.GRIPPER, (data["actions"]["open"]["angle_rad"],)),
            ),
        ),
        (
            "CHASSIS_STOP",
            Frame(
                src,
                CONSTANTS["CTRL_TARGET_CHASSIS"],
                CONSTANTS["CTRL_CHS_CMD_STOP"],
                (sequence + 5) & 0xFF,
            ),
        ),
    ]
    return frames


def decode(frame):
    info = {
        "source": frame.source,
        "target": frame.target,
        "command": frame.command,
        "frame_seq": frame.sequence,
    }
    if frame.source != MCU:
        info.update(kind="TX", payload_hex=frame.payload.hex(" ").upper())
    elif frame.target == ARM_TARGET and frame.command == CONSTANTS["CTRL_ARM_RPT_RESULT"]:
        value = ArmResult.decode(frame.payload)
        info.update(kind="ARM_RESULT", **asdict(value), description=value.describe())
    elif frame.target == ARM_TARGET and frame.command == CONSTANTS["CTRL_ARM_RPT_STATUS"]:
        info.update(kind="ARM_STATUS", **asdict(ArmStatus.decode(frame.payload)))
    elif frame.target == ARM_TARGET and frame.command == CONSTANTS["CTRL_ARM_RPT_DEMO"]:
        if len(frame.payload) not in (16, 17):
            raise ValueError("invalid DEMO length")
        fields = DEMO_STATUS.unpack_from(frame.payload)
        keys = (
            "tick_ms",
            "request_sequence",
            "request_command",
            "request_source",
            "state",
            "step",
            "step_count",
            "holding",
            "reason",
            "progress",
        )
        value = dict(zip(keys, fields, strict=True))
        if (
            value["request_command"] not in DEMO_COMMANDS
            or value["state"] > 4
            or value["holding"] > 3
            or not 0 <= value["step"] < value["step_count"]
            or not math.isfinite(value["progress"])
            or not 0 <= value["progress"] <= 1
        ):
            raise ValueError("invalid ARM DEMO status")
        if len(frame.payload) == 17:
            if frame.payload[16] > 15:
                raise ValueError("invalid DEMO events")
            value["events"] = frame.payload[16]
        info.update(kind="ARM_DEMO", **value)
    elif frame.target == ARM_TARGET and frame.command == CONSTANTS["CTRL_ARM_RPT_SERVO"]:
        if len(frame.payload) != 64:
            raise ValueError("invalid SERVO length")
        keys = ("id", "temperature_c", "voltage_dv", "fault_flags", "current_raw",
                "load_raw", "feedback_age_10ms", "feedback_gap_count")
        rows = [dict(zip(keys, row, strict=True))
                for row in struct.iter_unpack("<4B2H2B", frame.payload[4:])]
        if len({s["id"] for s in rows if 0 < s["id"] < 254}) != 6:
            raise ValueError("invalid SERVO ids")
        info.update(kind="ARM_SERVO", tick_ms=struct.unpack_from("<I", frame.payload)[0], servos=rows)
    elif frame.target == LIFT_TARGET and frame.command == CONSTANTS["CTRL_LIFT_RPT_STATUS"]:
        info.update(kind="LIFT_STATUS", **asdict(LiftStatus.decode(frame.payload)))
    elif frame.target == LIFT_TARGET and frame.command == CONSTANTS["CTRL_LIFT_RPT_RESULT"]:
        value = LiftResult.decode(frame.payload)
        info.update(kind="LIFT_RESULT", **asdict(value), description=value.describe())
    elif (
        frame.target == CONSTANTS["CTRL_TARGET_CHASSIS"]
        and frame.command == CONSTANTS["CTRL_CHS_RPT_STATUS"]
    ):
        values = struct.unpack("<I4B6f", frame.payload)
        info.update(
            kind="CHASSIS_STATUS",
            tick_ms=values[0],
            state=values[1],
            motor_block_flags=values[3],
            omega=values[7],
        )
    else:
        info.update(kind="OTHER", payload_hex=frame.payload.hex(" ").upper())
    return info


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="operation", required=True)
    make = commands.add_parser("generate", help="Print frames only; sends nothing")
    make.add_argument("--source", choices=("host", "bt"), default="host")
    make.add_argument(
        "--lift-z", type=float, required=True, help="Actual LIFT current_z, not platform height"
    )
    make.add_argument("--target", type=float, nargs=3, metavar=("X", "Y", "Z"))
    make.add_argument(
        "--release-target",
        type=float,
        nargs=3,
        metavar=("X", "Y", "Z"),
        help="External release TCP for 0x10..0x12; defaults to profiles.release",
    )
    make.add_argument("--front-place-target", type=float, nargs=3, metavar=("X", "Y", "Z"))
    make.add_argument(
        "--front-pick-target",
        type=float,
        nargs=3,
        metavar=("X", "Y", "Z"),
        help="Final arm_base TCP in meters. Without a target, omit observation-only front picks.",
    )
    make.add_argument("--seq", type=byte_value, default=0x21)
    read = commands.add_parser("decode", help="Decode copied RX HEX or a plain HEX file")
    read.add_argument("hex", nargs="*")
    read.add_argument("--file", type=Path)
    args = parser.parse_args(argv)
    try:
        if args.operation == "generate":
            for name, frame in generate(
                args.source,
                args.lift_z,
                args.target,
                args.seq,
                args.release_target,
                args.front_place_target,
                args.front_pick_target,
            ):
                print(f"{name} (SEQ=0x{frame.sequence:02X}):")
                print(frame.encode().hex(" ").upper())
            print("Frames only. Copy one HEX line per send; disable automatic repeat.")
        else:
            if bool(args.file) == bool(args.hex):
                parser.error("decode requires copied HEX or --file, not both")
            text = args.file.read_text(encoding="utf-8-sig") if args.file else " ".join(args.hex)
            raw = bytes.fromhex(re.sub(r"\b0[xX]", "", text).replace(",", " "))
            stream = Parser()
            frames = stream.feed(raw)
            if not frames:
                raise ValueError(
                    "no complete CRC-valid frame; paste a complete HEX frame or a longer RX segment"
                )
            for frame in frames:
                print(json.dumps(decode(frame), ensure_ascii=False))
            if stream.buffer:
                print(
                    "Incomplete trailing data retained; include the rest of that frame.",
                    file=sys.stderr,
                )
    except (ValueError, OverflowError, struct.error, OSError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
