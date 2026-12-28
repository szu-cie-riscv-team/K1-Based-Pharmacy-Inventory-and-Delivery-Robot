"""The wire contract is defined by the firmware headers, not old documents."""

from __future__ import annotations

import math
import re
import struct
from dataclasses import dataclass
from enum import IntEnum
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]


def read_constants(path: Path, known: dict | None = None) -> dict:
    """Read scalar C macros and enums without evaluating C expressions."""
    constants = dict(known or {})
    source = re.sub(r"/\*.*?\*/|//[^\n]*", "", path.read_text(encoding="utf-8"), flags=re.S)

    def scalar(expression: str) -> int | float:
        expression = expression.strip().strip("() ")
        if expression in constants:
            return constants[expression]
        match = re.fullmatch(
            r"([-+]?(?:0[xX][0-9a-fA-F]+|\d+(?:\.\d*)?(?:[eE][-+]?\d+)?))[uUlLfF]*",
            expression,
        )
        if not match:
            raise ValueError(f"Unsupported constant in {path.name}: {expression}")
        token = match[1]
        return (
            float(token)
            if "." in token or ("e" in token.lower() and "x" not in token.lower())
            else int(token, 0)
        )

    for name, expression in re.findall(r"^[ \t]*#define[ \t]+(\w+)[ \t]+([^\r\n]+)", source, re.M):
        try:
            constants[name] = scalar(expression)
        except ValueError:
            pass  # Header guards and non-scalar macros are not wire constants.
    for block in re.findall(r"typedef\s+enum\s*\{(.*?)\}", source, re.S):
        value = -1
        for item in block.split(","):
            if not item.strip():
                continue
            parts = item.strip().split("=", 1)
            value = int(scalar(parts[1])) if len(parts) == 2 else value + 1
            constants[parts[0].strip()] = value
    return constants


CONSTANTS = read_constants(REPO / "Application/Module/mdl_control_protocol.h")
ARM_CONSTANTS = read_constants(REPO / "Application/Task/task_arm.h", CONSTANTS)
LIMITS = read_constants(REPO / "Application/Module/SO101ARM/mdl_so101_arm_config.h")
OVER_TEMP_FLAG = read_constants(REPO / "Application/Device/dev_sts_servo_config.h")[
    "STS_SERVO_FAULT_OVER_TEMP"
]
OVER_TEMP_CONFIRM_MS = LIMITS["SO101_ARM_OVER_TEMP_CONFIRM_MS"]
SOF = bytes((CONSTANTS["CTRL_FRAME_SOF1"], CONSTANTS["CTRL_FRAME_SOF2"]))
MAX_PAYLOAD = CONSTANTS["CTRL_PROTOCOL_MAX_PAYLOAD"]
ARM_TARGET = CONSTANTS["CTRL_TARGET_ARM"]
LIFT_TARGET = CONSTANTS["CTRL_TARGET_LIFT"]
LIFT_LIMITS = read_constants(REPO / "Application/Module/mdl_lift_config.h")
HOST = CONSTANTS["CTRL_SRC_HOST"]
BT = CONSTANTS["CTRL_SRC_BT"]
MCU = CONSTANTS["CTRL_SRC_MCU"]
STATUS_COMMAND = CONSTANTS["CTRL_ARM_RPT_STATUS"]
RESULT_COMMAND = CONSTANTS["CTRL_ARM_RPT_RESULT"]
MOTION_COMMAND = CONSTANTS["CTRL_ARM_RPT_MOTION"]


class Command(IntEnum):
    STOP = CONSTANTS["CTRL_ARM_CMD_STOP"]
    HOME = CONSTANTS["CTRL_ARM_CMD_HOME"]
    MOVE_XYZ = CONSTANTS["CTRL_ARM_CMD_MOVE_XYZ"]
    MOVE_POSE = CONSTANTS["CTRL_ARM_CMD_MOVE_POSE"]
    GRIPPER = CONSTANTS["CTRL_ARM_CMD_GRIPPER"]
    CLEAR_FAULT = CONSTANTS["CTRL_ARM_CMD_CLEAR_FAULT"]
    DISABLE_TORQUE = CONSTANTS["CTRL_ARM_CMD_DISABLE_TORQUE"]
    GRIP = CONSTANTS["CTRL_ARM_CMD_GRIP"]
    MOVE_LINEAR = CONSTANTS["CTRL_ARM_CMD_MOVE_LINEAR"]
    MOVE_JOINTS = CONSTANTS["CTRL_ARM_CMD_MOVE_JOINTS"]
    MOVE_J1 = CONSTANTS["CTRL_ARM_CMD_MOVE_J1"]
    TOP_PICK_HOLD = CONSTANTS["CTRL_ARM_CMD_TOP_PICK_HOLD"]
    TOP_PICK_PLACE_LEFT = CONSTANTS["CTRL_ARM_CMD_TOP_PICK_PLACE_LEFT"]
    TOP_PICK_PLACE_RIGHT = CONSTANTS["CTRL_ARM_CMD_TOP_PICK_PLACE_RIGHT"]
    PLACE_LEFT = CONSTANTS["CTRL_ARM_CMD_PLACE_LEFT"]
    PLACE_RIGHT = CONSTANTS["CTRL_ARM_CMD_PLACE_RIGHT"]
    TOP_PLACE_FROM_HOLD = CONSTANTS["CTRL_ARM_CMD_TOP_PLACE_FROM_HOLD"]
    TOP_PLACE_FROM_LEFT = CONSTANTS["CTRL_ARM_CMD_TOP_PLACE_FROM_LEFT"]
    TOP_PLACE_FROM_RIGHT = CONSTANTS["CTRL_ARM_CMD_TOP_PLACE_FROM_RIGHT"]
    FRONT_PLACE_FROM_HOLD = CONSTANTS["CTRL_ARM_CMD_FRONT_PLACE_FROM_HOLD"]
    FRONT_PLACE_FROM_LEFT = CONSTANTS["CTRL_ARM_CMD_FRONT_PLACE_FROM_LEFT"]
    FRONT_PLACE_FROM_RIGHT = CONSTANTS["CTRL_ARM_CMD_FRONT_PLACE_FROM_RIGHT"]
    CARRY = CONSTANTS["CTRL_ARM_CMD_CARRY"]
    FRONT_PICK_HOLD = CONSTANTS["CTRL_ARM_CMD_FRONT_PICK_HOLD"]
    FRONT_PICK_PLACE_LEFT = CONSTANTS["CTRL_ARM_CMD_FRONT_PICK_PLACE_LEFT"]
    FRONT_PICK_PLACE_RIGHT = CONSTANTS["CTRL_ARM_CMD_FRONT_PICK_PLACE_RIGHT"]


# One registry drives TX generation and RX admission. IDs come from the MCU header;
# the values select the XYZ profile (None means height only) and legacy SEQ offset.
DEMO_SPECS = {
    "TOP_PICK_HOLD": ("top", 0),
    "TOP_PICK_PLACE_LEFT": ("top", 1),
    "TOP_PICK_PLACE_RIGHT": ("top", 2),
    "PLACE_LEFT": (None, 6),
    "PLACE_RIGHT": (None, 7),
    "TOP_PLACE_FROM_HOLD": ("release", 8),
    "TOP_PLACE_FROM_LEFT": ("release", 9),
    "TOP_PLACE_FROM_RIGHT": ("release", 10),
    "FRONT_PLACE_FROM_HOLD": ("front_place", 11),
    "FRONT_PLACE_FROM_LEFT": ("front_place", 12),
    "FRONT_PLACE_FROM_RIGHT": ("front_place", 13),
    "FRONT_PICK_HOLD": ("front_pick", 14),
    "FRONT_PICK_PLACE_LEFT": ("front_pick", 15),
    "FRONT_PICK_PLACE_RIGHT": ("front_pick", 16),
}


class ResultCode(IntEnum):
    NONE = CONSTANTS["CTRL_RESULT_NONE"]
    ACCEPTED = CONSTANTS["CTRL_RESULT_ACCEPTED"]
    REJECTED = CONSTANTS["CTRL_RESULT_REJECTED"]
    COMPLETED = CONSTANTS["CTRL_RESULT_COMPLETED"]
    ABORTED = CONSTANTS["CTRL_RESULT_ABORTED"]
    FAILED = CONSTANTS["CTRL_RESULT_FAILED"]
    SUPERSEDED = CONSTANTS["CTRL_RESULT_SUPERSEDED"]


class LiftCommand(IntEnum):
    STOP = CONSTANTS["CTRL_LIFT_CMD_STOP"]
    HOME = CONSTANTS["CTRL_LIFT_CMD_HOME"]
    MOVE_Z = CONSTANTS["CTRL_LIFT_CMD_MOVE_Z"]
    CLEAR_FAULT = CONSTANTS["CTRL_LIFT_CMD_CLEAR_FAULT"]


def lift_payload(command: LiftCommand, values: tuple[float, ...] = ()) -> bytes:
    count = 1 if command == LiftCommand.MOVE_Z else 0
    if len(values) != count or not all(math.isfinite(value) for value in values):
        raise ValueError(f"LIFT {command.name}: expected {count} finite values")
    if count and not LIFT_LIMITS["LIFT_Z_MIN_M"] <= values[0] <= LIFT_LIMITS["LIFT_Z_MAX_M"]:
        raise ValueError(
            f"Lift height must be {LIFT_LIMITS['LIFT_Z_MIN_M']:g}..{LIFT_LIMITS['LIFT_Z_MAX_M']:g} m"
        )
    return struct.pack("<f", *values) if count else b""


LIFT_STATUS_STRUCT = struct.Struct("<4B2f")
LIFT_RESULT_STRUCT = struct.Struct("<6B")


@dataclass(frozen=True)
class LiftStatus:
    is_homed: bool
    is_busy: bool
    has_fault: bool
    fault_reason: int
    current_z: float
    target_z: float

    @classmethod
    def decode(cls, payload: bytes) -> LiftStatus:
        fields = LIFT_STATUS_STRUCT.unpack(payload)
        if any(value not in (0, 1) for value in fields[:3]) or not all(
            math.isfinite(value) for value in fields[4:]
        ):
            raise ValueError("Invalid LIFT status")
        return cls(*fields)


@dataclass(frozen=True)
class LiftResult:
    request_sequence: int
    request_command: int
    request_source: int
    code: int
    reason: int
    fault_source: int

    @classmethod
    def decode(cls, payload: bytes) -> LiftResult:
        return cls(*LIFT_RESULT_STRUCT.unpack(payload))

    def describe(self) -> str:
        return (
            f"{constant_name('CTRL_RESULT_', self.code)} "
            f"reason={constant_name('CTRL_LIFT_REJECT_', self.reason)} "
            f"fault={constant_name('CTRL_LIFT_FAULT_', self.fault_source)}"
        )


def constant_name(prefix: str, value: int, constants: dict = ARM_CONSTANTS) -> str:
    return next(
        (
            key.removeprefix(prefix)
            for key, item in constants.items()
            if key.startswith(prefix) and item == value
        ),
        str(value),
    )


def crc8(data: bytes) -> int:
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ (0x07 if crc & 0x80 else 0)) & 0xFF
    return crc


@dataclass(frozen=True)
class Frame:
    source: int
    target: int
    command: int
    sequence: int
    payload: bytes = b""

    def encode(self) -> bytes:
        if len(self.payload) > MAX_PAYLOAD:
            raise ValueError("Payload exceeds firmware maximum")
        body = (
            bytes((self.source, self.target, self.command, self.sequence, len(self.payload)))
            + self.payload
        )
        return SOF + body + bytes((crc8(body),))


class Parser:
    def __init__(self) -> None:
        self.buffer = bytearray()

    def feed(self, data: bytes) -> list[Frame]:
        self.buffer.extend(data)
        frames = []
        while True:
            start = self.buffer.find(SOF)
            if start < 0:
                self.buffer[:] = self.buffer[-1:] if self.buffer.endswith(SOF[:1]) else b""
                break
            del self.buffer[:start]
            if len(self.buffer) < 7:
                break
            length = self.buffer[6]
            if length > MAX_PAYLOAD:
                del self.buffer[0]
                continue
            total = 8 + length
            if len(self.buffer) < total:
                break
            if crc8(self.buffer[2 : total - 1]) != self.buffer[total - 1]:
                del self.buffer[0]
                continue
            frames.append(Frame(*self.buffer[2:6], bytes(self.buffer[7 : total - 1])))
            del self.buffer[:total]
        return frames


COMMAND_ARITY = {command: 0 for command in Command}
COMMAND_ARITY.update(
    {
        Command.MOVE_XYZ: 3,
        Command.MOVE_POSE: 5,
        Command.GRIPPER: 1,
        Command.MOVE_LINEAR: 6,
        Command.MOVE_JOINTS: 6,
        Command.MOVE_J1: 2,
    }
)
POSITION_COMMANDS = (Command.MOVE_XYZ, Command.MOVE_POSE, Command.MOVE_LINEAR)
MOTION_COMMANDS = (Command.MOVE_LINEAR, Command.MOVE_JOINTS, Command.MOVE_J1)


def command_payload(command: Command, values: tuple[float, ...]) -> bytes:
    if command == Command.CARRY or command.name in DEMO_SPECS:
        tcp = command != Command.CARRY and DEMO_SPECS[command.name][0] is not None
        if len(values) != (4 if tcp else 1):
            raise ValueError("Expected TCP and lift travel, or travel only for tray storage")
        if tcp:
            command_payload(Command.MOVE_XYZ, values[:3])
        if not LIFT_LIMITS["LIFT_Z_MIN_M"] <= values[-1] <= LIFT_LIMITS["LIFT_Z_MAX_M"]:
            raise ValueError("Invalid lift travel")
        return struct.pack("<4f" if tcp else "<f", *values)
    if len(values) != COMMAND_ARITY[command] or not all(math.isfinite(value) for value in values):
        raise ValueError(f"{command.name}: expected {COMMAND_ARITY[command]} finite values")
    if (
        command == Command.GRIPPER
        and not LIMITS["SO101_ARM_GRIPPER_MIN_RAD"]
        <= values[0]
        <= LIMITS["SO101_ARM_GRIPPER_MAX_RAD"]
    ):
        raise ValueError("Gripper angle is outside the firmware calibrated range")
    if command in POSITION_COMMANDS:
        for axis, value in zip("XYZ", values[:3], strict=True):
            if (
                not LIMITS[f"SO101_ARM_WORKSPACE_{axis}_MIN_M"]
                <= value
                <= LIMITS[f"SO101_ARM_WORKSPACE_{axis}_MAX_M"]
            ):
                raise ValueError(f"{axis} outside firmware gross guard; target is not adjusted")
        if (
            not LIMITS["SO101_ARM_WORKSPACE_R_MIN_M"]
            <= math.hypot(*values[:2])
            <= LIMITS["SO101_ARM_WORKSPACE_R_MAX_M"]
        ):
            raise ValueError("XY radius outside firmware gross guard")
    if command in MOTION_COMMANDS:
        if not LIMITS["SO101_ARM_MOTION_MIN_SPEED_SCALE"] <= values[-1] <= 1.0:
            raise ValueError("Motion speed scale is outside the firmware range")
        joints = values[:5] if command == Command.MOVE_JOINTS else values[:1]
        if command in (Command.MOVE_JOINTS, Command.MOVE_J1):
            margin = LIMITS["SO101_ARM_REACH_HARD_LIMIT_MARGIN_RAD"]
            for index, value in enumerate(joints, 1):
                if not (
                    LIMITS[f"SO101_ARM_JOINT_{index}_MIN_RAD"] + margin
                    <= value
                    <= LIMITS[f"SO101_ARM_JOINT_{index}_MAX_RAD"] - margin
                ):
                    raise ValueError(f"J{index} is outside the firmware limit margin")
    try:
        return struct.pack(f"<{len(values)}f", *values)
    except (OverflowError, struct.error) as exc:
        raise ValueError("Target cannot be encoded as float32") from exc


STATUS_STRUCT = struct.Struct("<I8B8fI")
RESULT_STRUCT = struct.Struct("<I8B12f")
MOTION_STRUCT = struct.Struct("<I4B14f")


@dataclass(frozen=True)
class MotionStatus:
    tick_ms: int
    mode: int
    state: int
    request_sequence: int
    feedback_valid_mask: int
    joint_rad: tuple[float, ...]
    target_joint_rad: tuple[float, ...]
    roll: float
    pitch: float
    progress: float
    position_error_m: float

    @classmethod
    def decode(cls, payload: bytes) -> MotionStatus:
        fields = MOTION_STRUCT.unpack(payload)
        if (
            not all(math.isfinite(v) for v in fields[5:])
            or fields[1] > 3
            or fields[2] > 4
            or fields[4] & ~0x1F
            or not 0.0 <= fields[-2] <= 1.00001
            or fields[-1] < 0
        ):
            raise ValueError("Invalid ARM motion status")
        return cls(*fields[:5], tuple(fields[5:10]), tuple(fields[10:15]), *fields[15:])


@dataclass(frozen=True)
class ArmStatus:
    tick_ms: int
    state: int
    status: int
    is_busy: bool
    has_fault: bool
    active_command: int
    active_source: int
    active_sequence: int
    diagnostic: int
    xyz: tuple[float, ...]
    target_xyz: tuple[float, ...]
    gripper: float
    target_gripper: float
    fault_flags: int
    posture: int = 0
    holding: int = 0
    extended: bool = False

    @classmethod
    def decode(cls, payload: bytes) -> ArmStatus:
        if len(payload) not in (48, 50):
            raise ValueError("Invalid ARM status length")
        extension = payload[48:]
        if any(v > 2 for v in extension):
            raise ValueError("Invalid ARM posture/holding")
        fields = STATUS_STRUCT.unpack_from(payload)
        if (
            not all(math.isfinite(value) for value in fields[9:17])
            or fields[3] not in (0, 1)
            or fields[4] not in (0, 1)
        ):
            raise ValueError("Invalid ARM status")
        return cls(*fields[:9], tuple(fields[9:12]), tuple(fields[12:15]), *fields[15:],
                   *extension, extended=bool(extension))


@dataclass(frozen=True)
class ArmResult:
    tick_ms: int
    request_sequence: int
    request_command: int
    request_source: int
    code: int
    reason: int
    fault_source: int
    state_after: int
    diagnostic: int
    requested_xyz: tuple[float, ...]
    requested_gripper: float
    accepted_xyz: tuple[float, ...]
    accepted_gripper: float
    current_xyz: tuple[float, ...]
    current_gripper: float

    @classmethod
    def decode(cls, payload: bytes) -> ArmResult:
        fields = RESULT_STRUCT.unpack(payload)
        if not all(math.isfinite(value) for value in fields[9:]):
            raise ValueError("Invalid ARM result")
        return cls(
            *fields[:9],
            tuple(fields[9:12]),
            fields[12],
            tuple(fields[13:16]),
            fields[16],
            tuple(fields[17:20]),
            fields[20],
        )

    def describe(self) -> str:
        return f"{constant_name('CTRL_RESULT_', self.code)} reason={constant_name('CTRL_ARM_REASON_', self.reason)} fault={constant_name('ARM_FAULT_SRC_', self.fault_source)}"
