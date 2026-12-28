"""Named single actions and configuration-defined chains, with no firmware IK copy."""

from __future__ import annotations

import hashlib
import json
import math
from copy import copy
from dataclasses import dataclass
from pathlib import Path

from .protocol import Command, command_payload

DEFAULT_CONFIG = Path(__file__).resolve().parents[1] / "profiles.json"
VERTICAL_PATHS = (
    ("release.approach", "release.pre_down", "release.down", "release.retreat"),
    tuple(f"top.retrieve_left_{name}" for name in ("hover", "pre_down", "down", "lift")),
    tuple(f"top.retrieve_right_{name}" for name in ("hover", "pre_down", "down", "lift")),
)


def number(value, label: str, *, positive: bool = False) -> float:
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(value)
        or (positive and value <= 0)
    ):
        raise ValueError(f"{label}: expected a {'positive ' if positive else ''}finite number")
    return float(value)


def vector(value, count: int, label: str) -> tuple[float, ...]:
    if not isinstance(value, (list, tuple)) or len(value) != count:
        raise ValueError(f"{label}: expected {count} numbers")
    return tuple(number(item, label) for item in value)


def unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"Duplicate configuration key: {key}")
        result[key] = value
    return result


@dataclass(frozen=True)
class Action:
    name: str
    command: Command | None = None
    values: tuple[float, ...] = ()
    timeout: float | None = None
    seconds: float = 0.0
    internal: bool = False


class Config:
    def __init__(self, path: Path = DEFAULT_CONFIG) -> None:
        self.path = path.resolve()
        source = path.read_text(encoding="utf-8-sig")
        self.version = hashlib.sha256(source.encode()).hexdigest()[:10]
        self.data = json.loads(source, object_pairs_hook=unique_object)
        self.firmware = None
        if isinstance(self.data, dict) and self.data.get("schema_version") == 3:
            from .carry import configure

            # Both views use a single read, including on reload.
            base = copy(self)
            base.data = self._firmware_data()
            base._load_v1()
            configure(self, base)
            return
        self._load_v1()

    def _firmware_data(self):
        data = self.data
        fields = {
            "schema_version",
            "description",
            "reference",
            "settings",
            "profiles",
            "actions",
            "carry",
            "firmware",
        }
        if data.keys() != fields or not isinstance(data["firmware"], dict):
            raise ValueError("公共 Carry 配置字段不完整或存在未知字段")
        fw = data["firmware"]
        if fw.keys() != {"description", "profiles", "actions", "routes", "sequences"}:
            raise ValueError("旧固件配置字段无效")
        base = dict(fw, schema_version=1, reference=data["reference"], settings=data["settings"])
        for key in ("profiles", "actions"):
            shared, legacy = data[key], fw[key]
            if not isinstance(shared, dict) or not isinstance(legacy, dict):
                raise ValueError(f"{key} 必须为对象")
            if shared.keys() & legacy.keys():
                raise ValueError(f"{key} 不能重复定义共用标定")
            base[key] = {**shared, **legacy}
        return base

    def _load_v1(self):
        if not isinstance(self.data, dict) or self.data.get("schema_version") != 1:
            raise ValueError("需要单文件 Carry 配置 (schema_version=3) 或旧版配置 (1)")
        allowed = {
            "schema_version",
            "description",
            "reference",
            "settings",
            "profiles",
            "actions",
            "sequences",
            "routes",
        }
        if self.data.keys() - allowed:
            raise ValueError(f"Unknown config keys: {self.data.keys() - allowed}")
        self.settings = self.data.get("settings", {})
        setting_keys = {
            "command_timeout_s",
            "status_max_age_s",
            "pose_reached_m",
            "gripper_reached_rad",
            "require_lift_ready",
        }
        if not isinstance(self.settings, dict) or self.settings.keys() - setting_keys:
            raise ValueError("Unknown/non-object settings")
        for name, value in self.settings.items():
            if name == "require_lift_ready":
                if not isinstance(value, bool):
                    raise ValueError("require_lift_ready must be boolean")
            else:
                number(value, name, positive=True)
        self.actions = self.data.get("actions", {})
        self.sequences = self.data.get("sequences", {})
        self.routes = self.data.get("routes", {})
        self.profiles = self.data.get("profiles", {})
        if (
            not isinstance(self.actions, dict)
            or not self.actions
            or not isinstance(self.sequences, dict)
            or not isinstance(self.routes, dict)
            or not isinstance(self.profiles, dict)
        ):
            raise ValueError(
                "actions, sequences and profiles must be objects; actions cannot be empty"
            )
        self.front_pick_enabled = False
        for name, profile in self.profiles.items():
            if name == "front_pick":
                if (
                    not isinstance(profile, dict)
                    or not {"target_xyz", "calibrated"} <= profile.keys()
                    or profile.keys() - {"target_xyz", "calibrated", "pose_min_xyz", "pose_max_xyz"}
                    or not isinstance(profile["calibrated"], bool)
                ):
                    raise ValueError("front_pick needs calibrated and target_xyz")
                self.front_pick_enabled = profile["calibrated"]
                if profile["target_xyz"] is None:
                    continue
                if not any(vector(profile["target_xyz"], 3, name)):
                    raise ValueError("front_pick reference cannot be zero")
                continue
            if not isinstance(profile, dict) or profile.keys() != {"target_xyz"}:
                raise ValueError(f"{name}: profile must contain only target_xyz")
            vector(profile["target_xyz"], 3, name)
        # Validate every action and chain before any serial port is opened.
        for name, raw in self.actions.items():
            if not self.front_pick_enabled and name.startswith("front_pick."):
                if isinstance(raw, dict) and (
                    ("pose" in raw and raw["pose"] is None)
                    or ("angle_rad" in raw and raw["angle_rad"] is None)
                ):
                    continue
            self._table_action(name)
        self._validate_vertical_paths()
        for name in self.sequences:
            if name != "front-pick" or self.front_pick_enabled:
                self.table_steps(name)
        if self.front_pick_enabled:
            self._validate_front_pick()
        if "front_place" in self.profiles:
            self._validate_front_place()
        for name in self.routes:
            self.route_names(name)

    def route_names(self, name: str) -> list[str]:
        """Expand a route without treating an unobserved front TCP as a real goal."""
        parts = self.routes.get(name)
        if not isinstance(parts, list) or not parts:
            raise ValueError(f"{name}: 缺少有效的 routes 配置")
        names = []
        for part in parts:
            if isinstance(part, str):
                if part in self.actions:
                    names.append(part)
                else:
                    names.extend(self._step_names(part))
            elif (
                isinstance(part, dict)
                and part.keys() == {"sequence", "before"}
                and all(isinstance(v, str) for v in part.values())
            ):
                steps = self._step_names(part["sequence"])
                if steps.count(part["before"]) != 1:
                    raise ValueError(f"{name}: 缺少唯一的拼接点 {part['before']}")
                names.extend(steps[: steps.index(part["before"])])
            else:
                raise ValueError(f"{name}: 无效的路线片段 {part!r}")
        return names

    def _validate_front_place(self):
        steps = [s for s in self.plan("front-place-from-hold") if not s.internal]
        expected = (
            ("side.safe", Command.MOVE_POSE),
            ("front_place.approach", Command.MOVE_POSE),
            ("front_place.insert", Command.MOVE_LINEAR),
            ("front_place.down", Command.MOVE_LINEAR),
            ("front_place.open", Command.GRIPPER),
            ("settle", None),
            ("front_place.retreat", Command.MOVE_LINEAR),
            ("side.safe", Command.MOVE_POSE),
        )
        if tuple((s.name, s.command) for s in steps) != expected:
            raise ValueError("Invalid front placement sequence or command")
        for i, step in enumerate(steps):
            relative = "front_place" if i in (1, 2, 3, 6) else None
            if self.actions[step.name].get("relative_to") != relative:
                raise ValueError(f"{step.name}: invalid reference")
        approach, insert, down, retreat = (steps[i].values[:5] for i in (1, 2, 3, 6))
        if down[:3] != tuple(self.profiles["front_place"]["target_xyz"]):
            raise ValueError("front_place reference must match down XYZ")
        if (
            approach[0] >= insert[0]
            or approach[1:] != insert[1:]
            or insert[:2] != down[:2]
            or insert[2] <= down[2]
            or insert[3:] != down[3:]
            or retreat[0] >= down[0]
            or retreat[1:] != down[1:]
            or steps[4].values[0] <= 0
            or steps[5].seconds <= 0
        ):
            raise ValueError("Invalid front placement insertion, descent, release or retreat")

    def _validate_front_pick(self):
        steps = self.table_steps("front-pick")
        expected = (
            ("front_pick.ready", Command.MOVE_POSE),
            ("front_pick.open", Command.GRIPPER),
            ("front_pick.approach", Command.MOVE_POSE),
            ("front_pick.contact", Command.MOVE_LINEAR),
            ("grip", Command.GRIP),
            ("front_pick.retract", Command.MOVE_LINEAR),
            ("front_pick.carry", Command.MOVE_POSE),
        )
        if tuple((step.name, step.command) for step in steps) != expected:
            raise ValueError("Invalid front-pick sequence or command")
        for i, step in enumerate(steps):
            relative = "front_pick" if i in (2, 3, 5) else None
            if self.actions[step.name].get("relative_to") != relative:
                raise ValueError(f"{step.name}: invalid reference")
        if steps[1].values[0] <= 0 or any(not any(steps[i].values[:3]) for i in (0, 6)):
            raise ValueError("front_pick opening and ready/carry XYZ must be calibrated")
        contact = steps[3].values[:5]
        if contact[:3] != self.front_pick_reference:
            raise ValueError("front_pick reference must match contact XYZ")
        for i in (2, 5):
            pose = steps[i].values[:5]
            if pose[0] >= contact[0] or pose[1:] != contact[1:]:
                raise ValueError("front_pick approach/retract must be horizontal along X")

        # Intersect the calibrated box for contact, approach and retract.
        # This also works with an absolute reference and unequal offsets.
        profile = self.profiles["front_pick"]
        lo = vector(profile.get("pose_min_xyz"), 3, "pose_min_xyz")
        hi = vector(profile.get("pose_max_xyz"), 3, "pose_max_xyz")
        for step in (steps[0], steps[6]):
            if not all(lo[i] <= step.values[i] <= hi[i] for i in range(3)):
                raise ValueError(f"{step.name}: outside calibrated region")
        bounds = []
        for i in range(3):
            offsets = [steps[j].values[i] - contact[i] for j in (2, 3, 5)]
            bounds.append((lo[i] - min(offsets), hi[i] - max(offsets)))
        if any(low >= high for low, high in bounds):
            raise ValueError("Invalid front_pick calibrated region or offsets")
        self.front_pick_bounds = tuple(bounds)
        if profile["target_xyz"] is not None:
            self.front_pick_target(profile["target_xyz"])

    @property
    def front_pick_reference(self):
        # With an observation-only TCP, the first three table fields are offsets.
        # The origin is for translation arithmetic only. It is never a default goal.
        xyz = self.profiles["front_pick"]["target_xyz"]
        return (0.0, 0.0, 0.0) if xyz is None else vector(xyz, 3, "front_pick")

    def _validate_vertical_paths(self) -> None:
        for names in VERTICAL_PATHS:
            if not any(name in self.actions for name in names):
                continue
            if not all(name in self.actions for name in names):
                raise ValueError(f"Incomplete vertical path: {names}")
            actions = [self.action(name) for name in names]
            if any(
                action.command not in (Command.MOVE_POSE, Command.MOVE_LINEAR) for action in actions
            ):
                raise ValueError(f"{names[0]}: vertical path needs pose actions")
            if any(action.command != Command.MOVE_LINEAR for action in actions[1:]):
                raise ValueError(f"{names[0]}: descent/retreat must use MOVE_LINEAR")
            poses = [action.values[:5] for action in actions]
            down = poses[2]
            for pose in poses:
                if abs(pose[4] - math.pi / 2) > 1e-6:
                    raise ValueError(f"{names[0]}: pitch must be pi/2")
                if any(abs(pose[i] - down[i]) > 1e-6 for i in (0, 1, 3, 4)):
                    raise ValueError(f"{names[0]}: vertical path must share XY/Roll/Pitch")
            if not poses[0][2] > poses[1][2] > down[2] or poses[3][2] <= down[2]:
                raise ValueError(f"{names[0]}: expected hover > pre_down > down and raised retreat")

    def action(self, name: str, target: tuple[float, ...] | None = None) -> Action:
        raw = self.actions.get(name)
        if isinstance(raw, dict) and raw.get("relative_to") == "front_pick":
            target = self.front_pick_target(target)
        if self.firmware and isinstance(raw, dict) and raw.get("relative_to") == "front_place":
            from .carry import check_target

            if target is not None:
                check_target(target)
        return self._table_action(name, target)

    def front_pick_target(self, target):
        if not self.front_pick_enabled:
            raise ValueError("正抓未标定，禁止发送。请配置 front_pick 并核对固件版本")
        if target is None:
            target = self.profiles["front_pick"]["target_xyz"]
        if target is None:
            raise ValueError("请提供最终抓取 TCP X Y Z（米）")
        xyz = vector(target, 3, "front_pick")
        if not any(xyz):
            raise ValueError("正抓 TCP 不能为原点")
        for axis, value, (lo, hi) in zip("XYZ", xyz, self.front_pick_bounds, strict=True):
            if not lo <= value <= hi:
                raise ValueError(f"正抓 {axis} 超出标定范围，目标需在 {lo:g}～{hi:g} m")
        return xyz

    def _table_action(self, name, target=None):
        if target is not None:
            target = vector(target, 3, "target")
        if name not in self.actions:
            raise ValueError(f"Unknown action: {name}")
        raw = self.actions[name]
        if not isinstance(name, str) or not name or not isinstance(raw, dict):
            raise ValueError("Each action needs a name and object definition")
        kind = raw.get("command")
        if not isinstance(kind, str):
            raise ValueError(f"{name}: command is required")
        offset = (
            raw.get("relative_to") == "front_pick"
            and self.profiles.get("front_pick", {}).get("target_xyz") is None
        )
        pose_key = "offset_pose" if offset else "pose"
        allowed = {"command", "timeout_s"}
        if kind in ("move_pose", "move_linear"):
            allowed |= {pose_key, "relative_to"}
            if kind == "move_linear":
                allowed |= {"speed_scale"}
        elif kind in ("move_joints", "move_j1"):
            allowed |= {"joint_rad", "speed_scale"}
        elif kind == "move_xyz":
            allowed |= {"xyz", "relative_to"}
        elif kind == "gripper":
            allowed |= {"angle_rad"}
        elif kind == "wait":
            allowed = {"command", "seconds"}
        elif kind == "checkpoint":
            allowed = {"command", "message"}
        elif kind == "check_lift":
            allowed = {"command"}
        if raw.keys() - allowed:
            raise ValueError(f"{name}: unknown fields {raw.keys() - allowed}")
        timeout = number(raw["timeout_s"], name, positive=True) if "timeout_s" in raw else None
        if kind == "check_lift":
            return Action(name, internal=True)
        if kind == "wait":
            seconds = number(raw.get("seconds"), name)
            if not 0 <= seconds <= 60:
                raise ValueError("Wait duration must be 0..60 s")
            return Action(name, seconds=seconds)
        if kind == "checkpoint":
            message = raw.get("message", "Continue")
            if not isinstance(message, str) or not message:
                raise ValueError("Checkpoint message must be a nonempty string")
            return Action(name, internal=True)
        try:
            command = Command[kind.upper()]
        except KeyError as exc:
            raise ValueError(f"{name}: unsupported command {kind}") from exc
        if command in (Command.MOVE_POSE, Command.MOVE_LINEAR):
            values = vector(raw.get(pose_key), 5, name)
        elif command == Command.MOVE_JOINTS:
            values = vector(raw.get("joint_rad"), 5, name)
        elif command == Command.MOVE_J1:
            values = (number(raw.get("joint_rad"), name),)
        elif command == Command.MOVE_XYZ:
            values = vector(raw.get("xyz"), 3, name)
        elif command == Command.GRIPPER:
            values = (number(raw.get("angle_rad"), name),)
        else:
            values = ()
        if "relative_to" in raw:
            profile = raw["relative_to"]
            if command not in (Command.MOVE_POSE, Command.MOVE_LINEAR, Command.MOVE_XYZ):
                raise ValueError(f"{name}: relative_to needs a Cartesian target")
            if not isinstance(profile, str) or profile not in self.profiles:
                raise ValueError(f"{name}: unknown relative_to profile")
            reference = (
                self.front_pick_reference
                if profile == "front_pick"
                else vector(self.profiles[profile]["target_xyz"], 3, profile)
            )
            destination = reference if target is None else vector(target, 3, "target")
            values = (
                tuple(destination[i] + (values[i] - reference[i]) for i in range(3)) + values[3:]
            )
        if command in (Command.MOVE_LINEAR, Command.MOVE_JOINTS, Command.MOVE_J1):
            values += (number(raw.get("speed_scale", 1.0), "speed_scale", positive=True),)
        command_payload(command, values)
        return Action(name, command, values, timeout)

    def plan(self, name: str, target: tuple[float, ...] | None = None) -> list[Action]:
        return [self.action(step, target) for step in self._step_names(name)]

    def table_steps(self, name):
        """Validate unexpanded rows for export only, including TCP offsets."""
        return [self._table_action(step) for step in self._step_names(name)]

    def _step_names(self, name):
        if name not in self.sequences:
            raise ValueError(f"Unknown sequence: {name}")
        steps = self.sequences[name]
        if (
            not isinstance(steps, list)
            or not steps
            or not all(isinstance(step, str) for step in steps)
        ):
            raise ValueError(f"{name}: expected a nonempty array of action names")
        return steps
