"""K1 task boundaries. A tray is never inferred from the gripper angle."""

import math
import time
from dataclasses import dataclass
from pathlib import Path

from .client import DEMO_PHASES, ArmError
from .protocol import DEMO_SPECS, Command, ResultCode, command_payload
from .sequences import Action, Config, number, vector

COMBOS = {
    "top-pick": Command.TOP_PICK_HOLD,
    "top-left": Command.TOP_PICK_PLACE_LEFT,
    "top-right": Command.TOP_PICK_PLACE_RIGHT,
    "place-left": Command.PLACE_LEFT,
    "place-right": Command.PLACE_RIGHT,
    "release": Command.TOP_PLACE_FROM_HOLD,
    "release-left": Command.TOP_PLACE_FROM_LEFT,
    "release-right": Command.TOP_PLACE_FROM_RIGHT,
    "front-release": Command.FRONT_PLACE_FROM_HOLD,
    "front-release-left": Command.FRONT_PLACE_FROM_LEFT,
    "front-release-right": Command.FRONT_PLACE_FROM_RIGHT,
    "front-pick": Command.FRONT_PICK_HOLD,
    "front-left": Command.FRONT_PICK_PLACE_LEFT,
    "front-right": Command.FRONT_PICK_PLACE_RIGHT,
}
TESTS = ("test-left", "test-right")
NAMES = (*COMBOS, *TESTS, "ready", "carry")
# Preserve the original meaning of long names without advertising a second menu.
ALIASES = {
    "top-pick-place-left": "top-left",
    "top-pick-place-right": "top-right",
    "top-place-left": "place-left",
    "top-place-right": "place-right",
    "top-place-from-hold": "release",
    "top-place-from-left": "release-left",
    "top-place-from-right": "release-right",
    "front-place-from-hold": "front-release",
    "front-place-from-left": "front-release-left",
    "front-place-from-right": "front-release-right",
    "front-pick-place-left": "front-left",
    "front-pick-place-right": "front-right",
}


def front_plan(path, target):
    """Legacy K1 sequence for offline comparison only."""
    try:
        import yaml
    except ImportError as exc:
        raise ValueError("Install PyYAML for front mode") from exc

    try:
        data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        f = data["grasp"]["front"]
        if data["grasp"]["mode"] != "front":
            raise ValueError("K1 配置未选择 front 模式")
        if not all(
            x is True
            for x in (data["enabled"], data["calibration_confirmed"], f["calibration_confirmed"])
        ):
            raise ValueError("Disabled or uncalibrated front profile")
        lo, hi = f["pose_min_xyz"], f["pose_max_xyz"]
        if len(lo) != 3 or not all(
            math.isfinite(a) and math.isfinite(b) and a < b for a, b in zip(lo, hi, strict=True)
        ):
            raise ValueError("Invalid front region")

        def check(pose):
            pose = vector(pose, 5, "front pose")
            if not any(pose[:3]) or not all(lo[i] <= pose[i] <= hi[i] for i in range(3)):
                raise ValueError("Zero pose or outside calibrated region")
            command_payload(Command.MOVE_POSE, tuple(pose))

        poses = dict(f["poses"])
        check(poses["ready"])
        check(poses["carry"])
        x, y, z = target
        if not 0 < f["approach_m"] < math.inf or not 0 <= f["lift_m"] < math.inf:
            raise ValueError("Invalid approach/lift")
        number(f["open_rad"], "front open_rad", positive=True)
        angles = f["roll"], f["pitch"]
        poses.update(
            contact=(x, y, z, *angles),
            approach=(x - f["approach_m"], y, z, *angles),
            lifted=(x, y, z + f["lift_m"], *angles),
        )
        check(poses["approach"])
        steps = []
        ids = set()
        opened = False
        for stage in ("pick", "exit"):
            seq = f[stage]
            if not isinstance(seq, list) or not 1 <= len(seq) <= 32:
                raise ValueError("Invalid sequence length")
            for i, item in enumerate(seq):
                if not isinstance(item, dict):
                    raise ValueError("Invalid front step")
                kind = item["type"]
                if not isinstance(item["id"], str) or not item["id"] or item["id"] in ids:
                    raise ValueError("Invalid step id")
                ids.add(item["id"])
                if stage == "exit" and kind != "pose":
                    raise ValueError("Exit must preserve grip")
                if (kind == "grip") != (stage == "pick" and i == len(seq) - 1):
                    raise ValueError("Pick must end in GRIP")
                if kind == "pose":
                    key = item["target"]
                    if key == "contact" and (not opened or stage == "exit"):
                        raise ValueError("Contact requires open")
                    check(poses[key])
                    steps.append(Action(item["id"], Command.MOVE_POSE, tuple(poses[key])))
                elif kind == "open":
                    opened = True
                    steps.append(Action(item["id"], Command.GRIPPER, (f["open_rad"],)))
                elif kind == "grip" and i and seq[i - 1].get("target") == "contact" and opened:
                    steps.append(Action(item["id"], Command.GRIP))
                else:
                    raise ValueError("Invalid GRIP or step")
        if seq[-1]["target"] != "carry":
            raise ValueError("Exit must end at carry")
        for step in steps:
            command_payload(step.command, step.values)
        return steps
    except (TypeError, KeyError, IndexError, yaml.YAMLError) as exc:
        raise ValueError(f"Invalid front YAML: {exc}") from exc


def tray_path(config, side):
    """Execute a known empty-tray path only. Never replay arbitrary profile chains."""
    base = f"top.place_{side}_"
    names = [
        "top.safe",
        base + "turn",
        base + "hover",
        base + "pre_down",
        base + "down",
        "open",
        "settle",
        base + "hover",
        base + "high",
        "top.safe",
    ]
    kinds = [
        Command.MOVE_POSE,
        Command.MOVE_J1,
        Command.MOVE_LINEAR,
        Command.MOVE_LINEAR,
        Command.MOVE_LINEAR,
        Command.GRIPPER,
        None,
        Command.MOVE_LINEAR,
        Command.MOVE_LINEAR,
        Command.MOVE_POSE,
    ]
    steps = [config.action("top.safe")]
    steps.extend(a for a in config.plan("top-place-" + side) if not a.internal)
    if [a.name for a in steps] != names or [a.command for a in steps] != kinds:
        raise ValueError("空载路径与右/左托盘动作表不一致")
    hover, pre, down = (step.values for step in steps[2:5])
    if (
        not hover[2] > pre[2] > down[2]
        or abs(pre[2] - down[2] - 0.005) > 1e-6
        or any(abs(p[i] - hover[i]) > 1e-6 for p in (pre, down) for i in (0, 1, 3, 4))
        or down[5] > 1 / 6 + 1e-6
        or steps[6].seconds < 0.30
        or steps[5].values[0] <= 0
    ):
        raise ValueError("空载路径缺少竖直慢降、张爪或松爪等待")
    return steps


def plan(config: Config, name: str, target=()) -> list[Action]:
    """All targets here are final arm_base TCPs at the current lift height."""
    if name not in NAMES:
        raise ValueError("未知动作，输入 help 查看命令")
    profile = None
    if name in COMBOS:
        profile = DEMO_SPECS[COMBOS[name].name][0]
    if target and not profile:
        raise ValueError(f"{name} 不接受 XYZ")
    if name in TESTS:
        if config.firmware:
            return [config.action(key) for key in config.route_names(name)]
        return tray_path(config, name.split("-")[1])
    if name in ("ready", "carry"):
        key = "top.safe" if name == "ready" else "top.transport"
        step = config.action("common.carry" if config.firmware else key)
        if step.command != Command.MOVE_POSE:
            raise ValueError("准备位和运输位必须是 MOVE_POSE")
        return [step]
    if profile == "front_pick":
        target = config.front_pick_target(target or None)
    if profile == "front_place" and profile not in config.profiles:
        raise ValueError("缺少独立 front_place 配置")
    if profile:
        if not target:
            target = config.profiles.get(profile, {}).get("target_xyz")
        if not target:
            raise ValueError(f"缺少 {profile} 默认 TCP，请指定 X Y Z（米）")
        target = vector(target, 3, "TCP")
        command_payload(Command.MOVE_XYZ, target)
    return [Action(name, COMBOS[name], tuple(target))]


@dataclass
class Cargo:
    """Session notes, with a separate latch for verified GRIP/DEMO feedback."""

    hand: str = "?"
    left: str = "?"
    right: str = "?"
    confirmed_held: bool = False

    def describe(self):
        text = f"手 {self.hand}  左 {self.left}  右 {self.right}"
        if self.confirmed_held:
            text += "  反馈已确认持物"
        return text

    def record_hand(self, state):
        """Only call for a verified grip, opening or matched DEMO outcome."""
        self.hand = state
        if state != "?":
            self.confirmed_held = state == "held"

    def after_stop(self, pending):
        # A late GRIP result can arrive while waiting for STOP. STOP preserves a grasp.
        result = pending.terminal
        if (
            not result
            or result.code != ResultCode.COMPLETED
            or result.reason
            or result.fault_source
        ):
            return
        if pending.command == Command.GRIP or (
            pending.demo_completed() and pending.demo["holding"] == 2
        ):
            self.record_hand("held")

    def confirm(self, slots):
        if slots == ["empty"]:
            slots = ["empty"] * 3
        if (
            len(slots) != 3
            or slots[0] not in ("empty", "held", "?")
            or any(v not in ("empty", "loaded", "?") for v in slots[1:])
        ):
            raise ValueError(
                "用法 cargo empty 或 cargo <empty|held|?> <empty|loaded|?> <empty|loaded|?>（手 左 右）"
            )
        self.hand, self.left, self.right = slots

    def require(self, name):
        """Only verified device feedback restricts routes. Manual notes are display-only."""
        if name == "ready":
            return
        from_hand = name in ("carry", "place-left", "place-right", "release", "front-release")
        if self.confirmed_held and not from_hand:
            raise ArmError(f"反馈已确认持物，禁止启动 {name}，请先安全放置")

    def finish(self, name):
        if name in TESTS:
            return "空载路径完成，未执行抓取"
        if name in ("ready", "carry"):
            return "已到位"
        if name in ("top-pick", "front-pick"):
            self.record_hand("held")
            return "已确认夹持"
        self.record_hand("empty")
        side = name.split("-")[-1]
        if side in ("left", "right"):
            setattr(self, side, "?")
        return "已松爪，落稳及载位需现场确认"


def demo_phase(demo):
    if not demo:
        return "无匹配 DEMO"
    cmd = Command(demo["request_command"])
    index = demo["step"]
    phases = () if "events" in demo else DEMO_PHASES[cmd]
    where = (
        phases[index]
        if len(phases) == demo["step_count"] and 0 <= index < len(phases)
        else cmd.name
    )
    hand = ("未知", "空夹", "确认持物", "已释放")[demo["holding"]]
    if "events" in demo:
        where += f" events=0x{demo['events']:02x}"
    return f"{where} step={demo['step']} state={demo['state']} holding={demo['holding']}（{hand}）"


def run(client, cargo, name, steps):
    if name in COMBOS and (len(steps) != 1 or steps[0].command != COMBOS[name]):
        raise ArmError("正式动作必须对应一条匹配的固件组合命令")
    cargo.require(name)
    started = time.monotonic()
    step = steps[0]
    previous = client.history[-1] if client.history else None
    initial = client.begin_chain()
    try:
        print(f"{name} 执行中  升降 {initial * 1000:.2f} mm", flush=True)
        for step in steps:
            if step.command is None:
                client.wait_stationary(step.seconds)
            else:
                client.execute(
                    step.command,
                    step.values,
                    timeout=step.timeout,
                )
                if step.command == Command.GRIP:
                    cargo.record_hand("held")
        result = cargo.finish(name)
        print(f"{name} 完成  {time.monotonic() - started:.2f} s  {result}  |  {cargo.describe()}")
        print(
            f"升降最大偏移 {client.peak_dz * 1000:.2f} mm（PC 采样）  底盘 state={client.chassis['state']} block=0x{client.chassis['motor_block_flags']:02x}"
        )
    except (ArmError, OSError, KeyboardInterrupt, ValueError):
        req = client.history[-1] if client.history else None
        if req is not None and req is not previous:
            rejected = (
                name in COMBOS
                and not req.accepted
                and req.terminal
                and req.terminal.code == ResultCode.REJECTED
            )
            if name not in TESTS and not rejected:
                if (
                    req.demo
                    and req.terminal
                    and req.demo["state"] in (3, 4)
                    and req.paired()
                    and (req.extended or req.demo["step_count"] == len(DEMO_PHASES[req.command]))
                    and req.demo["reason"] == req.terminal.reason
                    and req.terminal.code
                    in (ResultCode.FAILED, ResultCode.ABORTED, ResultCode.SUPERSEDED)
                ):
                    cargo.record_hand(
                        {1: "empty", 2: "held", 3: "empty"}.get(req.demo["holding"], "?")
                    )
                elif req.command in COMBOS.values() or req.command in (
                    Command.GRIP,
                    Command.GRIPPER,
                ):
                    cargo.hand = "?"
                side = name.split("-")[-1]
                if side in ("left", "right"):
                    setattr(cargo, side, "?")
            print(
                f"{name} 中断  {time.monotonic() - started:.2f} s  {step.name}  seq={req.sequence}  {cargo.describe()}"
            )
            if req.command in COMBOS.values():
                print(demo_phase(req.demo))
                if req.terminal and req.terminal.reason == 16:
                    if req.accepted or (req.demo and req.demo["progress"] > 0):
                        print("reason=16  执行期间平台条件失效，请核对升降和底盘反馈。")
                    else:
                        print("reason=16  请核对固件夹持状态、升降和底盘反馈。")
                    if DEMO_SPECS[req.command.name][0] == "front_pick":
                        print("还需核对已烧录固件的 ARM_DEMO_FRONT_PICK_ENABLED。")
            if client.guard_failure:
                print(f"PC 观察到  {client.guard_failure}")
            c = client.chassis
            ref = req.values[-1] if req.command in COMBOS.values() else initial
            print(
                f"升降参考 {ref * 1000:.2f} mm  当前 {client.lift.status.current_z * 1000:.2f} mm  "
                f"全程最大偏移 {client.peak_dz * 1000:.2f} mm  底盘 state={c['state']} block=0x{c['motor_block_flags']:02x}  "
                f"底盘接收距今 {(time.monotonic() - client.chassis_received) * 1000:.0f} ms"
            )
        raise
    finally:
        with client.condition:
            client.guard_z = None
