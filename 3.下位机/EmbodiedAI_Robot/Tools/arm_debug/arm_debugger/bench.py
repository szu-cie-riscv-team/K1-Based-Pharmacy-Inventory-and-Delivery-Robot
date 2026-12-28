"""PC-only sequencing. The serial client still owns every request and its result."""

from dataclasses import dataclass

from . import business
from .client import ArmError
from .protocol import DEMO_SPECS, LIMITS, Command
from .sequences import DEFAULT_CONFIG, Action, Config


def load_config(path):
    try:
        config = Config(path)
        if config.firmware or "routes" in config.data or config.path == DEFAULT_CONFIG.resolve():
            validate_routes(config)
        return config
    except (KeyError, TypeError, IndexError, OverflowError, RecursionError) as exc:
        raise ValueError(f"无效配置 {path}: {exc}") from exc


def validate_routes(config: Config):
    """Verify joins against the firmware's fixed route semantics before any motion."""
    if set(config.routes) != set(business.COMBOS) | set(business.TESTS):
        raise ValueError("routes 必须包含 14 条组合路线和两条空载路线")
    if any(key not in config.profiles for key in ("top", "release", "front_place")):
        raise ValueError("需要 top、release 和 front_place 目标基准")
    close = config.action("close_angle")
    if close.command != Command.GRIPPER or close.values[0] >= config.action("open").values[0]:
        raise ValueError("close_angle 必须是小于 open 的夹爪角度")

    if config.firmware:
        # Validate both views before selecting any PC route.
        validate_routes(config.firmware)
        for name in config.routes:
            plan(config, name)
        return

    def segment(name):
        return [a.name for a in config.table_steps(name) if not a.internal]

    def check(name, expected):
        names = config.route_names(name)
        actual = [
            key
            for key in names
            if config.actions[key]["command"] not in ("checkpoint", "check_lift")
        ]
        if actual != expected:
            raise ValueError(f"{name}: 路线拼接与固件不一致，请检查 routes")

    # A changed sequence must never turn a release into a grip, skip a safe
    # transition, or dispatch a management/compound command as an ordinary point.
    def verify(name, keys, commands, relative=None, dynamic=()):
        steps = [s for s in config.table_steps(name) if not s.internal]
        if [s.name for s in steps] != keys or [s.command for s in steps] != commands:
            raise ValueError(f"{name}: 动作顺序或指令类型错误")
        for step in steps:
            reference = relative if step.name in dynamic else None
            if config.actions[step.name].get("relative_to") != reference:
                raise ValueError(f"{step.name}: 目标引用错误")

    pose, line, turn = Command.MOVE_POSE, Command.MOVE_LINEAR, Command.MOVE_J1
    opening, grip = Command.GRIPPER, Command.GRIP
    safe = ["top.safe"]
    pick = segment("top-pick")
    down = ["top.pick_approach", "top.pick_down", "top.pick_lift"]
    verify(
        "top-pick",
        ["open", *safe, *down[:2], "grip", down[2], *safe],
        [opening, pose, pose, line, grip, line, pose],
        "top",
        down,
    )
    release = segment("top-place-from-hold")
    drop = ["release.approach", "release.pre_down", "release.down", "release.retreat"]
    verify(
        "top-place-from-hold",
        [*safe, *drop[:3], "open", "settle", drop[3], *safe],
        [pose, pose, line, line, opening, None, line, pose],
        "release",
        drop,
    )
    front = segment("front-place-from-hold")
    check("top-pick", pick)
    check("release", release)
    check("front-release", front)
    if config.front_pick_enabled:
        front_pick = segment("front-pick")
        check("front-pick", front_pick)
    for side in ("left", "right"):
        store = [s.name for s in business.tray_path(config, side)]
        if any("relative_to" in config.actions[key] for key in store):
            raise ValueError("平台存放点必须固定")
        check("test-" + side, store)
        check("place-" + side, store)
        check("top-" + side, pick + store[1:])
        if config.front_pick_enabled:
            check("front-" + side, front_pick + store)
        prefix = f"top.retrieve_{side}_"
        tray = f"top.place_{side}_"
        take = [
            *safe,
            "open",
            tray + "turn",
            prefix + "hover",
            prefix + "pre_down",
            prefix + "down",
            "grip",
            prefix + "lift",
            tray + "high",
            *safe,
        ]
        verify(
            "top-place-from-" + side,
            take + release[1:],
            [
                pose,
                opening,
                turn,
                line,
                line,
                line,
                grip,
                line,
                line,
                pose,
                pose,
                line,
                line,
                opening,
                None,
                line,
                pose,
            ],
            "release",
            drop,
        )
        check("release-" + side, take + release[1:])
        check("front-release-" + side, take + front)


@dataclass(frozen=True)
class Plan:
    name: str
    target: tuple
    steps: tuple[Action, ...]


def plan(config, name, target=()):
    if name not in config.routes or name not in (*business.COMBOS, *business.TESTS):
        raise ValueError("未知 PC 路线，输入 list 查看")
    # Reuse target/profile validation without sending the firmware command.
    if name in business.COMBOS:
        target = business.plan(config, name, target)[0].values
    elif target:
        raise ValueError(f"{name} 不接受 XYZ")
    steps = tuple(config.action(key, target or None) for key in config.route_names(name))
    return Plan(name, target, tuple(s for s in steps if not s.internal))


def client_settings(config, timeout):
    settings = config.settings
    return dict(
        timeout=timeout or settings.get("command_timeout_s", 8),
        status_age=settings.get("status_max_age_s", 0.5),
        pose_tolerance=settings.get("pose_reached_m", 0.02),
        gripper_tolerance=settings.get("gripper_reached_rad", 0.20),
        require_lift_ready=settings.get("require_lift_ready", False),
    )


class Bench:
    """One selected plan, with a single lift reference across all pauses."""

    def __init__(self, config, client, cargo, timeout=None):
        self.config = config
        self.client = client
        self.cargo = cargo
        self.timeout = timeout
        self.selected: Plan | None = None
        self.index = 0
        self.paused_pose = None
        self.reload_failed = False
        self.requested = ()

    def cancel(self):
        with self.client.condition:
            self.client.guard_z = None
        self.selected = None
        self.index = 0
        self.paused_pose = None

    def describe(self):
        if self.selected:
            step = self.selected.steps[self.index]
            print(
                f"{self.selected.name}  已完成 {self.index}/{len(self.selected.steps)}"
                f"  下一步 {step.name}"
            )

    def _check_pause(self):
        client = self.client
        client._check_error()
        if client.request or client.lift.request or client.unresolved or client.lift.unresolved:
            raise ArmError("仍有在途或未确认指令")
        if self.index:
            client.platform(client.guard_z)
            status, motion = client.status, client.motion
            xyz, joints, angle = self.paused_pose
            if (
                motion.state in (1, 2, 4)
                or any(
                    abs(a - b) > LIMITS["SO101_ARM_REACHED_ANGLE_EPS_RAD"]
                    for a, b in zip(joints, motion.joint_rad, strict=True)
                )
                or any(
                    abs(a - b) > client.pose_tolerance for a, b in zip(xyz, status.xyz, strict=True)
                )
                or abs(status.gripper - angle) > client.gripper_tolerance
            ):
                raise ArmError("暂停期间机械臂或夹爪反馈变化，需重新核实")

    def reload(self):
        self.reload_failed = True
        new = load_config(self.config.path)
        if self.config.routes and not new.routes:
            raise ValueError("缺少 routes，保留原配置")
        candidate = None
        if self.selected:
            if bool(new.firmware) != bool(self.config.firmware):
                raise ValueError("不可跨版本续跑，先 cancel 再 reload")
            old = self.selected
            candidate = plan(new, old.name, self.requested)
            # Explicit XYZ can mask a changed reference or calibration box.
            profile = DEMO_SPECS[business.COMBOS[old.name].name][0] if old.target else None
            if self.index and (
                new.settings != self.config.settings
                or (profile and new.profiles[profile] != self.config.profiles[profile])
                or candidate.target != old.target
                or candidate.steps[: self.index] != old.steps[: self.index]
                or len(candidate.steps) <= self.index
            ):
                raise ValueError("已执行步骤、目标基准或安全设置改变，先 cancel 再 reload")
        with self.client.condition:
            self._check_pause()
            for key, value in client_settings(new, self.timeout).items():
                setattr(self.client, key, value)
            self.config = new
            self.selected = candidate
            self.reload_failed = False
        print(f"已加载 {new.path.name} 版本 {new.version}，未发送指令")
        if candidate:
            for i, step in enumerate(candidate.steps[self.index :], self.index + 1):
                if i > len(old.steps) or step != old.steps[i - 1]:
                    print(f"  更新 {i} {step.name}", step.values or f"{step.seconds:g} s")
            self.describe()

    def select(self, selected, requested):
        self.cancel()
        self.selected = selected
        self.requested = requested
        self.describe()

    def advance(self, continuous):
        if self.reload_failed:
            raise ArmError("重载未成功，修正并 reload 后才能继续")
        route = self.selected
        if not route:
            raise ArmError("请先 preview 动作名")
        client, cargo = self.client, self.cargo
        if not self.index:
            cargo.require(route.name)
        step = route.steps[self.index]
        previous = client.history[-1] if client.history else None
        try:
            with client.condition:
                self._check_pause()
            if not self.index:
                client.begin_chain()
            while self.index < len(route.steps):
                step = route.steps[self.index]
                label = f"[{self.index + 1}/{len(route.steps)}] {step.name}"
                print(label, flush=True)
                if step.command is None:
                    client.wait_stationary(step.seconds)
                else:
                    client.execute(step.command, step.values, timeout=step.timeout)
                    releasing = step.command == Command.GRIPPER and (
                        cargo.confirmed_held or route.name in ("place-left", "place-right")
                    )
                    if step.command == Command.GRIP:
                        cargo.record_hand("held")
                    elif step.command == Command.GRIPPER:
                        cargo.record_hand("empty")
                    side = route.name.split("-")[-1]
                    if side in ("left", "right") and (
                        step.command == Command.GRIP and "release-" in route.name or releasing
                    ):
                        setattr(cargo, side, "?")
                self.index += 1
                if not continuous and self.index < len(route.steps):
                    # STATUS can arrive before MOTION catches up to a completed MOVE_POSE.
                    client._wait_motion_ready(client.snapshot().tick_ms)
                    with client.condition:
                        client.platform(client.guard_z)
                        self.paused_pose = (
                            client.status.xyz,
                            client.motion.joint_rad,
                            client.status.gripper,
                        )
                    self.describe()
                    return
            result = cargo.finish(route.name)
            print(f"{route.name} 完成  {result}  {cargo.describe()}")
            self.cancel()
        except (RuntimeError, OSError, KeyboardInterrupt, ValueError):
            if self.index or (client.history and client.history[-1] is not previous):
                if step.command in (Command.GRIP, Command.GRIPPER):
                    cargo.hand = "?"
                side = route.name.split("-")[-1]
                if side in ("left", "right") and route.name not in business.TESTS:
                    setattr(cargo, side, "?")
            print(f"{route.name} 已中断  {step.name}  {cargo.describe()}")
            self.cancel()
            raise
