"""One outstanding ARM command, resolved by correlated firmware RESULT frames."""

from __future__ import annotations

import logging
import math
import secrets
import struct
import threading
import time
from dataclasses import dataclass
from typing import Protocol

from .protocol import (
    ARM_CONSTANTS,
    ARM_TARGET,
    CONSTANTS,
    LIFT_LIMITS,
    LIFT_TARGET,
    LIMITS,
    MCU,
    MOTION_COMMAND,
    MOTION_COMMANDS,
    OVER_TEMP_CONFIRM_MS,
    OVER_TEMP_FLAG,
    POSITION_COMMANDS,
    RESULT_COMMAND,
    STATUS_COMMAND,
    ArmResult,
    ArmStatus,
    Command,
    Frame,
    MotionStatus,
    Parser,
    ResultCode,
    command_payload,
)


class Transport(Protocol):
    def read(self) -> bytes: ...
    def write(self, data: bytes) -> None: ...
    def close(self) -> None: ...


# Zero-based steps. Front release needs both top.safe and side.safe.
_PICK = ("张爪", "准备位", "接近物品", "下降抓取", "夹持", "提起", "准备位")
_STORE = (
    "侧转",
    "悬停",
    "预下降",
    "末段慢降",
    "张爪",
    "等待落稳",
    "竖直退出",
    "抬升翻腕",
    "返回准备位",
)
_RETRIEVE = ("准备位", "张爪", "侧转", "悬停", "预下降", "末段慢降", "夹持", "提起", "抬升翻腕")
_RELEASE = (
    "准备位",
    "前方悬停",
    "预下降",
    "末段慢降",
    "张爪",
    "等待落稳",
    "竖直退出",
    "返回准备位",
)
_FRONT_PICK = ("正抓准备", "正抓张爪", "正抓接近", "水平伸入", "夹持", "水平撤离", "持物安全位")
_FRONT_RELEASE = (
    "侧向安全位",
    "正放接近",
    "水平送入",
    "末段慢降",
    "货架张爪",
    "等待落稳",
    "水平退出",
    "侧向安全位",
)
_HOLD = (Command.TOP_PICK_HOLD, Command.FRONT_PICK_HOLD)
DEMO_PHASES = {
    Command.TOP_PICK_HOLD: _PICK,
    Command.TOP_PICK_PLACE_LEFT: _PICK + _STORE,
    Command.TOP_PICK_PLACE_RIGHT: _PICK + _STORE,
    Command.PLACE_LEFT: _PICK[-1:] + _STORE,
    Command.PLACE_RIGHT: _PICK[-1:] + _STORE,
    Command.TOP_PLACE_FROM_HOLD: _RELEASE,
    Command.TOP_PLACE_FROM_LEFT: _RETRIEVE + _RELEASE,
    Command.TOP_PLACE_FROM_RIGHT: _RETRIEVE + _RELEASE,
    Command.FRONT_PLACE_FROM_HOLD: _FRONT_RELEASE,
    Command.FRONT_PLACE_FROM_LEFT: _RETRIEVE + ("返回准备位",) + _FRONT_RELEASE,
    Command.FRONT_PLACE_FROM_RIGHT: _RETRIEVE + ("返回准备位",) + _FRONT_RELEASE,
    Command.FRONT_PICK_HOLD: _FRONT_PICK,
    Command.FRONT_PICK_PLACE_LEFT: _FRONT_PICK + ("转入顶抓安全位",) + _STORE,
    Command.FRONT_PICK_PLACE_RIGHT: _FRONT_PICK + ("转入顶抓安全位",) + _STORE,
}
def expected_events(cmd):
    if cmd == Command.CARRY:
        return 0
    if cmd in _HOLD:
        return 3
    if cmd in (Command.PLACE_LEFT, Command.PLACE_RIGHT, Command.TOP_PLACE_FROM_HOLD,
               Command.FRONT_PLACE_FROM_HOLD):
        return 12
    return 15


DEMO_COUNTS = {cmd: len(phases) for cmd, phases in DEMO_PHASES.items()}


class ArmError(RuntimeError):
    """Command failure; no further sequence step may be sent."""


@dataclass
class Request:
    command: Command
    sequence: int
    source: int
    values: tuple[float, ...]
    sent_at: float
    baseline: int | None = None
    demo: dict | None = None
    accepted: bool = False
    terminal: ArmResult | None = None
    start_joint_rad: tuple[float, ...] | None = None

    extended: bool = False
    initial_holding: int = 0

    def paired(self):
        return bool(self.demo and self.demo["state"] >= 2 and self.terminal
                    and self.extended == ("events" in self.demo)
                    and (not self.extended or self.demo["tick_ms"] == self.terminal.tick_ms))

    def demo_completed(self) -> bool:
        """Validate the matched terminal DEMO independently of later status feedback."""
        d = self.demo
        if self.extended:
            hand = self.initial_holding if self.command == Command.CARRY else (
                2 if self.command in _HOLD else 3)
            return (self.paired() and d["state"] == 2 and not d["reason"]
                    and d["progress"] == 1 and d["step"] + 1 == d["step_count"]
                    and d["holding"] == hand and d["events"] == expected_events(self.command))
        return (
            d is not None
            and self.command in DEMO_COUNTS
            and d["state"] == 2
            and not d["reason"]
            and d["progress"] == 1
            and d["step_count"] == DEMO_COUNTS[self.command]
            and d["step"] + 1 == d["step_count"]
            and d["holding"] == (2 if self.command in _HOLD else 3)
        )

    def matches(self, result: ArmResult) -> bool:
        if (result.request_source, result.request_command, result.request_sequence) != (
            self.source,
            self.command,
            self.sequence,
        ):
            return False
        if (
            self.baseline is not None
            and not 0 < (result.tick_ms - self.baseline) & 0xFFFFFFFF < 0x80000000
        ):
            return False
        tcp = self.command in DEMO_COUNTS and len(self.values) == 4
        if self.command in POSITION_COMMANDS or tcp:
            return all(
                abs(a - b) < 0.00001
                for a, b in zip(result.requested_xyz, self.values[:3], strict=True)
            )
        if self.command == Command.GRIPPER:
            return abs(result.requested_gripper - self.values[0]) < 0.00001
        return True


class ArmClient:
    def __init__(
        self,
        transport: Transport,
        source: int,
        *,
        timeout: float = 8.0,
        status_age: float = 0.5,
        pose_tolerance: float = 0.020,
        gripper_tolerance: float = 0.20,
        motion_timeout: float | None = None,
        require_lift_ready: bool = False,
    ) -> None:
        self.transport = transport
        self.source = source
        self.timeout = timeout
        self.status_age = status_age
        self.pose_tolerance = pose_tolerance
        self.gripper_tolerance = gripper_tolerance
        self.motion_timeout = (
            motion_timeout
            if motion_timeout is not None
            else (
                LIMITS["SO101_ARM_MOTION_MAX_DURATION_S"]
                + LIMITS["SO101_ARM_MOTION_SETTLE_TIMEOUT_S"]
                + 2.0
            )
        )
        self.require_lift_ready = require_lift_ready
        self.motion: MotionStatus | None = None
        self.motion_received = 0.0
        self.condition = threading.Condition()
        self.shutdown = threading.Event()
        self.status: ArmStatus | None = None
        self.servo = None
        self.servo_received = 0.0
        self.status_received = 0.0
        self._over_temp_since: int | None = None
        self._over_temp_confirmed = False
        self.error: str | None = None
        self.request: Request | None = None
        self.unresolved: Request | None = None
        self.sequence = secrets.randbelow(256)
        from .lift import LiftControl

        self.chassis = None
        self.chassis_received = 0.0
        self.history = []
        self.guard_z = None
        self.guard_failure = None
        self.peak_dz = 0.0
        self.lift = LiftControl(self)
        self.reader = threading.Thread(target=self._receive, name="arm-serial-reader", daemon=True)
        self.reader.start()

    def _receive(self) -> None:
        from serial_frames import decode

        parser = Parser()
        try:
            while not self.shutdown.is_set():
                raw = self.transport.read()
                if not raw:
                    continue
                for frame in parser.feed(raw):
                    if frame.source != MCU or frame.target not in (
                        CONSTANTS["CTRL_TARGET_CHASSIS"],
                        ARM_TARGET,
                        LIFT_TARGET,
                    ):
                        continue
                    try:
                        if frame.target == CONSTANTS["CTRL_TARGET_CHASSIS"]:
                            if frame.command == CONSTANTS["CTRL_CHS_RPT_STATUS"]:
                                with self.condition:
                                    self.chassis = decode(frame)
                                    self.chassis_received = time.monotonic()
                                    self.observe_platform()
                                    self.condition.notify_all()
                            continue
                        if frame.target == LIFT_TARGET:
                            self.lift.feed(frame)
                            continue
                        if frame.command == STATUS_COMMAND:
                            status = ArmStatus.decode(frame.payload)
                            with self.condition:
                                if (
                                    self.status
                                    and (status.tick_ms - self.status.tick_ms) & 0xFFFFFFFF
                                    > 0x80000000
                                ):
                                    self.error = "MCU clock regressed/restarted; reconnect after checking the arm"
                                self.status = status
                                self.status_received = time.monotonic()
                                self._observe_temperature(status)
                                self.observe_platform()
                                self.condition.notify_all()
                        elif frame.command == CONSTANTS["CTRL_ARM_RPT_SERVO"]:
                            with self.condition:
                                self.servo = decode(frame)
                                self.servo_received = time.monotonic()
                                self.condition.notify_all()
                        elif frame.command == MOTION_COMMAND:
                            motion = MotionStatus.decode(frame.payload)
                            with self.condition:
                                self.motion = motion
                                self.motion_received = time.monotonic()
                                self.observe_platform()
                                self.condition.notify_all()
                        elif frame.command == CONSTANTS["CTRL_ARM_RPT_DEMO"]:
                            demo = decode(frame)
                            with self.condition:
                                r = self.request
                                if (
                                    r
                                    and r.baseline is not None
                                    and demo["request_source"] == r.source
                                    and demo["request_command"] == r.command
                                    and demo["request_sequence"] == r.sequence
                                    and 0 < (demo["tick_ms"] - r.baseline) & 0xFFFFFFFF < 0x80000000
                                    and r.extended == ("events" in demo)
                                    and (not r.demo or r.demo["state"] == 1)
                                ):
                                    r.demo = demo
                                    self.condition.notify_all()
                        elif frame.command == RESULT_COMMAND:
                            result = ArmResult.decode(frame.payload)
                            with self.condition:
                                for request in (self.request, self.unresolved):
                                    if request and request.matches(result):
                                        if result.code == ResultCode.ACCEPTED:
                                            request.accepted = True
                                        elif result.code in (
                                            ResultCode.REJECTED,
                                            ResultCode.COMPLETED,
                                            ResultCode.ABORTED,
                                            ResultCode.FAILED,
                                            ResultCode.SUPERSEDED,
                                        ):
                                            if request.terminal is None:
                                                request.terminal = result
                                        self.condition.notify_all()
                    except (ValueError, struct.error):
                        continue
        except Exception as exc:
            with self.condition:
                self.error = f"Receive failed: {exc}"
                self.condition.notify_all()

    def _observe_temperature(self, status: ArmStatus) -> None:
        """Track the aggregate bit on every ARM STATUS, including between steps."""
        if not status.fault_flags & OVER_TEMP_FLAG:
            self._over_temp_since = None
            self._over_temp_confirmed = False
        elif self._over_temp_since is None:
            self._over_temp_since = status.tick_ms
            logging.getLogger(__name__).warning(
                "舵机过温预警 tick=%d，开始计时，过温位持续达到 %d ms 时触发互锁",
                status.tick_ms,
                OVER_TEMP_CONFIRM_MS,
            )
        elif not self._over_temp_confirmed:
            elapsed = (status.tick_ms - self._over_temp_since) & 0xFFFFFFFF
            self._over_temp_confirmed = elapsed >= OVER_TEMP_CONFIRM_MS

    def _blocking_flags(self, status: ArmStatus) -> int:
        # Keep the raw flags for diagnostics. Never defer has_fault or any other bit.
        if self._over_temp_since is None or self._over_temp_confirmed:
            return status.fault_flags
        return status.fault_flags & ~OVER_TEMP_FLAG

    def _check_error(self) -> None:
        if self.error:
            raise ArmError(self.error)

    def snapshot(self, timeout: float = 3.0) -> ArmStatus:
        deadline = time.monotonic() + timeout
        with self.condition:
            while True:
                self._check_error()
                if self.status and time.monotonic() - self.status_received <= self.status_age:
                    return self.status
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise ArmError("No fresh ARM STATUS; check port, link source and firmware")
                self.condition.wait(min(remaining, 0.05))

    def motion_snapshot(self, timeout: float = 3.0) -> MotionStatus:
        deadline = time.monotonic() + timeout
        with self.condition:
            while True:
                self._check_error()
                if self.motion and time.monotonic() - self.motion_received <= self.status_age:
                    return self.motion
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise ArmError("No fresh ARM motion status; install matching firmware")
                self.condition.wait(min(remaining, 0.05))

    def _wait_motion_ready(self, minimum_tick_ms: int, timeout: float = 3.0) -> MotionStatus:
        # STATUS and MOTION have independent publication periods. A reached
        # STATUS can precede the terminal MOTION for the same trajectory.
        deadline = time.monotonic() + timeout
        ready_states = tuple(
            ARM_CONSTANTS[f"ARM_TASK_{name}"] for name in ("IDLE", "WAIT_TARGET", "REACHED")
        )
        with self.condition:
            while True:
                self._check_error()
                now = time.monotonic()
                status = self.status
                motion = self.motion
                fresh_status = status and now - self.status_received <= self.status_age
                if fresh_status and (
                    status.has_fault
                    or self._blocking_flags(status)
                    or (not status.is_busy and status.state not in ready_states)
                ):
                    raise ArmError("ARM is faulted or torque-disabled; motion command not sent")
                if (
                    fresh_status
                    and not status.is_busy
                    and status.state in ready_states
                    and motion
                    and now - self.motion_received <= self.status_age
                    and ((motion.tick_ms - minimum_tick_ms) & 0xFFFFFFFF) < 0x80000000
                    and motion.feedback_valid_mask == 0x1F
                    and motion.state not in (1, 2)
                ):
                    return motion
                remaining = deadline - now
                if remaining <= 0:
                    detail = (
                        f"motion_state={motion.state}, "
                        f"valid_mask=0x{motion.feedback_valid_mask:02x}, "
                        f"motion_tick={motion.tick_ms}, minimum_tick={minimum_tick_ms}"
                        if motion
                        else "no MOTION feedback; install matching firmware"
                    )
                    raise ArmError(f"ARM motion readiness timed out; command not sent ({detail})")
                self.condition.wait(min(remaining, 0.05))

    def begin_chain(self):
        self.snapshot()
        self.motion_snapshot()
        self.lift.snapshot()
        with self.condition:
            self.condition.wait_for(lambda: self.chassis is not None or self.error, timeout=1)
            self._check_error()
            self.guard_failure = None
            self.peak_dz = 0.0
            z = self.platform()
            if self.status.is_busy or self.status.active_source:
                raise ArmError("机械臂忙或被占用")
            self.guard_z = z
            return z

    def observe_platform(self):
        """Latch transient violations even when several frames arrive in one read."""
        if self.guard_z is None:
            return
        self.peak_dz = max(self.peak_dz, abs(self.lift.status.current_z - self.guard_z))
        if self.guard_failure is None:
            try:
                self.platform(self.guard_z)
            except ArmError as exc:
                self.guard_failure = str(exc)

    def platform(self, expected=None):
        if self.guard_z is not None and self.guard_failure:
            raise ArmError(self.guard_failure)
        now = time.monotonic()
        for label, stamp in (
            ("ARM", self.status_received),
            ("MOTION", self.motion_received),
            ("底盘", self.chassis_received),
            ("升降", self.lift.received),
        ):
            if not stamp or now - stamp > self.status_age:
                raise ArmError(f"{label}反馈缺失或过期")
        c, z, a, m = self.chassis, self.lift.status, self.status, self.motion
        if c["state"] or c["motor_block_flags"]:
            raise ArmError(f"底盘互锁 state={c['state']} block=0x{c['motor_block_flags']:02x}")
        if not LIFT_LIMITS["LIFT_Z_MIN_M"] <= z.current_z <= LIFT_LIMITS["LIFT_Z_MAX_M"]:
            raise ArmError(f"升降实际行程越界 z={z.current_z:.4f} m")
        if not z.is_homed or z.is_busy or z.has_fault or z.fault_reason:
            raise ArmError(f"升降互锁 homed={z.is_homed} busy={z.is_busy} fault={z.fault_reason}")
        if expected is not None and abs(z.current_z - expected) > LIFT_LIMITS["LIFT_REACHED_EPS_M"]:
            raise ArmError(f"升降偏移超限 ΔZ={(z.current_z - expected) * 1000:+.2f} mm")
        if (
            a.has_fault
            or self._blocking_flags(a)
            or m.feedback_valid_mask != 31
            or a.state == ARM_CONSTANTS["ARM_TASK_TORQUE_DISABLED"]
        ):
            raise ArmError(
                f"机械臂互锁 fault=0x{a.fault_flags:x} feedback=0x{m.feedback_valid_mask:x}"
            )
        if (a.is_busy or a.active_source) and (
            not self.request
            or (a.active_source, a.active_command, a.active_sequence)
            != (self.source, self.request.command, self.request.sequence)
        ):
            raise ArmError("机械臂忙或控制权改变")
        return z.current_z

    def wait_stationary(self, seconds):
        deadline = time.monotonic() + seconds
        with self.condition:
            while True:
                self._check_error()
                self.platform(self.guard_z)
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return
                self.condition.wait(min(remaining, 0.05))

    def execute(
        self, command: Command, values: tuple[float, ...] = (), *, timeout: float | None = None
    ) -> ArmResult:
        combo = command in DEMO_COUNTS or command == Command.CARRY
        if combo:
            self.lift.snapshot()
            values = (*values, self.lift.status.current_z)
        payload = command_payload(command, values)
        values = struct.unpack(f"<{len(payload) // 4}f", payload)
        recovery = command == Command.HOME
        management = recovery or command in (
            Command.STOP,
            Command.CLEAR_FAULT,
            Command.DISABLE_TORQUE,
        )
        if (self.unresolved or self.lift.unresolved) and command != Command.STOP:
            raise ArmError(
                "Previous command outcome is unresolved; issue STOP before further actions"
            )
        if recovery:
            # Firmware rechecks the recovery chain; cached faults do not veto HOME.
            self.snapshot()
        elif not management:
            ready_states = tuple(
                ARM_CONSTANTS[f"ARM_TASK_{name}"] for name in ("IDLE", "WAIT_TARGET", "REACHED")
            )
            with self.condition:
                status = self.snapshot()
                if status.diagnostic == ARM_CONSTANTS["ARM_DIAG_HOME_REQUIRED"]:
                    raise ArmError("请确认空载和回程空间后显式执行 home")
                if command == Command.CARRY and not status.extended:
                    raise ArmError("Legacy firmware does not support CARRY")
                if (
                    status.has_fault
                    or self._blocking_flags(status)
                    or status.is_busy
                    or status.state not in ready_states
                ):
                    raise ArmError(
                        "ARM is busy, faulted or torque-disabled; no motion command sent"
                    )
        start_joint_rad = None
        if not management and self.require_lift_ready:
            lift = self.lift.snapshot()
            if not lift.is_homed or lift.is_busy or lift.has_fault:
                raise ArmError("LIFT must be homed, stationary and fault-free before arm tuning")
        guarded = combo or (self.guard_z is not None and not management)
        if command in MOTION_COMMANDS or guarded:
            motion = self._wait_motion_ready(status.tick_ms)
            start_joint_rad = motion.joint_rad
        if recovery:
            default_timeout = self.motion_timeout + LIMITS["SO101_ARM_ENABLE_TIMEOUT_MS"] / 1000.0
        else:
            default_timeout = self.motion_timeout if command in MOTION_COMMANDS else self.timeout
        if combo:
            default_timeout = 60.0
        duration = default_timeout if timeout is None else timeout
        if not math.isfinite(duration) or duration <= 0:
            raise ValueError("Timeout must be positive and finite")
        with self.condition:
            self._check_error()
            if self.request or self.lift.request:
                raise ArmError("Another command is active")
            if guarded:
                z = self.platform(self.guard_z)
                if self.status.is_busy or self.status.active_source:
                    raise ArmError("ARM owned or busy")
                if combo:
                    values = (*values[:-1], z)
                    payload = command_payload(command, values)
            self.sequence = (self.sequence + 1) & 0xFF
            request = Request(command, self.sequence, self.source, values, time.monotonic())
            if self.status is not None:
                request.baseline = self.status.tick_ms
                request.extended = self.status.extended
                request.initial_holding = self.status.holding
            request.start_joint_rad = start_joint_rad
            self.history.append(request)
            del self.history[:-64]
            self.request = request
        raw = Frame(self.source, ARM_TARGET, command, request.sequence, payload).encode()
        deadline = request.sent_at + duration
        completed_verified = False
        try:
            self.transport.write(raw)
            with self.condition:
                while request.terminal is None:
                    self._check_error()
                    now = time.monotonic()
                    if guarded:
                        try:
                            self.platform(z)
                        except ArmError:
                            # DEMO and RESULT may be queued just behind the telemetry
                            # that tripped the guard. Collect diagnostics only, never retry.
                            if combo:
                                self.condition.wait_for(
                                    lambda: request.terminal is not None or self.error,
                                    timeout=max(0, min(0.25, deadline - now)),
                                )
                            if request.terminal and request.terminal.code != ResultCode.COMPLETED:
                                break
                            raise
                    remaining = deadline - now
                    if guarded and not request.accepted:
                        remaining = min(remaining, request.sent_at + 3 - now)
                    if remaining <= 0:
                        raise ArmError(
                            f"{command.name} timeout accepted={request.accepted}; STOP unconfirmed"
                        )
                    if (
                        (not management or recovery)
                        and self.status
                        and time.monotonic() - self.status_received > self.status_age
                    ):
                        raise ArmError("ARM feedback became stale; command outcome is unresolved")
                    self.condition.wait(min(remaining, 0.05))
                result = request.terminal
            if combo and result.code != ResultCode.REJECTED and (
                request.extended or result.code == ResultCode.COMPLETED
            ):
                with self.condition:
                    limit = min(deadline, time.monotonic() + 1)
                    while not request.paired():
                        self._check_error()
                        self.platform(z)
                        if time.monotonic() >= limit:
                            raise ArmError("Missing terminal DEMO; holding unknown")
                        self.condition.wait(0.02)
                    if result.code == ResultCode.COMPLETED and not request.demo_completed():
                        raise ArmError("DEMO 终态、事件或夹持结果异常")
            if result.code != ResultCode.COMPLETED or result.reason or result.fault_source:
                raise ArmError(f"{command.name} {result.describe()} (reason={result.reason})")
            if (command in POSITION_COMMANDS or (combo and len(values) == 4)) and any(
                abs(a - b) > 0.00001 for a, b in zip(result.accepted_xyz, values[:3], strict=True)
            ):
                raise ArmError("Firmware accepted a different XYZ; sequence stopped")
            if command == Command.GRIPPER and abs(result.accepted_gripper - values[0]) > 0.00001:
                raise ArmError("Firmware accepted a different gripper angle; sequence stopped")
            self._wait_reached(
                request, deadline if command != Command.CLEAR_FAULT else time.monotonic() + 15.0
            )
            if guarded:
                self.platform(z)
            completed_verified = True
            if recovery:
                with self.condition:
                    self.unresolved = None
            return result
        except OSError as exc:
            raise ArmError(f"Write failed; command outcome unknown: {exc}") from exc
        finally:
            with self.condition:
                if request.terminal is None or (
                    combo and request.extended and request.terminal.code != ResultCode.REJECTED
                    and not request.paired()
                ) or (
                    request.terminal.code == ResultCode.COMPLETED and not completed_verified
                ):
                    if command != Command.STOP or not self.unresolved:
                        self.unresolved = request
                self.request = None

    def _wait_reached(self, request: Request, deadline: float) -> None:
        barrier = time.monotonic()
        with self.condition:
            while True:
                self._check_error()
                if self.guard_z is not None:
                    self.platform(self.guard_z)
                status = self.status
                fresh = (
                    status
                    and self.status_received >= barrier
                    and 0 < ((status.tick_ms - request.terminal.tick_ms) & 0xFFFFFFFF) < 0x80000000
                    and time.monotonic() - self.status_received <= self.status_age
                )
                reached = bool(fresh and not status.is_busy)
                if reached:
                    if request.command == Command.STOP:
                        reached = status.state in tuple(
                            ARM_CONSTANTS[f"ARM_TASK_{name}"]
                            for name in (
                                "IDLE",
                                "WAIT_TARGET",
                                "REACHED",
                                "FAULT",
                                "TORQUE_DISABLED",
                            )
                        )
                    elif request.command == Command.DISABLE_TORQUE:
                        reached = status.state == ARM_CONSTANTS["ARM_TASK_TORQUE_DISABLED"]
                    else:
                        reached = (
                            not status.has_fault
                            and (
                                request.command == Command.HOME or not self._blocking_flags(status)
                            )
                            and status.state
                            in tuple(
                                ARM_CONSTANTS[f"ARM_TASK_{name}"]
                                for name in ("IDLE", "WAIT_TARGET", "REACHED")
                            )
                        )
                        if request.command in POSITION_COMMANDS:
                            reached = (
                                reached
                                and math.dist(status.xyz, request.values[:3]) <= self.pose_tolerance
                            )
                        elif request.command == Command.GRIPPER:
                            reached = (
                                reached
                                and abs(status.gripper - request.values[0])
                                <= self.gripper_tolerance
                            )
                        elif request.command == Command.HOME:
                            reached = (
                                reached
                                and abs(status.gripper - LIMITS["SO101_ARM_HOME_GRIPPER_RAD"])
                                <= self.gripper_tolerance
                            )
                if reached and request.extended and request.demo:
                    hand = request.demo["holding"]
                    reached = (status.extended and status.posture == 1 and not status.active_source
                               and status.holding == (1 if hand == 3 else hand))
                if reached and (
                    request.command in MOTION_COMMANDS or request.command == Command.HOME
                ):
                    motion = self.motion
                    reached = bool(
                        motion
                        and 0
                        < (motion.tick_ms - request.terminal.tick_ms) & 0xFFFFFFFF
                        < 0x80000000
                        and self.motion_received >= barrier
                        and time.monotonic() - self.motion_received <= self.status_age
                        and motion.request_sequence == request.sequence
                        and motion.feedback_valid_mask == 0x1F
                        and motion.state == 3
                    )
                    if reached:
                        epsilon = LIMITS["SO101_ARM_REACHED_ANGLE_EPS_RAD"]
                        if request.command == Command.HOME:
                            expected = tuple(
                                LIMITS[f"SO101_ARM_HOME_JOINT_{i}_RAD"] for i in range(1, 6)
                            )
                            reached = all(
                                abs(a - b) <= 0.00001
                                for a, b in zip(motion.target_joint_rad, expected, strict=True)
                            )
                        elif request.command == Command.MOVE_JOINTS:
                            expected = request.values[:5]
                        elif request.command == Command.MOVE_J1:
                            expected = (request.values[0], *request.start_joint_rad[1:])
                        else:
                            expected = motion.target_joint_rad
                        reached = reached and all(
                            abs(a - b) <= epsilon
                            for a, b in zip(motion.joint_rad, expected, strict=True)
                        )
                        indices = range(5) if request.command == Command.MOVE_JOINTS else range(1)
                        if request.command in (Command.MOVE_JOINTS, Command.MOVE_J1) and any(
                            abs(motion.target_joint_rad[i] - request.values[i]) > 0.00001
                            for i in indices
                        ):
                            raise ArmError("Firmware accepted different joint targets")
                if reached:
                    return
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise ArmError(
                        f"{request.command.name} COMPLETED, but fresh reached status did not pass"
                    )
                self.condition.wait(min(remaining, 0.05))

    def stop(self) -> ArmResult:
        previous = self.unresolved
        result = self.execute(Command.STOP, timeout=3.0)
        with self.condition:
            if previous and previous.accepted and previous.terminal is None:
                raise ArmError(
                    "STOP completed, but accepted original command has no terminal result; reconnect after checking the arm"
                )
            self.unresolved = None
        return result

    def close(self) -> None:
        self.shutdown.set()
        self.reader.join(timeout=1.0)
        self.transport.close()
