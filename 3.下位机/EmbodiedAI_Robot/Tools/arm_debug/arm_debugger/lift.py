"""Lift control shares the arm client's single serial receive loop."""

from __future__ import annotations

import time
from dataclasses import dataclass

from .protocol import (
    CONSTANTS,
    LIFT_LIMITS,
    LIFT_TARGET,
    Frame,
    LiftCommand,
    LiftResult,
    LiftStatus,
    ResultCode,
    lift_payload,
)


@dataclass
class LiftRequest:
    command: LiftCommand
    sequence: int
    source: int
    accepted: bool = False
    terminal: LiftResult | None = None

    def matches(self, result: LiftResult) -> bool:
        return (result.request_source, result.request_command, result.request_sequence) == (
            self.source,
            self.command,
            self.sequence,
        )


class LiftControl:
    def __init__(self, owner):
        self.owner = owner
        self.condition = owner.condition
        self.status: LiftStatus | None = None
        self.received = 0.0
        self.sequence = 0
        self.request: LiftRequest | None = None
        self.unresolved: LiftRequest | None = None

    def feed(self, frame: Frame) -> None:
        with self.condition:
            if frame.command == CONSTANTS["CTRL_LIFT_RPT_STATUS"]:
                self.status = LiftStatus.decode(frame.payload)
                self.received = time.monotonic()
            elif frame.command == CONSTANTS["CTRL_LIFT_RPT_RESULT"]:
                result = LiftResult.decode(frame.payload)
                for request in (self.request, self.unresolved):
                    if request and request.matches(result):
                        if result.code == ResultCode.ACCEPTED:
                            request.accepted = True
                        elif (
                            result.code
                            in (
                                ResultCode.REJECTED,
                                ResultCode.COMPLETED,
                                ResultCode.ABORTED,
                                ResultCode.FAILED,
                                ResultCode.SUPERSEDED,
                            )
                            and request.terminal is None
                        ):
                            request.terminal = result
            self.owner.observe_platform()
            self.condition.notify_all()

    def snapshot(self, timeout: float = 3.0) -> LiftStatus:
        from .client import ArmError

        deadline = time.monotonic() + timeout
        with self.condition:
            while True:
                self.owner._check_error()
                if self.status and time.monotonic() - self.received <= self.owner.status_age:
                    return self.status
                if time.monotonic() >= deadline:
                    raise ArmError(
                        "No fresh LIFT STATUS; current firmware requires a 12-byte payload"
                    )
                self.condition.wait(min(0.05, max(0, deadline - time.monotonic())))

    def execute(
        self, command: LiftCommand, values: tuple = (), *, timeout: float = 15.0
    ) -> LiftResult:
        from .client import ArmError
        from .sequences import number

        payload = lift_payload(command, values)
        number(timeout, "lift timeout", positive=True)
        if (self.unresolved or self.owner.unresolved) and command != LiftCommand.STOP:
            raise ArmError("Previous command is unresolved; confirm STOP before further motion")
        if command in (LiftCommand.MOVE_Z, LiftCommand.HOME):
            status = self.snapshot()
            if status.is_busy:
                raise ArmError("LIFT is busy; no command sent")
            if command == LiftCommand.MOVE_Z and (not status.is_homed or status.has_fault):
                raise ArmError("LIFT must be homed and fault-free; use lift status / lift home")
        with self.condition:
            self.owner._check_error()
            if self.request or self.owner.request:
                raise ArmError("Another command is active")
            # Six-byte results have no timestamp: never reuse a sequence in this session.
            # Reserve the final ID for STOP after an unresolved motion.
            limit = 256 if command == LiftCommand.STOP else 255
            if self.sequence >= limit:
                raise ArmError("LIFT sequence IDs exhausted; reconnect before further commands")
            request = LiftRequest(command, self.sequence, self.owner.source)
            self.sequence += 1
            self.request = request
        deadline = time.monotonic() + timeout
        complete = False
        try:
            raw = Frame(self.owner.source, LIFT_TARGET, command, request.sequence, payload).encode()
            self.owner.transport.write(raw)
            with self.condition:
                while request.terminal is None:
                    self.owner._check_error()
                    if time.monotonic() >= deadline:
                        raise ArmError(f"LIFT {command.name} timed out; STOP is not confirmed")
                    if self.status and time.monotonic() - self.received > self.owner.status_age:
                        raise ArmError("LIFT feedback became stale; command outcome is unresolved")
                    self.condition.wait(0.05)
                result = request.terminal
                if result.code != ResultCode.COMPLETED or result.reason or result.fault_source:
                    raise ArmError(f"LIFT {command.name}: {result.describe()}")
                barrier = time.monotonic()
                while True:
                    self.owner._check_error()
                    status = self.status
                    reached = bool(status and self.received >= barrier and not status.is_busy)
                    if reached and command != LiftCommand.STOP:
                        reached = not status.has_fault and not status.fault_reason
                        if command in (LiftCommand.HOME, LiftCommand.MOVE_Z):
                            reached = reached and status.is_homed
                        if command == LiftCommand.MOVE_Z:
                            tolerance = LIFT_LIMITS["LIFT_REACHED_EPS_M"]
                            reached = reached and abs(status.current_z - values[0]) <= tolerance
                            reached = reached and abs(status.target_z - values[0]) <= tolerance
                    if reached and time.monotonic() - self.received <= self.owner.status_age:
                        complete = True
                        return result
                    if time.monotonic() >= deadline:
                        raise ArmError("LIFT COMPLETED, but fresh reached status did not pass")
                    self.condition.wait(0.05)
        except OSError as exc:
            raise ArmError(f"LIFT write failed; outcome unknown: {exc}") from exc
        finally:
            with self.condition:
                if (
                    not complete
                    and (request.terminal is None or request.terminal.code == ResultCode.COMPLETED)
                    and self.unresolved is None
                ):
                    self.unresolved = request
                self.request = None

    def stop(self) -> LiftResult:
        from .client import ArmError

        previous = self.unresolved
        result = self.execute(LiftCommand.STOP, timeout=3.0)
        if previous and previous.accepted and previous.terminal is None:
            raise ArmError(
                "LIFT STOP completed but original accepted command has no terminal result"
            )
        self.unresolved = None
        return result
