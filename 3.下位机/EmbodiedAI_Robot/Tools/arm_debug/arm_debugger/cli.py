"""PC console. Parse and validate the entire command before opening a port."""

import argparse
import math
import time
from dataclasses import dataclass
from pathlib import Path

from . import bench, business
from .client import ArmClient, ArmError
from .protocol import BT, HOST, Command, LiftCommand, command_payload, constant_name, lift_payload
from .sequences import DEFAULT_CONFIG, Action, number
from .transport import (
    SerialTransport,
    available_ports,
    describe_port,
    port_kind,
    validate_bluetooth_port,
)

HELP = """机械臂  home 复位 | ready 准备位 | stop 停机械臂
夹爪    open 张开 | close 闭合 | grip 接触夹持 | gripper 弧度
升降    lift home 回零 | lift 0.20 定高（米）| lift stop 停升降
调试    list | point 点位名 | preview 动作名 [X Y Z] | step | run | reload | cancel
状态    status | cargo 查询（可选记录 手 左 右）| help | exit"""

MORE = """手动  j1 [度] | joints J1 J2 J3 J4 J5（可加 --rad）| xyz X Y Z | pose / movel X Y Z R P
查询  servo | motion | monitor [秒] | lift status | ports [--all] | list points
夹爪  close / gripper 只定位，grip 成功才确认持物。carry 持物运输位
载物  cargo 手 左 右，手用 empty/held/?，平台用 empty/loaded/?。仅作记录，异常后也可省略
标定  preview point 点位名 [X Y Z] 只查看，point 直接运动。坐标 arm_base 米，角度弧度
序列  preview 只选择，step 下一步，run 连续执行剩余步骤，cancel 清除选择
维护  clear-fault | lift clear-fault | disable-torque（会失去支撑）
固件  fw 动作名 [X Y Z] 直接执行板内整链，不使用 PC 的中间点位
中断  Ctrl+C 结束 PC 等待，未发送 STOP。stop 只管机械臂，lift stop 只管升降。"""

WARNING = (
    "Ctrl+C、cancel、超时和退出均不自动 STOP。请核实载物、起始姿态、路径净空、控制权和独立急停。"
)
BASIC = {
    "home": Command.HOME,
    "stop": Command.STOP,
    "j1": Command.MOVE_J1,
    "joints": Command.MOVE_JOINTS,
    "xyz": Command.MOVE_XYZ,
    "pose": Command.MOVE_POSE,
    "movel": Command.MOVE_LINEAR,
    "gripper": Command.GRIPPER,
    "grip": Command.GRIP,
    "open": Command.GRIPPER,
    "close": Command.GRIPPER,
    "clear-fault": Command.CLEAR_FAULT,
    "disable-torque": Command.DISABLE_TORQUE,
}
LIFT = {
    "home": LiftCommand.HOME,
    "z": LiftCommand.MOVE_Z,
    "stop": LiftCommand.STOP,
    "clear-fault": LiftCommand.CLEAR_FAULT,
}


@dataclass(frozen=True)
class Instruction:
    name: str
    steps: tuple[Action, ...] = ()
    lift: LiftCommand | None = None
    values: tuple = ()
    seconds: float = 0
    route: bench.Plan | None = None
    extended: bool | None = None

    @property
    def read_only(self):
        return not self.steps and self.lift is None and self.name != "shell"


def parse(words, config, front_yaml=None):
    name, *args = words or ["shell"]
    if name in ("step", "run", "cancel", "reload"):
        if args:
            raise ValueError("请先 preview 动作名，再输入 step 或 run，不要附加参数")
        return Instruction(name)
    if name == "arm" and args and args[0] in BASIC:
        name, *args = args
    if name == "list" and args in ([], ["points"]):
        if args:
            keys = [
                key
                for key, row in config.actions.items()
                if row["command"] in ("move_pose", "move_linear", "move_j1")
                or key in ("open", "front_pick.open", "front_place.open")
            ]
        else:
            keys = list(config.routes)
        return Instruction("list", values=tuple(keys))
    if name == "preview-k1":
        if not front_yaml or len(args) != 3:
            raise ValueError("用法 --front-yaml 文件 preview-k1 X Y Z（仅离线）")
        return Instruction(
            "preview", tuple(business.front_plan(front_yaml, tuple(map(float, args))))
        )
    if name == "point":
        if len(args) not in (1, 4):
            raise ValueError("用法 point 点位名 [X Y Z]")
        key = args[0]
        raw = config.actions.get(key)
        if not isinstance(raw, dict) or raw.get("command") not in (
            "move_pose",
            "move_linear",
            "move_j1",
            "gripper",
        ):
            raise ValueError("请选择一个已标定的姿态、直线、转向或张爪点")
        if len(args) == 4 and not raw.get("relative_to"):
            raise ValueError("固定点不接受 XYZ")
        step = config.action(key, tuple(map(float, args[1:])) if len(args) == 4 else None)
        if step.command == Command.GRIPPER:
            if key not in ("open", "front_place.open", "front_pick.open") or step.values[0] <= 0:
                raise ValueError("只允许独立张爪点")
        return Instruction("point", (step,))
    if name in ("preview", "fw", "fw-legacy"):
        if not args:
            raise ValueError(f"用法 {name} 动作名 [X Y Z]")
        if name == "preview" and args[0] == "point":
            return Instruction("preview", parse(args, config).steps)
        key = business.ALIASES.get(args[0], args[0])
        coords = args[1:]
        if coords[:1] == ["--target"]:
            coords = coords[1:]
            if len(coords) != 3:
                raise ValueError("请提供完整 XYZ")
        target = tuple(map(float, coords))
        if name in ("fw", "fw-legacy"):
            if key == "carry" and name == "fw" and not target:
                return Instruction(key, (Action(key, Command.CARRY, ()),))
            if key not in business.COMBOS:
                raise ValueError("fw 只接受固件组合动作")
            cfg = (config.firmware or config) if name == "fw-legacy" else config
            if cfg.firmware and key.startswith("front-release") and target:
                from .carry import check_target
                check_target(target)
            return Instruction(key, tuple(business.plan(cfg, key, target)),
                               extended=bool(cfg.firmware))
        if key in ("ready", "carry"):
            return Instruction("preview", tuple(business.plan(config, key, target)))
        route = bench.plan(config, key, target)
        return Instruction("preview", route.steps, values=target, route=route)
    if name in ("ready", "carry") and not args:
        return Instruction(name, tuple(business.plan(config, name)))
    if business.ALIASES.get(name, name) in business.NAMES:
        raise ValueError("已取消直接执行，请先 preview 动作名，再输入 step 或 run")
    if name in ("help", "-h", "--help") and args in ([], ["more"]):
        return Instruction("help")
    if name == "ports" and args in ([], ["--all"]):
        return Instruction("all-ports" if args else "ports")
    if name == "cargo":
        if args:
            business.Cargo().confirm(args)
        return Instruction(name, values=tuple(args))
    if name in ("shell", "status", "motion", "j1", "servo") and not args:
        return Instruction(name)
    if name == "status" and args[:1] == ["--watch"] and len(args) == 2:
        name, args = "monitor", args[1:]
    if name == "monitor" and len(args) <= 1:
        return Instruction(
            name, seconds=number(float(args[0]) if args else 5, "秒数", positive=True)
        )
    if name == "lift":
        if args == ["status"]:
            return Instruction("lift status")
        if len(args) == 1 and args[0] not in LIFT:
            args = ["z", args[0]]
        if not args or args[0] not in LIFT:
            raise ValueError(
                "用法 lift status | lift home | lift z 米 | lift stop | lift clear-fault"
            )
        cmd = LIFT[args[0]]
        values = tuple(map(float, args[1:]))
        lift_payload(cmd, values)
        return Instruction(name, lift=cmd, values=values)
    if name not in BASIC:
        raise ValueError("命令或参数有误，输入 help 查看命令")
    command = BASIC[name]
    rad = name in ("j1", "joints") and "--rad" in args
    if rad:
        args.remove("--rad")
    values = tuple(map(float, args))
    if name in ("open", "close"):
        step = config.action("open" if name == "open" else "close_angle")
        if values or step.command != command or (name == "open" and step.values[0] <= 0):
            raise ValueError(f"{name} 使用配置中的角度，不带参数")
        values = step.values
    if name in ("j1", "joints") and not rad:
        values = tuple(map(math.radians, values))
    if name in ("j1", "joints", "movel"):
        values += (1.0,)
    command_payload(command, values)
    return Instruction(name, (Action(name, command, values),))


def local(op, cargo):
    if op.name == "help":
        print(HELP)
        print(MORE)
    elif op.name == "list":
        width = max(map(len, op.values), default=0) + 2
        for i in range(0, len(op.values), 3):
            print("".join(key.ljust(width) for key in op.values[i : i + 3]).rstrip())
    elif op.name in ("ports", "all-ports"):
        for p in available_ports():
            if op.name == "all-ports" or port_kind(p) == "bluetooth":
                print(describe_port(p))
    elif op.name == "cargo":
        if op.values:
            cargo.confirm(list(op.values))
        print(cargo.describe())
    elif op.name == "preview":
        print("仅预览，单位 m / rad。未验证整链逆解或碰撞。")
        if op.route:
            count = sum(s.command is not None for s in op.steps)
            print(
                f"{op.route.name}  {len(op.steps)} 步，{count} 条基础指令  TCP {op.route.target or '固定'}"
            )
        for i, s in enumerate(op.steps, 1):
            if s.command is None:
                print(f"{i:2} {s.name} 等待 {s.seconds:g} s")
            else:
                print(
                    f"{i:2} {s.name}  {s.command.name} 0x{s.command:02X}",
                    *(f"{v:.6g}" for v in s.values),
                )
    else:
        return False
    return True


def show_lift(client, timeout=3):
    z = client.lift.snapshot(timeout)
    print(
        f"升降  z={z.current_z:.4f} m  目标={z.target_z:.4f} m  homed={z.is_homed} busy={z.is_busy} fault={z.has_fault} reason={constant_name('CTRL_LIFT_FAULT_', z.fault_reason)}"
    )


def show_status(client, wait):
    s = client.snapshot()
    if s.extended:
        print(f"posture={s.posture} holding={s.holding}")
    print(
        f"机械臂 {constant_name('ARM_TASK_', s.state)} busy={s.is_busy} fault={s.has_fault} flags=0x{s.fault_flags:08x} diag={constant_name('ARM_DIAG_', s.diagnostic)} tick={s.tick_ms}"
    )
    print(
        f"  XYZ={[round(v, 5) for v in s.xyz]}  目标={[round(v, 5) for v in s.target_xyz]} m  夹爪={s.gripper:.4f} / {s.target_gripper:.4f} rad"
    )
    try:
        show_lift(client, wait)
    except ArmError:
        print("升降  暂无新反馈")
    with client.condition:
        if wait:
            client.condition.wait_for(lambda: client.chassis is not None, timeout=wait)
        c = client.chassis
        age = time.monotonic() - client.chassis_received
    if c and age <= client.status_age:
        print(
            f"底盘  state={c['state']} block=0x{c['motor_block_flags']:02x}  接收距今 {age * 1000:.0f} ms"
        )
    else:
        print("底盘  暂无新反馈")


def show_motion(client, j1):
    m = client.motion_snapshot()
    if j1:
        print(
            f"J1 当前 {math.degrees(m.joint_rad[0]):.2f}°，目标 {math.degrees(m.target_joint_rad[0]):.2f}°"
        )
        return
    print(
        f"mode={m.mode} state={m.state} seq={m.request_sequence} feedback=0x{m.feedback_valid_mask:02x} progress={m.progress:.3f}"
    )
    print(
        f"  关节={[round(math.degrees(x), 2) for x in m.joint_rad]}  目标={[round(math.degrees(x), 2) for x in m.target_joint_rad]} °"
    )
    print(f"  R={m.roll:.4f} P={m.pitch:.4f} rad  FK 误差={m.position_error_m * 1000:.2f} mm")


def dispatch(op, client, cargo, lift_timeout=15):
    name = op.name
    if name == "preview":
        raise ValueError("预览不能下发")
    if name in ("motion", "j1") and op.read_only:
        show_motion(client, name == "j1")
    elif name == "servo":
        with client.condition:
            if not client.condition.wait_for(
                lambda: client.servo and time.monotonic() - client.servo_received <= 1, timeout=2
            ):
                raise ArmError("未收到新鲜 SERVO 帧")
            for row in client.servo["servos"]:
                print(" ".join(f"{k}={v}" for k, v in row.items()))
    elif name in ("status", "monitor"):
        deadline = time.monotonic() + op.seconds
        show_status(client, 0.4)
        while time.monotonic() < deadline:
            time.sleep(max(0, min(0.25, deadline - time.monotonic())))
            show_status(client, 0)
        print(cargo.describe())
    elif name == "lift status":
        show_lift(client)
    elif name in business.NAMES:
        if name in ("ready", "carry") and client.snapshot().extended:
            op = Instruction(name, (Action(name, Command.CARRY, ()),))
        if op.extended is not None and client.snapshot().extended != op.extended:
            raise ArmError("固件与动作表版本不符。新固件使用 fw，旧固件使用 fw-legacy")
        business.run(client, cargo, name, op.steps)
    elif op.lift == LiftCommand.STOP:
        print("升降", client.lift.stop().describe())
    elif name == "stop":
        pending = client.unresolved
        result = client.stop()
        if pending:
            cargo.after_stop(pending)
        print("机械臂", result.describe(), cargo.describe())
    elif op.lift is not None:
        print("升降", client.lift.execute(op.lift, op.values, timeout=lift_timeout).describe())
        show_lift(client)
    else:
        (step,) = op.steps
        if (
            cargo.confirmed_held
            and name != "open"
            and step.command
            in (
                Command.HOME,
                Command.GRIP,
                Command.GRIPPER,
                Command.DISABLE_TORQUE,
            )
        ):
            raise ArmError("反馈已确认持物，请先安全放置或托稳物品后显式 open")
        previous = client.history[-1] if client.history else None
        try:
            if name == "point":
                client.begin_chain()
            result = client.execute(step.command, step.values, timeout=step.timeout)
        except (ArmError, OSError, KeyboardInterrupt):
            if (
                client.history
                and client.history[-1] is not previous
                and step.command in (
                    Command.GRIPPER, Command.HOME, Command.GRIP, Command.DISABLE_TORQUE
                )
            ):
                cargo.hand = "?"
            raise
        finally:
            if name == "point":
                with client.condition:
                    client.guard_z = None
        if name == "grip":
            cargo.record_hand("held")
        elif name == "open" or (name == "point" and step.command == Command.GRIPPER):
            cargo.record_hand("empty")
        elif name in ("home", "close", "gripper", "disable-torque"):
            cargo.hand = "?"
        print(name, result.describe())


def warn_unresolved(client):
    if client.unresolved or client.lift.unresolved:
        pending = "stop" if client.unresolved else "lift stop"
        print(f"动作结果未确认，禁止继续运动。请现场核实并处理 {pending}。")


def shell(config, client, cargo, options):
    session = bench.Bench(config, client, cargo, options.timeout)
    print(f"配置 {config.path} 版本 {config.version}")
    print(HELP)
    print(WARNING)
    while True:
        try:
            words = input("arm> ").strip().split()
            if not words:
                continue
            if words in (["exit"], ["quit"], ["q"]):
                break
            if words[0] == "preview" and words[1:2] != ["point"]:
                session.cancel()  # A rejected selection must not leave the old plan armed.
            op = parse(words, session.config, options.front_yaml)
            if op.name == "shell":
                print(HELP)
            elif op.name == "reload":
                session.reload()
            elif op.name == "cancel":
                session.cancel()
                print("已清除选择，未发送 STOP")
            elif op.name in ("step", "run"):
                session.advance(op.name == "run")
            elif op.route:
                local(op, cargo)
                session.select(op.route, op.values)
            else:
                if session.reload_failed and op.name in (*business.NAMES, "point", "open", "close"):
                    raise ArmError("配置重载失败，修正并 reload 后才能使用配置动作")
                manual = op.name != "preview" and not op.read_only
                if session.selected and manual:
                    session.cancel()
                    print("已清除原序列，请重新 preview")
                if not local(op, cargo):
                    dispatch(op, client, cargo, options.lift_timeout)
                if op.name == "status":
                    print(f"配置 {session.config.version}")
                    session.describe()
        except EOFError:
            break
        except KeyboardInterrupt:
            print("\n已中断 PC 等待，未发送 STOP。")
        except (ValueError, OSError, RuntimeError) as exc:
            print(f"未完成  {exc}")
        warn_unresolved(client)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="K1 机械臂 PC 调试台，省略命令进入交互模式",
        epilog=HELP,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument("--port", help="蓝牙传出端口，例如 COM6")
    parser.add_argument("--link", "--source", choices=("bt", "host"), default="bt")
    parser.add_argument("--baud", "--baudrate", type=int, default=115200)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--front-yaml", type=Path, help="仅供 preview-k1 离线对照")
    parser.add_argument("--cargo", help="可选记录，empty 或用逗号分隔的手,左,右状态")
    parser.add_argument("--timeout", type=float, help="基础单步超时秒数")
    parser.add_argument("--lift-timeout", type=float, default=15)
    parser.add_argument("command", nargs=argparse.REMAINDER, help="命令和参数")
    opts = parser.parse_args(argv)
    client = None
    try:
        config = bench.load_config(opts.config)
        if config.firmware:
            print("公共 Carry 尚待实机验证。fw 使用新版整链，fw-legacy 使用旧固件目标。")
        cargo = business.Cargo()
        if opts.cargo is not None:
            cargo.confirm(opts.cargo.split(","))
        op = parse(opts.command, config, opts.front_yaml)
        if op.name in ("step", "run", "reload", "cancel"):
            raise ValueError("请在 arm> 交互窗口中使用此命令")
        if op.name in ("list", "preview"):
            print(f"配置 {config.path.name} 版本 {config.version}")
        if local(op, cargo):
            return 0
        number(opts.baud, "波特率", positive=True)
        number(opts.lift_timeout, "升降超时", positive=True)
        if opts.timeout is not None:
            number(opts.timeout, "单步超时", positive=True)
        if not opts.port and opts.link == "bt" and op.name == "shell":
            print("蓝牙串口")
            local(Instruction("ports"), cargo)
            opts.port = input("输入传出端口（如 COM6，q 退出） ").strip()
            if not opts.port or opts.port.lower() in ("exit", "q"):
                return 0
        if not opts.port:
            raise ValueError("请在命令前指定 --port 端口")
        if opts.link == "bt":
            validate_bluetooth_port(opts.port)
        source = BT if opts.link == "bt" else HOST
        print(f"连接 {opts.port}  {opts.link} SRC=0x{source:02X}  {opts.baud} baud", flush=True)
        transport = SerialTransport(opts.port, opts.baud, read_only=op.read_only)
        client = ArmClient(
            transport,
            source,
            motion_timeout=opts.timeout,
            **bench.client_settings(config, opts.timeout),
        )
        if op.name in ("lift", "lift status"):
            client.lift.snapshot()
        else:
            client.snapshot()
        if op.name == "shell":
            print("已收到 ARM STATUS")
            shell(config, client, cargo, opts)
        else:
            if not op.read_only:
                print(WARNING)
            dispatch(op, client, cargo, opts.lift_timeout)
        return 0
    except (EOFError, KeyboardInterrupt):
        print("\n已中断，未自动发送 STOP。")
        return 130
    except (ValueError, OSError, RuntimeError) as exc:
        print(f"未完成  {exc}")
        return 1
    finally:
        if client:
            warn_unresolved(client)
            client.close()
