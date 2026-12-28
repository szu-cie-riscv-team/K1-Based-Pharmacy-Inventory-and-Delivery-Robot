"""Fake STM32 on the far side of a com0com virtual serial pair.

Publishes ARM STATUS/MOTION + CHASSIS + LIFT telemetry and, on receiving an
ARM combo command (0x0B..0x19), replies RESULT ACCEPTED -> COMPLETED -> DEMO
so the real arm_debug client can run a full downlink closed loop offline.

No real hardware is touched. Run it first, then drive arm_debug against the
other end of the pair, e.g.:

    python Tools/arm_debug/fake_mcu.py --port COM11          # MCU side
    python Tools/arm_debug/arm_debug.py --link host --port COM10 \
        --cargo empty top-pick 0.31 0 -0.04
"""

import argparse
import os
import struct
import sys
import threading
import time
from pathlib import Path

sys.dont_write_bytecode = True
_HERE = Path(__file__).resolve().parent
for _c in (_HERE, _HERE / "Tools" / "arm_debug", Path(os.environ.get("ARM_DEBUG_ROOT", "") or ".")):
    if (_c / "arm_debugger" / "protocol.py").exists():
        sys.path.insert(0, str(_c))
        break

from arm_debugger.client import DEMO_COUNTS, expected_events  # noqa: E402
from arm_debugger.protocol import DEMO_SPECS, SOF, Command, crc8  # noqa: E402
from arm_debugger.transport import available_ports, port_kind  # noqa: E402

MCU = 0x10
HOST = 0x02
BT = 0x01
ARM = 0x02
LIFT = 0x03
CHASSIS = 0x01
ARM_TASK_IDLE = 3
RESULT_ACCEPTED = 1
RESULT_COMPLETED = 3

COMBO = frozenset((*DEMO_COUNTS, Command.CARRY))
TCP_CMDS = {Command[name] for name, (profile, _) in DEMO_SPECS.items() if profile}


def frame(src, tgt, cmd, seq, payload):
    body = bytes((src, tgt, cmd, seq, len(payload))) + payload
    return SOF + body + bytes((crc8(body),))


def arm_status(tick, hand=None):
    p = struct.pack(
        "<I8B8fI",
        tick,
        ARM_TASK_IDLE,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0.1489,
        -0.0007,
        0.0467,
        0.1489,
        -0.0007,
        0.0467,
        0.0031,
        0.0,
        0,
    )
    if hand is not None:
        p += bytes((1, hand))
    return frame(MCU, ARM, 0x80, tick & 0xFF, p)


def arm_motion(tick):
    p = struct.pack(
        "<I4B14f",
        tick,
        1,
        3,
        0,
        0x1F,
        0.0045,
        -0.997,
        1.014,
        1.402,
        1.500,
        0.0,
        -1.0,
        1.0,
        1.4,
        1.5,
        1.5002,
        1.4189,
        1.0,
        0.0,
    )
    return frame(MCU, ARM, 0x82, tick & 0xFF, p)


def chassis_status(tick):
    p = struct.pack("<I4B6f", tick, 0, 0, 0, 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    return frame(MCU, CHASSIS, 0x80, tick & 0xFF, p)


def lift_status(tick):
    p = struct.pack("<4B2f", 1, 0, 0, 0, 0.24, 0.24)
    return frame(MCU, LIFT, 0x80, tick & 0xFF, p)


def arm_result(tick, seq, cmd, src, code, tcp):
    p = struct.pack(
        "<I8B12f",
        tick,
        seq,
        cmd,
        src,
        code,
        0,
        0,
        ARM_TASK_IDLE,
        0,
        *tcp,
        0.0,
        *tcp,
        0.0,
        0.31,
        0.0,
        -0.04,
        0.0,
    )
    return frame(MCU, ARM, 0x81, seq, p)


def arm_demo(tick, seq, cmd, src, holding, count=None):
    step_count = count or DEMO_COUNTS[cmd]
    p = struct.pack("<I8Bf", tick, seq, cmd, src, 2, step_count - 1, step_count, holding, 0, 1.0)
    if count:
        p += bytes((expected_events(cmd),))
    return frame(MCU, ARM, 0x83, seq, p)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=115200)
    args = ap.parse_args()

    if not any(
        p.device.casefold() == args.port.casefold() and port_kind(p) == "virtual"
        for p in available_ports()
    ):
        ap.error("Only a recognized virtual port is allowed")
    import serial

    ser = serial.Serial(args.port, args.baud, timeout=0.05)
    stop = threading.Event()
    tick = 1_000_000
    hand = 1
    from arm_debugger.business import COMBOS
    from arm_debugger.sequences import Config
    cfg = Config()
    counts = {cmd: len(cfg.route_names(name)) for name, cmd in COMBOS.items()}
    counts[Command.CARRY] = 1

    def telemetry():
        nonlocal tick
        last_motion = 0.0
        while not stop.is_set():
            now = time.monotonic()
            tick += 1
            ser.write(arm_status(tick, hand))
            if tick % 10 == 0:
                samples = b"".join(struct.pack("<4B2H2B", i, 30, 75, 0, 2, 3, 1, 0)
                                   for i in range(1, 7))
                ser.write(frame(MCU, ARM, 0x84, tick & 255, struct.pack("<I", tick) + samples))
            ser.write(chassis_status(tick))
            ser.write(lift_status(tick))
            if now - last_motion >= 0.1:
                ser.write(arm_motion(tick))
                last_motion = now
            stop.wait(0.05)

    t = threading.Thread(target=telemetry, daemon=True)
    t.start()

    buf = bytearray()
    print(f"fake MCU on {args.port}; publishing telemetry, waiting for downlink", flush=True)
    try:
        while True:
            raw = ser.read(512)
            if not raw:
                time.sleep(0.002)
                continue
            buf.extend(raw)
            while True:
                idx = buf.find(SOF)
                if idx < 0:
                    buf[:] = buf[-1:] if buf.endswith(SOF[:1]) else b""
                    break
                del buf[:idx]
                if len(buf) < 7:
                    break
                length = buf[6]
                if length > 64:
                    del buf[0]
                    continue
                total = 8 + length
                if len(buf) < total:
                    break
                if crc8(buf[2 : total - 1]) != buf[total - 1]:
                    del buf[0]
                    continue
                src, tgt, cmd, seq = buf[2], buf[3], buf[4], buf[5]
                payload = bytes(buf[7 : total - 1])
                del buf[:total]
                print(
                    f"RX downlink src={src:02X} cmd={cmd:02X} seq={seq:02X} len={length}",
                    flush=True,
                )
                if src in (HOST, BT) and tgt == ARM and cmd in COMBO:
                    if length != (16 if cmd in TCP_CMDS else 4):
                        continue
                    tcp = struct.unpack("<3f", payload[:12]) if length == 16 else (0.0, 0.0, 0.0)
                    holding = 2 if cmd in (Command.TOP_PICK_HOLD, Command.FRONT_PICK_HOLD) else 3
                    if cmd == Command.CARRY:
                        holding = hand
                    hand = 1 if holding == 3 else holding
                    time.sleep(0.05)
                    ser.write(arm_result(tick, seq, cmd, src, RESULT_ACCEPTED, tcp))
                    ser.write(arm_result(tick + 1, seq, cmd, src, RESULT_COMPLETED, tcp))
                    ser.write(arm_demo(tick + 1, seq, cmd, src, holding, counts[cmd]))
                    print(f"    replied ACCEPTED+COMPLETED+DEMO holding={holding}", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        ser.close()


if __name__ == "__main__":
    main()
