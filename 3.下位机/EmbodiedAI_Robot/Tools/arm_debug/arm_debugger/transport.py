"""Serial transport for the STM32 control protocol."""

from __future__ import annotations

import re
import time


def available_ports():
    """Read port metadata only; never open/probe a serial connection."""
    try:
        from serial.tools import list_ports
    except ImportError as exc:
        raise RuntimeError(
            "Install serial support: python -m pip install -r Tools/arm_debug/requirements.txt"
        ) from exc
    return list(list_ports.comports())


def port_kind(port) -> str:
    metadata = " ".join(
        str(getattr(port, name, "") or "")
        for name in ("device", "description", "hwid", "manufacturer")
    ).upper()
    if (
        "JLINK" in metadata
        or "J-LINK" in metadata
        or "VID_1366" in metadata
        or "VID:PID=1366:" in metadata
    ):
        return "jlink"
    if "COM0COM" in metadata or "SERIAL PORT EMULATOR" in metadata:
        return "virtual"
    if any(
        token in metadata for token in ("BTHENUM", "BTHMODEM", "BLUETOOTH", "蓝牙", "/DEV/RFCOMM")
    ):
        return "bluetooth"
    return "serial"


def describe_port(port) -> str:
    kind = port_kind(port)
    label = {
        "bluetooth": "Bluetooth SPP",
        "jlink": "J-Link UART",
        "virtual": "virtual",
        "serial": "serial",
    }[kind]
    peer = re.search(r"(?:&|\\)([0-9A-F]{12})_", str(getattr(port, "hwid", "")).upper())
    if kind == "bluetooth" and peer and peer[1] != "000000000000":
        label += "; peer=" + ":".join(peer[1][i : i + 2] for i in range(0, 12, 2))
    return f"{port.device}: [{label}] {port.description}"


def validate_bluetooth_port(device: str) -> None:
    for port in available_ports():
        if port.device.casefold() == device.casefold():
            kind = port_kind(port)
            if kind in ("jlink", "virtual"):
                raise ValueError(
                    f"{device} is a {kind} port, not the paired Bluetooth module. "
                    "Choose its outgoing Bluetooth COM port using 'ports'."
                )
            return


class SerialTransport:
    def __init__(self, port: str, baud: int = 115200, *, read_only: bool = False) -> None:
        try:
            import serial
        except ImportError as exc:
            raise RuntimeError(
                "Install serial support: python -m pip install -r Tools/arm_debug/requirements.txt"
            ) from exc
        self.read_only = read_only
        self.serial = serial.Serial(
            port=port,
            baudrate=baud,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.05,
            write_timeout=1.0,
            xonxoff=False,
            rtscts=False,
            dsrdtr=False,
        )
        try:
            # Match the reference demo console's Bluetooth modem-line settings.
            self.serial.dtr = False
            self.serial.rts = False
            time.sleep(0.2)
            self.serial.reset_input_buffer()
        except Exception:
            self.serial.close()
            raise

    def read(self) -> bytes:
        return self.serial.read(min(max(self.serial.in_waiting, 1), 512))

    def write(self, data: bytes) -> None:
        if self.read_only:
            raise PermissionError("Read-only telemetry session")
        if self.serial.write(data) != len(data):
            raise OSError("Incomplete serial write")

    def close(self) -> None:
        self.serial.close()
