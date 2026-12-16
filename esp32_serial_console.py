#!/usr/bin/env python3
"""Control ESP32 mesh nodes through a verified base-station serial connection.

Install the dependency with: python -m pip install pyserial

Module usage:
    import esp32_serial_console as mesh

    port = mesh.autoConnect()
    nodes = mesh.getAllDevices()
    state = mesh.getStatus("24:6F:28:AA:BB:CC")
    new_state = mesh.toggleDevice("24:6F:28:AA:BB:CC")
    mesh.close()

``device`` arguments are node MAC addresses. API calls connect automatically
when ``connect`` has not been called.
"""

from __future__ import annotations

import argparse
import queue
import sys
import threading
import time
from typing import Dict, List, Optional

try:
    import serial
    from serial.tools import list_ports
except ImportError as import_error:
    serial = None
    list_ports = None
    _serial_import_error = import_error
else:
    _serial_import_error = None


KNOWN_USB_IDS = {
    (0x10C4, 0xEA60),  # Silicon Labs CP210x
    (0x1A86, 0x7523),  # QinHeng CH340
    (0x1A86, 0x55D4),  # QinHeng CH9102
    (0x0403, 0x6001),  # FTDI
    (0x303A, 0x1001),  # Espressif USB JTAG/serial
}
PORT_HINTS = (
    "esp32",
    "espressif",
    "cp210",
    "ch340",
    "ch910",
    "silicon labs",
    "usb serial",
    "uart",
    "ft232",
    "ftdi",
)


def port_description(port: object) -> str:
    fields = (
        getattr(port, "description", ""),
        getattr(port, "manufacturer", ""),
        getattr(port, "product", ""),
        getattr(port, "hwid", ""),
    )
    return " ".join(str(value) for value in fields if value).lower()


def is_likely_esp32_port(port: object) -> bool:
    vendor_id = getattr(port, "vid", None)
    product_id = getattr(port, "pid", None)
    if (vendor_id, product_id) in KNOWN_USB_IDS:
        return True

    description = port_description(port)
    return any(hint in description for hint in PORT_HINTS)


def find_port(
    requested_port: Optional[str],
    report_ambiguity: bool = True,
) -> Optional[str]:
    _require_pyserial()
    ports = list(list_ports.comports())
    if requested_port:
        for port in ports:
            if port.device.lower() == requested_port.lower():
                return port.device
        return None

    likely_ports = [port for port in ports if is_likely_esp32_port(port)]
    if len(likely_ports) == 1:
        return likely_ports[0].device

    if len(likely_ports) > 1:
        esp32_named = [
            port for port in likely_ports if "esp32" in port_description(port)
        ]
        if len(esp32_named) == 1:
            return esp32_named[0].device
        choices = ", ".join(port.device for port in likely_ports)
        if report_ambiguity:
            print(
                f"Multiple serial devices found ({choices}); specify one with --port.",
                file=sys.stderr,
            )
        return None

    if len(ports) == 1:
        return ports[0].device
    return None


def start_input_reader(messages: queue.Queue[Optional[str]]) -> None:
    def read_input() -> None:
        while True:
            try:
                message = input("> ")
            except EOFError:
                messages.put(None)
                return
            messages.put(message)

    threading.Thread(target=read_input, daemon=True).start()


def read_serial(
    connection: serial.Serial,
    stopped: threading.Event,
    disconnected: threading.Event,
) -> None:
    while not stopped.is_set():
        try:
            line = connection.readline()
        except (serial.SerialException, OSError) as error:
            print(f"\nSerial connection lost: {error}")
            disconnected.set()
            return

        if line:
            text = line.decode("utf-8", errors="replace").rstrip("\r\n")
            print(f"\n{text}")


def port_is_connected(device: str) -> bool:
    try:
        return any(port.device.lower() == device.lower() for port in list_ports.comports())
    except (OSError, serial.SerialException):
        return False


class BaseStationError(RuntimeError):
    """Raised when serial communication with a base station fails."""


def _require_pyserial() -> None:
    if serial is None:
        raise ImportError(
            "pyserial is required for serial communication; install it with "
            "'python -m pip install pyserial'."
        ) from _serial_import_error


def _read_line(connection: serial.Serial, deadline: float) -> Optional[str]:
    while time.monotonic() < deadline:
        raw_line = connection.readline()
        if raw_line:
            return raw_line.decode("utf-8", errors="replace").strip()
    return None


def _perform_discovery(
    connection: serial.Serial,
    timeout: float,
) -> List[str]:
    connection.reset_input_buffer()
    connection.write(b"DISCOVER\n")
    connection.flush()

    deadline = time.monotonic() + timeout
    lines: List[str] = []
    started = False

    while time.monotonic() < deadline:
        line = _read_line(connection, deadline)
        if line is None:
            break
        if not started:
            if line == "MESH_BEGIN":
                started = True
                lines.append(line)
            elif line == "ERR|UNKNOWN_COMMAND":
                raise BaseStationError("Serial device does not accept base commands.")
            continue

        lines.append(line)
        if line.startswith("MESH_END|"):
            return lines

    if started:
        raise BaseStationError("Base station discovery did not finish before timeout.")
    raise BaseStationError(
        "No base station response: DISCOVER did not produce MESH_BEGIN."
    )


def _parse_state_line(line: str) -> Optional[tuple[str, bool]]:
    fields = line.split("|")
    if len(fields) != 3 or fields[0] != "MESH_DEVICE_STATE":
        return None
    if fields[2] not in {"TRUE", "FALSE"}:
        return None
    return fields[1].upper(), fields[2] == "TRUE"


def _candidate_ports(requested_port: Optional[str]) -> List[str]:
    ports = list(list_ports.comports())
    if requested_port:
        return [
            port.device
            for port in ports
            if port.device.lower() == requested_port.lower()
        ]

    likely_ports = [port for port in ports if is_likely_esp32_port(port)]
    if likely_ports:
        return [port.device for port in likely_ports]
    if len(ports) == 1:
        return [ports[0].device]
    return []


class BaseStationClient:
    """Synchronous serial client for the firmware's base-station commands."""

    def __init__(
        self,
        port: Optional[str] = None,
        baudrate: int = 115200,
        timeout: float = 12.0,
    ) -> None:
        if baudrate <= 0 or timeout <= 0:
            raise ValueError("baudrate and timeout must be greater than zero")
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.connection: Optional[serial.Serial] = None
        self.devices: Dict[str, bool] = {}
        self._lock = threading.RLock()

    def connect(self) -> None:
        _require_pyserial()
        with self._lock:
            if self.connection is not None and self.connection.is_open:
                return

            candidates = _candidate_ports(self.port)
            if not candidates:
                if self.port:
                    raise BaseStationError(f"Serial port {self.port} is not available.")
                raise BaseStationError("No ESP32-like serial ports were found.")

            failures = []
            for device_port in candidates:
                connection = None
                try:
                    connection = serial.Serial(
                        port=device_port,
                        baudrate=self.baudrate,
                        timeout=0.25,
                        write_timeout=1,
                    )
                    discovery_lines = _perform_discovery(connection, self.timeout)
                except (BaseStationError, serial.SerialException, OSError) as error:
                    failures.append(f"{device_port}: {error}")
                    if connection is not None:
                        connection.close()
                    continue

                self.connection = connection
                self.port = device_port
                self._update_cached_devices(discovery_lines)
                return

            failure_details = "; ".join(failures)
            raise BaseStationError(
                f"No base station responded to DISCOVER. Tried: {failure_details}"
            )

    def close(self) -> None:
        with self._lock:
            if self.connection is not None:
                self.connection.close()
                self.connection = None

    def _ensure_connected(self) -> serial.Serial:
        self.connect()
        if self.connection is None or not self.connection.is_open:
            raise BaseStationError("Serial connection is not open.")
        return self.connection

    def _update_cached_devices(self, lines: List[str]) -> None:
        for line in lines:
            parsed = _parse_state_line(line)
            if parsed is not None:
                self.devices[parsed[0]] = parsed[1]

    def sendCommand(self, command: str, timeout: Optional[float] = None) -> List[str]:
        if not command or "\n" in command or "\r" in command:
            raise ValueError("command must be a non-empty single line")

        with self._lock:
            connection = self._ensure_connected()
            response_timeout = self.timeout if timeout is None else timeout
            if response_timeout <= 0:
                raise ValueError("timeout must be greater than zero")

            try:
                connection.write((command + "\n").encode("utf-8"))
                connection.flush()
                lines = self._read_command_response(
                    connection,
                    command,
                    time.monotonic() + response_timeout,
                )
            except (serial.SerialException, OSError) as error:
                self.close()
                raise BaseStationError(f"Serial communication failed: {error}") from error

            self._update_cached_devices(lines)
            return lines

    def _read_command_response(
        self,
        connection: serial.Serial,
        command: str,
        deadline: float,
    ) -> List[str]:
        lines: List[str] = []
        waiting_for_discovery = command == "DISCOVER"
        waiting_for_states = command == "STATE"
        expected_prefix = None
        if command == "STATUS":
            expected_prefix = ("STATUS|", "ERR|")
        elif command.startswith("STATE|"):
            expected_prefix = ("STATE|", "ERR|")
        elif command.startswith("SEND|"):
            expected_prefix = ("TX|", "ERR|")

        started = not waiting_for_discovery and not waiting_for_states
        while time.monotonic() < deadline:
            line = _read_line(connection, deadline)
            if line is None:
                break

            if waiting_for_discovery:
                if line == "MESH_BEGIN":
                    lines.append(line)
                    started = True
                elif started:
                    lines.append(line)
                    if line.startswith("MESH_END|"):
                        return lines
                continue

            if waiting_for_states:
                if line.startswith("MESH_STATES_BEGIN|"):
                    started = True
                if started:
                    lines.append(line)
                    if line.startswith("MESH_STATES_END|"):
                        return lines
                continue

            lines.append(line)
            if expected_prefix is None or line.startswith(expected_prefix):
                return lines

        raise BaseStationError(f"No response received for command {command!r}.")

    def getStatus(self, device: str) -> bool:
        mac = _normalize_mac(device)
        response = self.sendCommand(f"STATE|{mac}")
        for line in response:
            fields = line.split("|")
            if len(fields) == 3 and fields[0] == "STATE" and fields[1] == mac:
                if fields[2] not in {"TRUE", "FALSE"}:
                    break
                self.devices[mac] = fields[2] == "TRUE"
                return self.devices[mac]
        raise BaseStationError(f"Base station returned no cached state for {mac}.")

    def getAllDevices(self) -> Dict[str, bool]:
        response = self.sendCommand("STATE")
        devices: Dict[str, bool] = {}
        for line in response:
            parsed = _parse_state_line(line)
            if parsed is not None:
                devices[parsed[0]] = parsed[1]
        self.devices.update(devices)
        return devices

    def toggleDevice(self, device: str, timeout: float = 5.0) -> bool:
        mac = _normalize_mac(device)
        previous_state = self.getStatus(mac)
        response = self.sendCommand(f"SEND|{mac}|TOGGLE|8")
        if "TX|OK" not in response:
            raise BaseStationError(f"Base station failed to send TOGGLE to {mac}.")

        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            current_state = self.getStatus(mac)
            if current_state != previous_state:
                return current_state
            time.sleep(0.1)

        raise BaseStationError(f"Timed out waiting for {mac} to change state.")


def _normalize_mac(device: str) -> str:
    parts = device.strip().split(":")
    if len(parts) != 6:
        raise ValueError(f"Invalid MAC address: {device!r}")
    try:
        octets = [int(part, 16) for part in parts]
    except ValueError as error:
        raise ValueError(f"Invalid MAC address: {device!r}") from error
    if any(octet < 0 or octet > 255 for octet in octets):
        raise ValueError(f"Invalid MAC address: {device!r}")
    return ":".join(f"{octet:02X}" for octet in octets)


_default_client = BaseStationClient()


def connect(port: Optional[str] = None, baudrate: int = 115200) -> None:
    """Connect to a selected port, or auto-detect and verify a base station."""
    global _default_client
    _default_client.close()
    _default_client = BaseStationClient(port=port, baudrate=baudrate)
    _default_client.connect()


def autoConnect() -> str:
    """Find a serial device that responds as a base station and return its port.

    Candidate ports are tried until one returns a complete DISCOVER response
    beginning with MESH_BEGIN.
    """
    connect()
    if _default_client.port is None:
        raise BaseStationError("Connected base station did not report a serial port.")
    return _default_client.port


def close() -> None:
    """Close the module-level serial connection."""
    _default_client.close()


def getStatus(device: str) -> bool:
    """Return a node's cached switch state from the base station."""
    return _default_client.getStatus(device)


def getAllDevices() -> Dict[str, bool]:
    """Return all node MAC addresses and cached states from the base station."""
    return _default_client.getAllDevices()


def toggleDevice(device: str) -> bool:
    """Toggle a node and return its confirmed new state."""
    return _default_client.toggleDevice(device)


def sendCommand(command: str) -> List[str]:
    """Send a base-station serial command and return its response lines."""
    return _default_client.sendCommand(command)


def run(args: argparse.Namespace) -> int:
    messages: queue.Queue[Optional[str]] = queue.Queue()
    start_input_reader(messages)
    requested_port = args.port
    announced_search = False
    last_open_error: Optional[str] = None

    while True:
        device = find_port(requested_port, report_ambiguity=not announced_search)
        if device is None:
            if not announced_search:
                target = requested_port or "an ESP32 serial device"
                print(f"Waiting for {target}...")
                announced_search = True
            try:
                message = messages.get(timeout=args.poll_interval)
            except queue.Empty:
                continue
            if message is None or message.strip().lower() in {"quit", "exit"}:
                return 0
            print("Not connected; message was not sent.")
            continue

        try:
            connection = serial.Serial(
                port=device,
                baudrate=args.baud,
                timeout=0.25,
                write_timeout=1,
            )
        except PermissionError as error:
            error_message = (
                f"Could not open {device}: access denied. Another program may "
                "already have this port open. Close the Arduino IDE Serial "
                "Monitor/Plotter or other serial terminal; retrying."
            )
            if error_message != last_open_error:
                print(error_message, file=sys.stderr)
                last_open_error = error_message
            time.sleep(args.poll_interval)
            continue
        except (serial.SerialException, OSError) as error:
            error_message = f"Could not open {device}: {error}"
            if error_message != last_open_error:
                print(error_message, file=sys.stderr)
                last_open_error = error_message
            time.sleep(args.poll_interval)
            continue

        try:
            discovery_lines = _perform_discovery(connection, args.timeout)
        except BaseStationError as error:
            print(f"{device} is not responding as a base station: {error}")
            connection.close()
            time.sleep(args.poll_interval)
            continue

        last_open_error = None
        print(f"Verified base station on {device} at {args.baud} baud.")
        print("Close the Arduino IDE Serial Monitor first if it has this port open.")
        print("Commands: STATUS, DISCOVER, STATE|<MAC>, or SEND|*|Hello|3.")
        for line in discovery_lines:
            print(line)
        stopped = threading.Event()
        disconnected = threading.Event()
        reader = threading.Thread(
            target=read_serial,
            args=(connection, stopped, disconnected),
            daemon=True,
        )
        reader.start()
        last_presence_check = time.monotonic()

        try:
            while not disconnected.is_set():
                try:
                    message = messages.get(timeout=0.1)
                except queue.Empty:
                    message = ""

                if message is None or message.strip().lower() in {"quit", "exit"}:
                    return 0
                if message:
                    try:
                        connection.write((message + "\n").encode("utf-8"))
                        connection.flush()
                    except (serial.SerialException, OSError) as error:
                        print(f"\nSerial connection lost: {error}")
                        disconnected.set()
                        break

                now = time.monotonic()
                if now - last_presence_check >= 1.0:
                    if not port_is_connected(device):
                        print(f"\n{device} disconnected; searching again...")
                        disconnected.set()
                        break
                    last_presence_check = now
        finally:
            stopped.set()
            connection.close()
            reader.join(timeout=1)

        requested_port = args.port
        announced_search = False
        time.sleep(args.poll_interval)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Read and write messages over an ESP32 serial connection."
    )
    parser.add_argument(
        "--port",
        help="use a specific serial port (for example COM5); auto-discover by default",
    )
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--poll-interval", type=float, default=2.0)
    parser.add_argument("--timeout", type=float, default=12.0)
    args = parser.parse_args()
    if args.baud <= 0:
        parser.error("--baud must be greater than zero")
    if args.poll_interval <= 0:
        parser.error("--poll-interval must be greater than zero")
    if args.timeout <= 0:
        parser.error("--timeout must be greater than zero")
    return args


if __name__ == "__main__":
    try:
        raise SystemExit(run(parse_args()))
    except KeyboardInterrupt:
        print("\nExiting.")
