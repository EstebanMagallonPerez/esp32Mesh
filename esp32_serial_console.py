#!/usr/bin/env python3
"""Discover an ESP32 serial port, display its output, and send serial commands.

Install the dependency with: python -m pip install pyserial
"""

from __future__ import annotations

import argparse
import queue
import sys
import threading
import time
from typing import Optional

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    print(
        "Missing dependency: pyserial. Install it with "
        "'python -m pip install pyserial'.",
        file=sys.stderr,
    )
    raise SystemExit(1)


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

        last_open_error = None
        print(f"Connected to {device} at {args.baud} baud. Type 'quit' to exit.")
        print("Close the Arduino IDE Serial Monitor first if it has this port open.")
        print("Commands: STATUS, DISCOVER, STATE|<MAC>, or SEND|*|Hello|3.")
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
    args = parser.parse_args()
    if args.baud <= 0:
        parser.error("--baud must be greater than zero")
    if args.poll_interval <= 0:
        parser.error("--poll-interval must be greater than zero")
    return args


if __name__ == "__main__":
    try:
        raise SystemExit(run(parse_args()))
    except KeyboardInterrupt:
        print("\nExiting.")
