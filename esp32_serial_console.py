#!/usr/bin/env python3
"""Send and receive pipe-delimited messages through an ESP32 base station."""

from __future__ import annotations

import argparse
import queue
import sys
import threading
import time
from typing import Callable, Dict, List, Optional

try:
    import serial
    from serial.tools import list_ports
except ImportError as import_error:
    serial = None
    list_ports = None
    _serial_import_error = import_error
else:
    _serial_import_error = None


MAX_MESH_DEPTH = 8

messageQueue: queue.Queue[List[str]] = queue.Queue()
sendQueue: queue.Queue[str] = queue.Queue()
messageCallbacks: Dict[str, Callable[[List[str]], None]] = {}

_connection = None
_active_port = None
_serial_thread: Optional[threading.Thread] = None
_processor_thread: Optional[threading.Thread] = None
_stopped = threading.Event()
_supervisor_thread: Optional[threading.Thread] = None
_supervisor_stop = threading.Event()


class BaseStationError(RuntimeError):
    """Raised when serial communication with a base station fails."""


def _require_pyserial() -> None:
    if serial is None:
        raise ImportError(
            "pyserial is required for serial communication; install it with "
            "'python -m pip install pyserial'."
        ) from _serial_import_error


def read_message(connection) -> Optional[List[str]]:
    raw_line = connection.readline()
    if not raw_line:
        return None
    return _parse_message(raw_line)


def _parse_message(raw_line: bytes) -> List[str]:
    return raw_line.decode("utf-8", errors="replace").strip().split("|")


def _probe_base_station(connection, timeout: float) -> List[List[str]]:
    connection.reset_input_buffer()
    connection.write(b"STATE\n")
    connection.flush()

    deadline = time.monotonic() + timeout
    messages = []
    while time.monotonic() < deadline:
        values = read_message(connection)
        if values is None:
            continue
        print(f"Base station -> PC: {'|'.join(values)}", flush=True)
        messages.append(values)
        if values[0] in {"MESH_STATES_BEGIN", "MESH_DEVICE_STATE"}:
            return messages
        if values[0] == "ERR":
            raise BaseStationError("|".join(values))
    raise BaseStationError("STATE probe did not identify a base station.")


def _process_messages() -> None:
    while not _stopped.is_set():
        try:
            values = messageQueue.get(timeout=0.25)
        except queue.Empty:
            continue
        callback = messageCallbacks.get(values[0])
        if callback is not None:
            try:
                callback(values)
            except Exception as error:
                print(f"Base station message callback failed: {error}", flush=True)


def _serial_messages(connection) -> None:
    read_buffer = bytearray()
    while not _stopped.is_set():
        try:
            while True:
                message = sendQueue.get_nowait()
                connection.write((message + "\n").encode("utf-8"))
                connection.flush()
        except queue.Empty:
            pass
        except (serial.SerialException, OSError) as error:
            print(f"Base station serial send failed: {error}", flush=True)
            return

        try:
            raw_line = connection.readline()
        except (serial.SerialException, OSError) as error:
            if not _stopped.is_set():
                print(f"Base station serial connection lost: {error}", flush=True)
            return

        if raw_line:
            read_buffer.extend(raw_line)
        while b"\n" in read_buffer:
            raw_line, _, remaining = read_buffer.partition(b"\n")
            read_buffer = bytearray(remaining)
            values = _parse_message(bytes(raw_line))
            print(f"Base station -> PC: {'|'.join(values)}", flush=True)
            messageQueue.put(values)


def registerCallback(message_type: str, callback: Callable[[List[str]], None]) -> None:
    messageCallbacks[message_type] = callback


def isConnected() -> bool:
    return (
        _connection is not None
        and _connection.is_open
        and _serial_thread is not None
        and _serial_thread.is_alive()
        and _processor_thread is not None
        and _processor_thread.is_alive()
    )


def _supervise_connection(
    port: Optional[str],
    baudrate: int,
    timeout: float,
    retry_interval: float,
) -> None:
    while not _supervisor_stop.is_set():
        if not isConnected():
            try:
                connect(port, baudrate, timeout)
            except (BaseStationError, ImportError, OSError) as error:
                print(
                    f"Base station connection failed; retrying in "
                    f"{retry_interval:g} seconds: {error}",
                    flush=True,
                )

        if _supervisor_stop.is_set():
            close()
            return

        _supervisor_stop.wait(1 if isConnected() else retry_interval)

    close()


def startSupervisor(
    port: Optional[str] = None,
    baudrate: int = 115200,
    timeout: float = 1.0,
    retry_interval: float = 5.0,
) -> threading.Thread:
    global _supervisor_thread
    if _supervisor_thread is not None and _supervisor_thread.is_alive():
        return _supervisor_thread

    _supervisor_stop.clear()
    _supervisor_thread = threading.Thread(
        target=_supervise_connection,
        args=(port, baudrate, timeout, retry_interval),
        name="ESP32BaseStationSupervisor",
        daemon=True,
    )
    _supervisor_thread.start()
    return _supervisor_thread


def stopSupervisor() -> None:
    _supervisor_stop.set()
    thread = _supervisor_thread
    if thread is not None and thread is not threading.current_thread():
        thread.join(timeout=2)
    close()


def connect(
    port: Optional[str] = None,
    baudrate: int = 115200,
    timeout: float = 1.0,
) -> None:
    global _connection, _active_port, _serial_thread, _processor_thread
    _require_pyserial()

    if isConnected():
        return
    close()

    ports = sorted(list_ports.comports())
    if port is not None:
        ports = [candidate for candidate in ports if candidate.device == port]

    failures = []
    for candidate in ports:
        device_port = candidate.device
        connection = None
        print(f"Trying {device_port} at {baudrate} baud...", flush=True)
        try:
            connection = serial.Serial(
                port=device_port,
                baudrate=baudrate,
                timeout=0.01,
                write_timeout=1,
            )
            initial_messages = _probe_base_station(connection, timeout)
        except (BaseStationError, serial.SerialException, OSError) as error:
            failures.append(f"{device_port}: {error}")
            if connection is not None:
                connection.close()
            continue

        _stopped.clear()
        connection.timeout = None
        _connection = connection
        _active_port = device_port
        for values in initial_messages:
            messageQueue.put(values)

        _processor_thread = threading.Thread(
            target=_process_messages,
            name="ESP32BaseStationMessages",
            daemon=True,
        )
        _serial_thread = threading.Thread(
            target=_serial_messages,
            args=(connection,),
            name="ESP32BaseStationIO",
            daemon=True,
        )
        _processor_thread.start()
        _serial_thread.start()
        return

    details = "; ".join(failures) or "No ESP32-like serial ports were found."
    raise BaseStationError(f"No base station connected. {details}")


def close() -> None:
    global _connection
    _stopped.set()
    if _connection is not None:
        _connection.close()
        _connection = None
    for thread in (_serial_thread, _processor_thread):
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=1)


def sendMessage(message: str) -> None:
    sendQueue.put(message)
    if (
        _connection is not None
        and _serial_thread is not None
        and _serial_thread.is_alive()
    ):
        try:
            _connection.cancel_read()
        except (serial.SerialException, OSError) as error:
            raise BaseStationError(
                f"Could not wake base station serial reader: {error}"
            ) from error


def toggleDevice(mac: str) -> None:
    sendMessage(f"SEND|{mac}|TOGGLE|{MAX_MESH_DEPTH}")


def setDeviceState(mac: str, state: bool) -> None:
    sendMessage(f"SEND|{mac}|{'TRUE' if state else 'FALSE'}|{MAX_MESH_DEPTH}")


def requestStatus(mac: str) -> None:
    sendMessage(f"STATE|{mac}")


def broadcastState(state: bool, depth_count: int = MAX_MESH_DEPTH) -> None:
    payload = "TRUE" if state else "FALSE"
    sendMessage(f"SEND|*|{payload}|{depth_count}")


def run(args: argparse.Namespace) -> int:
    while True:
        try:
            connect(args.port, args.baud, args.timeout)
            break
        except BaseStationError as error:
            print(f"Waiting for base station: {error}", file=sys.stderr)
            time.sleep(args.poll_interval)

    print(f"Connected to base station on {_active_port} at {args.baud} baud.")
    print("Enter a serial message, or type 'quit' to exit.")
    try:
        while True:
            try:
                message = input("> ").strip()
            except EOFError:
                return 0
            if message.lower() in {"quit", "exit"}:
                return 0
            if message:
                sendMessage(message)
    except KeyboardInterrupt:
        return 0
    finally:
        close()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Read and write messages over an ESP32 serial connection."
    )
    parser.add_argument("--port", help="use a specific serial port")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--poll-interval", type=float, default=2.0)
    parser.add_argument("--timeout", type=float, default=1.0)
    return parser.parse_args()


if __name__ == "__main__":
    raise SystemExit(run(parse_args()))
