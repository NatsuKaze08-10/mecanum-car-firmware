#!/usr/bin/env python3
"""Send wheel_v3 serial console commands and print the responses.

Requires pyserial. Install with: pip install pyserial
Connect the ESP32-S3 native USB Type-C port, not the CH343 port.

Lift the wheels before using --drive.
"""

from __future__ import annotations

import argparse
import time

import serial


def read_for(port: serial.Serial, seconds: float) -> str:
    end = time.time() + seconds
    chunks: list[bytes] = []
    while time.time() < end:
        waiting = port.in_waiting
        if waiting:
            chunks.append(port.read(waiting))
        else:
            time.sleep(0.05)
    return b"".join(chunks).decode("utf-8", errors="replace").strip()


def send(port: serial.Serial, command: str, wait: float = 0.8) -> None:
    print(f">>> {command}")
    port.write((command + "\n").encode("ascii"))
    port.flush()
    response = read_for(port, wait)
    if response:
        print(response)
    print()


def main() -> None:
    parser = argparse.ArgumentParser(description="wheel_v3 serial console demo")
    parser.add_argument("port", help="Serial port such as COM8")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--drive", action="store_true", help="Run CMD test, lift wheels first")
    args = parser.parse_args()

    with serial.Serial(args.port, args.baud, timeout=0.2) as port:
        time.sleep(0.5)
        port.reset_input_buffer()
        for command in ("PING", "STATUS", "HELP"):
            send(port, command)
        send(port, "SERVO 60")
        send(port, "SERVO 90")
        send(port, "IBUS")
        if args.drive:
            print("WARNING: CMD will drive the motors for about 0.5 seconds.")
            send(port, "CMD 0 0.3 0 0.4", wait=0.3)
            time.sleep(0.4)
            send(port, "STOP")
        else:
            send(port, "STOP")
        send(port, "STATUS")


if __name__ == "__main__":
    main()

