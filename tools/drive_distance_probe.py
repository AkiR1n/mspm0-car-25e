#!/usr/bin/env python3
"""Drive a bounded straight-line distance while logging wheel and yaw response."""

from __future__ import annotations

import argparse
import csv
import math
import re
import time
from pathlib import Path

import serial


ENCODER_PATTERN = re.compile(
    r"^encoder count=(?P<left>-?\d+),(?P<right>-?\d+) "
    r"speed=(?P<left_speed>[-+0-9.]+),(?P<right_speed>[-+0-9.]+) mps$"
)
IMU_PATTERN = re.compile(r"^imu .*?yaw=(?P<yaw>[-+0-9.]+) .*?fault=(?P<fault>0x[0-9A-Fa-f]+)$")


def send(port: serial.Serial, command: str) -> None:
    port.write(f"{command}\r".encode("ascii"))
    port.flush()


def read_initial_state(port: serial.Serial) -> tuple[int, int, float]:
    left = right = None
    yaw = None
    deadline = time.monotonic() + 2.0
    next_request = 0.0

    while time.monotonic() < deadline:
        now = time.monotonic()
        if now >= next_request:
            send(port, "encoder")
            send(port, "imu")
            next_request = now + 0.1

        line = port.readline().decode("ascii", errors="replace").strip()
        encoder = ENCODER_PATTERN.match(line)
        imu = IMU_PATTERN.match(line)
        if encoder is not None:
            left = int(encoder.group("left"))
            right = int(encoder.group("right"))
        elif imu is not None and int(imu.group("fault"), 16) == 0:
            yaw = float(imu.group("yaw"))
        if left is not None and right is not None and yaw is not None:
            return left, right, yaw

    raise RuntimeError("failed to read encoder and fault-free IMU baseline")


def make_row(
    *,
    phase: str,
    elapsed: float,
    left: int,
    right: int,
    left0: int,
    right0: int,
    circumference: float,
    pulses_per_revolution: int,
    yaw: float,
    yaw0: float,
    left_speed: float,
    right_speed: float,
) -> dict[str, str | float | int]:
    left_distance = (left - left0) * circumference / pulses_per_revolution
    right_distance = (right - right0) * circumference / pulses_per_revolution
    return {
        "phase": phase,
        "time_s": elapsed,
        "left_count": left,
        "right_count": right,
        "left_distance_m": left_distance,
        "right_distance_m": right_distance,
        "average_distance_m": 0.5 * (left_distance + right_distance),
        "yaw_deg": yaw,
        "yaw_change_deg": yaw - yaw0,
        "left_speed_mps": left_speed,
        "right_speed_mps": right_speed,
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="/dev/ttyCMSIS-DAP")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--speed", type=float, default=0.25)
    parser.add_argument("--distance", type=float, default=0.70)
    parser.add_argument("--ramp-time", type=float, default=0.0)
    parser.add_argument("--timeout", type=float, default=5.0)
    parser.add_argument("--max-yaw-change", type=float, default=8.0)
    parser.add_argument("--max-wheel-delta", type=float, default=0.12)
    parser.add_argument("--settle-time", type=float, default=2.0)
    parser.add_argument("--settle-speed", type=float, default=0.01)
    parser.add_argument("--settle-samples", type=int, default=3)
    parser.add_argument("--pulses-per-revolution", type=int, default=13 * 28 * 4)
    parser.add_argument("--wheel-radius", type=float, default=0.0325)
    parser.add_argument("--output", type=Path, default=Path("logs/drive-distance.csv"))
    args = parser.parse_args()

    if args.speed <= 0.0 or args.distance <= 0.0:
        parser.error("speed and distance must be positive")

    circumference = 2.0 * math.pi * args.wheel_radius
    rows: list[dict[str, str | float | int]] = []
    result = 2
    stop_row: dict[str, str | float | int] | None = None
    final_row: dict[str, str | float | int] | None = None

    with serial.Serial(args.port, args.baud, timeout=0.01) as port:
        port.reset_input_buffer()
        send(port, "stop")
        time.sleep(0.1)
        port.reset_input_buffer()
        left0, right0, yaw0 = read_initial_state(port)
        start = time.monotonic()
        next_command = start
        next_sample = start
        latest_yaw = yaw0

        print(f"baseline left={left0} right={right0} yaw={yaw0:+.3f}")
        try:
            while True:
                now = time.monotonic()
                elapsed = now - start
                if elapsed > args.timeout:
                    print("safety stop: timeout")
                    result = 2
                    break

                if now >= next_command:
                    ramp = 1.0
                    if args.ramp_time > 0.0:
                        ramp = min(1.0, elapsed / args.ramp_time)
                    send(port, f"twist,{args.speed * ramp:.3f},0")
                    next_command += 0.1
                if now >= next_sample:
                    send(port, "encoder")
                    send(port, "imu")
                    next_sample += 0.1

                line = port.readline().decode("ascii", errors="replace").strip()
                imu = IMU_PATTERN.match(line)
                if imu is not None:
                    if int(imu.group("fault"), 16) != 0:
                        print(f"safety stop: IMU fault {imu.group('fault')}")
                        result = 3
                        break
                    latest_yaw = float(imu.group("yaw"))
                    continue

                encoder = ENCODER_PATTERN.match(line)
                if encoder is None:
                    continue

                left = int(encoder.group("left"))
                right = int(encoder.group("right"))
                row = make_row(
                    phase="drive",
                    elapsed=elapsed,
                    left=left,
                    right=right,
                    left0=left0,
                    right0=right0,
                    circumference=circumference,
                    pulses_per_revolution=args.pulses_per_revolution,
                    yaw=latest_yaw,
                    yaw0=yaw0,
                    left_speed=float(encoder.group("left_speed")),
                    right_speed=float(encoder.group("right_speed")),
                )
                rows.append(row)
                left_distance = float(row["left_distance_m"])
                right_distance = float(row["right_distance_m"])
                average_distance = float(row["average_distance_m"])
                yaw_change = float(row["yaw_change_deg"])
                print(
                    f"t={elapsed:4.2f}s d={average_distance:5.3f}m "
                    f"wheel={left_distance:5.3f}/{right_distance:5.3f}m "
                    f"yaw={yaw_change:+5.2f}deg"
                )

                if left_distance < -0.01 or right_distance < -0.01:
                    print("safety stop: a wheel moved backward")
                    result = 3
                    break
                if abs(left_distance - right_distance) > args.max_wheel_delta:
                    print("safety stop: wheel distance mismatch")
                    result = 3
                    break
                if abs(yaw_change) > args.max_yaw_change:
                    print("safety stop: yaw limit")
                    result = 3
                    break
                if average_distance >= args.distance:
                    print("target distance reached")
                    result = 0
                    break
        finally:
            send(port, "stop")
            time.sleep(0.1)
            send(port, "stop")

        if rows:
            stop_row = rows[-1]
        settle_deadline = time.monotonic() + max(0.0, args.settle_time)
        next_sample = 0.0
        stationary_samples = 0
        while time.monotonic() < settle_deadline:
            now = time.monotonic()
            if now >= next_sample:
                send(port, "encoder")
                send(port, "imu")
                next_sample = now + 0.1

            line = port.readline().decode("ascii", errors="replace").strip()
            imu = IMU_PATTERN.match(line)
            if imu is not None:
                if int(imu.group("fault"), 16) == 0:
                    latest_yaw = float(imu.group("yaw"))
                continue

            encoder = ENCODER_PATTERN.match(line)
            if encoder is None:
                continue

            elapsed = now - start
            final_row = make_row(
                phase="coast",
                elapsed=elapsed,
                left=int(encoder.group("left")),
                right=int(encoder.group("right")),
                left0=left0,
                right0=right0,
                circumference=circumference,
                pulses_per_revolution=args.pulses_per_revolution,
                yaw=latest_yaw,
                yaw0=yaw0,
                left_speed=float(encoder.group("left_speed")),
                right_speed=float(encoder.group("right_speed")),
            )
            rows.append(final_row)
            if (
                abs(float(final_row["left_speed_mps"])) <= args.settle_speed
                and abs(float(final_row["right_speed_mps"])) <= args.settle_speed
            ):
                stationary_samples += 1
            else:
                stationary_samples = 0
            if stationary_samples >= max(1, args.settle_samples):
                break

        send(port, "stop")

    if rows:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("w", newline="", encoding="utf-8") as file:
            writer = csv.DictWriter(file, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
        print(f"log: {args.output}")
    if stop_row is not None and final_row is not None:
        stop_distance = float(stop_row["average_distance_m"])
        final_distance = float(final_row["average_distance_m"])
        print(
            f"stop distance={stop_distance:.3f}m "
            f"final distance={final_distance:.3f}m "
            f"coast={final_distance - stop_distance:.3f}m"
        )
    return result


if __name__ == "__main__":
    raise SystemExit(main())
