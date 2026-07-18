#!/usr/bin/env python3
"""Collect periodic BMI088 status frames and summarize static yaw drift."""

from __future__ import annotations

import argparse
import csv
import re
import statistics
import time
from pathlib import Path

import serial


IMU_PATTERN = re.compile(
    r"^imu ready=(?P<ready>\d+) .*?drdy=(?P<drdy>\d+) .*?"
    r"yaw=(?P<yaw>[-+0-9.]+) .*?"
    r"gz=(?P<gyro_z>[-+0-9.]+).*?"
    r"lost=(?P<lost>\d+) timeout=(?P<timeout>\d+) "
    r"read=(?P<read>\d+) overrun=(?P<overrun>\d+) "
    r"fault=(?P<fault>0x[0-9A-Fa-f]+)"
)


def send_command(port: serial.Serial, command: str) -> None:
    for byte in f"{command}\r".encode("ascii"):
        port.write(bytes((byte,)))
        port.flush()
        time.sleep(0.005)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--duration", type=float, default=60.0)
    parser.add_argument("--period", type=float, default=0.1)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()

    samples: list[dict[str, float | int]] = []
    start = time.monotonic()
    next_request = start

    with serial.Serial(args.port, args.baud, timeout=0.05) as port:
        port.reset_input_buffer()
        while time.monotonic() - start < args.duration:
            now = time.monotonic()
            if now >= next_request:
                send_command(port, "imu")
                next_request = now + args.period

            line = port.readline().decode("ascii", errors="replace").strip()
            match = IMU_PATTERN.match(line)
            if match is None:
                continue
            sample = {
                "time_s": time.monotonic() - start,
                "ready": int(match.group("ready")),
                "drdy": int(match.group("drdy")),
                "yaw_deg": float(match.group("yaw")),
                "gyro_z_dps": float(match.group("gyro_z")),
                "lost": int(match.group("lost")),
                "timeout": int(match.group("timeout")),
                "read_error": int(match.group("read")),
                "overrun": int(match.group("overrun")),
                "fault": int(match.group("fault"), 16),
            }
            samples.append(sample)
            print(
                f"t={sample['time_s']:7.2f}s ready={sample['ready']} "
                f"drdy={sample['drdy']:8d} "
                f"yaw={sample['yaw_deg']:+9.4f} "
                f"gz={sample['gyro_z_dps']:+8.4f} "
                f"cnt={sample['lost']}/{sample['timeout']}/"
                f"{sample['read_error']}/{sample['overrun']} "
                f"fault=0x{sample['fault']:08X}"
            )

    ready = [sample for sample in samples if sample["ready"] == 1]
    if len(ready) < 2:
        print("insufficient ready samples")
        return 2

    yaw = [float(sample["yaw_deg"]) for sample in ready]
    gyro_z = [float(sample["gyro_z_dps"]) for sample in ready]
    duration = float(ready[-1]["time_s"]) - float(ready[0]["time_s"])
    drift = yaw[-1] - yaw[0]
    drdy_rate = (int(ready[-1]["drdy"]) - int(ready[0]["drdy"])) / duration
    counter_names = ("lost", "timeout", "read_error", "overrun")
    counter_deltas = {
        name: int(ready[-1][name]) - int(ready[0][name])
        for name in counter_names
    }
    fault_samples = sum(int(sample["fault"]) != 0 for sample in ready)
    print(
        f"summary samples={len(ready)} duration={duration:.2f}s "
        f"drdy_rate={drdy_rate:.3f}Hz "
        f"drift={drift:+.5f}deg rate={drift / duration:+.7f}deg/s "
        f"gyro_z_mean={statistics.fmean(gyro_z):+.6f}dps "
        f"counter_delta={counter_deltas['lost']}/{counter_deltas['timeout']}/"
        f"{counter_deltas['read_error']}/{counter_deltas['overrun']} "
        f"fault_samples={fault_samples}"
    )

    if args.output is not None:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("w", newline="", encoding="utf-8") as file:
            writer = csv.DictWriter(file, fieldnames=samples[0].keys())
            writer.writeheader()
            writer.writerows(samples)
    if fault_samples != 0 or any(delta != 0 for delta in counter_deltas.values()):
        return 3
    if not 380.0 <= drdy_rate <= 420.0:
        return 4
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
