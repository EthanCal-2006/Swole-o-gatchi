#!/usr/bin/env python3
"""Calibrate the accelerometer (per-axis offset and scale). Takes about 2 minutes.

    python tools/calibrate_imu.py                 # guided, talks to the ESP32
    python tools/calibrate_imu.py --port COM5

Put the GY-521 (on its breadboard is fine) flat on a table and follow the prompts:
it asks you to rest it on each of its 6 faces. Keep it completely still while it
measures. The result is saved to tools/imu_cal.json and used automatically by
tools/analyze.py from then on.

Why: at rest a perfect sensor reads 9.81 m/s^2 in every orientation. Yours reads
about 8.0 face-up. That's either a scale error on every axis or an offset on one -
only measuring several orientations can tell which, and they need different fixes.
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from swole.calib import DEFAULT_PATH, G, fit_accel_cal   # noqa: E402

POSES = [
    "chip side UP, flat on the table",
    "chip side DOWN (flip it over)",
    "standing on its LONG edge (pins side down)",
    "standing on the OPPOSITE long edge",
    "standing on a SHORT edge",
    "standing on the OPPOSITE short edge",
]


def open_port(port: str | None):
    import serial
    from logger import BAUD, find_port
    port = port or find_port()
    ser = serial.Serial(port, BAUD, timeout=0.2)
    time.sleep(1.5)
    ser.reset_input_buffer()
    return ser


def measure(ser, seconds: float = 2.5) -> np.ndarray:
    ser.reset_input_buffer()
    ser.write(b"r")
    rows, end = [], time.time() + seconds
    while time.time() < end:
        line = ser.readline().decode(errors="replace").strip()
        if line.startswith("D,"):
            try:
                rows.append([float(x) for x in line[2:].split(",")])
            except ValueError:
                pass
    ser.write(b"s")
    time.sleep(0.2)
    return np.asarray(rows)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port")
    ap.add_argument("--out", default=str(DEFAULT_PATH))
    args = ap.parse_args(argv)

    ser = open_port(args.port)
    means = []
    try:
        for i, pose in enumerate(POSES, 1):
            while True:
                input(f"\n[{i}/{len(POSES)}] Rest the sensor {pose}, let go, then press Enter...")
                time.sleep(0.5)
                d = measure(ser)
                if len(d) < 100:
                    print("  not enough data - is the firmware running? trying again")
                    continue
                acc, gyr = d[:, 1:4], d[:, 4:7]
                acc_std = np.linalg.norm(acc, axis=1).std()
                gyr_mean = np.degrees(np.linalg.norm(gyr - gyr.mean(0), axis=1).mean())
                if acc_std > 0.08 or gyr_mean > 1.5:
                    print(f"  it moved (accel std {acc_std:.3f}) - hold it still and try again")
                    continue
                m = acc.mean(axis=0)
                print(f"  reading [{m[0]:+.2f} {m[1]:+.2f} {m[2]:+.2f}]  |a| = {np.linalg.norm(m):.2f} m/s^2")
                means.append(m)
                break
    finally:
        ser.close()

    cal = fit_accel_cal(np.asarray(means))
    print("\nResult")
    print(f"  offset (m/s^2): [{cal.offset[0]:+.3f} {cal.offset[1]:+.3f} {cal.offset[2]:+.3f}]")
    print(f"  scale         : [{cal.scale[0]:.4f} {cal.scale[1]:.4f} {cal.scale[2]:.4f}]")
    print(f"  fit error     : {cal.rms_error:.3f} m/s^2 (good: < 0.05)")
    raw = np.linalg.norm(np.asarray(means), axis=1)
    print(f"  |a| before: {raw.min():.2f}..{raw.max():.2f}   after: all ~{G:.2f}")
    if max(abs(s - 1) for s in cal.scale) > 0.1:
        print("  -> mostly a SCALE error: this chip reads low on every axis.")
    if max(abs(o) for o in cal.offset) > 0.5:
        print("  -> large OFFSET on at least one axis.")
    cal.save(args.out)
    print(f"\nSaved to {args.out} - analyze.py will use it automatically.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
