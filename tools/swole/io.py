"""Load recordings written by tools/logger.py."""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np


@dataclass
class Recording:
    t: np.ndarray          # seconds from first sample, shape (N,)
    acc: np.ndarray        # m/s^2, sensor frame, shape (N, 3)
    gyr: np.ndarray        # rad/s, sensor frame, shape (N, 3)
    meta: dict = field(default_factory=dict)
    path: str | None = None

    @property
    def fs(self) -> float:
        return 1.0 / float(np.median(np.diff(self.t)))


def unwrap_micros(t_us: np.ndarray) -> np.ndarray:
    """ESP32 micros() wraps every ~71.6 minutes; undo that."""
    t = t_us.astype(np.int64)
    d = np.diff(t)
    d[d < 0] += 2**32
    return np.concatenate([[0], np.cumsum(d)]).astype(np.float64)


def load_recording(path: str | Path) -> Recording:
    path = Path(path)
    meta: dict[str, str] = {}
    rows: list[list[float]] = []
    with path.open() as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            if line.startswith("#"):
                body = line[1:].strip()
                if "=" in body and " " not in body.split("=", 1)[0]:
                    k, v = body.split("=", 1)
                    meta[k.strip()] = v.strip()
                continue
            if line.startswith("t_us"):
                continue
            if line.startswith("D,"):
                line = line[2:]
            parts = line.split(",")
            if len(parts) != 7:
                continue
            try:
                rows.append([float(p) for p in parts])
            except ValueError:
                continue
    if len(rows) < 10:
        raise ValueError(f"{path}: only {len(rows)} samples found")
    a = np.asarray(rows)
    t = unwrap_micros(a[:, 0]) * 1e-6
    return Recording(t=t, acc=a[:, 1:4], gyr=a[:, 4:7], meta=meta, path=str(path))


def save_recording(rec: Recording, path: str | Path) -> None:
    path = Path(path)
    with path.open("w") as f:
        for k, v in rec.meta.items():
            f.write(f"# {k}={v}\n")
        f.write("t_us,ax,ay,az,gx,gy,gz\n")
        t_us = np.round(rec.t * 1e6).astype(np.int64)
        for i in range(len(t_us)):
            ax, ay, az = rec.acc[i]
            gx, gy, gz = rec.gyr[i]
            f.write(f"{t_us[i]},{ax:.4f},{ay:.4f},{az:.4f},{gx:.5f},{gy:.5f},{gz:.5f}\n")
