"""Per-axis accelerometer calibration (offset + scale) from still poses.

A perfect accelerometer reads exactly 1 g (9.80665 m/s^2) at rest in every
orientation. Holding the sensor still in ~6 different orientations (each face up)
lets us solve for each axis's offset and scale:

    a_true = (a_raw - offset) * scale
"""
from __future__ import annotations

import json
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

G = 9.80665
DEFAULT_PATH = Path(__file__).resolve().parents[1] / "imu_cal.json"


@dataclass
class AccelCal:
    offset: list           # m/s^2, per axis
    scale: list            # per axis
    rms_error: float       # m/s^2, how far poses are from exactly 1 g after calibration
    n_poses: int

    def apply(self, acc: np.ndarray) -> np.ndarray:
        return (acc - np.asarray(self.offset)) * np.asarray(self.scale)

    def save(self, path: str | Path = DEFAULT_PATH) -> None:
        Path(path).write_text(json.dumps(asdict(self), indent=2))

    @classmethod
    def load(cls, path: str | Path = DEFAULT_PATH) -> "AccelCal | None":
        path = Path(path)
        if not path.exists():
            return None
        return cls(**json.loads(path.read_text()))


def fit_accel_cal(pose_means: np.ndarray) -> AccelCal:
    """Fit offset/scale from the mean raw reading of each still pose (N x 3, N >= 6)."""
    from scipy.optimize import least_squares

    a = np.asarray(pose_means, dtype=float)
    if len(a) < 6:
        raise ValueError("need at least 6 still poses (one per face)")

    def resid(x):
        o, s = x[:3], x[3:]
        return np.linalg.norm((a - o) * s, axis=1) - G

    x0 = np.concatenate([np.zeros(3), np.full(3, G / np.linalg.norm(a, axis=1).mean())])
    sol = least_squares(resid, x0)
    o, s = sol.x[:3], sol.x[3:]
    rms = float(np.sqrt(np.mean(resid(sol.x) ** 2)))
    return AccelCal(offset=o.tolist(), scale=s.tolist(), rms_error=rms, n_poses=len(a))
