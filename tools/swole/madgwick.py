"""Madgwick IMU orientation filter (gyro + accel, no magnetometer).

Quaternions are [w, x, y, z] and describe the sensor->world rotation, so a
vector measured by the sensor maps to the world frame with
``rotation_matrix(q) @ v``. World z points up.
"""
from __future__ import annotations

import numpy as np


def rotation_matrix(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def quat_from_accel(a: np.ndarray) -> np.ndarray:
    """Initial orientation from a gravity reading (yaw set to 0)."""
    ax, ay, az = a / np.linalg.norm(a)
    roll = np.arctan2(ay, az)
    pitch = np.arctan2(-ax, np.hypot(ay, az))
    cr, sr = np.cos(roll / 2), np.sin(roll / 2)
    cp, sp = np.cos(pitch / 2), np.sin(pitch / 2)
    # yaw = 0
    return np.array([cr * cp, sr * cp, cr * sp, -sr * sp])


def madgwick_step(q: np.ndarray, gyr: np.ndarray, acc: np.ndarray, beta: float, dt: float) -> np.ndarray:
    q1, q2, q3, q4 = q
    gx, gy, gz = gyr
    q_dot = 0.5 * np.array([
        -q2 * gx - q3 * gy - q4 * gz,
        q1 * gx + q3 * gz - q4 * gy,
        q1 * gy - q2 * gz + q4 * gx,
        q1 * gz + q2 * gy - q3 * gx,
    ])
    n = np.linalg.norm(acc)
    if n > 1e-6 and beta > 0:
        ax, ay, az = acc / n
        f = np.array([
            2 * (q2 * q4 - q1 * q3) - ax,
            2 * (q1 * q2 + q3 * q4) - ay,
            2 * (0.5 - q2 * q2 - q3 * q3) - az,
        ])
        j = np.array([
            [-2 * q3, 2 * q4, -2 * q1, 2 * q2],
            [2 * q2, 2 * q1, 2 * q4, 2 * q3],
            [0.0, -4 * q2, -4 * q3, 0.0],
        ])
        step = j.T @ f
        sn = np.linalg.norm(step)
        if sn > 1e-12:
            q_dot = q_dot - beta * step / sn
    q = q + q_dot * dt
    return q / np.linalg.norm(q)
