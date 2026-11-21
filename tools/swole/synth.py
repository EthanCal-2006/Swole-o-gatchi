"""Synthetic IMU recordings of reps with known ground truth (for tests and demos)."""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .io import Recording

G = 9.80665


@dataclass
class SynthRep:
    con_s: float = 1.0          # concentric (up) time
    top_pause_s: float = 0.6
    neg_s: float = 2.5          # eccentric (down) time
    bottom_pause_s: float = 0.6
    short_top_m: float = 0.0    # how far short of full ROM at the top
    short_bottom_m: float = 0.0 # how far short of full ROM at the bottom (starts next rep higher)


@dataclass
class SynthConfig:
    fs: float = 200.0
    rom_m: float = 0.40
    lead_still_s: float = 3.0
    tail_still_s: float = 2.0
    tilt_deg: tuple = (10.0, -6.0, 30.0)   # fixed mounting rotation (x, y, z)
    swing_deg: float = 25.0                # extra rotation about sensor x across the ROM
    acc_noise: float = 0.025
    gyr_noise: float = 0.002
    gyr_bias: tuple = (0.02, -0.012, 0.015)
    acc_bias: tuple = (0.03, -0.02, 0.04)
    seed: int = 1
    acc_scale: float = 1.0                 # sensor reads this fraction of the true acceleration
    lead_motion_s: float = 0.0             # wave the weight around before the still start
    top_tremor: float = 0.0                # m/s^2 amplitude of ~10 Hz muscle tremor while holding the top
    top_tremor_dps: float = 0.0            # gyro wobble during the top hold
    lead_tremor: float = 0.0               # m/s^2 amplitude of hand tremor during the starting hold
    lead_tremor_dps: float = 0.0           # gyro wobble during the starting hold
    tail_drop_m: float = 0.0               # after the set, lower the weight this far with no final stop
    reps: list = field(default_factory=lambda: [SynthRep() for _ in range(5)])


def _rot(axis: str, ang: float) -> np.ndarray:
    c, s = np.cos(ang), np.sin(ang)
    if axis == "x":
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    if axis == "y":
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def _ease(n: int, a: float, b: float) -> np.ndarray:
    x = np.linspace(0, 1, n, endpoint=False)
    return a + (b - a) * (1 - np.cos(np.pi * x)) / 2


def make_height(cfg: SynthConfig):
    """Return t, h and per-rep ground truth (curl-style: start at the bottom)."""
    fs, rom = cfg.fs, cfg.rom_m
    parts = [np.zeros(int(cfg.lead_still_s * fs))]
    hold = [np.zeros(len(parts[0]), bool)]
    truth = []
    level = 0.0
    for i, r in enumerate(cfg.reps):
        top = rom - r.short_top_m
        bottom = r.short_bottom_m
        parts.append(_ease(int(r.con_s * fs), level, top))
        parts.append(np.full(int(r.top_pause_s * fs), top))
        parts.append(_ease(int(r.neg_s * fs), top, bottom))
        parts.append(np.full(int(r.bottom_pause_s * fs), bottom))
        hold += [np.zeros(int(r.con_s * fs), bool), np.ones(int(r.top_pause_s * fs), bool),
                 np.zeros(int(r.neg_s * fs), bool), np.zeros(int(r.bottom_pause_s * fs), bool)]
        truth.append(dict(top_m=top, bottom_m=bottom, neg_s=r.neg_s, top_pause_s=r.top_pause_s))
        level = bottom
    parts.append(np.full(int(cfg.tail_still_s * fs), level))
    hold.append(np.zeros(int(cfg.tail_still_s * fs), bool))
    if cfg.tail_drop_m:
        parts.append(_ease(int(0.6 * fs), level, level - cfg.tail_drop_m))
        hold.append(np.zeros(int(0.6 * fs), bool))
    h = np.concatenate(parts)
    t = np.arange(len(h)) / fs
    make_height.top_hold = np.concatenate(hold)
    return t, h, truth


def make_recording(cfg: SynthConfig | None = None) -> tuple[Recording, np.ndarray, list[dict]]:
    cfg = cfg or SynthConfig()
    rng = np.random.default_rng(cfg.seed)
    t, h, truth = make_height(cfg)
    fs = cfg.fs
    a_world_z = np.gradient(np.gradient(h, 1 / fs), 1 / fs)

    tx, ty, tz = np.radians(cfg.tilt_deg)
    r0 = _rot("z", tz) @ _rot("y", ty) @ _rot("x", tx)
    theta = np.radians(cfg.swing_deg) * h / cfg.rom_m
    theta_dot = np.gradient(theta, 1 / fs)

    n = len(t)
    acc = np.empty((n, 3))
    gyr = np.zeros((n, 3))
    for i in range(n):
        r = r0 @ _rot("x", theta[i])            # sensor -> world
        f_world = np.array([0.0, 0.0, a_world_z[i] + G])
        acc[i] = r.T @ f_world
        gyr[i, 0] = theta_dot[i]
    hold = make_height.top_hold
    if cfg.top_tremor or cfg.top_tremor_dps:
        # muscle tremor: ~10 Hz shaking (no net movement) plus wobble while squeezing at the top
        ph = 2 * np.pi * 10.0 * t
        acc[hold] += cfg.top_tremor * np.stack([np.sin(ph), np.cos(1.3 * ph), np.sin(0.7 * ph)], 1)[hold]
        gyr[hold] += np.radians(cfg.top_tremor_dps) * np.stack(
            [np.sin(0.9 * ph), np.cos(1.1 * ph), np.sin(1.7 * ph)], 1)[hold]
    if cfg.lead_tremor or cfg.lead_tremor_dps:
        # holding the weight by hand before the first rep: ~8 Hz shaking, no net movement
        lead = t < cfg.lead_still_s
        ph = 2 * np.pi * 8.0 * t
        acc[lead] += cfg.lead_tremor * np.stack([np.sin(ph), np.cos(1.2 * ph), np.sin(0.8 * ph)], 1)[lead]
        gyr[lead] += np.radians(cfg.lead_tremor_dps) * np.stack(
            [np.sin(0.9 * ph), np.cos(1.1 * ph), np.sin(1.3 * ph)], 1)[lead]
    acc += rng.normal(0, cfg.acc_noise, acc.shape) + np.asarray(cfg.acc_bias)
    gyr += rng.normal(0, cfg.gyr_noise, gyr.shape) + np.asarray(cfg.gyr_bias)
    acc *= cfg.acc_scale
    if cfg.lead_motion_s:
        m = int(cfg.lead_motion_s * fs)
        tt = np.arange(m) / fs
        lead_acc = acc[:1].repeat(m, 0) + np.stack([2 * np.sin(9 * tt), 3 * np.sin(7 * tt), 2 * np.cos(5 * tt)], 1)
        lead_gyr = gyr[:1].repeat(m, 0) + np.stack([2 * np.sin(4 * tt), np.cos(3 * tt), np.sin(5 * tt)], 1)
        acc = np.concatenate([lead_acc, acc])
        gyr = np.concatenate([lead_gyr, gyr])
        t = np.arange(len(acc)) / fs
    rec = Recording(t=t, acc=acc, gyr=gyr, meta={"source": "synthetic"})
    return rec, h, truth
