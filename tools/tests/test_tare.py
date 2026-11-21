import numpy as np

from swole.pipeline import process
from swole.reps import segment_reps
from swole.synth import SynthConfig, SynthRep, make_recording
from swole.tare import TareMonitor

FS = 200.0


def feed(mon, acc, gyr, t0=0.0):
    """Feed samples; return (time of DONE or None, number of MOVED events)."""
    moved = 0
    for i in range(len(acc)):
        t = t0 + i / FS
        state = mon.update(t, acc[i], gyr[i])
        if state == TareMonitor.MOVED:
            moved += 1
        if state == TareMonitor.DONE:
            return t, moved
    return None, moved


def still(seconds, tremor=0.0, tremor_dps=0.0, seed=0):
    rng = np.random.default_rng(seed)
    n = int(seconds * FS)
    t = np.arange(n) / FS
    ph = 2 * np.pi * 8.0 * t
    acc = np.tile([0.5, -0.3, 9.79], (n, 1)) + rng.normal(0, 0.025, (n, 3))
    acc += tremor * np.stack([np.sin(ph), np.cos(1.2 * ph), np.sin(0.8 * ph)], 1)
    gyr = np.tile([0.02, -0.01, 0.015], (n, 1)) + rng.normal(0, 0.002, (n, 3))
    gyr += np.radians(tremor_dps) * np.stack([np.sin(0.9 * ph), np.cos(1.1 * ph), np.sin(1.3 * ph)], 1)
    return acc, gyr


def movement(seconds):
    n = int(seconds * FS)
    t = np.arange(n) / FS
    acc = np.tile([0.5, -0.3, 9.79], (n, 1)) + np.stack(
        [2 * np.sin(9 * t), 3 * np.sin(7 * t), 2 * np.cos(5 * t)], 1)
    gyr = np.stack([1.5 * np.sin(4 * t), np.cos(3 * t), np.sin(5 * t)], 1)
    return acc, gyr


def test_still_hold_finishes_after_three_seconds():
    acc, gyr = still(5)
    t, moved = feed(TareMonitor(), acc, gyr)
    assert t is not None and 2.95 < t < 3.05 and moved == 0


def test_shaking_in_place_is_allowed():
    acc, gyr = still(5, tremor=0.3, tremor_dps=2.0)
    t, moved = feed(TareMonitor(), acc, gyr)
    assert t is not None and t < 3.05 and moved == 0


def test_movement_restarts_the_countdown():
    a1, g1 = still(2.0)          # 2 s held, then the lifter moves for 1 s
    a2, g2 = movement(1.0)
    a3, g3 = still(5.0, seed=1)
    acc, gyr = np.concatenate([a1, a2, a3]), np.concatenate([g1, g2, g3])
    mon = TareMonitor()
    t, moved = feed(mon, acc, gyr)
    assert moved >= 1                          # the lifter is told the count restarted
    assert t is not None and t > 3.0 + 3.0 - 0.1   # a full 3 s after the movement ended
    assert 2.9 < mon.start_t < 3.3


def test_rotating_the_weight_slowly_restarts():
    acc, gyr = still(5)
    gyr[300:400, 0] += 0.6                     # turning it over at ~34 deg/s
    t, moved = feed(TareMonitor(), acc, gyr)
    assert moved == 1 and t > 4.9


def test_analyzer_starts_at_the_confirmed_hold():
    # 12 s of fidgeting before the good hold: further than the analyzer's own 8 s search
    rec, h, _ = make_recording(SynthConfig(reps=[SynthRep() for _ in range(5)]))
    a, g = movement(12.0)
    rec.acc = np.concatenate([a, rec.acc])
    rec.gyr = np.concatenate([g, rec.gyr])
    rec.t = np.arange(len(rec.acc)) / FS
    rec.meta["tare_start_s"] = "12.0"
    tr = process(rec)
    assert abs(tr.info["crop_start_s"] - 12.0) < 0.1
    assert len(segment_reps(tr)) == 5
    assert np.abs(tr.height - h).max() < 1.0 * 0.0254


def test_slow_tilt_restarts_even_with_quiet_gyro():
    # tipping the weight 20 deg over 2 s: the magnitude of gravity stays 9.8 m/s^2 but its
    # direction moves across the axes
    acc, gyr = still(6)
    n = len(acc)
    ang = np.radians(np.clip((np.arange(n) / FS - 1.0) / 2.0, 0, 1) * 20.0)
    acc[:, 1] = -0.3 * np.cos(ang) + 9.79 * np.sin(ang)
    acc[:, 2] = 9.79 * np.cos(ang) + 0.3 * np.sin(ang)
    t, moved = feed(TareMonitor(), acc, gyr)
    assert moved >= 1 and t > 3.5
