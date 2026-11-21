from pathlib import Path

import numpy as np
import pytest

from swole.anomaly import AnomalyMonitor
from swole.io import load_recording
from swole.pipeline import process
from swole.reps import segment_reps
from swole.synth import SynthConfig, SynthRep, make_recording

FS = 200.0
DATA = Path(__file__).parent / "data"


def replay(t, acc, gyr, start=0.0):
    mon = AnomalyMonitor()
    for i in np.flatnonzero(t >= start):
        if mon.update(t[i], acc[i], gyr[i]):
            return mon
    return None


def synth_set(swing_deg=110.0, n_reps=8, **kw):
    rec, h, _ = make_recording(SynthConfig(swing_deg=swing_deg,
                                           reps=[SynthRep(**kw) for _ in range(n_reps)]))
    return rec, h


def append(rec, acc, gyr):
    rec.acc = np.concatenate([rec.acc, acc])
    rec.gyr = np.concatenate([rec.gyr, gyr])
    rec.t = np.arange(len(rec.acc)) / FS
    return rec


def rest(seconds, gravity=(0.0, 0.0, 9.81)):
    n = int(seconds * FS)
    rng = np.random.default_rng(3)
    return (np.tile(gravity, (n, 1)) + rng.normal(0, 0.03, (n, 3)),
            rng.normal(0, 0.003, (n, 3)))


@pytest.mark.parametrize("name", sorted(p.name for p in DATA.glob("*.csv")))
def test_real_sets_never_trigger(name):
    # every real set so far: curls with 110+ deg swings, touch-and-go, thigh bumps up to
    # 4 g, brief weightless turnarounds
    r = load_recording(DATA / name)
    go = float(r.meta.get("tare_start_s", 0.0)) + 3.0
    mon = replay(r.t, r.acc, r.gyr, start=go)
    assert mon is None, mon.reason


@pytest.mark.parametrize("kw", [dict(), dict(top_pause_s=0, bottom_pause_s=0, neg_s=1.0),
                                dict(con_s=0.5, neg_s=0.8)])
def test_synthetic_curl_sets_never_trigger(kw):
    rec, _ = synth_set(**kw)
    assert replay(rec.t, rec.acc, rec.gyr, start=3.0) is None


def test_dropped_weight_stops_at_the_drop():
    rec, _ = synth_set(n_reps=5)
    t_drop = rec.t[-1]
    n = int(0.3 * FS)                                     # ~0.45 m free fall
    fall = (np.random.default_rng(1).normal(0, 0.2, (n, 3)), np.tile([0.5, 0.2, 0.1], (n, 1)))
    hit = (np.tile([25.0, 12.0, 30.0], (4, 1)), np.tile([3.0, 1.0, 0.5], (4, 1)))
    rec = append(rec, *fall)
    rec = append(rec, *hit)
    rec = append(rec, *rest(3.0, gravity=(9.81, 0.0, 0.0)))  # lands on its side
    mon = replay(rec.t, rec.acc, rec.gyr, start=3.0)
    assert mon is not None and "free fall" in mon.reason
    assert abs(mon.onset_t - t_drop) < 0.05


def test_tumbling_weight_stops():
    rec, _ = synth_set(n_reps=5)
    n = int(0.2 * FS)
    rec = append(rec, np.tile([0.0, 0.0, 9.81], (n, 1)), np.tile([9.0, 3.0, 1.0], (n, 1)))
    mon = replay(rec.t, rec.acc, rec.gyr, start=3.0)
    assert mon is not None and "rotating" in mon.reason


def test_press_that_rolls_onto_its_side_stops():
    # a press barely tilts (here: 10 deg swing); then the dumbbell is rolled 90 deg onto
    # its side - slowly enough that neither free fall nor tumbling fires
    rec, _ = synth_set(swing_deg=10, n_reps=6)
    n = int(1.0 * FS)
    ang = np.linspace(0, np.pi / 2, n)
    roll_acc = np.stack([9.81 * np.sin(ang), np.zeros(n), 9.81 * np.cos(ang)], 1)
    roll_gyr = np.tile([0.0, np.pi / 2, 0.0], (n, 1))     # 90 deg/s, far below tumbling
    t_roll = rec.t[-1]
    rec = append(rec, roll_acc, roll_gyr)
    rec = append(rec, *rest(3.0, gravity=(9.81, 0.0, 0.0)))
    mon = replay(rec.t, rec.acc, rec.gyr, start=3.0)
    assert mon is not None and "tilted" in mon.reason
    assert t_roll < mon.onset_t < t_roll + 1.5


def test_curl_swing_is_not_mistaken_for_rolling_over():
    rec, _ = synth_set(swing_deg=130, n_reps=8)
    assert replay(rec.t, rec.acc, rec.gyr, start=3.0) is None


def test_analyzer_ignores_everything_after_an_auto_stop():
    rec, h = synth_set(swing_deg=25, n_reps=5)
    t_stop = rec.t[-1]
    n = int(0.3 * FS)
    rec = append(rec, np.random.default_rng(2).normal(0, 0.2, (n, 3)), np.tile([0.5, 0.2, 0.1], (n, 1)))
    rec = append(rec, *rest(2.0, gravity=(9.81, 0.0, 0.0)))
    rec.meta["auto_stop_s"] = f"{t_stop:.3f}"
    rec.meta["auto_stop_reason"] = "free fall for 0.21 s (weight dropped?)"
    tr = process(rec)
    assert tr.t[-1] <= t_stop + 0.01
    assert any("auto-stopped" in w for w in tr.info["warnings"])
    assert len(segment_reps(tr)) == 5
    assert np.abs(tr.height - h[:len(tr.height)]).max() < 1.0 * 0.0254
