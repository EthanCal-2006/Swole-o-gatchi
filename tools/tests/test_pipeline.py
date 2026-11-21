import numpy as np
import pytest

from swole.io import load_recording, save_recording
from swole.pipeline import process
from swole.reps import grade_reps, segment_reps
from swole.synth import SynthConfig, SynthRep, make_recording

IN = 0.0254


def run(cfg):
    rec, h, truth = make_recording(cfg)
    track = process(rec)
    reps = segment_reps(track)
    cal, reps = grade_reps(reps)
    return track, h, truth, reps


def test_height_tracks_ground_truth_within_an_inch():
    track, h, _, _ = run(SynthConfig(reps=[SynthRep() for _ in range(8)]))
    assert np.abs(track.height - h).max() < 1.0 * IN


def test_slow_negative_is_not_mistaken_for_a_stop():
    # 2.5 s negative over 40 cm: acceleration stays tiny for most of the way down
    track, h, _, _ = run(SynthConfig(reps=[SynthRep(neg_s=2.5) for _ in range(6)]))
    assert np.abs(track.height - h).max() < 1.0 * IN


@pytest.mark.xfail(reason="KNOWN LIMIT: very slow negatives (>=4 s over 40 cm) drift with IMU-only "
                          "tracking; a ToF distance sensor fixes this", strict=False)
def test_very_slow_negative_known_limit():
    track, h, _, _ = run(SynthConfig(reps=[SynthRep(neg_s=4.0) for _ in range(6)]))
    assert np.abs(track.height - h).max() < 1.0 * IN


def test_large_accel_bias_is_compensated():
    # ~0.01 g bias on every axis - worse than a typical MPU-6050
    cfg = SynthConfig(acc_bias=(0.08, -0.06, 0.10), reps=[SynthRep() for _ in range(6)])
    track, h, _, _ = run(cfg)
    assert np.abs(track.height - h).max() < 1.25 * IN


def test_rep_metrics_and_grades():
    cfg = SynthConfig(reps=[SynthRep() for _ in range(5)] + [   # 5 reference reps
        SynthRep(),                               # good
        SynthRep(short_top_m=2.4 * IN),           # decent (top)
        SynthRep(neg_s=2.0),                      # decent (negative ~83% of reference)
        SynthRep(top_pause_s=0.1, neg_s=0.8),     # bad (fast negative; no pause is fine)
        SynthRep(short_bottom_m=2.6 * IN),        # decent (bottom)
        SynthRep(short_top_m=5.0 * IN),           # bad (covers < 75% of the reference range)
    ])
    _, _, truth, reps = run(cfg)
    assert len(reps) == len(truth)
    for r, tt in zip(reps, truth):
        assert abs(r.metrics.top_m - tt["top_m"]) < 0.75 * IN
        assert abs(r.metrics.bottom_m - tt["bottom_m"]) < 0.75 * IN
        assert abs(r.metrics.neg_s - tt["neg_s"]) < 0.15
    grades = [r.score.grade if r.score else "REF" for r in reps]
    assert grades == ["REF"] * 5 + ["GOOD", "DECENT", "DECENT", "BAD", "DECENT", "BAD"]


def test_csv_roundtrip(tmp_path):
    rec, _, _ = make_recording(SynthConfig(reps=[SynthRep()]))
    p = tmp_path / "x.csv"
    save_recording(rec, p)
    back = load_recording(p)
    assert back.acc.shape == rec.acc.shape
    assert abs(back.fs - 200.0) < 0.5
    assert back.meta["source"] == "synthetic"


def test_loader_accepts_raw_serial_lines(tmp_path):
    p = tmp_path / "raw.csv"
    lines = ["# Swole-o-gatchi rep logger", "# REC START"]
    lines += [f"D,{1000 + 5000 * i},0.0,0.0,9.81,0.0,0.0,0.0" for i in range(50)]
    lines += ["garbage line", "# REC STOP samples=50"]
    p.write_text("\n".join(lines))
    rec = load_recording(p)
    assert len(rec.t) == 50 and abs(rec.fs - 200) < 1
