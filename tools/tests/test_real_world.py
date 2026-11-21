"""Regression tests for problems found in real recordings (Nov 2026 debugging session).

Symptom: height drifted far below 0 during a set.
Causes found and fixed:
  1. GY-521 read 8.0 m/s^2 at rest (not 9.81)            -> rescale / per-axis calibration
  2. recording started while moving                      -> crop to first still window
  3. muscle tremor at the top hid real stops             -> judge stops on smoothed velocity
  4. bottom pauses only ~0.1 s long                      -> shorter minimum stop
  5. stop rejected because a whole rep nets ~0 movement  -> direction check uses only the
                                                            last second before the stop
  6. weight set down with no final stop -> runaway tail  -> ignore everything after last stop
"""
from pathlib import Path

import numpy as np
import pytest

from swole.calib import fit_accel_cal
from swole.io import load_recording
from swole.pipeline import process
from swole.reps import grade_reps, segment_reps
from swole.synth import SynthConfig, SynthRep, make_recording

IN = 0.0254
REAL = Path(__file__).parent / "data" / "real_curl_25lb.csv"


def realistic_reps(n=6, **kw):
    # short (0.12 s) bottom pauses like real curls
    return [SynthRep(bottom_pause_s=0.12, **kw) for _ in range(n)]


def test_sensor_reading_low_is_rescaled():
    rec, h, _ = make_recording(SynthConfig(acc_scale=0.816, reps=[SynthRep() for _ in range(5)]))
    tr = process(rec)
    assert abs(tr.info["accel_scale"] - 1 / 0.816) < 0.02
    assert np.abs(tr.height - h).max() < 1.0 * IN


def test_recording_that_starts_moving_is_cropped():
    rec, h, _ = make_recording(SynthConfig(lead_motion_s=2.0, reps=[SynthRep() for _ in range(4)]))
    tr = process(rec)
    assert 1.9 < tr.info["crop_start_s"] < 2.3
    extra = len(tr.height) - len(h)        # crop may keep a few samples of the lead-in
    ours = tr.height[extra:] if extra > 0 else tr.height
    truth = h if extra > 0 else h[-len(tr.height):]
    assert np.abs(ours - (truth - truth[0] + ours[0])).max() < 1.0 * IN


def test_top_tremor_and_short_bottom_pauses_never_go_negative():
    cfg = SynthConfig(top_tremor=0.8, top_tremor_dps=10, reps=realistic_reps(neg_s=1.5))
    rec, h, _ = make_recording(cfg)
    tr = process(rec)
    assert tr.height.min() > -0.5 * IN
    assert np.abs(tr.height - h).max() < 1.0 * IN


def test_top_stop_detected_despite_tremor():
    cfg = SynthConfig(top_tremor=0.8, top_tremor_dps=10, reps=realistic_reps(neg_s=2.5))
    rec, _, _ = make_recording(cfg)
    reps = segment_reps(process(rec))
    _, reps = grade_reps(reps)
    assert all(r.metrics.top_stop_s >= 0.4 for r in reps)       # truth: 0.6 s holds
    assert all(r.score.grade == "GOOD" for r in reps if r.score)


def test_setting_weight_down_does_not_drag_height():
    cfg = SynthConfig(tail_still_s=0.0, tail_drop_m=0.5, reps=[SynthRep() for _ in range(4)])
    rec, h, _ = make_recording(cfg)
    tr = process(rec)
    reps = segment_reps(tr)
    assert len(reps) == 4
    ve = tr.info["valid_end"]
    assert np.abs(tr.height[:ve] - h[:ve]).max() < 1.0 * IN


def test_accel_calibration_distinguishes_scale_from_offset():
    g = 9.80665
    faces = np.array([[0, 0, 1], [0, 0, -1], [1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0]]) * g
    c = fit_accel_cal(faces * 0.816)
    assert np.allclose(c.scale, 1 / 0.816, atol=0.01) and np.allclose(c.offset, 0, atol=0.01)
    c = fit_accel_cal(faces + [0, 0, -1.85])
    assert np.allclose(c.scale, 1, atol=0.01) and np.allclose(c.offset, [0, 0, -1.85], atol=0.01)


@pytest.mark.skipif(not REAL.exists(), reason="real recording not present")
def test_real_curl_set_stays_above_zero():
    rec = load_recording(REAL)
    tr = process(rec)
    h = tr.height / IN
    assert h.min() > -1.0                                  # was -141 in before the fixes
    # the arm hangs at the same height at every bottom pause
    for a, b in [(9.2, 9.9), (14.42, 14.58), (17.32, 17.42), (19.92, 20.02)]:
        seg = h[(tr.t >= a) & (tr.t <= b)]
        assert abs(seg.mean()) < 2.0
    reps = segment_reps(tr)
    assert len(reps) == 6                                  # calibration + 5 working reps
    assert 18 < h.max() < 30                               # dumbbell curl travel


def test_three_second_negatives_stay_within_an_inch():
    # one missed stop used to cascade into feet of drift on slow negatives
    for kw in ({}, dict(swing_deg=0), dict(acc_scale=0.816)):
        rec, h, _ = make_recording(SynthConfig(reps=[SynthRep(neg_s=3.0) for _ in range(6)], **kw))
        assert np.abs(process(rec).height - h).max() < 1.0 * IN, kw


def test_four_second_dumbbell_negatives_stay_close():
    # dumbbells rotate a little during the rep, which separates slow movement from a stop
    rec, h, _ = make_recording(SynthConfig(reps=[SynthRep(neg_s=4.0) for _ in range(6)]))
    assert np.abs(process(rec).height - h).max() < 3.0 * IN


REST = Path(__file__).parent / "data" / "real_curl_long_rest.csv"


@pytest.mark.skipif(not REST.exists(), reason="real recording not present")
def test_long_rest_after_missed_stop_is_still_a_stop():
    # A missed stop at the top of rep 5 let velocity drift to ~0.14 m/s, past the
    # zero-velocity gate, so the 3-5 s rest before the working set was rejected as
    # "moving" and height fell ~25 in during it. A flat velocity that long is a stop.
    tr = process(load_recording(REST))
    rest = tr.still[(tr.t >= 21.5) & (tr.t <= 23.5)]
    assert rest.mean() > 0.9
    h = tr.height[tr.t <= 24.0] / IN
    assert h.min() > -2.0


CREEP = Path(__file__).parent / "data" / "real_curl_calibrated_rest.csv"


@pytest.mark.skipif(not CREEP.exists(), reason="real recording not present")
def test_height_does_not_creep_during_a_long_rest():
    # velocity used to be pinned to 0 only at the middle of each stop, so leftover
    # bias crept the height ~0.35 in upward over a 6 s rest between reference and set
    tr = process(load_recording(CREEP))
    h = tr.height / IN
    a = h[(tr.t >= 20.0) & (tr.t <= 20.7)].mean()
    b = h[(tr.t >= 25.0) & (tr.t <= 25.7)].mean()
    assert abs(b - a) < 0.05


SHAKY = Path(__file__).parent / "data" / "real_curl_shaky_holds.csv"


@pytest.mark.skipif(not SHAKY.exists(), reason="real recording not present")
def test_shaky_hold_at_the_top_still_counts_as_a_pause():
    # Reps 9 and 10 were slow grinders held ~0.4 s at the top, but the arm shook and the
    # speed flickered just past the stop threshold, chopping the pause to 0.05 s.
    # Rep 11 really didn't pause (it went straight back down) and must stay short.
    reps = segment_reps(process(load_recording(SHAKY)))
    stops = [r.metrics.top_stop_s for r in reps]
    assert stops[8] > 0.3 and stops[9] > 0.3
    assert stops[10] < 0.2


OVERSHOOT = Path(__file__).parent / "data" / "real_curl_overshoot_holds.csv"


@pytest.mark.skipif(not OVERSHOOT.exists(), reason="real recording not present")
def test_hold_after_overshooting_the_top_counts_as_a_pause():
    # Reps 9 and 11 overshot the top, dropped back 0.2-0.4 in, THEN held. The pause was
    # measured at the overshoot peak (an instant) and missed the hold. Rep 10 never held -
    # it sank steadily at ~0.07 m/s straight into the negative - and must stay short.
    from swole.calib import AccelCal
    from swole.pipeline import PipelineParams
    # the 6-face calibration this recording was made with (tools/imu_cal.json at the time)
    cal = AccelCal(offset=[0.45535, -0.16719, -1.98094], scale=[0.99813, 1.00489, 0.98656],
                   rms_error=0.0, n_poses=6)
    reps = segment_reps(process(load_recording(OVERSHOOT), PipelineParams(accel_cal=cal)))
    stops = [r.metrics.top_stop_s for r in reps]
    assert stops[8] > 0.15 and stops[10] > 0.25
    assert stops[9] < 0.1


def test_shaky_starting_hold_is_still_accepted():
    # Holding the dumbbell by hand before the first rep trembles a little. A hold with
    # 0.3 m/s^2 of tremor used to be rejected: the analyzer skipped to the first quiet
    # moment AFTER rep 1, losing a reference rep and wrecking the height track.
    cfg = SynthConfig(lead_tremor=0.3, lead_tremor_dps=2.0, reps=[SynthRep() for _ in range(6)])
    rec, h, _ = make_recording(cfg)
    tr = process(rec)
    assert tr.info["crop_start_s"] == 0.0
    assert len(segment_reps(tr)) == 6
    assert np.abs(tr.height - h).max() < 1.0 * IN


def test_moving_start_is_still_cropped():
    # the margin must not let real movement pass as the starting hold
    rec, _, _ = make_recording(SynthConfig(lead_motion_s=2.0, reps=[SynthRep() for _ in range(4)]))
    assert process(rec).info["crop_start_s"] > 1.9


TOUCH_AND_GO = Path(__file__).parent / "data" / "real_curl_touch_and_go.csv"


def _user_cal():
    from swole.calib import AccelCal
    return AccelCal(offset=[0.45535, -0.16719, -1.98094], scale=[0.99813, 1.00489, 0.98656],
                    rms_error=0.0, n_poses=6)


@pytest.mark.skipif(not TOUCH_AND_GO.exists(), reason="real recording not present")
def test_touch_and_go_reps_are_tracked_from_rotation_turnarounds():
    # No pause anywhere in the set, so there were no stops to reset drift: velocity ran
    # away to -3 m/s and the analyzer found no reps. The forearm's rotation reversals
    # (rep tops and bottoms) now serve as zero-velocity points.
    from swole.pipeline import PipelineParams
    tr = process(load_recording(TOUCH_AND_GO), PipelineParams(accel_cal=_user_cal()))
    assert tr.info["turnarounds_used"] >= 20
    reps = segment_reps(tr)
    assert len(reps) >= 11
    rom = [(r.metrics.top_m - r.metrics.bottom_m) / IN for r in reps[:11]]
    assert all(18 < x < 28 for x in rom)                  # full curls, ~23 in
    bottoms = [r.metrics.bottom_m / IN for r in reps[:11]]
    assert max(bottoms) - min(bottoms) < 4.0


def test_synthetic_touch_and_go_curls_stay_accurate():
    cfg = SynthConfig(swing_deg=110, reps=[SynthRep(top_pause_s=0, bottom_pause_s=0, neg_s=1.3)
                                          for _ in range(10)])
    rec, h, _ = make_recording(cfg)
    tr = process(rec)
    assert tr.info["turnarounds_used"] >= 18
    assert np.abs(tr.height - h).max() < 1.5 * IN


def test_lifts_without_much_rotation_dont_use_turnarounds():
    # a machine / press barely rotates: rotation reversals would be noise, so only
    # pauses are used (same as before)
    rec, _, _ = make_recording(SynthConfig(swing_deg=10, reps=[SynthRep() for _ in range(5)]))
    assert process(rec).info["turnarounds_used"] == 0
