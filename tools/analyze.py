#!/usr/bin/env python3
"""Analyze a rep recording: height track, rep detection and good/decent/bad grades.

Examples
    python tools/analyze.py data/curl_01.csv
    python tools/analyze.py data/curl_01.csv --rules tools/rules.json --no-show
    python tools/analyze.py --demo                  # synthetic set, no hardware needed

The first 5 reps in the recording are REFERENCE reps (solid, controlled, full range).
Every later rep is graded against the space those reference reps filled. Use
--ref-reps to change the count (e.g. --ref-reps 1 for older single-calibration-rep
recordings), or --calib-file to take the reference reps from a separate recording.
Recordings must start with the weight held still for 2-3 seconds.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path


sys.path.insert(0, str(Path(__file__).resolve().parent))

from swole.calib import AccelCal                          # noqa: E402
from swole.io import load_recording                      # noqa: E402
from swole.pipeline import PipelineParams, process         # noqa: E402
from swole.reps import DEFAULT_REF_REPS, grade_reps, segment_reps   # noqa: E402
from swole.scorer import M_PER_IN, Calibration, Rules, reference_calibration  # noqa: E402

GRADE_COLORS = {"GOOD": "#2e9d4b", "DECENT": "#e0a100", "BAD": "#d13b3b", "REF": "#4a6cd4"}


def load_rules(path: str | None) -> Rules:
    if not path:
        return Rules()
    return Rules.from_dict(json.loads(Path(path).read_text()))


def calibration_from_file(path: str, pp: PipelineParams, rules: Rules, n_ref: int) -> Calibration:
    track = process(load_recording(path), pp)
    reps = segment_reps(track)
    if not reps:
        raise SystemExit(f"no rep found in calibration file {path}")
    cal = reference_calibration([r.metrics for r in reps[:n_ref]], rules)
    if len(reps) < n_ref:
        cal.warnings.insert(0, f"only {len(reps)} reps in {path} - expected {n_ref} reference reps")
    return cal


def print_report(reps, cal: Calibration, track, rec_name: str) -> None:
    print(f"\n{rec_name}")
    n_used = len(cal.used) if cal.used else 1
    print(f"  reference range (top to bottom, {n_used} rep{'s' if n_used != 1 else ''}): "
          f"{cal.rom_m / M_PER_IN:.1f} in")
    print(f"  reference negative {cal.neg_s:.2f} s")
    print(f"  GOOD slack (how much the reference reps varied, min. sensor precision): "
          f"range {cal.rom_tol_m / M_PER_IN:.1f} in, negative {cal.neg_tol_s:.2f} s")
    for w in cal.warnings:
        print(f"  REFERENCE: {w}")
    b = track.info.get("acc_bias")
    if b is not None:
        print(f"  estimated accel bias: [{b[0]:+.3f} {b[1]:+.3f} {b[2]:+.3f}] m/s^2")
    for w in track.info.get("warnings", []):
        print(f"  WARNING: {w}")
    print()
    print("  rep  grade      range  short by  top stop  negative  notes")
    print("  ---  -------  -------  --------  --------  --------  -----")
    counts = {"GOOD": 0, "DECENT": 0, "BAD": 0}
    for r in reps:
        m = r.metrics
        rom_in = m.rom_m / M_PER_IN
        if r.is_calibration:
            print(f"  {r.index + 1:>3}  REF      {rom_in:4.1f} in  {'':8}  {m.top_stop_s:6.2f} s  {m.neg_s:6.2f} s  reference rep")
            continue
        s = r.score
        counts[s.grade] += 1
        print(f"  {r.index + 1:>3}  {s.grade:<7}  {rom_in:4.1f} in  {s.rom_short_in:5.1f} in  "
              f"{m.top_stop_s:6.2f} s  {m.neg_s:6.2f} s  {'; '.join(s.reasons)}")
    total = sum(counts.values())
    print(f"\n  {total} working reps: {counts['GOOD']} good, {counts['DECENT']} decent, {counts['BAD']} bad\n")


def plot(track, reps, cal: Calibration, rules: Rules, title: str, out: Path | None, show: bool) -> None:
    import matplotlib
    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = track.t
    h_in = track.height / M_PER_IN
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 7), sharex=True,
                                   gridspec_kw={"height_ratios": [3, 1]})
    # still shading
    from swole.pipeline import _runs
    for s, e in _runs(track.still):
        ax1.axvspan(t[s], t[min(e, len(t) - 1)], color="#000", alpha=0.06, lw=0)

    # Grades depend only on each rep's own travel (top to bottom), so the height track's
    # absolute level - which drifts - doesn't matter. Each rep's travel is drawn as a bar.
    ax1.plot(t, h_in, color="#222", lw=1.3)
    for r in reps:
        g = "REF" if r.is_calibration else r.score.grade
        c = GRADE_COLORS[g]
        ax1.axvspan(t[r.neg_start_idx], t[r.neg_end_idx], color=c, alpha=0.18, lw=0)
        ax1.plot(t[r.top_idx], h_in[r.top_idx], "v", color=c, ms=8)
        ax1.plot(t[r.bottom_idx], h_in[r.bottom_idx], "^", color=c, ms=8)
        ax1.vlines(t[r.bottom_idx], h_in[r.bottom_idx], h_in[r.top_idx], color=c, lw=2, alpha=0.6)
        ax1.annotate(f"{r.index + 1}\n{g}\n{r.metrics.rom_m / M_PER_IN:.1f}in", (t[r.top_idx], h_in[r.top_idx]),
                     textcoords="offset points", xytext=(0, 10), ha="center", fontsize=7, color=c)
    ax1.set_ylabel("height (in)")
    ax1.set_title(f"{title}   (reference range {cal.rom_m / M_PER_IN:.1f} in, negative {cal.neg_s:.2f} s)")
    ax1.grid(alpha=0.3)

    ax2.plot(t, track.velocity, color="#555", lw=1)
    ax2.axhline(0, color="#999", lw=0.8)
    ax2.set_ylabel("velocity (m/s)")
    ax2.set_xlabel("time (s)")
    ax2.grid(alpha=0.3)
    fig.tight_layout()
    if out:
        fig.savefig(out, dpi=120)
        print(f"  plot saved to {out}")
    if show:
        plt.show()
    plt.close(fig)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recording", nargs="?", help="CSV from tools/logger.py")
    ap.add_argument("--ref-reps", type=int, default=DEFAULT_REF_REPS,
                    help=f"number of reference reps at the start (default {DEFAULT_REF_REPS})")
    ap.add_argument("--calib-file", help="separate recording whose first --ref-reps reps are the reference")
    ap.add_argument("--rules", help="JSON file overriding grading rules (see tools/rules.json)")
    ap.add_argument("--plot", help="where to save the plot (default: next to the CSV as .png)")
    ap.add_argument("--no-show", action="store_true", help="don't open a plot window")
    ap.add_argument("--no-bias-fit", action="store_true", help="disable accelerometer bias estimation")
    ap.add_argument("--demo", action="store_true", help="analyze a synthetic recording (no hardware needed)")
    ap.add_argument("--debug", action="store_true", help="show every candidate stop and why it was accepted/rejected")
    args = ap.parse_args(argv)

    cal_file = None if args.demo else AccelCal.load()
    pp = PipelineParams(fit_acc_bias=not args.no_bias_fit, accel_cal=cal_file)
    if cal_file is not None:
        print(f"using accelerometer calibration (tools/imu_cal.json, fit error {cal_file.rms_error:.3f} m/s^2)")
    rules = load_rules(args.rules)

    if args.demo:
        from swole.synth import SynthConfig, SynthRep, make_recording
        IN = M_PER_IN
        cfg = SynthConfig(reps=[SynthRep() for _ in range(args.ref_reps)] + [
            SynthRep(), SynthRep(short_top_m=2.4 * IN), SynthRep(neg_s=1.5),
            SynthRep(top_pause_s=0.1, neg_s=0.8), SynthRep(short_bottom_m=2.6 * IN),
            SynthRep(short_top_m=4.0 * IN), SynthRep()])
        rec, _, _ = make_recording(cfg)
        name = "demo (synthetic set)"
        out = Path(args.plot) if args.plot else Path(__file__).resolve().parents[1] / "data" / "demo.png"
        out.parent.mkdir(exist_ok=True)
    else:
        if not args.recording:
            ap.error("give a recording CSV, or use --demo")
        rec = load_recording(args.recording)
        name = args.recording
        out = Path(args.plot) if args.plot else Path(args.recording).with_suffix(".png")

    track = process(rec, pp)
    if args.debug:
        print("\nstop detection log:")
        for d in track.info.get("stop_log", []):
            extra = "  ".join(f"{k}={v:+.3f}" for k, v in d.items() if k not in ("t0", "t1", "verdict"))
            print(f"  {d['t0']:6.2f}-{d['t1']:6.2f} s  {d['verdict']:<26} {extra}")
    reps = segment_reps(track)
    if not reps:
        print("No reps found. Check that the recording starts still and the weight moved at least ~2 in.")
        return 1
    if args.ref_reps < 1:
        ap.error("--ref-reps must be at least 1")
    calibration = calibration_from_file(args.calib_file, pp, rules, args.ref_reps) if args.calib_file else None
    cal, reps = grade_reps(reps, rules, calibration, n_ref=args.ref_reps)
    print_report(reps, cal, track, name)
    plot(track, reps, cal, rules, name, out, show=not args.no_show)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
