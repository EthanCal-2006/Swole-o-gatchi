"""Height track -> individual reps -> metrics and grades."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.signal import find_peaks

from .pipeline import Track, _runs
from .scorer import Calibration, RepMetrics, RepScore, Rules, reference_calibration, score_rep


@dataclass
class RepParams:
    min_prom_m: float = 0.05     # a top/bottom must stand out by at least 5 cm (~2 in)
    eps_m: float = 0.01          # 1 cm: "left the top" / "reached the bottom" threshold
    stop_search_s: float = 0.05  # look this far around the top for a still run
    stop_v_thr: float = 0.04     # m/s: slower than this (vertically) counts as stopped.
                                 # Hand-held tops tremble, so "stopped" is judged from the
                                 # weight's vertical speed, not from the raw sensor being still.
    stop_v_smooth_s: float = 0.1
    stop_v_keep: float = 0.06    # m/s: once stopped at the top, the hold only ends when the
                                 # weight moves faster than this. Grinding reps shake during
                                 # the hold (speed flickers ~0.05 m/s with no net movement).
    neg_v_thr: float = 0.015     # m/s: the negative is timed from when the weight starts
                                 # moving down faster than this until it slows below it
                                 # (lower than stop_v_thr so slow, controlled ends count)


@dataclass
class Rep:
    index: int
    top_idx: int
    bottom_idx: int
    neg_start_idx: int
    neg_end_idx: int
    metrics: RepMetrics
    score: RepScore | None = None    # None for reference reps
    is_calibration: bool = False     # one of the reference reps


def find_extrema(h: np.ndarray, prom: float) -> tuple[np.ndarray, np.ndarray]:
    """Tops and bottoms, including plateaus at the very start/end of the recording."""
    big = (h.max() - h.min()) + 1.0
    h_top = np.concatenate([[h.min() - big], h, [h.min() - big]])
    h_bot = np.concatenate([[h.max() + big], h, [h.max() + big]])
    tops, _ = find_peaks(h_top, prominence=prom)
    bottoms, _ = find_peaks(-h_bot, prominence=prom)
    return tops - 1, bottoms - 1


def _still_run_at(track: Track, idx: int, p: RepParams) -> tuple[int, int] | None:
    """The confirmed still run containing (or within stop_search_s of) idx."""
    fs = track.info.get("fs") or 1.0 / float(np.median(np.diff(track.t)))
    w = int(round(p.stop_search_s * fs))
    best = None
    for s, e in _runs(track.still):
        if s - w <= idx < e + w and (best is None or e - s > best[1] - best[0]):
            best = (s, e)
    return best


def _longest_hold_near(speed: np.ndarray, idx: int, thr: float, keep_thr: float,
                       search: int) -> tuple[int, int] | None:
    """Longest hold (see _slow_run_at) starting anywhere within +/-search of idx.

    A fast rep often overshoots the top, drops back a little and THEN holds; the
    instant of reversal at the peak is not the pause - the hold after it is.
    """
    lo, hi = max(0, idx - search), min(len(speed), idx + search + 1)
    best = None
    i = lo
    while i < hi:
        if speed[i] < thr:
            run = _slow_run_at(speed, i, thr, 0, keep_thr)
            if best is None or run[1] - run[0] > best[1] - best[0]:
                best = run
            i = run[1]
        else:
            i += 1
    return best


def _slow_run_at(speed: np.ndarray, idx: int, thr: float, search: int = 0,
                 keep_thr: float | None = None) -> tuple[int, int] | None:
    """Contiguous [start, end) run where speed < thr, at idx or the nearest one within +/-search.

    With keep_thr (> thr) the run starts below thr but only ends once speed exceeds
    keep_thr (hysteresis), so shaking during a hold doesn't chop the hold up.
    """
    keep = thr if keep_thr is None else keep_thr
    if speed[idx] >= thr:
        lo, hi = max(0, idx - search), min(len(speed), idx + search + 1)
        near = np.flatnonzero(speed[lo:hi] < thr)
        if len(near) == 0:
            return None
        idx = lo + int(near[np.argmin(np.abs(lo + near - idx))])
    s = idx
    while s > 0 and speed[s - 1] < keep:
        s -= 1
    e = idx + 1
    while e < len(speed) and speed[e] < keep:
        e += 1
    return s, e


def _union(a: tuple[int, int] | None, b: tuple[int, int] | None) -> tuple[int, int] | None:
    if a is None:
        return b
    if b is None:
        return a
    return min(a[0], b[0]), max(a[1], b[1])


def segment_reps(track: Track, p: RepParams | None = None) -> list[Rep]:
    p = p or RepParams()
    h, t = track.height, track.t
    valid_end = int(track.info.get("valid_end", len(h)))
    if valid_end < len(h):
        h = h[:valid_end]           # nothing trustworthy after the last stop
    fs0 = track.info.get("fs") or 1.0 / float(np.median(np.diff(t)))
    nsm = max(1, int(round(p.stop_v_smooth_s * fs0)))
    speed = np.abs(np.convolve(track.velocity[:len(h)], np.ones(nsm) / nsm, mode="same"))
    near = int(round(0.3 * fs0))     # the turning point can sit at the edge of its pause
    tops, bottoms = find_extrema(h, p.min_prom_m)
    reps: list[Rep] = []
    for k, top in enumerate(tops):
        next_top = tops[k + 1] if k + 1 < len(tops) else len(h)
        cands = bottoms[(bottoms > top) & (bottoms < next_top)]
        if len(cands) == 0:
            continue
        bottom = int(cands[np.argmin(h[cands])])
        top_h, bot_h = float(h[top]), float(h[bottom])
        fs = track.info.get("fs") or 1.0 / float(np.median(np.diff(t)))
        # A stop is where the sensor is still OR the weight isn't moving vertically.
        top_still = _still_run_at(track, int(top), p)
        bot_still = _still_run_at(track, bottom, p)
        top_stop_run = _union(top_still, _longest_hold_near(speed, int(top), p.stop_v_thr, p.stop_v_keep, near))
        # negative timing uses a stricter "stopped" definition so slow ends still count
        top_run = _union(top_still, _slow_run_at(speed, int(top), p.neg_v_thr, near))
        bot_run = _union(bot_still, _slow_run_at(speed, bottom, p.neg_v_thr, near))
        # Negative starts when the weight leaves the top stop (or drops eps below the top
        # if it never stopped) and ends when it arrives at the bottom (start of the bottom
        # pause, or the lowest point if there was no pause).
        if top_run is not None:
            neg_start = top_run[1] - 1
        else:
            after = np.flatnonzero(h[top:bottom + 1] < top_h - p.eps_m)
            neg_start = top + int(after[0]) if len(after) else int(top)
        neg_end = bot_run[0] if (bot_run is not None and bot_run[0] > neg_start) else bottom
        m = RepMetrics(top_m=top_h, bottom_m=bot_h,
                       top_stop_s=(top_stop_run[1] - top_stop_run[0]) / fs if top_stop_run else 0.0,
                       neg_s=float(t[neg_end] - t[neg_start]))
        reps.append(Rep(index=len(reps), top_idx=int(top), bottom_idx=bottom,
                        neg_start_idx=neg_start, neg_end_idx=neg_end, metrics=m))
    return reps


DEFAULT_REF_REPS = 5


def grade_reps(reps: list[Rep], rules: Rules | None = None, calibration: Calibration | None = None,
               n_ref: int = DEFAULT_REF_REPS) -> tuple[Calibration | None, list[Rep]]:
    """Grade reps against the space filled by the first n_ref (reference) reps.

    If a calibration is given (e.g. from a separate reference recording), every rep is
    a working rep.
    """
    rules = rules or Rules()
    if calibration is None:
        if not reps:
            return None, reps
        refs = reps[:n_ref]
        for r in refs:
            r.is_calibration = True
        calibration = reference_calibration([r.metrics for r in refs], rules)
        if len(refs) < n_ref:
            calibration.warnings.insert(0, f"only {len(refs)} reps found - expected {n_ref} reference "
                                           "reps before the working set")
        elif len(reps) == n_ref:
            calibration.warnings.insert(0, f"no working reps after the {n_ref} reference reps")
    for r in reps:
        if not r.is_calibration:
            r.score = score_rep(r.metrics, calibration, rules)
    return calibration, reps
