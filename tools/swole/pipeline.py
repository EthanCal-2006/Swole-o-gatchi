"""IMU recording -> vertical height track of the weight.

Steps
1. Estimate gyro bias and gravity magnitude from the still period at the start.
2. Detect "still" samples (weight not moving).
3. Madgwick orientation, trusting the accelerometer strongly only while still.
4. Rotate acceleration into the world frame and subtract gravity.
5. Integrate to vertical velocity, forcing velocity to 0 while still and
   removing linear drift across each moving segment (zero-velocity updates).
6. Integrate to height.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .io import Recording
from .madgwick import madgwick_step, quat_from_accel, rotation_matrix

G = 9.80665


@dataclass
class PipelineParams:
    # --- start of recording ---
    init_still_s: float = 1.0       # length of the still window used for gyro bias / gravity
    init_search_s: float = 8.0      # look this far into the recording for the stillest window
    init_max_acc_std: float = 0.25  # m/s^2: stiller than this counts as a proper still start.
                                    # Hand-held starting holds tremble (real holds measured up to
                                    # ~0.12); 0.25 leaves a margin while real lifting is > 1.
    accel_cal: object = None        # swole.calib.AccelCal from tools/calibrate_imu.py (per-axis fix)
    normalize_g: bool = True        # rescale accel so gravity reads 9.80665 (fixes sensors that
                                    # read e.g. 8.0 m/s^2 at rest - common on cheap GY-521s)
    # --- candidate stops (cheap test; confirmed below) ---
    still_acc_thr: float = 0.20     # m/s^2: | |a| - g | (smoothed) below this can be still
    still_gyr_thr: float = 0.15     # rad/s (~8.6 deg/s): |gyro - bias| (smoothed) below this
    still_min_s: float = 0.08       # real bottom-of-rep pauses can be only ~0.1 s
    smooth_s: float = 0.05          # moving-average window for the candidate detector
    # --- confirming a stop ---
    zupt_smooth_s: float = 0.10     # smooth velocity first so hand tremor (8-12 Hz) is ignored
    zupt_v_tol: float = 0.008       # m/s: velocity this flat counts as stopped
    zupt_v_gate: float = 0.10       # m/s: ...and it must be this close to zero
                                    # (a slow, steady negative also has ~0 acceleration!)
    zupt_v_gate_rate: float = 0.0   # m/s per second since the last stop (drift allowance)
    zero_in_stops: bool = True      # velocity is exactly 0 throughout every confirmed stop
    long_flat_s: float = 1.5       # velocity flat this long is a stop even past the gate:
                                    # nobody moves a weight at a perfectly steady speed for
                                    # 1.5 s, but drift after a missed stop can push a real
                                    # rest's velocity past the gate (and cascade)
    reversal_check: bool = True     # a real stop separates movements in opposite directions
    reversal_min_m: float = 0.03    # only judge direction when both sides move at least 3 cm
    reversal_look_s: float = 1.0    # how far after the stop to look for the next movement
    sure_stop_v: float = 0.04       # m/s: a stop this close to zero speed...
    sure_stop_s: float = 0.4        # ...with the sensor quiet this long skips the direction check
                                    # (e.g. the last bottom pause before setting the weight down)
    end_still_min_s: float = 0.5    # a still run this long at the very end is always a stop
    # --- dead-still periods are always stops (breaks drift cascades) ---
    strong_acc_thr: float = 0.06    # m/s^2 (smoothed)  real stops: < 0.05, real movement: > 0.2
    strong_gyr_thr: float = 0.05    # rad/s (~2.9 deg/s)
    strong_min_s: float = 0.10
    strong_smooth_s: float = 0.10
    strong_v_gate: float = 0.12     # m/s: even a dead-still period must have a plausible speed
    # --- turnarounds without a pause (touch-and-go reps) ---
    # In a curl-like lift the forearm swings ~100+ deg each way. Where that rotation
    # reverses, the weight is at the top or bottom and its vertical speed is zero - even
    # if it never pauses. The gyro sees these reversals directly (it barely drifts), so
    # they are used as extra zero-velocity points between stops.
    rotation_zupt: bool = True
    rotation_min_deg: float = 30.0      # a reversal must swing at least this much each way
    rotation_axis_min_frac: float = 0.7 # ...about one dominant axis (otherwise: not curl-like)
    rotation_moving_rad_s: float = 0.5  # samples rotating faster than this define the axis
    # --- accelerometer bias ---
    fit_acc_bias: bool = True       # 2nd pass: estimate accel bias from the still periods
    acc_bias_ridge: float = 0.001   # regularization for the bias fit (keeps it near 0 when unobservable)
    bias_iterations: int = 2
    # --- orientation ---
    beta_still: float = 0.3         # Madgwick gain while still (trust accel)
    beta_move: float = 0.005        # Madgwick gain while moving (trust gyro)
    # --- sanity ---
    saturation_g: float = 3.9       # warn when |a| gets near the +/-4 g range limit


@dataclass
class Track:
    t: np.ndarray
    height: np.ndarray       # m, up positive, 0 at start
    velocity: np.ndarray     # m/s vertical
    acc_lin: np.ndarray      # m/s^2 vertical, gravity removed
    still: np.ndarray        # bool mask
    quat: np.ndarray         # (N, 4)
    info: dict = field(default_factory=dict)


def _runs(mask: np.ndarray) -> list[tuple[int, int]]:
    """Return [start, end) index pairs of True runs."""
    m = np.concatenate([[False], mask.astype(bool), [False]])
    d = np.diff(m.astype(np.int8))
    starts = np.flatnonzero(d == 1)
    ends = np.flatnonzero(d == -1)
    return list(zip(starts, ends))


def _moving_average(x: np.ndarray, n: int) -> np.ndarray:
    if n <= 1:
        return x
    k = np.ones(n) / n
    return np.convolve(x, k, mode="same")


def _moving_average_edge(x: np.ndarray, n: int) -> np.ndarray:
    """Centered moving average that doesn't pull the ends toward zero."""
    if n <= 1 or len(x) < 2:
        return x
    pad = n // 2
    xp = np.concatenate([np.full(pad, x[0]), x, np.full(n - 1 - pad, x[-1])])
    return np.convolve(xp, np.ones(n) / n, mode="valid")


def detect_still(acc: np.ndarray, gyr: np.ndarray, g_mag: float, gyro_bias: np.ndarray,
                 fs: float, p: PipelineParams) -> np.ndarray:
    n_smooth = max(1, int(round(p.smooth_s * fs)))
    acc_dev = _moving_average(np.abs(np.linalg.norm(acc, axis=1) - g_mag), n_smooth)
    gyr_dev = _moving_average(np.linalg.norm(gyr - gyro_bias, axis=1), n_smooth)
    raw = (acc_dev < p.still_acc_thr) & (gyr_dev < p.still_gyr_thr)
    min_len = max(1, int(round(p.still_min_s * fs)))
    still = np.zeros_like(raw)
    for s, e in _runs(raw):
        if e - s >= min_len:
            still[s:e] = True
    return still


def estimate_acc_bias(acc_still: np.ndarray, ridge: float) -> np.ndarray:
    """Fit b so that |a - b| is the same in every still pose (sphere fit, free radius).

    The weight stops in different orientations (top vs bottom of the rep), and a
    true accelerometer always reads exactly 1 g at rest. Only bias components that
    change |a| between the poses you actually held are observable - which are also
    the ones that cause height errors. The ridge term keeps the rest near zero.
    """
    from scipy.optimize import least_squares

    if len(acc_still) < 20:
        return np.zeros(3)
    idx = np.linspace(0, len(acc_still) - 1, min(len(acc_still), 600)).astype(int)
    a = acc_still[idx]
    wgt = np.sqrt(ridge * len(a))

    def resid(x):
        b, r = x[:3], x[3]
        return np.concatenate([np.linalg.norm(a - b, axis=1) - r, wgt * b])

    x0 = np.array([0.0, 0.0, 0.0, float(np.linalg.norm(a, axis=1).mean())])
    return least_squares(resid, x0).x[:3]


def rotation_reversals(gyr: np.ndarray, gyro_bias: np.ndarray, fs: float,
                       p: PipelineParams) -> np.ndarray:
    """Sample indices where the dominant rotation reverses (rep tops and bottoms).

    Empty if the lift doesn't rotate mostly about one axis (e.g. a machine with no
    rotation), in which case only pauses are used as zero-velocity points.
    """
    from scipy.signal import find_peaks
    g = gyr - gyro_bias
    moving = np.linalg.norm(g, axis=1) > p.rotation_moving_rad_s
    if moving.sum() < fs:                       # under 1 s of real rotation
        return np.zeros(0, dtype=int)
    _, sv, vt = np.linalg.svd(g[moving], full_matrices=False)
    if sv[0] ** 2 / float((sv ** 2).sum()) < p.rotation_axis_min_frac:
        return np.zeros(0, dtype=int)
    ang = np.degrees(np.cumsum(g @ vt[0]) / fs)
    prom = p.rotation_min_deg
    tops, _ = find_peaks(ang, prominence=prom)
    bots, _ = find_peaks(-ang, prominence=prom)
    return np.sort(np.concatenate([tops, bots])).astype(int)


def find_still_start(rec: Recording, p: PipelineParams) -> tuple[int, float, int]:
    """Start index, accel std and length of the still window used to initialise.

    Prefers the earliest properly-still window of init_still_s; if the recording has no
    such window, falls back to shorter windows (0.5 s, 0.3 s) before giving up and
    using the stillest window found.

    If the logger confirmed a still hold live (meta "tare_start_s"), the search starts
    there - the lifter may have moved and restarted the hold several times before it.
    """
    off = 0
    tare = rec.meta.get("tare_start_s")
    if tare is not None:
        try:
            off = int(np.searchsorted(rec.t, float(tare)))
        except ValueError:
            off = 0
        if 0 < off < len(rec.t) - 10:
            sub = Recording(t=rec.t[off:], acc=rec.acc[off:], gyr=rec.gyr[off:], meta={})
            i, std, w = find_still_start(sub, p)
            return off + i, std, w
    fs = rec.fs
    best = None
    for length_s in (p.init_still_s, 0.5, 0.3):
        w = max(10, int(round(length_s * fs)))
        lim = min(len(rec.t), int(round(p.init_search_s * fs)) + w)
        if lim <= w:
            continue
        na = np.linalg.norm(rec.acc[:lim], axis=1)
        ng = np.linalg.norm(rec.gyr[:lim] - np.median(rec.gyr[:lim], axis=0), axis=1)
        wa = np.lib.stride_tricks.sliding_window_view(na, w)
        wg = np.lib.stride_tricks.sliding_window_view(ng, w)
        sa = wa.std(axis=1)
        sg = wg.mean(axis=1)
        # every sample must be still, not just the average: even a few samples of motion
        # at the window edge corrupt the gyro bias and starting orientation
        peak_a = np.abs(wa - np.median(wa, axis=1, keepdims=True)).max(axis=1)
        peak_g = wg.max(axis=1)
        ok = np.flatnonzero((sa < p.init_max_acc_std) & (sg < p.still_gyr_thr)
                            & (peak_a < 4 * p.init_max_acc_std) & (peak_g < 2 * p.still_gyr_thr))
        if len(ok):
            i = int(ok[0])
            return i, float(sa[i]), w
        i = int(np.argmin(sa + 2.0 * sg))
        if best is None or sa[i] < best[1]:
            best = (i, float(sa[i]), w)
    if best is None:
        n = min(len(rec.t), 10)
        return 0, float(np.linalg.norm(rec.acc[:n], axis=1).std()), n
    return best


def prepare(rec: Recording, p: PipelineParams) -> tuple[Recording, dict]:
    """Crop to the still start and fix the accelerometer scale."""
    info: dict = {"warnings": []}
    stop = rec.meta.get("auto_stop_s")
    if stop is not None:
        # the logger stopped on absurd movement (drop, tumble, roll-over): drop that part
        try:
            k = int(np.searchsorted(rec.t, float(stop)))
        except ValueError:
            k = len(rec.t)
        if 10 < k < len(rec.t):
            rec = Recording(t=rec.t[:k], acc=rec.acc[:k], gyr=rec.gyr[:k], meta=rec.meta, path=rec.path)
            info["warnings"].append(f"recording auto-stopped at {float(stop):.1f} s: "
                                    f"{rec.meta.get('auto_stop_reason', 'absurd movement')} - "
                                    "everything after that is ignored")
    i0, std0, n0 = find_still_start(rec, p)
    if std0 > p.init_max_acc_std:
        info["warnings"].append(
            f"no still period at the start (best accel std {std0:.2f} m/s^2) - hold the weight "
            "completely still for 2-3 s before the first rep; results will be unreliable")
    if i0 > 0:
        info["warnings"].append(f"ignored the first {rec.t[i0]:.1f} s (weight was moving before the still start)")
    acc = rec.acc[i0:]
    if p.accel_cal is not None:
        acc = p.accel_cal.apply(acc)
        info["accel_cal"] = True
    gyr = rec.gyr[i0:]
    t = rec.t[i0:] - rec.t[i0]
    g_meas = float(np.linalg.norm(acc[:n0], axis=1).mean())
    scale = 1.0
    # Small deviations are usually bias (handled later); only a clearly wrong reading
    # (> 3 %) is treated as a scale error and rescaled.
    if p.normalize_g and g_meas > 0 and abs(G / g_meas - 1.0) > 0.03:
        scale = G / g_meas
        info["warnings"].append(
            f"accelerometer reads {g_meas:.2f} m/s^2 at rest instead of {G:.2f} - "
            f"rescaled by {scale:.3f} (run tools/calibrate_imu.py for a per-axis calibration)")
        acc = acc * scale
    sat = np.linalg.norm(rec.acc[i0:], axis=1) > p.saturation_g * g_meas
    if sat.any():
        ts = t[sat]
        info["warnings"].append(
            f"accelerometer hit its range limit {int(sat.sum())} times "
            f"(first at {ts[0]:.1f} s) - usually setting the weight down hard")
    info.update(crop_start_s=float(rec.t[i0]), accel_scale=scale, g_measured=g_meas, init_n=n0)
    return Recording(t=t, acc=acc, gyr=gyr, meta=rec.meta, path=rec.path), info


def process(rec: Recording, p: PipelineParams | None = None) -> Track:
    p = p or PipelineParams()
    rec, pre = prepare(rec, p)
    bias = np.zeros(3)
    init_n = pre["init_n"]
    track = _process_once(rec, p, bias, init_n)
    if p.fit_acc_bias:
        for _ in range(p.bias_iterations):
            new_bias = estimate_acc_bias(rec.acc[track.still], p.acc_bias_ridge)
            if np.linalg.norm(new_bias) > 0.5:        # implausible (> ~0.05 g): ignore
                break
            bias = new_bias
            track = _process_once(rec, p, bias, init_n)
        track.info["acc_bias"] = bias.tolist()
    track.info["warnings"] = pre.pop("warnings") + track.info["warnings"]
    track.info.update(pre)
    return track


def _process_once(rec: Recording, p: PipelineParams, acc_bias: np.ndarray,
                  init_n: int | None = None) -> Track:
    t, acc, gyr = rec.t, rec.acc - acc_bias, rec.gyr
    n = len(t)
    fs = rec.fs
    dt = np.diff(t, prepend=t[0] - 1.0 / fs)

    n0 = init_n if init_n else max(10, min(n // 4, int(round(p.init_still_s * fs))))
    gyro_bias = gyr[:n0].mean(axis=0)
    g_mag = float(np.linalg.norm(acc[:n0], axis=1).mean())
    warnings = []

    # Candidate still periods: low acceleration AND low rotation. Constant-velocity
    # motion also looks like this, so candidates are confirmed later with a velocity gate.
    cand = detect_still(acc, gyr, g_mag, gyro_bias, fs, p)
    cand[:n0] = True
    # Dead-still periods: the sensor is quieter than any real movement ever is, so they
    # are stops even when the (drifting) velocity estimate disagrees.
    ns = max(1, int(round(p.strong_smooth_s * fs)))
    a_dev = _moving_average_edge(np.abs(np.linalg.norm(acc, axis=1) - g_mag), ns)
    g_dev = _moving_average_edge(np.linalg.norm(gyr - gyro_bias, axis=1), ns)
    strong_raw = (a_dev < p.strong_acc_thr) & (g_dev < p.strong_gyr_thr) & cand
    strong = np.zeros(n, dtype=bool)
    for s_, e_ in _runs(strong_raw):
        if e_ - s_ >= int(round(p.strong_min_s * fs)):
            strong[s_:e_] = True

    # Orientation (accelerometer trusted strongly only during candidates)
    q = quat_from_accel(acc[:n0].mean(axis=0))
    quats = np.empty((n, 4))
    acc_lin = np.empty(n)
    for i in range(n):
        beta = p.beta_still if cand[i] else p.beta_move
        q = madgwick_step(q, gyr[i] - gyro_bias, acc[i], beta, dt[i])
        quats[i] = q
        acc_lin[i] = (rotation_matrix(q) @ acc[i])[2] - g_mag

    # Velocity with gated zero-velocity updates.
    # Velocity is pinned to 0 at the MIDDLE of each confirmed stop (an "anchor") and
    # integrated freely in between, with linear drift removed between anchors. Anchoring
    # at the middle means the slow start/end of a movement is never clipped.
    vel = np.zeros(n)
    still = np.zeros(n, dtype=bool)
    runs = _runs(cand)
    w = max(2, int(round(p.still_min_s * fs)))
    s0, e0 = runs[0]
    still[s0:e0] = True
    # The initial hold is known to be still, so pin velocity to 0 right up to (almost)
    # its end - otherwise the drift correction leaks into the hold and the height creeps.
    anchor = max((s0 + e0) // 2, e0 - 1 - w)   # velocity is 0 here
    anchors = [anchor]
    vel[:anchor + 1] = 0.0
    rejected = 0
    stop_log: list[dict] = []          # why each quiet period was accepted / rejected

    def log(s_: int, e_: int, verdict: str, **kw) -> None:
        stop_log.append(dict(t0=float(t[s_]), t1=float(t[min(e_, n) - 1]), verdict=verdict, **kw))

    def integrate(i0: int, i1: int) -> np.ndarray:
        a = acc_lin[i0:i1 + 1]
        return np.concatenate([[0.0], np.cumsum(0.5 * (a[1:] + a[:-1]) * dt[i0 + 1:i1 + 1])])

    def reversal_ok(s: int, e: int, ss: int, ee: int, plateau: float) -> bool:
        """A real stop separates movements in opposite directions (or is long and dead-still)."""
        sure = abs(plateau) < p.sure_stop_v and (e - s) >= int(round(p.sure_stop_s * fs))
        if not p.reversal_check or sure:
            return True
        look_end = min(n - 1, ee + int(round(p.reversal_look_s * fs)))
        v_all = integrate(anchor, look_end)
        seg_v = v_all[: ss - anchor + 1]
        seg_v = seg_v - np.linspace(0.0, seg_v[-1], len(seg_v))
        # only the LAST stretch before the stop matters: a whole rep between two bottom
        # stops nets ~0 displacement, so the direction must be judged locally
        lb = max(0, (ss - anchor + 1) - int(round(p.reversal_look_s * fs)))
        before = float(np.sum(seg_v[lb:] * dt[anchor + lb:ss + 1]))
        if ee < look_end:
            v_after = v_all[ee - anchor:] - v_all[ee - anchor]
            after = float(np.sum(v_after * dt[ee:look_end + 1]))
        else:
            after = 0.0            # recording ends in this stop
        if (abs(before) > p.reversal_min_m and abs(after) > p.reversal_min_m
                and np.sign(before) == np.sign(after)):
            log(s, e, "no direction change", before=before, after=after, plateau=plateau)
            return False
        return True

    # Events in time order: quiet periods (confirmed or rejected below) and rotation
    # reversals (always zero-velocity points).
    revs = rotation_reversals(gyr, gyro_bias, fs, p) if p.rotation_zupt else np.zeros(0, int)
    reversal_pts: list[int] = []
    events = [(s_, e_, False) for s_, e_ in runs[1:]] + [(int(i), int(i) + 1, True) for i in revs]
    events.sort(key=lambda ev: ev[0])

    for s, e, is_rev in events:
        if e - 1 <= anchor:
            continue
        if is_rev:
            v = integrate(anchor, s)
            seg = v - np.linspace(0.0, v[-1], len(v))
            vel[anchor:s + 1] = seg
            log(s, e, "TURNAROUND (rotation reversed)")
            reversal_pts.append(s)
            anchor = s
            anchors.append(anchor)
            continue
        v = integrate(anchor, e - 1)
        off = max(s, anchor + 1) - anchor
        # judge flatness on smoothed velocity so muscle tremor doesn't hide a real stop
        v_run = _moving_average_edge(v, max(1, int(round(p.zupt_smooth_s * fs))))[off:]
        if e >= n and e - max(s, anchor + 1) >= int(round(p.end_still_min_s * fs)):
            # The recording ends with the weight resting: that is a stop no matter how
            # much drift the integrated velocity has picked up (a long rep with no
            # confirmed stop in between can easily drift past the velocity gate).
            ss, ee = anchor + off, e
            new_anchor = (ss + ee) // 2
            # the quiet run can begin with the slow tail of a long negative; only call it
            # stopped from where the sensor is dead still (if it ever is)
            ds = np.flatnonzero(strong[ss:ee])
            still[(ss + int(ds[0])) if len(ds) else new_anchor:ee] = True
            seg = v[: new_anchor - anchor + 1].copy()
            seg -= np.linspace(0.0, seg[-1], len(seg))
            vel[anchor:new_anchor + 1] = seg
            anchor = new_anchor
            anchors.append(anchor)
            continue
        sr = [r for r in _runs(strong[s:e])]
        if sr and e - 1 > anchor:
            # accept the longest dead-still stretch inside this quiet period outright
            a0, b0 = max(sr, key=lambda r: r[1] - r[0])
            ss, ee = max(s + a0, anchor + 1), s + b0
            v_ds = integrate(anchor, ee - 1) if ee - 1 > anchor else None
            pl = None
            if v_ds is not None and ee - ss >= 2:
                vs = _moving_average_edge(v_ds, max(1, int(round(p.zupt_smooth_s * fs))))
                pl = float(vs[ss - anchor:].mean())
            if pl is not None and abs(pl) < p.strong_v_gate and reversal_ok(s, e, ss, ee, pl):
                still[ss:ee] = True
                log(ss, ee, "STOP (dead still)", plateau=pl)
                new_anchor = (ss + ee) // 2
                seg = v_ds[: new_anchor - anchor + 1].copy()
                seg -= np.linspace(0.0, seg[-1], len(seg))
                vel[anchor:new_anchor + 1] = seg
                anchor = new_anchor
                anchors.append(anchor)
                continue
        if len(v_run) < w:
            rejected += 1
            log(s, e, "too short")
            continue
        # The flattest, closest-to-zero stretch of velocity is the real stop. The approach
        # into a stop and the start of the next movement can also be quiet, but their
        # velocity is still changing; a steady movement is flat but clearly non-zero.
        win = np.lib.stride_tricks.sliding_window_view(v_run, w)
        flat = (win.max(axis=1) - win.min(axis=1)) < p.zupt_v_tol
        if not flat.any():
            rejected += 1
            log(s, e, "velocity never settles", spread=float((win.max(axis=1) - win.min(axis=1)).min()))
            continue
        means = win.mean(axis=1)
        cidx = np.flatnonzero(flat)
        k = int(cidx[np.argmin(np.abs(means[cidx]))])
        plateau = float(means[k])
        gate = p.zupt_v_gate + p.zupt_v_gate_rate * (t[anchor + off + k] - t[anchor])
        idx = np.arange(len(v_run))
        slope = np.polyfit(np.arange(w), win[k], 1)[0]
        trend = plateau + slope * (idx - (k + (w - 1) / 2))
        ok = np.abs(v_run - trend) < p.zupt_v_tol
        sub = [r for r in _runs(ok) if r[0] <= k + w // 2 < r[1]]
        long_flat = bool(sub) and sub[0][1] - sub[0][0] >= int(round(p.long_flat_s * fs))
        if abs(plateau) > gate and not long_flat:
            rejected += 1
            log(s, e, "moving (speed too high)", plateau=plateau)
            continue
        if not sub or sub[0][1] - sub[0][0] < w:
            rejected += 1
            log(s, e, "settled stretch too short", plateau=plateau)
            continue
        ss, ee = off + anchor + sub[0][0], off + anchor + sub[0][1]
        if not reversal_ok(s, e, ss, ee, plateau):
            rejected += 1
            continue               # kept moving the same way: a slow steady stretch, not a stop
        still[ss:ee] = True
        log(ss, ee, "STOP", plateau=plateau)
        new_anchor = (ss + ee) // 2
        seg = v[: new_anchor - anchor + 1].copy()
        seg -= np.linspace(0.0, seg[-1], len(seg))
        vel[anchor:new_anchor + 1] = seg
        anchor = new_anchor
        anchors.append(anchor)

    valid_end = n
    if anchor < n - 1:
        tail = integrate(anchor, n - 1)
        if np.abs(tail).max() > p.zupt_v_gate:
            # No stop after this point (e.g. the weight was set down, or Ctrl+C mid-rep).
            # Without a stop there is nothing to correct drift against, so don't trust it.
            valid_end = anchor + 1
            vel[anchor:] = 0.0
            warnings.append(
                f"ignored the last {t[-1] - t[anchor]:.1f} s: no stop after it to correct drift "
                "(hold still for 2 s at the end of the set before setting the weight down)")
        else:
            vel[anchor:] = tail

    if p.zero_in_stops:
        # A confirmed stop has zero velocity along its whole length, not just at its
        # middle anchor: otherwise leftover bias creeps the height during long rests.
        # Re-integrate each movement between two stops so it starts and ends at 0.
        zv = still.copy()
        zv[[i for i in reversal_pts if i < valid_end]] = True
        sruns = _runs(zv[:valid_end])
        for (_, a1), (b0, _) in zip(sruns, sruns[1:]):
            seg = integrate(a1 - 1, b0)
            seg -= np.linspace(0.0, seg[-1], len(seg))
            vel[a1 - 1:b0 + 1] = seg
        if sruns and valid_end == n and sruns[-1][1] < n:
            vel[sruns[-1][1] - 1:] = integrate(sruns[-1][1] - 1, n - 1)
        for a0, a1 in sruns:
            vel[a0:a1] = 0.0

    height = np.cumsum(vel * dt)
    height -= height[0]

    info = {
        "fs": fs,
        "gyro_bias": gyro_bias.tolist(),
        "g_mag": g_mag,
        "warnings": warnings,
        "quiet_periods_rejected": rejected,
        "anchors": anchors,
        "init_samples": n0,
        "valid_end": valid_end,
        "stop_log": stop_log,
        "turnarounds_used": len(reversal_pts),
    }
    return Track(t=t, height=height, velocity=vel, acc_lin=acc_lin, still=still, quat=quats, info=info)
