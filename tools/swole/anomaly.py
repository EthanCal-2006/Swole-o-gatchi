"""Live detection of absurd movement during a set, so recording can stop on its own.

Real lifting (measured over every recording so far) never does any of these:

  free fall  : |a| below 2 m/s^2 for 0.2 s or more. A weight dropped even 1 ft is
               weightless for ~0.25 s; real sets peaked at 0.15 s of near-weightlessness.
  tumbling   : rotation faster than 8 rad/s (~460 deg/s, near the gyro's 500 deg/s
               limit). Real sets peaked at 6.1 rad/s.
  axis change: the sensor tilts 45 deg or more BEYOND anything it reached earlier in
               the set, and stays there for 1 s (e.g. the weight ends up on its side on
               the floor). Learned per set, so a curl's ~110 deg swing is normal while a
               press that suddenly rolls over is not.

Single hard spikes (up to 4 g) and brief weightless moments happen in normal sets
(bumping the thigh, a fast turnaround), so they are NOT triggers on their own.
"""
from __future__ import annotations

import math
from collections import deque


class AnomalyMonitor:
    def __init__(self, free_fall_acc: float = 2.0, free_fall_s: float = 0.2,
                 tumble_rad_s: float = 8.0, tilt_margin_deg: float = 45.0,
                 tilt_hold_s: float = 1.0, learn_s: float = 8.0, gravity_window_s: float = 0.5,
                 env_lag_s: float = 2.0):
        self.free_fall_acc = free_fall_acc
        self.free_fall_s = free_fall_s
        self.tumble_rad_s = tumble_rad_s
        self.tilt_margin_deg = tilt_margin_deg
        self.tilt_hold_s = tilt_hold_s
        self.learn_s = learn_s                  # don't judge tilt until the set is this old
        self.gravity_window_s = gravity_window_s
        # the envelope only includes tilts at least this old, so a sudden new orientation
        # stands out instead of smoothly growing the envelope
        self.env_lag_s = env_lag_s
        self._recent: deque = deque()           # (t, tilt) not yet old enough for the envelope
        self.reason: str | None = None
        self.onset_t: float | None = None       # when the anomaly started
        self._t0: float | None = None
        self._ref: tuple | None = None          # gravity direction at the start of the set
        self._env_deg = 0.0                     # largest tilt from _ref seen so far
        self._win: deque = deque()              # (t, acc) for the gravity estimate
        self._sum = [0.0, 0.0, 0.0]
        self._fall_start: float | None = None
        self._tilt_start: float | None = None

    @property
    def triggered(self) -> bool:
        return self.reason is not None

    def _trigger(self, reason: str, onset: float) -> str:
        self.reason, self.onset_t = reason, onset
        return reason

    def update(self, t: float, acc, gyr) -> str | None:
        """Feed one sample. Returns a reason string the first time an anomaly is found."""
        if self.reason is not None:
            return None
        if self._t0 is None:
            self._t0 = t
        a = math.sqrt(acc[0] ** 2 + acc[1] ** 2 + acc[2] ** 2)
        g = math.sqrt(gyr[0] ** 2 + gyr[1] ** 2 + gyr[2] ** 2)

        # free fall
        if a < self.free_fall_acc:
            if self._fall_start is None:
                self._fall_start = t
            elif t - self._fall_start >= self.free_fall_s:
                return self._trigger(f"free fall for {t - self._fall_start:.2f} s (weight dropped?)",
                                     self._fall_start)
        else:
            self._fall_start = None

        # tumbling
        if g > self.tumble_rad_s:
            return self._trigger(f"rotating at {math.degrees(g):.0f} deg/s (weight tumbling?)", t)

        # gravity direction: mean acceleration over the last window (rep motion averages out)
        self._win.append((t, (acc[0], acc[1], acc[2])))
        for i in range(3):
            self._sum[i] += acc[i]
        while self._win and t - self._win[0][0] > self.gravity_window_s:
            _, old = self._win.popleft()
            for i in range(3):
                self._sum[i] -= old[i]
        if t - self._win[0][0] < 0.8 * self.gravity_window_s:
            return None
        n = len(self._win)
        gv = [s / n for s in self._sum]
        norm = math.sqrt(sum(x * x for x in gv))
        if norm < 1e-6:
            return None
        gv = [x / norm for x in gv]
        if self._ref is None:
            self._ref = tuple(gv)
            return None
        dot = max(-1.0, min(1.0, sum(gv[i] * self._ref[i] for i in range(3))))
        tilt = math.degrees(math.acos(dot))
        self._recent.append((t, tilt))
        while self._recent and t - self._recent[0][0] > self.env_lag_s:
            _, old = self._recent.popleft()
            if old > self._env_deg:
                self._env_deg = old

        if t - self._t0 >= self.learn_s and tilt > self._env_deg + self.tilt_margin_deg:
            if self._tilt_start is None:
                self._tilt_start = t
            elif t - self._tilt_start >= self.tilt_hold_s:
                return self._trigger(f"tilted {tilt:.0f} deg from the start, beyond the "
                                     f"{self._env_deg:.0f} deg seen during the set (weight set down "
                                     "or flipped?)", self._tilt_start)
        else:
            self._tilt_start = None
        return None
