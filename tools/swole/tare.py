"""Live check of the starting hold ("tare") while recording.

The analyzer needs the weight held still for a few seconds before the first rep to
measure gravity and gyro bias. TareMonitor watches the samples as they stream in and
restarts the countdown whenever the weight moves, so the lifter is only told GO after
a genuinely still hold. Hand tremor (shaking in place) is allowed - the limits match
what the analyzer accepts as a still start (see PipelineParams.init_max_acc_std).
"""
from __future__ import annotations

import math
from collections import deque


class TareMonitor:
    COUNTING = "counting"
    MOVED = "moved"        # movement ended a hold that had been going for a while
    DONE = "done"

    def __init__(self, hold_s: float = 3.0, window_s: float = 0.25,
                 acc_std_max: float = 0.3, acc_dev_max: float = 1.0, gyr_dev_max: float = 0.3,
                 announce_after_s: float = 0.3):
        self.hold_s = hold_s
        self.window_s = window_s
        # Accel is judged per axis, not by magnitude: turning the weight tilts gravity
        # across the axes even though |a| stays 9.8; shaking in place only jiggles it.
        self.acc_std_max = acc_std_max      # m/s^2 per axis over window_s: tremor stays below
        self.acc_dev_max = acc_dev_max      # m/s^2 per axis from the hold's mean (~6 deg tilt)
        self.gyr_dev_max = gyr_dev_max      # rad/s (~17 deg/s): rotating the weight is movement
        self.announce_after_s = announce_after_s
        self.done = False
        self.resets = 0
        # gyro reading of a still sensor (its bias), learned from the first hold that lasts
        # 0.5 s and kept across restarts - otherwise a restart that happens mid-rotation
        # would learn the rotation as "still"
        self._g_ref: list[float] | None = None
        self._restart(None)

    def _restart(self, t: float | None) -> None:
        self.start_t = t
        self._win: deque[tuple[float, tuple]] = deque()   # (t, acc) over the last window_s
        self._n = 0
        self._sum_a = [0.0, 0.0, 0.0]
        self._sum_g = [0.0, 0.0, 0.0]

    def elapsed(self, t: float) -> float:
        return 0.0 if self.start_t is None else t - self.start_t

    def update(self, t: float, acc, gyr) -> str:
        """Feed one sample (t in s, acc in m/s^2, gyr in rad/s). Returns the state."""
        if self.done:
            return self.DONE
        if self.start_t is None:
            self.start_t = t
        a = (float(acc[0]), float(acc[1]), float(acc[2]))

        moved = False
        if self._n >= 20:   # compare with the hold so far once there's a baseline
            da = max(abs(a[i] - self._sum_a[i] / self._n) for i in range(3))
            g_ref = self._g_ref or [x / self._n for x in self._sum_g]
            dg = math.sqrt(sum((gyr[i] - g_ref[i]) ** 2 for i in range(3)))
            moved = da > self.acc_dev_max or dg > self.gyr_dev_max
        self._win.append((t, a))
        while self._win and t - self._win[0][0] > self.window_s:
            self._win.popleft()
        if not moved and len(self._win) >= 10:
            for i in range(3):
                vals = [v[i] for _, v in self._win]
                m = sum(vals) / len(vals)
                if math.sqrt(sum((x - m) ** 2 for x in vals) / len(vals)) > self.acc_std_max:
                    moved = True
                    break

        if moved:
            was = self.elapsed(t)
            self.resets += 1
            self._restart(t)
            return self.MOVED if was >= self.announce_after_s else self.COUNTING

        self._n += 1
        for i in range(3):
            self._sum_a[i] += a[i]
            self._sum_g[i] += gyr[i]
        if self._g_ref is None and t - self.start_t >= 0.5:
            self._g_ref = [x / self._n for x in self._sum_g]
        if t - self.start_t >= self.hold_s:
            self.done = True
            return self.DONE
        return self.COUNTING
