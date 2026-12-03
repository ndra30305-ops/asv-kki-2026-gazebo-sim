"""Pure-pursuit untuk jalur rapat (tanpa ROS, jadi bisa dites offline)."""
import math
import numpy as np


class PurePursuit:
    def __init__(self, path, lookahead=1.5, v_max=0.8, w_max=1.5, wheelbase=0.5):
        self.path, self.L, self.v_max, self.w_max, self.wb = path, lookahead, v_max, w_max, wheelbase
        self.idx = 0

    def progress(self):
        return self.idx / max(1, len(self.path) - 1)

    def step(self, x, y, yaw, v_scale=1.0):
        n = len(self.path)
        hi = min(n, self.idx + 80)
        d = np.hypot(self.path[self.idx:hi, 0] - x, self.path[self.idx:hi, 1] - y)
        self.idx += int(np.argmin(d))
        j = self.idx
        while j < n - 1 and math.hypot(*(self.path[j] - (x, y))) < self.L:
            j += 1
        tx, ty = self.path[j]
        alpha = math.atan2(ty - y, tx - x) - yaw
        alpha = math.atan2(math.sin(alpha), math.cos(alpha))
        v = self.v_max * v_scale * max(0.25, math.cos(alpha) ** 2)
        w = max(-self.w_max, min(self.w_max, 2.0 * v * math.sin(alpha) / self.L))
        return v, w
