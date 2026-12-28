"""Small geometry helpers. Plain math, since the IMU path runs at 300 Hz."""
import math
from bisect import bisect_left

G = 9.80665


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def finite(*values):
    return all(math.isfinite(v) for v in values)


def quat_ok(q):
    return finite(*q) and abs(math.sqrt(sum(c * c for c in q)) - 1.0) < 0.05


def quat_to_rpy(q):
    x, y, z, w = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def rotate_xy(q, v):
    """Horizontal part of R(q) * v."""
    x, y, z, w = q
    return ((1 - 2 * (y * y + z * z)) * v[0] + 2 * (x * y - w * z) * v[1] + 2 * (x * z + w * y) * v[2],
            2 * (x * y + w * z) * v[0] + (1 - 2 * (x * x + z * z)) * v[1] + 2 * (y * z - w * x) * v[2])


def rot2(angle, x, y):
    c, s = math.cos(angle), math.sin(angle)
    return c * x - s * y, s * x + c * y


def confidence(residual, limit):
    """1 while the residual is under half its limit, then linear to 0 at the limit."""
    return max(0.0, min(1.0, 2.0 * (1.0 - abs(residual) / limit)))


class History(object):
    """Time-stamped tuples with linear interpolation. Streams are asynchronous, so
    every cross-check looks both sides up at the same stamp instead of using 'latest'."""

    def __init__(self, keep_s, max_gap):
        self.keep_s, self.max_gap = keep_s, max_gap
        self.t, self.v = [], []

    def add(self, t, value):
        if self.t and t <= self.t[-1]:
            return
        self.t.append(t)
        self.v.append(tuple(value))
        if len(self.t) > 64 and self.t[0] < t - 2 * self.keep_s:
            cut = bisect_left(self.t, t - self.keep_s)
            del self.t[:cut], self.v[:cut]

    def clear(self):
        self.t, self.v = [], []

    def at(self, t):
        """Interpolated value, or None if t is not bracketed closely enough."""
        if not self.t:
            return None
        i = bisect_left(self.t, t)
        if i == len(self.t):
            return self.v[-1] if t - self.t[-1] <= self.max_gap else None
        if self.t[i] == t:
            return self.v[i]
        if i == 0 or self.t[i] - self.t[i - 1] > self.max_gap:
            return None
        f = (t - self.t[i - 1]) / (self.t[i] - self.t[i - 1])
        return tuple(a + f * (b - a) for a, b in zip(self.v[i - 1], self.v[i]))

    def delta(self, t, window):
        a, b = self.at(t - window), self.at(t)
        return None if a is None or b is None else tuple(q - p for p, q in zip(a, b))

    def since(self, t0, t1):
        return self.v[bisect_left(self.t, t0):bisect_left(self.t, t1)]
