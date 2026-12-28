"""Health levels, the hysteresis latch every stream uses, and stream timing."""
from collections import deque

HEALTHY, DEGRADED, FAULTY, DEAD = "HEALTHY", "DEGRADED", "FAULTY", "DEAD"
_ORDER = {HEALTHY: 0, DEGRADED: 1, FAULTY: 2, DEAD: 3}
OK, WARN, BAD = 0, 1, 2


def worst(*levels):
    return max(levels, key=_ORDER.get)


class HealthLatch(object):
    """Quick to distrust, slow to trust.

    level    what we report.
    trusted  whether the data may be used. A WARN lowers the level but keeps the
             stream trusted; `fault_n` consecutive BAD results, or silence, revoke
             trust. Trust returns only after recover_s of clean data that also
             contains recover_n samples, so one good message is never enough.
    """

    def __init__(self, fault_n, recover_s, recover_n):
        self.fault_n, self.recover_s, self.recover_n = fault_n, recover_s, recover_n
        self.level, self.trusted = DEAD, False
        self.bad_run = 0
        self.good_since, self.good_n = None, 0
        self.extra_hold = 0.0

    def update(self, t, severity):
        if severity == OK:
            self.bad_run = 0
            if self.good_since is None:
                self.good_since, self.good_n = t, 0
            self.good_n += 1
            if self.level == DEAD:
                self.level = DEGRADED        # talking again, still on probation
            if (self.level != HEALTHY and self.good_n >= self.recover_n
                    and t - self.good_since >= self.recover_s + self.extra_hold):
                self.level, self.trusted, self.extra_hold = HEALTHY, True, 0.0
            return
        self.good_since = None
        if severity == BAD:
            self.bad_run += 1
            if self.bad_run >= self.fault_n:
                self.level, self.trusted = FAULTY, False
                return
        if self.level in (HEALTHY, DEAD):
            self.level = DEGRADED

    def kill(self):
        self.level, self.trusted = DEAD, False
        self.good_since, self.bad_run = None, 0


class StreamTiming(object):
    """Silence, latency and message rate of one stream."""

    def __init__(self, cfg, persist_s):
        self.cfg, self.persist_s = cfg, persist_s
        self.last_arrival = None
        self.latency = 0.0
        self.arrivals = deque()
        self.problem_since = None

    def on_message(self, stamp, now):
        """Returns WARN when latency or rate has been abnormal for persist_s."""
        first = self.last_arrival is None or now - self.last_arrival > self.cfg["dead_s"]
        self.latency = now - stamp
        self.last_arrival = now
        if first:
            self.arrivals.clear()
            self.problem_since = None
        self.arrivals.append(now)
        while self.arrivals[0] < now - 2.0:
            self.arrivals.popleft()
        span = now - self.arrivals[0]
        slow = span > 1.5 and (len(self.arrivals) - 1) / span < self.cfg["min_hz"]
        if not (slow or self.latency > self.cfg["late_s"]):
            self.problem_since = None
            return OK
        if self.problem_since is None:
            self.problem_since = now
        return WARN if now - self.problem_since >= self.persist_s else OK

    def silent(self, now):
        return self.last_arrival is None or now - self.last_arrival > self.cfg["dead_s"]


class Monitor(object):
    """Common part of all stream monitors: timing, latch, confidence, last reason."""

    def __init__(self, name, cfg):
        s = cfg["streams"][name]
        self.name, self.cfg = name, cfg
        self.timing = StreamTiming(s, cfg["warn_persist_s"])
        self.latch = HealthLatch(s["fault_n"], s["recover_s"], s["recover_n"])
        self.score, self.reason = 0.0, "no data"
        self.passing = False                   # the latest message itself was acceptable

    def finish(self, now, stamp, severity, score, reason):
        timing = self.timing.on_message(stamp, now)
        if timing > severity:
            severity, reason, score = timing, "late or slow", min(score, 0.5)
        self.latch.update(now, severity)
        self.passing = severity != BAD
        # drop at once, climb back gradually
        self.score = score if score < self.score else self.score + 0.1 * (score - self.score)
        self.reason = reason if severity != OK else ("" if self.latch.level == HEALTHY else self.reason)
        return severity

    def check_silence(self, now):
        if self.timing.silent(now) and self.latch.level != DEAD:
            self.latch.kill()
            self.score, self.reason = 0.0, "no data"

    @property
    def level(self):
        return self.latch.level

    @property
    def trusted(self):
        return self.latch.trusted
