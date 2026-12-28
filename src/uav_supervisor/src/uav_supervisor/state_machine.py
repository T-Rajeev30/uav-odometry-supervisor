"""INITIALIZING -> TRACKING <-> DEGRADED <-> LOST. Pure function of time and flags."""

INITIALIZING, TRACKING, DEGRADED, LOST = "INITIALIZING", "TRACKING", "DEGRADED", "LOST"


class TrackingStateMachine(object):
    def __init__(self, cfg):
        self.c = cfg["state_machine"]
        self.state = INITIALIZING
        self._since = {}

    def _held(self, name, condition, t, hold):
        """True once `condition` has been continuously true for `hold` seconds."""
        if not condition:
            self._since.pop(name, None)
            return False
        return t - self._since.setdefault(name, t) >= hold

    def update(self, t, ready, localised, impaired):
        """ready      every start-up stream is healthy
        localised  the odometry we hand out can be trusted
        impaired   any source is faulted, silent or on probation"""
        c = self.c
        ready_held = self._held("ready", ready, t, c["init_hold_s"])
        lost_held = self._held("lost", not localised, t, c["lost_after_s"])
        found_held = self._held("found", localised, t, c["lost_exit_s"])
        clear_held = self._held("clear", localised and not impaired, t, c["tracking_hold_s"])

        if self.state == INITIALIZING:
            if ready_held:
                self.state = TRACKING
        elif self.state == TRACKING:
            if impaired or not localised:
                self.state = DEGRADED
        elif self.state == DEGRADED:
            if lost_held:
                self.state = LOST
            elif clear_held:
                self.state = TRACKING
        elif self.state == LOST:
            if found_held:
                self.state = DEGRADED          # never straight back to TRACKING
                self._since.pop("clear", None)
        return self.state
