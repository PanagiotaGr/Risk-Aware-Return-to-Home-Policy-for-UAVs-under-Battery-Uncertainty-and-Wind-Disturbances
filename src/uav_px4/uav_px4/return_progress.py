"""Ordered simulation-only home return evidence checks."""

import math


class ReturnProgress:
    """Track ordered outbound, direct-return, RTL and near-home disarm events."""

    def __init__(self):
        self.outbound = False
        self.direct_return = False
        self.rtl = False
        self.home_disarmed = False

    def state(self, north, east, up, armed):
        """Observe finite home-relative position and arming state."""
        if not all(math.isfinite(v) for v in (north, east, up)):
            return
        distance = math.hypot(north, east)
        if armed and distance >= 10.0 and up >= 2.0:
            self.outbound = True
        if self.rtl and not armed and distance <= 5.0 and abs(up) <= 1.5:
            self.home_disarmed = True

    def action(self, action):
        """Require direct return after an observed outbound leg."""
        if self.outbound and action == 'RETURN_HOME_DIRECT':
            self.direct_return = True

    def mode(self, mode):
        """Require native PX4 RTL after the supervisor decision."""
        if self.direct_return and mode == 'AUTO_RTL':
            self.rtl = True
