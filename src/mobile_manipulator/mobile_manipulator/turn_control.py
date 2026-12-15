"""Heading feedback and limits for the differential drive."""

from math import atan2, cos, hypot, radians, sin


def angle_error(target, heading):
    delta = target - heading
    return atan2(sin(delta), cos(delta))


class TurnLimitError(Exception):
    """Stop the mission without retrying the same navigation goal."""


class TurnGuard:
    """Allow a U-turn, but cancel a full spin or repeated oscillation."""

    def __init__(self, heading):
        self.last = heading
        self.anchor = None
        self.travel = 0.0

    def update(self, heading, position=None):
        if position is not None:
            if (self.anchor is None or
                    hypot(position.x-self.anchor.x, position.y-self.anchor.y) >= 0.12):
                self.anchor = position
                self.travel = 0.0
        self.travel += abs(angle_error(heading, self.last))
        self.last = heading
        if self.travel > radians(210):
            raise TurnLimitError('Turn limit reached without translation')
