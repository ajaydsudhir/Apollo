"""
Human-stop logic: decide when a detected person is close enough to halt the robot.

Pure Python (no ROS imports) so it can be unit tested without a robot.
"""

from typing import Optional


def in_stop_zone(bearing: float, distance: Optional[float],
                 corridor_half_angle: float, stop_distance: float) -> bool:
    """
    Return True if a person is inside the forward stop corridor.

    bearing is the angle from the camera axis in radians. A missing depth
    reading counts as inside the zone, so the robot fails safe.
    """
    if abs(bearing) > corridor_half_angle:
        return False
    return distance is None or distance <= stop_distance


class StopController:
    """Latch the stop while a person is in the zone, then hold for hold_time seconds."""

    def __init__(self, hold_time: float):
        """Create a controller that releases hold_time seconds after the last zone sighting."""
        self._hold_time = hold_time
        self._last_seen: Optional[float] = None

    def observe(self, now: float, in_zone: bool) -> None:
        """Record a frame. Only frames with a person in the zone refresh the hold timer."""
        if in_zone:
            self._last_seen = now

    def stopped(self, now: float) -> bool:
        """Return True if the robot must hold still at time now."""
        return self._last_seen is not None and now - self._last_seen <= self._hold_time
