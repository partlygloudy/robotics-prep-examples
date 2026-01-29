"""Common math utilities used throughout the stack"""

from math import pi


def bound_angle(angle):
    """Bounds an angle to the range [-pi, pi]."""
    while angle > pi:
        angle -= 2 * pi
    while angle < -pi:
        angle += 2 * pi
    return angle