"""Single-axis equivalent of Team 3 actuators.update_gimbal, in radians."""
from math import copysign, expm1, radians

TAU = 0.05
RATE = radians(20)


def advance(angle, request, limit, dt):
    error = min(limit, max(-limit, request)) - angle
    # Travel at the rate limit until the remaining error is RATE * TAU.
    linear = min(dt, max(0., abs(error) / RATE - TAU))
    distance = RATE * linear
    distance += (abs(error) - distance) * -expm1(-(dt - linear) / TAU)
    return angle + copysign(distance, error)
