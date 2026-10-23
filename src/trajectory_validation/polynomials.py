import math

import numpy as np
from numpy.polynomial import polynomial as poly


# use normalized segment time to avoid powers of short durations
def coefficients(q0, v0, a0, q1, v1, a1, duration):
    c0 = np.array(q0, dtype=float, copy=True)
    c1 = duration * v0
    c2 = 0.5 * duration ** 2 * a0
    displacement = q1 - c0 - c1 - c2
    velocity = duration * v1 - c1 - 2.0 * c2
    acceleration = duration ** 2 * a1 - 2.0 * c2
    return np.array([
        c0, c1, c2,
        10.0 * displacement - 4.0 * velocity + 0.5 * acceleration,
        -15.0 * displacement + 7.0 * velocity - acceleration,
        6.0 * displacement - 3.0 * velocity + 0.5 * acceleration,
    ])


# differentiate analytically with respect to seconds
def derivative(coefficients, duration, order):
    return poly.polyder(coefficients, m=order, axis=0) / duration ** order


# isolate real roots through derivative partitions and bisection
def roots(coefficients, lower=0.0, upper=1.0):
    c = np.array(coefficients, dtype=float, copy=True)
    while len(c) > 1 and c[-1] == 0.0:
        c = c[:-1]
    scale = np.max(np.abs(c))
    if len(c) <= 1 or scale == 0.0:
        return []
    c /= scale
    critical = roots(poly.polyder(c), lower, upper)
    partition = sorted(set([lower, *critical, upper]))
    result = []
    # retain near-tangent candidates as conservative extra evaluations
    for point in partition:
        if abs(poly.polyval(point, c)) <= 1e-12 * len(c):
            result.append(point)
    for left, right in zip(partition[:-1], partition[1:]):
        fl = poly.polyval(left, c)
        fr = poly.polyval(right, c)
        if (fl < 0.0 < fr) or (fr < 0.0 < fl):
            for _ in range(80):
                middle = (left + right) / 2.0
                fm = poly.polyval(middle, c)
                if right - left <= 1e-13:
                    break
                if (fl < 0.0 < fm) or (fm < 0.0 < fl):
                    right = middle
                elif fm == 0.0:
                    left = right = middle
                    break
                else:
                    left, fl = middle, fm
            result.append((left + right) / 2.0)
    return sorted(set(point for point in result if lower <= point <= upper))


# include both ends and every interior stationary candidate
def extrema(c, duration, order, joint, lower=0.0, upper=1.0):
    values = derivative(c, duration, order)[:, joint]
    stationary = poly.polyder(values)
    points = sorted(set([lower, upper, *roots(stationary, lower, upper)]))
    return [(u, float(poly.polyval(u, values))) for u in points]


# mirror the existing duration serialization without creating a ros message
def serialized_times(times):
    result = []
    for value in times:
        seconds = math.floor(float(value))
        nanoseconds = round((float(value) - seconds) * 1_000_000_000)
        total = seconds * 1_000_000_000 + nanoseconds
        if not 0 <= total <= 2_147_483_647 * 1_000_000_000 + 999_999_999:
            raise ValueError("time exceeds the nonnegative ROS Duration range")
        result.append(total)
    return result
