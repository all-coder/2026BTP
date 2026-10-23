import numpy as np

from trajectory_planning.lspb import _sample_times, _vector


def _basis_values(value, knots, degree):
    basis = np.zeros(len(knots) - 1, dtype=float)

    for index in range(len(basis)):
        if knots[index] <= value < knots[index + 1] or (
            value == knots[-1] and knots[index] < knots[index + 1] == value
        ):
            basis[index] = 1.0

    # use the left limit at the final knot
    for order in range(1, degree + 1):
        count = len(basis) - 1
        next_basis = np.zeros(count, dtype=float)

        for index in range(count):
            left_denominator = knots[index + order] - knots[index]
            right_denominator = (
                knots[index + order + 1] - knots[index + 1]
            )

            if left_denominator > 0.0:
                left = (value - knots[index]) / left_denominator
                next_basis[index] += left * basis[index]

            if right_denominator > 0.0:
                right = (
                    knots[index + order + 1] - value
                ) / right_denominator
                next_basis[index] += right * basis[index + 1]

        basis = next_basis

    return basis


def plan(q0, qf, duration, dt, points=None):
    q0 = _vector(q0, "q0")
    qf = _vector(qf, "qf")

    if q0.shape != qf.shape:
        raise ValueError("q0 and qf must have matching dimensions.")

    duration = float(duration)
    dt = float(dt)

    if not np.isfinite(duration) or duration <= 0.0:
        raise ValueError("duration must be greater than zero.")

    if not np.isfinite(dt) or dt <= 0.0:
        raise ValueError("dt must be greater than zero.")

    # treat optional intermediate values as b-spline control points
    if points is None:
        intermediate = np.empty((0, q0.size), dtype=float)
    else:
        intermediate = np.asarray(points, dtype=float)

        if intermediate.size == 0:
            intermediate = np.empty((0, q0.size), dtype=float)
        elif intermediate.ndim == 1:
            intermediate = intermediate.reshape(1, -1)

        if intermediate.ndim != 2 or intermediate.shape[1] != q0.size:
            raise ValueError("control points must match the q0 dimensions.")

        if not np.all(np.isfinite(intermediate)):
            raise ValueError("control points must contain only finite values.")

    # three endpoint controls give zero velocity and acceleration
    controls = np.vstack((q0, q0, q0, intermediate, qf, qf, qf))
    degree = 3
    interior_count = len(controls) - degree - 1

    if interior_count > 0:
        interior = np.arange(1, interior_count + 1, dtype=float)
        interior /= interior_count + 1
    else:
        interior = np.empty(0, dtype=float)

    knots = np.concatenate((
        np.zeros(degree + 1),
        interior,
        np.ones(degree + 1),
    ))

    # derivative control polygons avoid cancellation of repeated endpoint values
    first_controls = degree * np.diff(controls, axis=0) / (
        knots[degree + 1:-1] - knots[1:-degree - 1]
    )[:, None]
    second_controls = (degree - 1) * np.diff(first_controls, axis=0) / (
        knots[degree + 1:-2] - knots[2:-degree - 1]
    )[:, None]

    t = _sample_times(duration, dt)
    q = np.empty((t.size, q0.size), dtype=float)
    qd = np.empty_like(q)
    qdd = np.empty_like(q)

    # evaluate the clamped cubic b-spline over normalized time
    for sample, sample_time in enumerate(t):
        value = sample_time / duration

        basis = _basis_values(value, knots, degree)
        first = _basis_values(value, knots[1:-1], degree - 1)
        second = _basis_values(value, knots[2:-2], degree - 2)
        q[sample] = basis @ controls
        qd[sample] = (first @ first_controls) / duration
        qdd[sample] = (second @ second_controls) / duration / duration

    return {
        "t": t,
        "q": q,
        "qd": qd,
        "qdd": qdd,
    }
