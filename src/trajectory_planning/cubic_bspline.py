import numpy as np


def _vector(values, name):
    values = np.asarray(values, dtype=float)

    if values.ndim == 0:
        values = values.reshape(1)

    if values.ndim != 1 or values.size == 0:
        raise ValueError(f"{name} must be a non-empty vector.")

    if not np.all(np.isfinite(values)):
        raise ValueError(f"{name} must contain only finite values.")

    return values


def _sample_times(duration, dt):
    t = np.arange(0.0, duration, dt, dtype=float)
    return np.append(t, duration)


def _basis_values(value, knots, degree):
    basis = np.zeros(len(knots) - 1, dtype=float)
    first = np.zeros_like(basis)
    second = np.zeros_like(basis)

    for index in range(len(basis)):
        if knots[index] <= value < knots[index + 1]:
            basis[index] = 1.0

    # build the cubic basis and its analytic derivatives
    for order in range(1, degree + 1):
        count = len(basis) - 1
        next_basis = np.zeros(count, dtype=float)
        next_first = np.zeros(count, dtype=float)
        next_second = np.zeros(count, dtype=float)

        for index in range(count):
            left_denominator = knots[index + order] - knots[index]
            right_denominator = (
                knots[index + order + 1] - knots[index + 1]
            )

            if left_denominator > 0.0:
                left = (value - knots[index]) / left_denominator
                next_basis[index] += left * basis[index]
                next_first[index] += (
                    basis[index] / left_denominator
                    + left * first[index]
                )
                next_second[index] += (
                    2.0 * first[index] / left_denominator
                    + left * second[index]
                )

            if right_denominator > 0.0:
                right = (
                    knots[index + order + 1] - value
                ) / right_denominator
                next_basis[index] += right * basis[index + 1]
                next_first[index] += (
                    -basis[index + 1] / right_denominator
                    + right * first[index + 1]
                )
                next_second[index] += (
                    -2.0 * first[index + 1] / right_denominator
                    + right * second[index + 1]
                )

        basis = next_basis
        first = next_first
        second = next_second

    return basis, first, second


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

    # repeat endpoint controls to start and finish at rest
    controls = np.vstack((q0, q0, intermediate, qf, qf))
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

    t = _sample_times(duration, dt)
    q = np.empty((t.size, q0.size), dtype=float)
    qd = np.empty_like(q)
    qdd = np.empty_like(q)

    # evaluate the clamped cubic b-spline over normalized time
    for sample, sample_time in enumerate(t):
        value = sample_time / duration

        if value == 1.0:
            value = np.nextafter(1.0, 0.0)

        basis, first, second = _basis_values(value, knots, degree)
        q[sample] = basis @ controls
        qd[sample] = (first @ controls) / duration
        qdd[sample] = (second @ controls) / (duration * duration)

    q[0] = q0
    q[-1] = qf
    qd[0] = 0.0
    qd[-1] = 0.0

    return {
        "t": t,
        "q": q,
        "qd": qd,
        "qdd": qdd,
    }
