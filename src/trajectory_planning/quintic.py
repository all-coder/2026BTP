import numpy as np

from trajectory_planning.lspb import _sample_times, _vector


# evaluate the existing quintic law and its analytical time derivatives
def time_scaling(t, duration):
    duration = float(duration)
    t = np.asarray(t, dtype=float)
    if not np.isfinite(duration) or duration <= 0.0:
        raise ValueError("duration must be greater than zero.")
    if not np.all(np.isfinite(t)) or np.any(t < 0.0) or np.any(t > duration):
        raise ValueError("time samples must be finite and within the duration.")
    u = t / duration
    v = np.minimum(u, 1.0 - u)
    blend = v ** 3 * (10.0 + v * (-15.0 + 6.0 * v))
    s = np.where(u <= 0.5, blend, 1.0 - blend)
    sd = 30.0 * u ** 2 * (1.0 - u) ** 2 / duration
    sdd = 60.0 * u * (1.0 - u) * (1.0 - 2.0 * u) / duration ** 2
    sddd = 60.0 * (1.0 - 6.0 * u + 6.0 * u ** 2) / duration ** 3
    return s, sd, sdd, sddd


def plan(q0, qf, duration, dt):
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

    t = _sample_times(duration, dt)
    delta = qf - q0
    s, sd, sdd, sddd = (values[:, None] for values in time_scaling(t, duration))

    q = q0 + s * delta
    q[0] = q0
    q[-1] = qf

    return {
        "t": t,
        "q": q,
        "qd": sd * delta,
        "qdd": sdd * delta,
        "qddd": sddd * delta,
    }


# include compulsory waypoint times independently of the requested sample interval
def sample_path(spline, parameters, duration, dt):
    from trajectory_validation.polynomials import serialized_times

    duration, dt = float(duration), float(dt)
    if not np.isfinite(dt) or dt <= 0.0:
        raise ValueError("dt must be positive and finite")
    time_scaling([0.0], duration)
    parameters = np.asarray(parameters, dtype=float)
    if (parameters.ndim != 1 or len(parameters) < 2 or not np.all(np.isfinite(parameters))
            or parameters[0] != 0.0 or parameters[-1] != 1.0 or np.any(np.diff(parameters) <= 0.0)):
        raise ValueError("path parameters must strictly increase from zero to one")
    lower = np.zeros_like(parameters)
    upper = np.ones_like(parameters)
    for _ in range(64):
        middle = (lower + upper) / 2.0
        progress = time_scaling(middle, 1.0)[0]
        lower = np.where(progress < parameters, middle, lower)
        upper = np.where(progress >= parameters, middle, upper)
    waypoint_times = duration * (lower + upper) / 2.0
    waypoint_times[0], waypoint_times[-1] = 0.0, duration
    waypoint_ns = serialized_times(waypoint_times)
    if any(b <= a for a, b in zip(waypoint_ns[:-1], waypoint_ns[1:])):
        raise ValueError("compulsory waypoint times collapse at nanosecond precision.")

    # distribute samples within each interval to avoid almost coincident timestamps
    intervals = [np.linspace(a, b, max(2, int(np.ceil((b - a) / dt))) + 1)[:-1]
                 for a, b in zip(waypoint_times[:-1], waypoint_times[1:])]
    t = np.concatenate([*intervals, [duration]])
    ns = serialized_times(t)
    if any(b <= a for a, b in zip(ns[:-1], ns[1:])):
        raise ValueError("trajectory samples collapse at nanosecond precision")
    indices = np.searchsorted(t, waypoint_times)
    s, sd, sdd, sddd = time_scaling(t, duration)
    if not np.allclose(s[indices], parameters, rtol=0.0, atol=2e-14):
        raise ValueError("could not invert quintic waypoint times accurately.")
    s[indices] = parameters

    # apply the chain rule without further ik or numerical differentiation
    first = spline.derivative(1)(s)
    second = spline.derivative(2)(s)
    third = spline.derivative(3)(s)
    return {
        "t": t,
        "q": spline(s),
        "qd": first * sd[:, None],
        "qdd": second * sd[:, None] ** 2 + first * sdd[:, None],
        "qddd": third * sd[:, None] ** 3
        + 3.0 * second * (sd * sdd)[:, None] + first * sddd[:, None],
        "waypoint_indices": indices,
        "path_s": s,
    }
