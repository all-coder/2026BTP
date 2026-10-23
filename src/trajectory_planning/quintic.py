import numpy as np

from trajectory_planning.lspb import _sample_times, _vector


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
    u = (t / duration)[:, None]
    delta = qf - q0

    # craig's rest-to-rest quintic, evaluated symmetrically near the endpoints
    v = np.minimum(u, 1.0 - u)
    blend = v ** 3 * (10.0 + v * (-15.0 + 6.0 * v))
    s = np.where(u <= 0.5, blend, 1.0 - blend)
    sd = 30.0 * u ** 2 * (1.0 - u) ** 2 / duration
    sdd = 60.0 * u * (1.0 - u) * (1.0 - 2.0 * u) / duration / duration

    q = q0 + s * delta
    q[0] = q0
    q[-1] = qf

    return {
        "t": t,
        "q": q,
        "qd": sd * delta,
        "qdd": sdd * delta,
    }
