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


def plan(q0, qf, duration, dt, blend_time=None, acceleration=None):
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

    if blend_time is not None and acceleration is not None:
        raise ValueError("choose blend_time or acceleration, not both.")

    delta = qf - q0
    dimensions = q0.size

    # choose the blend duration from craig's quadratic relation
    if acceleration is not None:
        acceleration = np.asarray(acceleration, dtype=float)

        if acceleration.ndim == 0:
            acceleration = np.full(dimensions, float(acceleration))

        if acceleration.shape != q0.shape:
            raise ValueError("acceleration must be scalar or match q0.")

        if not np.all(np.isfinite(acceleration)) or np.any(acceleration <= 0.0):
            raise ValueError("acceleration must contain positive finite values.")

        required = 4.0 * np.abs(delta) / (duration * duration)

        if np.any(acceleration + 1e-12 < required):
            raise ValueError("acceleration is too small for the requested move.")

        blend = np.full(dimensions, duration / 2.0)
        moving = np.abs(delta) > 0.0
        discriminant = (
            duration * duration
            - 4.0 * np.abs(delta[moving]) / acceleration[moving]
        )
        blend[moving] = 0.5 * (
            duration - np.sqrt(np.maximum(0.0, discriminant))
        )
    else:
        if blend_time is None:
            blend_time = duration / 4.0

        blend = np.asarray(blend_time, dtype=float)

        if blend.ndim == 0:
            blend = np.full(dimensions, float(blend))

        if blend.shape != q0.shape:
            raise ValueError("blend_time must be scalar or match q0.")

        if (
            not np.all(np.isfinite(blend))
            or np.any(blend <= 0.0)
            or np.any(blend > duration / 2.0)
        ):
            raise ValueError("blend_time must be in (0, duration / 2].")

    acceleration_values = delta / (blend * (duration - blend))
    velocity_values = acceleration_values * blend

    t = _sample_times(duration, dt)
    q = np.empty((t.size, dimensions), dtype=float)
    qd = np.empty_like(q)
    qdd = np.empty_like(q)

    # evaluate the acceleration, linear, and deceleration sections
    for sample, sample_time in enumerate(t):
        for joint in range(dimensions):
            tb = blend[joint]
            acc = acceleration_values[joint]
            velocity = velocity_values[joint]

            if sample_time < tb:
                q[sample, joint] = (
                    q0[joint] + 0.5 * acc * sample_time * sample_time
                )
                qd[sample, joint] = acc * sample_time
                qdd[sample, joint] = acc
            elif sample_time <= duration - tb:
                q[sample, joint] = (
                    q0[joint]
                    + 0.5 * acc * tb * tb
                    + velocity * (sample_time - tb)
                )
                qd[sample, joint] = velocity
                qdd[sample, joint] = 0.0
            else:
                remaining = duration - sample_time
                q[sample, joint] = (
                    qf[joint] - 0.5 * acc * remaining * remaining
                )
                qd[sample, joint] = acc * remaining
                qdd[sample, joint] = -acc

    q[-1] = qf
    qd[-1] = 0.0

    return {
        "t": t,
        "q": q,
        "qd": qd,
        "qdd": qdd,
    }
