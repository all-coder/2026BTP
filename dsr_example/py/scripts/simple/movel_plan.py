#!/usr/bin/env python3
"""
movel_plan.py

Port of movel_plan.m - plans a straight-line Cartesian segment with a
trapezoidal velocity profile (accel -> cruise -> decel).
"""

import numpy as np


def movel_plan(x_target, vel, acc, current_pos, dt=0.005):
    """
    Plan a straight-line segment from current_pos to x_target.

    Parameters
    ----------
    x_target : (3,) array-like - target position (mm)
    vel : float - max speed (mm/s)
    acc : float - max acceleration (mm/s^2)
    current_pos : (3,) array-like - starting position (mm)
    dt : float - time step (s)

    Returns
    -------
    seg : dict with 'type', 'x_start', 'x_end', 'dist', 't_total',
          'peak_vel', 'acc', 'tvec', 'pos', 'vel_mag'
    """
    x0 = np.asarray(current_pos, dtype=float)
    x1 = np.asarray(x_target, dtype=float)

    diff_vec = x1 - x0
    total_dist = np.linalg.norm(diff_vec)

    if total_dist < 1e-9:
        raise ValueError("movel_plan: start == target, nothing to move")

    unit_vec = diff_vec / total_dist

    t_acc = vel / acc
    d_acc = 0.5 * acc * t_acc ** 2

    if 2 * d_acc > total_dist:
        t_acc = np.sqrt(total_dist / acc)
        peak_vel = acc * t_acc
        d_const = 0.0
        t_const = 0.0
    else:
        peak_vel = vel
        d_const = total_dist - 2 * d_acc
        t_const = d_const / vel

    t_total = 2 * t_acc + t_const

    tvec = np.arange(0.0, t_total + dt, dt)
    if tvec[-1] > t_total:
        tvec[-1] = t_total
    N = len(tvec)

    pos = np.zeros((N, 3))
    vel_mag = np.zeros(N)

    for i, ti in enumerate(tvec):
        if ti <= t_acc:
            s = 0.5 * acc * ti ** 2
            v_i = acc * ti
        elif ti <= t_acc + t_const:
            s = d_acc + peak_vel * (ti - t_acc)
            v_i = peak_vel
        else:
            dt_d = ti - (t_acc + t_const)
            s = d_acc + d_const + peak_vel * dt_d - 0.5 * acc * dt_d ** 2
            v_i = peak_vel - acc * dt_d

        s = np.clip(s, 0.0, total_dist)
        pos[i] = x0 + unit_vec * s
        vel_mag[i] = max(0.0, v_i)

    seg = {
        'type': 'movel',
        'x_start': x0,
        'x_end': x1,
        'dist': total_dist,
        't_total': t_total,
        'peak_vel': peak_vel,
        'acc': acc,
        'tvec': tvec,
        'pos': pos,
        'vel_mag': vel_mag,
    }
    return seg


if __name__ == "__main__":
    seg = movel_plan([300.0, 100.0, 50.0], vel=80, acc=50, current_pos=[0.0, 0.0, 0.0])
    print(f"dist={seg['dist']:.2f}mm  t_total={seg['t_total']:.3f}s  "
          f"peak_vel={seg['peak_vel']:.2f}mm/s  samples={len(seg['tvec'])}")
    print("start:", seg['pos'][0], " end:", seg['pos'][-1])
