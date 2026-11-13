#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import numpy as np

def time_scaling(T, dt):
    if T<=0 or dt<=0:
        raise ValueError("Duration T and dt are not positive")
    t = np.arange(0, T + dt/2, dt)
    x = t/T
    s = 10*x**3 - 15*x**4 + 6*x**5
    return t, s

def linear(P0, Pf, T, dt):
    t, s = time_scaling(T, dt)
    P0 = np.array(P0, dtype=float)
    Pf = np.array(Pf, dtype=float)
    P = P0 + s[:, None]*(Pf - P0)
    return t, P

def circular(R, C, rev, T, dt):
    t, s = time_scaling(T, dt)
    C = np.array(C, dtype=float)
    th = 2*np.pi*rev*s
    x = C[0] + R*np.cos(th)
    y = C[1] + R*np.sin(th)
    z = np.full_like(t, C[2])
    P = np.column_stack((x, y, z))
    return t, P

def helical(R, h, C, rev, T, dt):
    t, s = time_scaling(T, dt)
    C = np.array(C, dtype=float)
    th = 2*np.pi*rev*s
    x = C[0] + R*np.cos(th)
    y = C[1] + R*np.sin(th)
    z = C[2] + h*s
    P = np.column_stack((x, y, z))
    return t, P
