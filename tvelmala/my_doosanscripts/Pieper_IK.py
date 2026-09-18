#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from my_doosanscripts.Forward_Kinematics import FK
from my_doosanscripts.DH_Table import compute_MDH
import numpy as np

# MDH Parameters (d1,d2,l2,l3 belong to d, while l1 is a)
d1, d2 = 0.1524, 0.0342
l1, l2, l3 = 0.62, 0.5589, 0.1211

# Aquiring Rotation Matrix till q1, q2, q3
def R03_matrix(q1, Q2, Q3):
    T = np.eye(4)
    T = T @ compute_MDH(0,        0,  d1, q1)
    T = T @ compute_MDH(-np.pi/2, 0,  d2, Q2)  # Q2 = q2 - pi/2
    T = T @ compute_MDH(0,        l1, 0,  Q3)  # Q3 = q3 + pi/2
    return T[:3, :3]

# Decoupling Strat
def ik(T_target, branch, tol=1e-9):
    R = T_target[:3, :3]
    p_tar = T_target[:3, 3]
    
    # Isolating wrist center (wc)
    p_wc = p_tar - l3 * R[:, 2]
    px, py, pz = p_wc

    # Solving Joint 1
    r2 = px*px + py*py
    if r2 < d2*d2 - 1e-9:
        return None
    rad = np.sqrt(max(r2 - d2*d2, 0.0))
    q1 = np.arctan2(py, px) - np.arctan2(d2, rad)

    # Solving for Joint 3
    c1, s1 = np.cos(q1), np.sin(q1)
    u = px*c1 + py*s1
    v = pz - d1

    k = (u*u + v*v - l1*l1 - l2*l2) / (2*l1*l2)
    if abs(k) > 1.0 + 1e-7:
        return None
    k = max(-1.0, min(1.0, k))
    
    Q3 = np.arcsin(k)

    # Solving for Joint 2
    A = l1 + l2*np.sin(Q3)
    B = l2*np.cos(Q3)
    Q2 = np.arctan2(B*u - A*v, A*u + B*v)

    theta1 = q1
    theta2 = Q2 + np.pi/2
    theta3 = Q3 - np.pi/2

    # Solving for Joint 4, 5, 6
    R03 = R03_matrix(theta1, Q2, Q3)
    R36 = R03.T @ R
    
    c5 = np.clip(-R36[1, 2], -1.0, 1.0) # Clamping
    s5 = np.sqrt(max(0.0, 1.0 - c5**2))
    theta5 = np.arctan2(s5, c5)

    if abs(s5) > 1e-6:
        # Regular (Non-singular) Case
        theta4 = np.arctan2(R36[2, 2]/s5, R36[0, 2]/s5)
        theta6 = np.arctan2(-R36[1, 1]/s5, R36[1, 0]/s5)
    else:
        # Wrist Singularity Case
        theta4 = 0.0
        if c5 > 0:
            theta6 = np.arctan2(-R36[0, 1], R36[0, 0])
        else:
            theta6 = np.arctan2(R36[0, 1], -R36[0, 0])
    q_sol = np.array([theta1, theta2, theta3, theta4, theta5, theta6])

    Tc, _, _ = FK(q_sol)
    if np.max(np.abs(Tc - T_target)) < tol:
        return q_sol
    return None