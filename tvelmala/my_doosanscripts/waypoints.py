#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import numpy as np
from my_doosanscripts.Forward_Kinematics import FK
from my_doosanscripts.Pieper_IK import ik_best

def wrap(a):
    # angles wrapping to [-pi, pi]
    return (a + np.pi) % (2 * np.pi) - np.pi

def transformation(P, R):
    T_list = []
    for p in P:
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = p
        T_list.append(T)
    return T_list

def near_wrist_singularity(q, theta5_min_deg):
    a5 = abs(math.degrees(wrap(q[4])))
    return a5 < theta5_min_deg or a5 > 180.0 - theta5_min_deg

# Waypoint generation
def generate_joint_trajectory(T_list, q_init, theta5_min_deg=5.0, max_jump_deg=15.0):
    Q = [np.array(q_init, dtype=float)]
    q_prev = Q[0]
    
    # Safety checks
    for i, T in enumerate(T_list[1:], start=1):
        q = ik_best(T, q_prev)
        if q is None:
            return None, f"no valid IK at waypoint {i}/{len(T_list)}"
        
        q = q_prev + wrap(q - q_prev)
        T_check = FK(q)[0]
        pos_err = np.linalg.norm(T_check[:3, 3] - T[:3, 3])

        if pos_err > 1e-3 :
            return None, f"FK validation failed at waypoint {i}"
        
        if near_wrist_singularity(q, theta5_min_deg):
            a5 = abs(math.degrees(wrap(q[4])))
            return None, f"waypoint {i}/{len(T_list)} near wrist singularity (|q5|={a5:.1f} deg)"
        
        jump = np.degrees(np.abs(q - q_prev)).max()
        if jump > max_jump_deg:
            return None, f"joint jump {jump:.1f} deg > {max_jump_deg} deg at waypoint {i}"
        
        Q.append(q)
        q_prev = q
        
    return np.array(Q), None

def compute_derivatives(qs, t_array):
    # velocities and accelerations
    qs = np.array(qs, dtype=np.float64)
    qd = np.gradient(qs, t_array, axis=0)
    qdd = np.gradient(qd, t_array, axis=0)

    # BCs
    qd[0] = qd[-1] = 0.0
    qdd[0] = qdd[-1] = 0.0
    
    return qd, qdd