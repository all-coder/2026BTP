#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"DLS Method for solving Inverse Kinematics"

from Forward_Kinematics import FK
import numpy as np


def Jacobian(T_copy):
    n = len(T_copy) - 1
    pf = T_copy[-1][:3,3]
    J = np.zeros((3,n)) 
    
    for i in range(n):
        z = T_copy[i][:3,2]
        p = T_copy[i][:3,3]
        
        # v = dr = (w x r) = ((dq*z) x (pf -p)) ---> 1
        # J = dr/dq ---> 2
        
        J[:,i] = np.cross(z, pf - p) # From 1 and 2: J = z x (pf - p) ---> 3 
        
    return J
        
def IK(pos_tar, q0): # define target postion and inital theta values
    damping = 0.05   # Modify damping coefficent
    max_iters = 100
    tol = 1e-2
    q = np.array(q0, dtype=float)
        
    for i in range(max_iters):
        T_final, pos_curr, T_copy = FK(q)
        e = pos_tar - pos_curr  # error in position
        
        if np.linalg.norm(e) < tol:
            return q
        
        J = Jacobian(T_copy)
        
        # DLS equation: delta_q = J^T * (J * J^T + lambda^2 * I)^(-1) * e
        
        A = np.linalg.inv(J @ J.T + (damping**2) * np.eye(3))
        delta_q = J.T @ np.linalg.solve(A, e)
        
        q += delta_q
        
    return q

#def SVD(pos_tar,q0):
#    q = np.array(q0, dtype=float)
#    T_final, pos_curr, R, T_copy = FK(q)
#    J = Jacobian(T_copy)
    
    
    