#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from my_doosanscripts.DH_Table import MDH, compute_MDH
import numpy as np

def FK(theta):
    mdh = MDH(theta)
    rows = mdh.shape[0]
    T_curr = np.eye(4)
    T_copy = [T_curr.copy()]
    
    for i in range(rows):
        alpha, a, d, th = mdh[i]
        T_link = compute_MDH(alpha, a, d, th)
        T_curr = T_curr @ T_link
        T_copy.append(T_curr.copy()) 
        
    T_final = T_curr
    #R = T_final[:3, :3]
    pos = T_final[:3, 3]
    
    return T_final, pos, T_copy
