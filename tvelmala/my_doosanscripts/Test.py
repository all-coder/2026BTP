#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import numpy as np
from Forward_Kinematics import FK
from DLS_IK import IK

q_init = np.array([0, 0, 0, 0, 0, 0], dtype=float)

# Forward Kinematics
T_final, ee_pos, T_copy = FK(q_init)
print("Initial Joint Angles:", q_init)
print("Calculated End Effector Position [x, y, z]:", ee_pos)

# Inverse Kinematics (DLS Method)
tar_pos = np.array([0, 0.3, 0.08], dtype=float) 
q_solved = IK(tar_pos, q_init)
print("\nTarget Position:", tar_pos)
print("Solved Joint Angles (deg):", q_solved)

# Verify with Forward Kinematics 
_, verified_pos, _ = FK(q_solved)
print("Verified End Effector Position:", verified_pos)