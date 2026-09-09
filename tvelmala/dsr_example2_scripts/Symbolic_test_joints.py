#!/usr/bin/env python3
"Symbolic Test Joint to compare with "

import sympy as sp

theta1, theta2, theta3, theta4, theta5, theta6 = sp.symbols(
    'theta1 theta2 theta3 theta4 theta5 theta6'
)
theta_syms = [theta1, theta2, theta3, theta4, theta5, theta6]

d1, d2, l1, l2, l3 = sp.symbols('d1 d2 l1 l2 l3')

q_list = [[0, 0, 0, 0, 0, 0],
          [90, 0, 0, 0, 0, 0],
          [0, 90, 0, 0, 0, 0],
          [0, 0, 90, 0, 0, 0],
          [0, 0, 0, 90, 0, 0],
          [0, 0, 0, 0, 90, 0],
          [0, 0, 0, 0, 0, 90]]

def MDH(theta):
    mdh = [[       0,   0,  d1,         theta[0]],
           [-sp.pi/2,   0,  d2, theta[1]-sp.pi/2],
           [       0,  l1,   0, theta[2]+sp.pi/2],
           [ sp.pi/2,   0,  l2,         theta[3]],
           [-sp.pi/2,   0,   0,         theta[4]],
           [ sp.pi/2,   0,  l3,         theta[5]]]
    return mdh


def compute_MDH(alpha, a, d, theta_i):
    ca, sa = sp.cos(alpha), sp.sin(alpha)
    cth, sth = sp.cos(theta_i), sp.sin(theta_i)

    T = sp.Matrix([[   cth,   -sth,   0,     a],
                   [sth*ca, cth*ca, -sa, -d*sa],
                   [sth*sa, cth*sa,  ca,  d*ca],
                   [     0,      0,   0,     1],
                   ])
    return T


def forward_kinematics(theta):
    mdh_table = MDH(theta)
    T = sp.eye(4)
    for alpha, a, d, th in mdh_table:
        T = T * compute_MDH(alpha, a, d, th)
    return T


if __name__ == "__main__":
    T_symbolic = forward_kinematics(theta_syms)

    for i, q_deg in enumerate(q_list):
        q_rad = [sp.rad(v) for v in q_deg] # Conversion to radian

        subs_map = dict(zip(theta_syms, q_rad)) # symbolic joint space is mapped to the inputted joint space
        T_eval = sp.simplify(T_symbolic.subs(subs_map))

        pos = T_eval[:3, 3]

        print(f"Iteration {i}")
        print(f"Joint angles (deg): {q_deg}")
        print("Transformation matrix (symbolic in d1, d2, l1, l2, l3):")
        sp.pprint(T_eval)
        print("\nEnd-effector position [x, y, z]:")
        sp.pprint(pos)
        print("\n" + "-"*60 + "\n")