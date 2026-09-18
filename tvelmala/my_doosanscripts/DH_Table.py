#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import numpy as np

# [alpha, a, d, theta]
def MDH(theta):
    #d1, d2 = 0.15, 0.03
    #l1, l2, l3 = 0.63, 0.56, 0.12
    
    d1, d2 = 0.1524, 0.0342
    l1, l2, l3 = 0.62, 0.5589, 0.1211
    mdh = np.array([[       0,    0,   d1,          theta[0]],
                    [-np.pi/2,    0,   d2,  theta[1]-np.pi/2],
                    [       0,   l1,    0,  theta[2]+np.pi/2],
                    [ np.pi/2,    0,   l2,          theta[3]],
                    [-np.pi/2,    0,    0,          theta[4]],
		            [ np.pi/2,    0,   l3,          theta[5]],
                    ],
                   dtype=float,)
    return mdh


def compute_MDH(alpha, a, d, theta):
    ca, sa = np.cos(alpha), np.sin(alpha) 
    cth, sth  = np.cos(theta), np.sin(theta);
    
    T = np.array([[   cth,    -sth,   0,     a],
                  [sth*ca,  cth*ca, -sa, -d*sa],
                  [sth*sa,  cth*sa,  ca,  d*ca],
                  [     0,       0,   0,     1],
                  ],
                 dtype=float,)
    return T