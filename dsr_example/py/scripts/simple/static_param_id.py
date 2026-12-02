#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
static_param_id.py
Move the Doosan M1013 through a list of joint poses with movej, stop at each
one, average the joint torque sensor, then identify link mass and first moment
(m*c) from the gravity-only static torque model  tau = Y(q) * phi.

Usage (robot / emulator running, same place as hi.py):
  python3 static_param_id.py
  python3 static_param_id.py _urdf:=/home/shiv/m1013.urdf _vel:=20 _acc:=20 \
                             _settle:=2.0 _window:=3.0 _lam:=0.01
  # re-fit from a saved log without moving the robot:
  python3 static_param_id.py _from_csv:=/home/shiv/static_log.csv

Assumes: base z is up (gravity = [0,0,-9.81] in the URDF base frame), joint
torques in N.m from /<ns>/state.actual_jts, joint angles in deg.
"""
import os
import sys
import csv
import threading
import xml.etree.ElementTree as ET

import rospy
sys.dont_write_bytecode = True
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../../common/imp")))

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m1013"
import DR_init
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL
from DSR_ROBOT import *
from dsr_msgs.msg import RobotState, RobotStop
import numpy as np

POSES = [
    [0,   0, -90,   0,   0,  0],
    [-90,  0,   90, 0, -90,  0],
    [0,   0,   0, -90,   0,  0],
    [0, -90,  90,  90, -90, 90],
    [0,   0, -90,  90,  90, 90],
    [0,  90, -90, -90,  90, 90],
    [0,   0,  90,  90,  90, 90],
    [-90, -90,  90, -90, -90, 90],
    [0,   0,  90,   0,   0,  0],
    [0,  90, -90, -90,   0, 90],
    [0,   0,  90,  90, -90, 90],
    [0,   0,  90,   0,   0, 90],
    [0,   0, -90, -90, -90, 90],
    [90,  0,   90,   0,   0,  0],
]

# conservative M1013 joint limits [deg] (a little inside the real ones)
LIM = np.array([359.0, 94.0, 134.0, 359.0, 134.0, 359.0])


# ---------------------------------------------------------------- kinematics
def rpy2R(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Rz @ Ry @ Rx


def rot_axis(axis, q):
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(q) * K + (1 - np.cos(q)) * (K @ K)


def _vec(node, key, default="0 0 0"):
    if node is None:
        return np.array([float(x) for x in default.split()])
    return np.array([float(x) for x in node.get(key, default).split()])


def load_urdf(path):
    """Return (chain, prior). chain[i] = dict(xyz, R0, axis, link) for the 6 revolute
    joints in order; prior[i] = (mass, com_xyz) of the child link of joint i."""
    root = ET.parse(path).getroot()
    links = {l.get("name"): l for l in root.findall("link")}
    by_parent, children = {}, set()
    for j in root.findall("joint"):
        by_parent.setdefault(j.find("parent").get("link"), []).append(j)
        children.add(j.find("child").get("link"))
    cur = [n for n in links if n not in children][0]

    chain = []
    pend_xyz, pend_R = np.zeros(3), np.eye(3)
    while cur in by_parent:
        j = by_parent[cur][0]
        o = j.find("origin")
        xyz = _vec(o, "xyz")
        R0 = rpy2R(*_vec(o, "rpy"))
        xyz_t = pend_xyz + pend_R @ xyz
        R_t = pend_R @ R0
        child = j.find("child").get("link")
        if j.get("type") in ("revolute", "continuous"):
            ax = j.find("axis")
            chain.append(dict(xyz=xyz_t, R0=R_t, axis=_vec(ax, "xyz", "1 0 0"), link=child))
            pend_xyz, pend_R = np.zeros(3), np.eye(3)
        else:
            pend_xyz, pend_R = xyz_t, R_t
        cur = child

    prior = []
    for c in chain:
        inert = links[c["link"]].find("inertial")
        if inert is None:
            prior.append((0.0, np.zeros(3)))
        else:
            m = float(inert.find("mass").get("value"))
            prior.append((m, _vec(inert.find("origin"), "xyz")))
    return chain, prior


def fk(q, chain):
    o, R = np.zeros(3), np.eye(3)
    O, Rs, Z = [], [], []
    for c, qi in zip(chain, q):
        o = o + R @ c["xyz"]
        R = R @ c["R0"] @ rot_axis(c["axis"], qi)
        O.append(o.copy())
        Rs.append(R.copy())
        Z.append(R @ (c["axis"] / np.linalg.norm(c["axis"])))
    return O, Rs, Z


def regressor(q, chain, g):
    """Y (n x 4n): tau_i = sum_{j>=i} -z_i . [ (m_j (o_j - o_i) + R_j mc_j) x g ]
    parameters per link j: [m_j, mc_jx, mc_jy, mc_jz] in link-j frame (joint j frame)."""
    O, Rs, Z = fk(q, chain)
    n = len(chain)
    Y = np.zeros((n, 4 * n))
    for i in range(n):
        for j in range(i, n):
            Y[i, 4 * j] = -Z[i] @ np.cross(O[j] - O[i], g)
            for k in range(3):
                Y[i, 4 * j + 1 + k] = -Z[i] @ np.cross(Rs[j][:, k], g)
    return Y


# ------------------------------------------------------------- data capture
class Collector(object):
    def __init__(self):
        self.lock = threading.Lock()
        self.buf = []
        self.on = False
        rospy.Subscriber("/%s%s/state" % (ROBOT_ID, ROBOT_MODEL), RobotState,
                         self.cb, queue_size=1)

    def cb(self, msg):
        s = (list(msg.current_posj), list(msg.current_velj), list(msg.actual_jts))
        with self.lock:
            if self.on:
                self.buf.append(s)

    def grab(self, T):
        with self.lock:
            self.buf = []
            self.on = True
        rospy.sleep(T)
        with self.lock:
            self.on = False
            return list(self.buf)


def measure(col, settle, window, vtol, tries=3):
    rospy.sleep(settle)
    q = tau = None
    ok = False
    for _ in range(tries):
        d = col.grab(window)
        if len(d) < 3:
            continue
        q = np.mean([x[0] for x in d], axis=0)
        tau = np.mean([x[2] for x in d], axis=0)
        vmax = np.max(np.abs([x[1] for x in d]))
        if vmax < vtol:
            ok = True
            break
        rospy.logwarn("robot still moving (|qd|max=%.3f deg/s), waiting more", vmax)
    return q, tau, ok


def run_motion(col, poses, vel, acc, settle, window, vtol, bidir, delta, out_csv):
    rows = []
    for n, p in enumerate(poses):
        if rospy.is_shutdown():
            break
        p = np.array(p, float)
        for s in ((+1, -1) if bidir else (0,)):
            if s != 0:  # approach from either side to cancel static friction
                pre = np.clip(p + s * delta, -LIM, LIM)
                movej(posj(*pre.tolist()), vel=vel, acc=acc)
            movej(posj(*p.tolist()), vel=vel, acc=acc)
            q, tau, ok = measure(col, settle, window, vtol)
            if q is None:
                rospy.logwarn("pose %d: no data, skipped", n)
                continue
            rospy.loginfo("pose %2d side %+d  tau = %s%s", n, s,
                          np.array2string(tau, precision=2, suppress_small=True),
                          "" if ok else "  (NOT settled)")
            rows.append(list(q) + list(tau))
    if out_csv:
        with open(out_csv, "w") as f:
            w = csv.writer(f)
            w.writerow(["q%d_deg" % (i + 1) for i in range(6)] +
                       ["tau%d_Nm" % (i + 1) for i in range(6)])
            w.writerows(rows)
        rospy.loginfo("saved %s", out_csv)
    return np.array(rows)


# ------------------------------------------------------------------- the fit
def fit(data, chain, prior, g, lam, use_bias):
    n = len(chain)
    q_all = np.radians(data[:, :6])
    tau_all = data[:, 6:12].copy()

    phi0 = np.zeros(4 * n)
    w = np.zeros(4 * n)
    for j, (m, c) in enumerate(prior):
        phi0[4 * j:4 * j + 4] = [m, m * c[0], m * c[1], m * c[2]]
        s = max(m, 0.5)
        w[4 * j] = 1.0 / s
        w[4 * j + 1:4 * j + 4] = 1.0 / (s * 0.15)

    Ys = [regressor(q, chain, g) for q in q_all]
    Y = np.vstack(Ys)
    t = tau_all.reshape(-1)

    # the gravity model sign depends on the sensor convention: check against URDF prediction
    pred0 = Y @ phi0
    sgn = 1.0 if np.dot(pred0, t) >= 0 else -1.0
    t = sgn * t
    print("torque sign convention: %s (corr. with URDF prediction)" % ("+" if sgn > 0 else "-flipped"))

    nb = n if use_bias else 0
    if nb:
        B = np.vstack([np.eye(n) for _ in q_all])
        Y = np.hstack([Y, B])
    npar = Y.shape[1]

    pri = np.zeros(npar)
    pri[:4 * n] = phi0
    W = np.zeros(npar)
    W[:4 * n] = w
    A = np.vstack([Y, np.sqrt(lam) * np.diag(W)])
    b = np.concatenate([t, np.sqrt(lam) * W * pri])
    sol, *_ = np.linalg.lstsq(A, b, rcond=None)

    res = t - Y @ sol
    dof = max(len(t) - np.linalg.matrix_rank(Y), 1)
    sigma2 = float(res @ res) / dof
    cov = sigma2 * np.linalg.pinv(A.T @ A)
    std = np.sqrt(np.clip(np.diag(cov), 0, None))

    sv = np.linalg.svd(Y[:, :4 * n], compute_uv=False)
    print("regressor rank: %d / %d   (cond of non-zero part: %.1e)" %
          (np.linalg.matrix_rank(Y[:, :4 * n], tol=1e-8), 4 * n,
           sv[0] / max(sv[sv > 1e-8][-1], 1e-12)))
    rms = np.sqrt(np.mean(res.reshape(-1, n) ** 2, axis=0))
    print("residual rms per joint [N.m]: %s" % np.array2string(rms, precision=3))
    if nb:
        print("fitted torque bias  [N.m]: %s" % np.array2string(sol[4 * n:], precision=3))

    print("\n link |  m_fit  m_urdf  (std) |   com_fit [m]            |   com_urdf [m]")
    for j in range(n):
        m, mc = sol[4 * j], sol[4 * j + 1:4 * j + 4]
        m0, c0 = prior[j]
        if abs(m) > 1e-3:
            c = mc / m
            cs = "%7.3f %7.3f %7.3f" % tuple(c)
        else:
            cs = "   n/a"
        print("  %d   | %6.2f %6.2f (%5.2f) | %-24s | %6.3f %6.3f %6.3f" %
              (j + 1, m, m0, std[4 * j], cs, c0[0], c0[1], c0[2]))
    print("\nLarge std (or values that stay at the URDF prior) = not excited / not identifiable"
          " by statics (e.g. link 1; joint 1 axis is vertical).")
    return sol


# ---------------------------------------------------------------------- main
def shutdown():
    print("shutdown time!")
    try:
        pub_stop.publish(stop_mode=STOP_TYPE_QUICK)
    except Exception:
        pass
    return 0


if __name__ == "__main__":
    rospy.init_node("static_param_id")
    rospy.on_shutdown(shutdown)

    urdf = rospy.get_param("~urdf", os.path.join(os.path.dirname(os.path.abspath(__file__)), "m1013.urdf"))
    vel = float(rospy.get_param("~vel", 20.0))
    acc = float(rospy.get_param("~acc", 20.0))
    settle = float(rospy.get_param("~settle", 2.0))
    window = float(rospy.get_param("~window", 3.0))
    vtol = float(rospy.get_param("~vtol", 0.05))       # deg/s
    bidir = bool(rospy.get_param("~bidir", True))
    delta = float(rospy.get_param("~delta", 8.0))      # deg, approach offset
    lam = float(rospy.get_param("~lam", 0.01))
    use_bias = bool(rospy.get_param("~bias", True))
    gz = float(rospy.get_param("~gravity_z", -9.81))
    csv_out = rospy.get_param("~log_csv", os.path.expanduser("~/static_log.csv"))
    from_csv = rospy.get_param("~from_csv", "")

    chain, prior = load_urdf(urdf)
    g = np.array([0.0, 0.0, gz])

    if from_csv:
        data = np.loadtxt(from_csv, delimiter=",", skiprows=1)
    else:
        pub_stop = rospy.Publisher("/" + ROBOT_ID + ROBOT_MODEL + "/stop", RobotStop, queue_size=10)
        col = Collector()
        rospy.sleep(1.0)
        data = run_motion(col, POSES, vel, acc, settle, window, vtol, bidir, delta, csv_out)

    if len(data) == 0:
        rospy.logerr("no data collected")
    else:
        fit(data, chain, prior, g, lam, use_bias)
    print("good bye!")
