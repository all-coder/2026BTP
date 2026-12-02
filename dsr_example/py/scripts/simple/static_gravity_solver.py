#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
static_gravity_solver.py
Offline least squares for the gravity parameters of the Doosan M1013.
Prints ONLY per-link mass and COM (link frame) with relative error vs the URDF.

Input : CSV from static_gravity_poses.py  (measured q [deg] and mean actual_jts [N.m])
Model : static torque = Y(q) @ phi,  phi = [m_i, m_i*c_i (3)] for links i=1..6,
        c_i expressed in link frame i (URDF joint chain, local COM from URDF prior).

Static torque only fixes 10 combinations of the 24 parameters, so mass and COM of
each link are anchored to the URDF (weighted least squares around the URDF values).

Usage:  python3 static_gravity_solver.py static_log.csv [--sign -1] [--validate val_log.csv]
  --sign : reported torque = sign * gravity load.  The emulator reports the holding
           torque, i.e. the opposite sign of the gravity load, so the default is -1.
"""
import argparse
import numpy as np

np.set_printoptions(precision=4, suppress=True, linewidth=150)
g = np.array([0.0, 0.0, -9.81])
H = np.pi / 2


# ---------------- Kinematics from the URDF ----------------
def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def T(R, p):
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = p
    return M


def Rzq(q):
    c, s = np.cos(q), np.sin(q)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


J = [T(rpy(0, 0, 0), [0, 0, 0.1525]),
     T(rpy(0, -H, -H), [0, 0.0345, 0]),
     T(rpy(0, 0, H), [0.62, 0, 0]),
     T(rpy(H, 0, 0), [0, -0.559, 0]),
     T(rpy(-H, 0, 0), [0, 0, 0]),
     T(rpy(H, 0, 0), [0, -0.121, 0])]


def fk(q):
    M = np.eye(4)
    out = []
    for i in range(6):
        M = M @ J[i] @ T(Rzq(q[i]), [0, 0, 0])
        out.append(M.copy())
    return out


# ---------------- URDF prior (COM given in base frame at zero pose) ----------------
MASS = np.array([7.446, 10.569, 3.614, 3.785, 2.598, 1.128])
COM_W0 = np.array([[7e-5, 0.044281, 0.143327], [-1.6e-5, 0.189372, 0.418558],
                   [6e-6, 0.07917, 0.781807], [-2.1e-5, 0.12337, 1.148],
                   [-1.7e-5, 0.06662, 1.33103], [-0.000174, 0.034708, 1.40022]])
F0 = fk(np.zeros(6))
COM_L = np.array([F0[i][:3, :3].T @ (COM_W0[i] - F0[i][:3, 3]) for i in range(6)])
PHI_PRIOR = np.concatenate([[MASS[i], *(MASS[i] * COM_L[i])] for i in range(6)])


def gravity_regressor(q):
    """6x24 matrix Y(q): gravity load torque = Y @ phi."""
    F = fk(q)
    Y = np.zeros((6, 24))
    for j in range(6):
        zj = F[j][:3, 2]
        oj = F[j][:3, 3]
        for i in range(j, 6):
            Ri = F[i][:3, :3]
            pi_ = F[i][:3, 3]
            Y[j, 4 * i] = zj @ np.cross(pi_ - oj, g)
            for k in range(3):
                Y[j, 4 * i + 1 + k] = zj @ np.cross(Ri[:, k], g)
    return Y


# ---------------- Per-link mass and COM with relative error ----------------
def show_mass_com(Y, tau, out_csv="link_params_estimate.csv", sm=0.05, smc=0.05, com_tol=0.01):
    """Per-link mass and COM (link frame) with relative error vs URDF.

    Returns phi (24 vector) so it can be reused for validation.
    sm, smc : anchoring weights (mass +-sm*m, moment +-smc*m metres).
    com_tol : COM components with |URDF value| < com_tol [m] show '~0' instead of a
              relative error (a % of a near-zero number is meaningless).
    """
    sc = np.zeros(24)
    for i in range(6):
        sc[4 * i] = sm * MASS[i]
        sc[4 * i + 1:4 * i + 4] = smc * MASS[i]
    dl = np.linalg.lstsq(Y * sc, tau - Y @ PHI_PRIOR, rcond=1e-9)[0]
    phi = PHI_PRIOR + sc * dl
    m = np.array([phi[4 * i] for i in range(6)])
    c = np.array([phi[4 * i + 1:4 * i + 4] / m[i] for i in range(6)])

    def rel(est, ref, tol):
        return "%+7.1f%%" % (100 * (est - ref) / abs(ref)) if abs(ref) > tol else "   ~0   "

    print("\nMASS  [kg]")
    print("  link    URDF      est     rel.err")
    for i in range(6):
        print("  %d   %7.3f  %7.3f  %s" % (i + 1, MASS[i], m[i], rel(m[i], MASS[i], 1e-9)))

    print("\nCOM in link frame [m]   (URDF -> est, rel.err; '~0' when |URDF value| < %.0f mm)" % (com_tol * 1000))
    print("  link            x                          y                          z              |dCOM| [mm]")
    rows = []
    for i in range(6):
        cells = ["%8.4f->%8.4f %s" % (COM_L[i][k], c[i][k], rel(c[i][k], COM_L[i][k], com_tol))
                 for k in range(3)]
        d = 1000 * np.linalg.norm(c[i] - COM_L[i])
        print("  %d   %s  %s  %s  %8.1f" % ((i + 1,) + tuple(cells) + (d,)))
        rows.append([i + 1, MASS[i], m[i]] + list(COM_L[i]) + list(c[i]))

    print("\n  NOTE: link 1, m2 and mz2 are invisible to static torque (they stay at URDF values).")
    print("        The rest is the URDF-anchored solution among many that fit equally well;")
    print("        different anchoring weights shift COMs by ~1-2 cm.")

    with open(out_csv, "w") as f:
        f.write("link,mass_urdf,mass_est,cx_urdf,cy_urdf,cz_urdf,cx_est,cy_est,cz_est\n")
        for row in rows:
            f.write(",".join("%.6f" % v if k else "%d" % v for k, v in enumerate(row)) + "\n")
    print("  saved:", out_csv)
    return phi


# ---------------- Validation on poses not used in the fit ----------------
def validate(path, phi, sign):
    d = np.atleast_1d(np.genfromtxt(path, delimiter=",", names=True))
    poses = sorted(set(int(p) for p in d["pose"]))
    print("\nvalidation on poses NOT used in the fit (reported torque, N.m)")
    print("  pose   q [deg]                          measured (j2..j5)           predicted (j2..j5)        error (j2..j5)")
    e_fit, e_urdf = [], []
    for p in poses:
        rows = d[d["pose"] == p]
        qd = [np.mean(rows["q%d" % i]) for i in range(1, 7)]
        meas = np.array([np.mean(rows["tau%d" % i]) for i in range(1, 7)])
        Yq = gravity_regressor(np.radians(qd))
        pred = sign * (Yq @ phi)
        pred0 = sign * (Yq @ PHI_PRIOR)
        e_fit.append(pred - meas)
        e_urdf.append(pred0 - meas)
        print("  %3d   %-30s %-26s %-26s %s" % (p, np.array2string(np.array(qd), precision=0, suppress_small=True),
              np.array2string(meas[1:5], precision=2), np.array2string(pred[1:5], precision=2),
              np.array2string((pred - meas)[1:5], precision=3)))
    rms = lambda e: np.sqrt(np.mean(np.array(e) ** 2, axis=0))
    print("  RMS error per joint [N.m]  identified:", rms(e_fit))
    print("  RMS error per joint [N.m]  URDF prior:", rms(e_urdf))
    print("  (identified model should be near the measurement noise; if it is not, a frame/geometry term is wrong)")


# ---------------- Main ----------------
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--sign", type=float, default=-1.0)
    ap.add_argument("--out", default="gravity_params.npz")
    ap.add_argument("--validate", default="", help="CSV from static_gravity_poses.py at poses NOT used in the fit")
    a = ap.parse_args()

    d = np.atleast_1d(np.genfromtxt(a.csv, delimiter=",", names=True))
    poses = sorted(set(int(p) for p in d["pose"]))

    Ys, taus = [], []
    for p in poses:                       # average the +/- approach rows of each pose
        rows = d[d["pose"] == p]
        q = np.radians([np.mean(rows["q%d" % i]) for i in range(1, 7)])
        tau = np.array([np.mean(rows["tau%d" % i]) for i in range(1, 7)])
        Ys.append(gravity_regressor(q))
        taus.append(a.sign * tau)         # convert to gravity load
    Y = np.vstack(Ys)
    tau = np.concatenate(taus)
    print("poses used: %d   equations: %d" % (len(poses), len(tau)))

    phi = show_mass_com(Y, tau)

    if a.validate:
        validate(a.validate, phi, a.sign)

    np.savez(a.out, phi=phi)
    print("\nsaved:", a.out)
    print("predicted reported torque for any q is  sign * gravity_regressor(q) @ phi")


if __name__ == "__main__":
    main()
