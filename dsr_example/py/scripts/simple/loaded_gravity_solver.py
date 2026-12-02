#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
loaded_gravity_solver.py
Standalone offline least-squares solver for static gravity parameters of the
payloaded Doosan M1013 (per-link mass, link-frame CoM, and isolated payload).

Usage:
  python3 loaded_gravity_solver.py /home/shiv/static_loaded_14.csv
  python3 loaded_gravity_solver.py /home/shiv/static_loaded_14.csv --validate /home/shiv/static_loaded_val.csv
  python3 loaded_gravity_solver.py /home/shiv/static_loaded_14.csv --sign -1
"""
import argparse
import os
import numpy as np

np.set_printoptions(precision=4, suppress=True, linewidth=150)
G_VEC = np.array([0.0, 0.0, -9.81])
H = np.pi / 2.0


# ---------------- Kinematics from URDF ----------------
def rpy(r, p, y):
    cr, sr = np.cos(r), np.sin(r)
    cp, sp = np.cos(p), np.sin(p)
    cy, sy = np.cos(y), np.sin(y)
    Rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    Ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    Rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return Rz @ Ry @ Rx


def T(R, p):
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = p
    return M


def Rzq(q):
    c, s = np.cos(q), np.sin(q)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


JOINTS = [
    T(rpy(0, 0, 0), [0.0, 0.0, 0.1525]),
    T(rpy(0, -H, -H), [0.0, 0.0345, 0.0]),
    T(rpy(0, 0, H), [0.62, 0.0, 0.0]),
    T(rpy(H, 0, 0), [0.0, -0.559, 0.0]),
    T(rpy(-H, 0, 0), [0.0, 0.0, 0.0]),
    T(rpy(H, 0, 0), [0.0, -0.121, 0.0]),
]


def fk(q):
    M = np.eye(4)
    out = []
    for i in range(6):
        M = M @ JOINTS[i] @ T(Rzq(q[i]), [0.0, 0.0, 0.0])
        out.append(M.copy())
    return out


# ---------------- Nominal Unloaded URDF Prior ----------------
MASS_UNLOADED = np.array([7.446, 10.569, 3.614, 3.785, 2.598, 1.128])
COM_W0_UNLOADED = np.array([
    [7e-5, 0.044281, 0.143327],
    [-1.6e-5, 0.189372, 0.418558],
    [6e-6, 0.07917, 0.781807],
    [-2.1e-5, 0.12337, 1.148],
    [-1.7e-5, 0.06662, 1.33103],
    [-0.000174, 0.034708, 1.40022],
])

F0 = fk(np.zeros(6))
COM_L_UNLOADED = np.array([F0[i][:3, :3].T @ (COM_W0_UNLOADED[i] - F0[i][:3, 3]) for i in range(6)])


def build_loaded_prior(payload_mass, payload_com_link6):
    """Combine nominal unloaded link6 with the attached payload in link6 frame."""
    mass = MASS_UNLOADED.copy()
    com_l = COM_L_UNLOADED.copy()

    m6_orig = MASS_UNLOADED[5]
    c6_orig = COM_L_UNLOADED[5]
    m6_tot = m6_orig + payload_mass
    c6_tot = (m6_orig * c6_orig + payload_mass * payload_com_link6) / m6_tot

    mass[5] = m6_tot
    com_l[5] = c6_tot
    phi_prior = np.concatenate([[mass[i], *(mass[i] * com_l[i])] for i in range(6)])
    return mass, com_l, phi_prior


# ---------------- Linear Gravity Regressor ----------------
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
            Y[j, 4 * i] = zj @ np.cross(pi_ - oj, G_VEC)
            for k in range(3):
                Y[j, 4 * i + 1 + k] = zj @ np.cross(Ri[:, k], G_VEC)
    return Y


# ---------------- Weighted Least-Squares Solver ----------------
def solve_and_report(
    Y,
    tau,
    mass_ref,
    com_l_ref,
    phi_prior,
    payload_mass_true,
    payload_com_true,
    out_csv="loaded_link_params_estimate.csv",
    sm_arm=0.05,
    smc_arm=0.05,
    sm_pay=0.05,
    smc_pay=0.05,
    com_tol=0.01,
):
    sc = np.zeros(24)
    for i in range(5):
        sc[4 * i] = sm_arm * mass_ref[i]
        sc[4 * i + 1:4 * i + 4] = smc_arm * mass_ref[i]
    sc[20] = sm_pay * mass_ref[5]
    sc[21:24] = smc_pay * mass_ref[5]

    dl = np.linalg.lstsq(Y * sc, tau - Y @ phi_prior, rcond=1e-9)[0]
    phi = phi_prior + sc * dl

    m_est = np.array([phi[4 * i] for i in range(6)])
    c_est = np.array([phi[4 * i + 1:4 * i + 4] / m_est[i] for i in range(6)])
    rmse = np.sqrt(np.mean((tau - Y @ phi) ** 2))

    def rel(est, ref, tol):
        return "%+7.1f%%" % (100.0 * (est - ref) / abs(ref)) if abs(ref) > tol else "   ~0   "

    print(f"torque fit RMSE: {rmse:.4f} N.m")
    print("\nMASS  [kg]")
    print("  link    URDF      est     rel.err")
    for i in range(6):
        print("  %d   %7.3f  %7.3f  %s" % (i + 1, mass_ref[i], m_est[i], rel(m_est[i], mass_ref[i], 1e-9)))

    print("\nCOM in link frame [m]   (URDF -> est, rel.err; '~0' when |URDF value| < %.0f mm)" % (com_tol * 1000))
    print("  link            x                          y                          z              |dCOM| [mm]")
    rows = []
    for i in range(6):
        cells = [
            "%8.4f->%8.4f %s" % (com_l_ref[i][k], c_est[i][k], rel(c_est[i][k], com_l_ref[i][k], com_tol))
            for k in range(3)
        ]
        d_mm = 1000.0 * np.linalg.norm(c_est[i] - com_l_ref[i])
        print("  %d   %s  %s  %s  %8.1f" % ((i + 1,) + tuple(cells) + (d_mm,)))
        rows.append([i + 1, mass_ref[i], m_est[i]] + list(com_l_ref[i]) + list(c_est[i]))

    with open(out_csv, "w") as f:
        f.write("link,mass_urdf,mass_est,cx_urdf,cy_urdf,cz_urdf,cx_est,cy_est,cz_est\n")
        for row in rows:
            f.write(",".join("%.6f" % v if k else "%d" % v for k, v in enumerate(row)) + "\n")
    print("\n  saved:", out_csv)

    # Isolate payload parameters (Link6_est - Link6_nominal_unloaded)
    m6_orig = MASS_UNLOADED[5]
    c6_orig = COM_L_UNLOADED[5]
    mp_est = phi[20] - m6_orig
    cp_est = (phi[21:24] - m6_orig * c6_orig) / mp_est

    print("\nISOLATED PAYLOAD (Link6_est - Link6_nominal)")
    print(f"  Mass  : {mp_est:.4f} kg  (URDF: {payload_mass_true:.4f} kg, rel.err: {100*(mp_est - payload_mass_true)/payload_mass_true:+.2f}%)")
    for idx, axis in enumerate(("X", "Y", "Z")):
        err_pct = 100.0 * (cp_est[idx] - payload_com_true[idx]) / abs(payload_com_true[idx])
        print(f"  CoM {axis} : {cp_est[idx]*1000:6.2f} mm (URDF: {payload_com_true[idx]*1000:6.2f} mm, rel.err: {err_pct:+.2f}%)")

    return phi


# ---------------- Out-of-Sample Validation ----------------
def validate(path, phi, phi_prior, sign):
    d = np.atleast_1d(np.genfromtxt(path, delimiter=",", names=True))
    poses = sorted(set(int(p) for p in d["pose"]))
    print("\nVALIDATION ON UNSEEN POSES (reported torque, N.m)")
    print("  pose   q [deg]                          measured (j2..j5)           predicted (j2..j5)        error (j2..j5)")
    e_fit, e_urdf = [], []
    for p in poses:
        rows = d[d["pose"] == p]
        qd = [np.mean(rows["q%d" % i]) for i in range(1, 7)]
        meas = np.array([np.mean(rows["tau%d" % i]) for i in range(1, 7)])
        Yq = gravity_regressor(np.radians(qd))
        pred = sign * (Yq @ phi)
        pred0 = sign * (Yq @ phi_prior)
        e_fit.append(pred - meas)
        e_urdf.append(pred0 - meas)
        print(
            "  %3d   %-30s %-26s %-26s %s"
            % (
                p,
                np.array2string(np.array(qd), precision=0, suppress_small=True),
                np.array2string(meas[1:5], precision=2),
                np.array2string(pred[1:5], precision=2),
                np.array2string((pred - meas)[1:5], precision=3),
            )
        )
    rms = lambda e: np.sqrt(np.mean(np.array(e) ** 2, axis=0))
    print("  RMS error per joint [N.m]  identified:", rms(e_fit))
    print("  RMS error per joint [N.m]  URDF prior:", rms(e_urdf))


# ---------------- Main ----------------
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", nargs="?", default=os.path.expanduser("~/static_loaded_14.csv"), help="CSV from static_gravity_poses.py")
    ap.add_argument("--sign", type=float, default=1.0, help="+1.0 for Gazebo FT sensors, -1.0 for controller actual_jts")
    ap.add_argument("--payload-mass", type=float, default=2.500, help="Ground-truth payload mass [kg] in URDF")
    ap.add_argument("--payload-com", type=float, nargs=3, default=[0.015, -0.020, 0.085], help="Ground-truth payload CoM [m] in link6 frame")
    ap.add_argument("--sm-arm", type=float, default=0.05, help="Relative prior std for links 1..5 (default 0.05)")
    ap.add_argument("--sm-pay", type=float, default=0.05, help="Relative prior std for payloaded link 6 (default 0.05)")
    ap.add_argument("--out-csv", default="loaded_link_params_estimate.csv")
    ap.add_argument("--out-npz", default="loaded_gravity_params.npz")
    ap.add_argument("--validate", default="", help="Optional validation CSV path")
    args = ap.parse_args()

    if not os.path.exists(args.csv):
        raise FileNotFoundError(f"Input CSV not found: {args.csv}")

    d = np.atleast_1d(np.genfromtxt(args.csv, delimiter=",", names=True))
    poses = sorted(set(int(p) for p in d["pose"]))

    Ys, taus = [], []
    for p in poses:
        rows = d[d["pose"] == p]
        q = np.radians([np.mean(rows["q%d" % i]) for i in range(1, 7)])
        tau = np.array([np.mean(rows["tau%d" % i]) for i in range(1, 7)])
        Ys.append(gravity_regressor(q))
        taus.append(args.sign * tau)

    Y = np.vstack(Ys)
    tau = np.concatenate(taus)
    print("poses used: %d   equations: %d" % (len(poses), len(tau)))

    payload_com = np.array(args.payload_com, dtype=float)
    mass_ref, com_l_ref, phi_prior = build_loaded_prior(args.payload_mass, payload_com)

    phi = solve_and_report(
        Y,
        tau,
        mass_ref,
        com_l_ref,
        phi_prior,
        args.payload_mass,
        payload_com,
        out_csv=args.out_csv,
        sm_arm=args.sm_arm,
        smc_arm=args.sm_arm,
        sm_pay=args.sm_pay,
        smc_pay=args.sm_pay,
    )

    if args.validate:
        validate(args.validate, phi, phi_prior, args.sign)

    np.savez(args.out_npz, phi=phi)
    print("  saved:", args.out_npz)


if __name__ == "__main__":
    main()
