import argparse
import csv
import numpy as np


# ==============================================================================
# 1. DOOSAN M1013 URDF NOMINAL INERTIAL PRIOR (phi_0) & MDH KINEMATICS
# ==============================================================================
URDF_NOMINAL_LINKS = [
    (7.446,  0.0001,  0.0443, -0.0092),   # Link 1
    (10.569, 0.2661, -0.0000,  0.1549),   # Link 2
    (3.614,  0.0000, -0.0093,  0.0447),   # Link 3
    (3.785, -0.0000,  0.0889, -0.1835),   # Link 4
    (2.598, -0.0000,  0.0005,  0.0321),   # Link 5
    (1.128, -0.00017, 0.00021, -0.05228), # Link 6 (bare flange)
]


def build_urdf_prior_vector():
    phi_0 = np.zeros(24)
    for i, (m, cx, cy, cz) in enumerate(URDF_NOMINAL_LINKS):
        phi_0[4 * i : 4 * (i + 1)] = [m, m * cx, m * cy, m * cz]
    return phi_0


def forward_kinematics_m1013(q):
    mdh_table = [
        (0.0,    0.0,        0.1525,  0.0),        # Joint 1
        (0.0,   -np.pi / 2,  0.0345, -np.pi / 2),  # Joint 2
        (0.620,  0.0,        0.0,     np.pi / 2),  # Joint 3
        (0.0,    np.pi / 2,  0.559,   0.0),        # Joint 4
        (0.0,   -np.pi / 2,  0.0,     0.0),        # Joint 5
        (0.0,    np.pi / 2,  0.121,   0.0),        # Joint 6
    ]

    T = np.eye(4)
    p_joints, z_joints = [], []
    p_links, R_links = [], []

    for i in range(6):
        a, alpha, d, theta_off = mdh_table[i]
        theta = q[i] + theta_off

        ca, sa = np.cos(alpha), np.sin(alpha)
        ct, st = np.cos(theta), np.sin(theta)

        T_i = np.array([
            [ct,      -st,       0.0,  a],
            [st * ca,  ct * ca, -sa,  -d * sa],
            [st * sa,  ct * sa,  ca,   d * ca],
            [0.0,      0.0,      0.0,  1.0]
        ])

        T = T @ T_i
        p_joints.append(T[:3, 3].copy())
        z_joints.append(T[:3, 2].copy())
        p_links.append(T[:3, 3].copy())
        R_links.append(T[:3, :3].copy())

    return np.array(p_joints), np.array(z_joints), np.array(p_links), np.array(R_links)


# ==============================================================================
# 2. SINGLE-POSE & STACKED REGRESSOR MATRIX Y (6N x 24)
# ==============================================================================
def compute_single_pose_regressor(q, g):
    p_joints, z_joints, p_links, R_links = forward_kinematics_m1013(q)
    Y_q = np.zeros((6, 24))

    for j in range(6):
        z_j = z_joints[j]
        p_j = p_joints[j]
        for i in range(j, 6):
            p_i = p_links[i]
            x_i = R_links[i][:, 0]
            y_i = R_links[i][:, 1]
            z_i = R_links[i][:, 2]

            col = 4 * i
            Y_q[j, col + 0] = np.dot(z_j, np.cross(p_i - p_j, g))
            Y_q[j, col + 1] = np.dot(z_j, np.cross(x_i, g))
            Y_q[j, col + 2] = np.dot(z_j, np.cross(y_i, g))
            Y_q[j, col + 3] = np.dot(z_j, np.cross(z_i, g))

    return Y_q


def build_stacked_regressor(Q_poses, tau_poses, sign=1.0):
    g = np.array([0.0, 0.0, sign * 9.81])
    N = Q_poses.shape[0]
    Y = np.vstack([compute_single_pose_regressor(Q_poses[k], g) for k in range(N)])
    tau_measured = tau_poses.reshape(-1)
    return Y, tau_measured


# ==============================================================================
# 3. SVD + URDF PRIOR REGRESSION SOLVER
# ==============================================================================
def solve_svd_with_prior(Y, tau_robot, phi_0, svd_tol=1e-6, damping=0.0):
    residual = tau_robot - Y @ phi_0
    U, s, Vt = np.linalg.svd(Y, full_matrices=False)

    rank = int(np.sum(s > svd_tol * s[0]))
    U_r = U[:, :rank]
    s_r = s[:rank]
    Vt_r = Vt[:rank, :]

    inv_s = s_r / (s_r ** 2 + damping)
    delta_phi = Vt_r.T @ (inv_s * (U_r.T @ residual))
    phi_est = phi_0 + delta_phi

    tau_pred = Y @ phi_est
    rmse = np.sqrt(np.mean((tau_robot - tau_pred) ** 2))
    return phi_est, rank, rmse


# ==============================================================================
# 4. HEADER-AWARE CSV LOADER
# ==============================================================================
def load_static_csv(csv_path, force_deg=False):
    with open(csv_path, 'r') as f:
        reader = csv.reader(f)
        header = [h.strip() for h in next(reader)]

    q_idx, tau_idx = [], []
    lower_h = [h.lower() for h in header]

    for j in range(1, 7):
        candidates_q = [f"q{j}_rad", f"q{j}", f"joint_{j}", f"j{j}", f"q{j}_deg"]
        found_q = next((idx for cand in candidates_q for idx, h in enumerate(lower_h) if h == cand), None)
        if found_q is not None:
            q_idx.append(found_q)

        candidates_t = [f"tau{j}", f"tau_{j}", f"t{j}", f"torque_{j}", f"torque{j}", f"trq{j}"]
        found_t = next((idx for cand in candidates_t for idx, h in enumerate(lower_h) if h == cand), None)
        if found_t is not None:
            tau_idx.append(found_t)

    if len(q_idx) == 6 and len(tau_idx) == 6:
        data = np.loadtxt(csv_path, delimiter=',', skiprows=1)
        Q = data[:, q_idx]
        tau = data[:, tau_idx]
        is_deg = force_deg or any("deg" in header[i].lower() for i in q_idx) or (np.max(np.abs(Q)) > 2 * np.pi)
    else:
        data = np.loadtxt(csv_path, delimiter=',', skiprows=1)
        Q = data[:, -12:-6]
        tau = data[:, -6:]
        is_deg = force_deg or (np.max(np.abs(Q)) > 2 * np.pi)

    if is_deg:
        Q = np.deg2rad(Q)

    return Q, tau


# ==============================================================================
# 5. CLI MAIN
# ==============================================================================
def main():
    parser = argparse.ArgumentParser(
        description="Doosan M1013 SVD + URDF Prior Gravity Identification"
    )
    parser.add_argument("csv_file", type=str)
    parser.add_argument("--sign", type=float, default=1.0, choices=[-1.0, 1.0])
    parser.add_argument("--payload-mass", type=float, required=True)
    parser.add_argument("--payload-com", type=float, nargs=3, required=True)
    parser.add_argument("--damping", type=float, default=0.0)
    parser.add_argument("--deg", action="store_true")
    args = parser.parse_args()

    Q_data, tau_data = load_static_csv(args.csv_file, force_deg=args.deg)
    N = Q_data.shape[0]
    Y, tau_measured = build_stacked_regressor(Q_data, tau_data, sign=args.sign)

    m_pay = args.payload_mass
    c_pay = np.array(args.payload_com)
    phi_payload = np.array([m_pay, m_pay * c_pay[0], m_pay * c_pay[1], m_pay * c_pay[2]])
    tau_payload = Y[:, 20:24] @ phi_payload
    tau_robot = tau_measured - tau_payload

    phi_0 = build_urdf_prior_vector()
    phi_est, rank, rmse = solve_svd_with_prior(Y, tau_robot, phi_0, damping=args.damping)

    print(f"poses used: {N}   equations: {6 * N}   SVD rank: {rank}/24")
    print(f"subtracted known payload: mass={m_pay:.3f} kg, com={c_pay.tolist()} m")
    print(f"torque fit RMSE (after subtracting known payload): {rmse:.4f} N.m\n")

    print("MASS  [kg]  (bare robot links, link 6 alone)")
    print("  link    URDF      est     rel.err")
    for i in range(6):
        m_urdf = phi_0[4 * i]
        m_est = phi_est[4 * i]
        rel = ((m_est - m_urdf) / m_urdf) * 100.0
        print(f"  {i+1:4d}  {m_urdf:7.3f}  {m_est:7.3f}    {rel:+5.1f}%")

    print("\nCOM in link frame [m]   (URDF -> est, rel.err; '~0' when |URDF value| < 10 mm)")
    print("  link            x                          y                          z              |dCOM| [mm]")
    for i in range(6):
        m_u = phi_0[4 * i]
        c_u = phi_0[4 * i + 1 : 4 * (i + 1)] / m_u
        m_e = phi_est[4 * i]
        c_e = phi_est[4 * i + 1 : 4 * (i + 1)] / m_e

        parts = []
        for k in range(3):
            if abs(c_u[k]) < 0.010:
                rel_str = "   ~0    "
            else:
                rel_pct = ((c_e[k] - c_u[k]) / abs(c_u[k])) * 100.0
                rel_str = f" {rel_pct:+6.1f}% "
            parts.append(f"{c_u[k]:8.4f}->{c_e[k]:8.4f} {rel_str}")

        dcom_mm = np.linalg.norm(c_e - c_u) * 1000.0
        print(f"  {i+1:4d}  " + " ".join(parts) + f"    {dcom_mm:6.1f}")

    m6_u = phi_0[20]
    c6_u = (phi_0[21:24] / m6_u) * 1000.0
    m6_e = phi_est[20]
    c6_e = (phi_est[21:24] / m6_e) * 1000.0
    rel_m6 = ((m6_e - m6_u) / m6_u) * 100.0
    dcom6 = np.linalg.norm(c6_e - c6_u)

    print("\nLINK 6 ALONE (bare flange without payload):")
    print(f"  Mass  : {m6_e:.4f} kg  (URDF: {m6_u:.4f} kg, rel.err: {rel_m6:+.2f}%)")
    print(f"  CoM   : [{c6_e[0]:7.2f}, {c6_e[1]:7.2f}, {c6_e[2]:7.2f}] mm "
          f"(URDF: [{c6_u[0]:7.2f}, {c6_u[1]:7.2f}, {c6_u[2]:7.2f}] mm, |dCOM|: {dcom6:.2f} mm)")

    np.savez("gravity_params_svd.npz", phi_est=phi_est, phi_0=phi_0, rmse=rmse)
    print("\n  saved: gravity_params_svd.npz")


if __name__ == "__main__":
    main()
