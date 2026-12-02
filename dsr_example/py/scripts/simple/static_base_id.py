#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
static_base_id.py  (numpy only, no ROS needed)

Gravity-only (static) identification of the Doosan M1013 following
Antonelli, Caccavale, Chiacchio, Robotica 17 (1999):
  * model        tau = P(q) gamma          gamma = [m, m*c_x, m*c_y, m*c_z] per link
  * base params  SVD / rank analysis -> theta = gamma_ind + beta * gamma_dep  (Appendix)
  * estimation   theta_hat = (W'W)^-1 W' tau
  * exciting poses  minimise  l1*cond(W) + l2/sigma_min(W)   (eq. 12)

Usage
  python3 static_base_id.py fit   --urdf m1013.urdf --csv ~/static_log.csv
  python3 static_base_id.py poses --urdf m1013.urdf --n 14
  python3 static_base_id.py selftest --urdf m1013.urdf

NOTE on the URDF: in the Doosan m1013.urdf the <inertial><origin xyz> of every
link is given in the BASE frame at the zero pose (not in the link frame).  This
file converts it to link-frame coordinates  c_local = R_j(0)^T (c_base - o_j(0)),
which is what the regressor uses.
"""
import sys
import argparse
import xml.etree.ElementTree as ET

import numpy as np

# conservative joint limits [deg] (min of URDF +-150 and the real M1013 limits)
LIM = np.array([150.0, 94.0, 134.0, 150.0, 134.0, 150.0])
G = np.array([0.0, 0.0, -9.81])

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


def load_urdf(path, inertial_in_base_zero=True):
    """chain: 6 revolute joints in order. prior: list of (mass, com in LINK frame)."""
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

    O0, R0s, _ = fk(np.zeros(len(chain)), chain)
    prior = []
    for j, c in enumerate(chain):
        inert = links[c["link"]].find("inertial")
        if inert is None:
            prior.append((0.0, np.zeros(3)))
            continue
        m = float(inert.find("mass").get("value"))
        com = _vec(inert.find("origin"), "xyz")
        if inertial_in_base_zero:
            com = R0s[j].T @ (com - O0[j])
        prior.append((m, com))
    return chain, prior


def prior_gamma(prior):
    g = np.zeros(4 * len(prior))
    for j, (m, c) in enumerate(prior):
        g[4 * j:4 * j + 4] = [m, m * c[0], m * c[1], m * c[2]]
    return g


def rel_err(est, ref, tol):
    """relative error in % vs reference; '~0' when |reference| < tol (a % of ~0 is meaningless)."""
    if abs(ref) < tol:
        return "   ~0   "
    return "%+7.1f%%" % (100.0 * (est - ref) / abs(ref))


# ------------------------------------------------------------ static model
def regressor(q, chain, g=G):
    """P (n x 4n):  tau_i = sum_{j>=i} -z_i . [ (m_j (o_j-o_i) + R_j mc_j) x g ]"""
    O, Rs, Z = fk(q, chain)
    n = len(chain)
    P = np.zeros((n, 4 * n))
    for i in range(n):
        for j in range(i, n):
            P[i, 4 * j] = -Z[i] @ np.cross(O[j] - O[i], g)
            for k in range(3):
                P[i, 4 * j + 1 + k] = -Z[i] @ np.cross(Rs[j][:, k], g)
    return P


def gamma_names(n):
    out = []
    for j in range(n):
        out += ["m%d" % (j + 1), "mcx%d" % (j + 1), "mcy%d" % (j + 1), "mcz%d" % (j + 1)]
    return out


# ------------------------------------------------- base parameters (Appendix)
def base_structure(chain, g=G, M=400, seed=0):
    """Numerical base-parameter reduction.
    - unidentifiable: columns of P that are identically zero
    - independent   : absolutely identifiable / chosen representatives
    - dependent     : columns that are linear combinations of independent ones
    theta = gamma_ind + beta @ gamma_dep   (eq. 29 of the paper)"""
    rng = np.random.default_rng(seed)
    P = np.vstack([regressor(np.radians(rng.uniform(-LIM, LIM)), chain, g) for _ in range(M)])
    cn = np.linalg.norm(P, axis=0)
    scale = cn.max()
    ind, dep, unid = [], [], []
    Q = np.zeros((P.shape[0], 0))
    for k in range(P.shape[1]):
        if cn[k] < 1e-9 * scale:
            unid.append(k)
            continue
        v = P[:, k].copy()
        for _ in range(2):                       # re-orthogonalise for stability
            v = v - Q @ (Q.T @ v)
        if np.linalg.norm(v) > 1e-7 * scale:
            Q = np.column_stack([Q, v / np.linalg.norm(v)])
            ind.append(k)
        else:
            dep.append(k)
    beta = (np.linalg.lstsq(P[:, ind], P[:, dep], rcond=None)[0].T
            if dep else np.zeros((0, len(ind))))
    # beta has shape (len(ind), len(dep)) so that  P_dep = P_ind @ beta
    beta = np.linalg.lstsq(P[:, ind], P[:, dep], rcond=None)[0] if dep else np.zeros((len(ind), 0))
    return dict(ind=ind, dep=dep, unid=unid, beta=beta, p=len(ind))


def theta_of(gamma, base):
    return gamma[base["ind"]] + base["beta"] @ gamma[base["dep"]] if base["dep"] else gamma[base["ind"]]


def theta_labels(n, base):
    names = gamma_names(n)
    labs = []
    for a, k in enumerate(base["ind"]):
        s = names[k]
        for b, d in enumerate(base["dep"]):
            c = base["beta"][a, b]
            if abs(c) > 1e-6:
                s += " %s%.3g*%s" % ("+" if c > 0 else "-", abs(c), names[d])
        labs.append(s)
    return labs


def W_of(q_rad, chain, base, g=G):
    return regressor(q_rad, chain, g)[:, base["ind"]]


# -------------------------------------------------------------------- fit
def fit_base(data, chain, prior, base, use_bias=True, g=G, verbose=True):
    n = len(chain)
    q_all = np.radians(data[:, :n])
    tau = data[:, n:2 * n].copy()
    Ws = [W_of(q, chain, base, g) for q in q_all]
    W = np.vstack(Ws)
    t = tau.reshape(-1)

    th0 = theta_of(prior_gamma(prior), base)
    pred0 = W @ th0
    sgn = 1.0 if np.dot(pred0, t) >= 0 else -1.0
    t = sgn * t
    if verbose:
        print("torque sign vs URDF model: %s   (corr = %.3f)" %
              ("+" if sgn > 0 else "FLIPPED",
               np.dot(pred0, t) / (np.linalg.norm(pred0) * np.linalg.norm(t) + 1e-12)))
        if np.linalg.norm(t) < 0.5 * np.sqrt(len(t)):
            print("WARNING: measured torques are ~0 (|tau| rms = %.3f N.m). The emulator probably does "
                  "not simulate joint torque; the numbers below are meaningless." %
                  (np.linalg.norm(t) / np.sqrt(len(t))))

    A = W
    if use_bias:
        A = np.hstack([W, np.vstack([np.eye(n) for _ in q_all])])
    sol, *_ = np.linalg.lstsq(A, t, rcond=None)
    res = t - A @ sol
    rk = np.linalg.matrix_rank(A, tol=1e-8 * np.linalg.norm(A, 2))
    dof = max(len(t) - rk, 1)
    sigma2 = float(res @ res) / dof
    cov = sigma2 * np.linalg.pinv(A.T @ A)
    std = np.sqrt(np.clip(np.diag(cov), 0, None))
    sv = np.linalg.svd(W, compute_uv=False)
    sv = sv[sv > 1e-9 * sv[0]]

    # leave-one-pose-out validation
    key = [tuple(np.round(r, 0)) for r in data[:, :n]]
    uniq = sorted(set(key))
    errs = []
    for u in uniq:
        te = np.array([k == u for k in key])
        tr = ~te
        Atr = np.vstack([A[6 * i:6 * i + 6] for i in range(len(key)) if tr[i]])
        ttr = np.concatenate([t[6 * i:6 * i + 6] for i in range(len(key)) if tr[i]])
        s2, *_ = np.linalg.lstsq(Atr, ttr, rcond=None)
        Ate = np.vstack([A[6 * i:6 * i + 6] for i in range(len(key)) if te[i]])
        tte = np.concatenate([t[6 * i:6 * i + 6] for i in range(len(key)) if te[i]])
        errs.append((tte - Ate @ s2).reshape(-1, n))
    loo = np.sqrt(np.mean(np.vstack(errs) ** 2, axis=0))

    if verbose:
        print("base parameters p = %d  (unidentifiable cols: %d, dependent cols: %d, of %d)" %
              (base["p"], len(base["unid"]), len(base["dep"]), 4 * n))
        print("cond(W) = %.1f   sigma_min(W) = %.3f   rank(A) = %d" % (sv[0] / sv[-1], sv[-1], rk))
        print("residual rms per joint [N.m]   : %s" %
              np.array2string(np.sqrt(np.mean(res.reshape(-1, n) ** 2, axis=0)), precision=3))
        print("leave-one-pose-out rms [N.m]   : %s" % np.array2string(loo, precision=3))
        if use_bias:
            print("fitted torque bias [N.m]       : %s" % np.array2string(sol[base["p"]:], precision=3))
        labs = theta_labels(n, base)
        print("\n  base parameter (units kg, kg.m)            fit      URDF     std    rel.err vs URDF")
        for a in range(base["p"]):
            print("  %-40s %8.3f %8.3f %7.3f   %s" % (labs[a][:40], sol[a], th0[a], std[a],
                                                     rel_err(sol[a], th0[a], 0.01)))
        print("  (rel.err = (fit-URDF)/|URDF|, '~0' when |URDF| < 0.01 kg.m)")
        print("\nParameters not listed (unidentifiable by statics): %s" %
              ", ".join(gamma_names(n)[k] for k in base["unid"]))
    return sol[:base["p"]], std[:base["p"]], th0



# ------------------------------------------- individual masses and COMs
def theta_matrix(base, n):
    """A (p x 4n) with theta = A @ gamma."""
    A = np.zeros((base["p"], 4 * n))
    for a, k in enumerate(base["ind"]):
        A[a, k] = 1.0
        for b, d in enumerate(base["dep"]):
            A[a, d] = base["beta"][a, b]
    return A


def minimax_params(theta, prior, base, n, mass_tol, com_tol=0.01, x_start=None):
    """Smallest possible MAXIMUM relative COM error vs URDF, with every mass within +-mass_tol of the
    URDF and the identified base parameters reproduced exactly.
    (COM components with |URDF| < com_tol are limited to com_tol in absolute terms instead.)
    Returns (feasible, max_com_rel_err, gamma)."""
    from scipy.optimize import minimize
    A = theta_matrix(base, n)
    g0 = prior_gamma(prior)
    m0 = np.array([p[0] for p in prior])
    c0 = np.array([p[1] for p in prior])
    mask = np.abs(c0) >= com_tol

    def split(g):
        m = g[0::4]
        return m, np.array([g[4 * j + 1:4 * j + 4] / m[j] for j in range(n)])

    def ineq(x):
        m, c = split(x[:4 * n])
        rel = np.abs(c - c0)[mask] / np.abs(c0)[mask]
        ab = com_tol - np.abs(c - c0)[~mask]
        return np.concatenate([x[-1] - rel, ab, mass_tol - np.abs(m - m0) / m0])

    corr = np.linalg.lstsq(A, theta - A @ g0, rcond=None)[0]
    cons = [{"type": "eq", "fun": lambda x: A @ x[:4 * n] - theta},
            {"type": "ineq", "fun": ineq}]
    starts = [g0 + corr]
    try:                                   # a smooth relative-error solution is a good second start
        starts.append(min_rel_error_params(theta, prior, base, n, verbose=False, mass_tol=mass_tol))
    except Exception:
        pass
    best = None
    for gs in starts:
        for t0 in (0.3, 0.05):
            r = minimize(lambda x: x[-1], np.append(gs, t0), method="SLSQP", constraints=cons,
                         options=dict(maxiter=1500, ftol=1e-13))
            g = r.x[:4 * n]
            viol = max(float(np.max(np.abs(A @ g - theta))), float(max(0.0, -np.min(ineq(r.x)))))
            # true max COM relative error of this solution (independent of the slack variable)
            m, c = split(g)
            tmax = float(np.max(np.abs(c - c0)[mask] / np.abs(c0)[mask]))
            cand = (viol < 1e-5, tmax, g)
            if best is None or (cand[0], -cand[1]) > (best[0], -best[1]):
                best = cand
    return best


def min_rel_error_params(theta, prior, base, n, com_tol=0.01, verbose=True, mass_tol=0.5):
    """Among ALL per-link (m, c) that reproduce the identified base parameters exactly
    (A gamma = theta), pick the one with the smallest relative error vs the URDF:
        min  sum_j [ ((m_j-m0_j)/m0_j)^2 + sum_k ((c_jk-c0_jk)/max(|c0_jk|,com_tol))^2 ]
    Only the directions the data cannot see are free, so the data-determined values keep their
    (unavoidable) error; the rest is pulled as close to the URDF as the constraints allow."""
    from scipy.optimize import minimize
    g0 = prior_gamma(prior)
    A = theta_matrix(base, n)
    m0 = np.array([p[0] for p in prior])
    c0 = np.array([p[1] for p in prior])

    def split(g):
        m = g[0::4]
        c = np.array([g[4 * j + 1:4 * j + 4] / m[j] for j in range(n)])
        return m, c

    def cost(g):
        m, c = split(g)
        e_m = (m - m0) / m0
        e_c = (c - c0) / np.maximum(np.abs(c0), com_tol)
        return float(np.sum(e_m ** 2) + np.sum(e_c ** 2))

    # start: URDF corrected to satisfy the constraints (minimum change in gamma)
    corr = np.linalg.lstsq(A, theta - A @ g0, rcond=None)[0]
    start = g0 + corr
    cons = {"type": "eq", "fun": lambda g: A @ g - theta, "jac": lambda g: A}
    bnds = [((1 - mass_tol) * m0[j], (1 + mass_tol) * m0[j]) if k == 0 else (None, None)
            for j in range(n) for k in range(4)]
    res = minimize(cost, start, method="SLSQP", constraints=[cons], bounds=bnds,
                   options=dict(maxiter=500, ftol=1e-14))
    g = res.x
    if verbose:
        print("\n  [min-rel] least relative error vs URDF subject to the identified base parameters "
              "(converged=%s, cost %.4f -> %.4f)" % (res.success, cost(start), cost(g)))
    return g


def individual_params(theta, prior, base, n, masses=None, mu=1e8, verbose=True, mass_anchor=0.05, min_rel=False, mass_tol=0.5, minimax=False):
    """Individual link masses / first moments consistent with the identified base
    parameters:   min ||D (gamma - gamma0)||^2   s.t.  A gamma = theta
    (gamma0 = URDF prior).  Statics only fixes theta; everything else stays as close
    to the prior as the constraints allow.  `masses` (list of n, kg, or None entries)
    adds measured link masses as extra (soft, heavy) constraints."""
    g0 = prior_gamma(prior)
    A = theta_matrix(base, n)
    if minimax:
        ok, t, g = minimax_params(theta, prior, base, n, mass_tol)
        if verbose:
            print("\n  [minimax] masses within +-%.1f%% of URDF; smallest possible max COM rel.error = %.1f%%  (%s)"
                  % (100 * mass_tol, 100 * t, "feasible" if ok else "NOT feasible"))
        masses = None
        mass_anchor = 0
        g_fixed = g
    elif min_rel:
        g = min_rel_error_params(theta, prior, base, n, verbose=verbose, mass_tol=mass_tol)
        masses = None
        mass_anchor = 0
        g_fixed = g
    else:
        g_fixed = None
    if mass_anchor and masses is None:
        # stage 1 (masses, same rule as static_gravity_solver): min-norm change from the URDF with
        # ONE relative unit of `mass_anchor`*m for mass and for moment of every link
        D1 = np.zeros(4 * n)
        for j, (m, c) in enumerate(prior):
            D1[4 * j:4 * j + 4] = 1.0 / (mass_anchor * m)
        H1 = np.diag(D1 ** 2) + mu * A.T @ A
        g1 = np.linalg.solve(H1, D1 ** 2 * g0 + mu * A.T @ theta)
        masses = [g1[4 * j] for j in range(n)]
        if verbose:
            print("\n  masses: anchored to the URDF with %.0f%% weight (as static_gravity_solver);"
                  " COM: static_base_id weights on the moments, masses held fixed." % (100 * mass_anchor))
    D = np.zeros(4 * n)
    for j, (m, c) in enumerate(prior):
        s = max(m, 0.5)
        D[4 * j] = 1.0 / s
        D[4 * j + 1:4 * j + 4] = 1.0 / (s * 0.15)
    rows, rhs, wts = [A], [theta], [np.full(base["p"], mu)]
    if masses is not None:
        for j, mj in enumerate(masses):
            if mj is None:
                continue
            r = np.zeros(4 * n)
            r[4 * j] = 1.0
            rows.append(r[None, :]); rhs.append(np.array([mj])); wts.append(np.array([1e6]))
    Ac = np.vstack(rows); bc = np.concatenate(rhs); w = np.concatenate(wts)
    H = np.diag(D ** 2) + Ac.T @ (w[:, None] * Ac)
    g = np.linalg.solve(H, D ** 2 * g0 + Ac.T @ (w * bc))
    if g_fixed is not None:
        g = g_fixed

    # how much of each parameter is pinned by the data (0 = free / prior only, 1 = determined)
    Ncon = Ac[:base["p"]] if masses is None else Ac
    u, sv, vt = np.linalg.svd(Ncon)
    rk = int(np.sum(sv > 1e-9 * sv[0]))
    Nsp = vt[rk:].T                                   # nullspace basis (4n x (4n-rk))
    determined = 1.0 - np.sum(Nsp ** 2, axis=1)

    if verbose:
        print("\n  MASS [kg]")
        print("  link     URDF      est   rel.err")
        for j in range(n):
            print("   %d    %7.3f  %7.3f  %s" % (j + 1, prior[j][0], g[4 * j], rel_err(g[4 * j], prior[j][0], 1e-9)))
        print("\n  COM in link frame [m]  (URDF -> est  rel.err ; '~0' when |URDF| < 10 mm)   | determined (m,mcx,mcy,mcz)")
        print("  link            x                          y                          z              |dCOM| mm |")
        for j in range(n):
            m, mc = g[4 * j], g[4 * j + 1:4 * j + 4]
            m0, c0 = prior[j]
            c = mc / m if abs(m) > 1e-6 else np.full(3, np.nan)
            cells = ["%8.4f->%8.4f %s" % (c0[k], c[k], rel_err(c[k], c0[k], 0.01)) for k in range(3)]
            det = determined[4 * j:4 * j + 4]
            print("   %d   %s  %s  %s  %6.1f  | %s" % ((j + 1,) + tuple(cells) +
                  (1000 * np.linalg.norm(c - c0), " ".join("%.2f" % d for d in det))))
        print("\n  determined = 1.00 -> fixed by the data; 0.00 -> not observable by statics, value is just"
              " the URDF prior (or measured mass); in between -> only a combination is fixed.")
    return g, determined

# ------------------------------------------------------- exciting poses
def pose_cost(Ws, l1=1.0, l2=1.0):
    s = np.linalg.svd(np.vstack(Ws), compute_uv=False)
    smin = max(s[-1], 1e-9)
    return l1 * s[0] / smin + l2 / smin, s[0] / smin, smin


def optimize_poses(chain, base, N=14, iters=4000, restarts=4, seed=0, l1=1.0, l2=1.0, g=G):
    rng = np.random.default_rng(seed)
    best = (np.inf, None, None)
    for r in range(restarts):
        X = rng.uniform(-LIM, LIM, (N, 6))
        Ws = [W_of(np.radians(x), chain, base, g) for x in X]
        c, _, _ = pose_cost(Ws, l1, l2)
        for it in range(iters):
            i = rng.integers(N)
            sig = 40.0 * (1 - it / iters) + 3.0
            xn = np.clip(X[i] + rng.normal(0, sig, 6), -LIM, LIM)
            Wn = W_of(np.radians(xn), chain, base, g)
            old = Ws[i]
            Ws[i] = Wn
            cn, _, _ = pose_cost(Ws, l1, l2)
            if cn < c:
                c, X[i] = cn, xn
            else:
                Ws[i] = old
        if c < best[0]:
            best = (c, X.copy(), None)
    X = np.round(best[1])                                  # whole degrees
    Ws = [W_of(np.radians(x), chain, base, g) for x in X]
    c, cond, smin = pose_cost(Ws, l1, l2)
    return X, c, cond, smin


def load_csv(path):
    """Accepts both formats: [q1..q6,tau1..tau6] or the pose/dir/n/q*/tau*/tau_std* log."""
    d = np.atleast_1d(np.genfromtxt(path, delimiter=",", names=True))
    names = d.dtype.names
    cols = ["q%d" % i for i in range(1, 7)] + ["tau%d" % i for i in range(1, 7)]
    if all(c in names for c in cols):
        return np.column_stack([d[c] for c in cols])
    cols = ["q%d_deg" % i for i in range(1, 7)] + ["tau%d_Nm" % i for i in range(1, 7)]
    return np.column_stack([d[c] for c in cols])


# -------------------------------------------------------------- self test
def selftest(urdf):
    chain, prior = load_urdf(urdf)
    base = base_structure(chain)
    print("== self test ==  base parameters p = %d / %d" % (base["p"], 4 * len(chain)))
    rng = np.random.default_rng(1)
    gam_true = prior_gamma(prior) * (1 + 0.3 * rng.standard_normal(4 * len(chain)))
    bias = rng.normal(0, 0.1, 6)
    rows = []
    for pose in POSES + POSES:
        q = np.radians(np.array(pose, float))
        tau = regressor(q, chain) @ gam_true + bias + rng.normal(0, 0.05, 6)
        rows.append(list(pose) + list(tau))
    data = np.array(rows, float)
    th, std, th0 = fit_base(data, chain, prior, base)
    th_true = theta_of(gam_true, base)
    print("max |theta_fit - theta_true| = %.4f  (max std %.4f)" % (np.max(np.abs(th - th_true)), std.max()))
    g_ind, det = individual_params(th, prior, base, len(chain))
    print("theta reproduced by individual params: max err %.2e" % np.max(np.abs(theta_of(g_ind, base) - th)))
    return np.max(np.abs(th - th_true))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["fit", "poses", "selftest"])
    ap.add_argument("--urdf", default="m1013.urdf")
    ap.add_argument("--csv", default="")
    ap.add_argument("--n", type=int, default=14)
    ap.add_argument("--no-bias", action="store_true")
    ap.add_argument("--individual", action="store_true", help="also print per-link masses and COMs")
    ap.add_argument("--mass-anchor", type=float, default=0.05,
                    help="relative anchoring of the masses to the URDF (0.05 = static_gravity_solver rule); "
                         "0 = pure static_base_id weights for mass and COM")
    ap.add_argument("--min-rel", action="store_true",
                    help="choose, among all solutions that fit the data, the one with the smallest relative error vs the URDF")
    ap.add_argument("--mass-tol", type=float, default=0.05,
                    help="with --min-rel: masses may move at most this fraction from the URDF (default 0.05)")
    ap.add_argument("--minimax", action="store_true",
                    help="minimise the MAXIMUM relative COM error vs URDF with masses within --mass-tol")
    ap.add_argument("--mass-limit", type=float, default=0.0,
                    help="with --minimax: max relative mass error, e.g. 0.01 = 1%% (overrides --mass-tol)")
    ap.add_argument("--com-limit", type=float, default=0.0,
                    help="with --minimax: target max relative COM error, e.g. 0.05; reports whether it is reachable "
                         "and the mass tolerance that would be needed")
    ap.add_argument("--masses", default="", help="comma list of 6 measured link masses [kg], use - to skip one")
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()

    if a.cmd == "selftest":
        selftest(a.urdf)
        return
    chain, prior = load_urdf(a.urdf)
    base = base_structure(chain)
    if a.cmd == "fit":
        data = load_csv(a.csv)
        th, std, th0 = fit_base(data, chain, prior, base, use_bias=not a.no_bias)
        if a.individual or a.masses or a.min_rel or a.minimax or a.mass_anchor != 0.05:
            ms = None
            if a.masses:
                ms = [None if x.strip() in ("-", "") else float(x) for x in a.masses.split(",")]
            mt = a.mass_limit if a.mass_limit > 0 else a.mass_tol
            if a.minimax and a.com_limit > 0:
                ok, t, _ = minimax_params(th, prior, base, len(chain), mt)
                print("\n  target: mass within %.1f%% and COM within %.1f%% -> best achievable COM error %.1f%% : %s"
                      % (100 * mt, 100 * a.com_limit, 100 * t, "REACHED" if t <= a.com_limit + 1e-6 else "NOT reachable"))
                if t > a.com_limit + 1e-6:        # find the smallest mass tolerance that reaches the COM target
                    lo, hi = mt, 0.2
                    for _ in range(14):
                        mid = 0.5 * (lo + hi)
                        ok2, t2, _g = minimax_params(th, prior, base, len(chain), mid)
                        if ok2 and t2 <= a.com_limit:
                            hi = mid
                        else:
                            lo = mid
                    print("  -> COM <= %.1f%% needs masses allowed to move about +-%.1f%%" % (100 * a.com_limit, 100 * hi))
                    mt = hi
            individual_params(th, prior, base, len(chain), masses=ms, mass_anchor=a.mass_anchor,
                              min_rel=a.min_rel, mass_tol=mt, minimax=a.minimax)
    else:
        X, c, cond, smin = optimize_poses(chain, base, N=a.n, seed=a.seed)
        print("# p=%d base params, cond(W)=%.1f, sigma_min=%.3f" % (base["p"], cond, smin))
        Wcur = [W_of(np.radians(np.array(p, float)), chain, base) for p in POSES]
        _, c0, s0 = pose_cost(Wcur)
        print("# your current POSES: cond(W)=%.1f, sigma_min=%.3f" % (c0, s0))
        print("POSES = [")
        for x in X:
            print("    [%s]," % ", ".join("%d" % v for v in x))
        print("]")


if __name__ == "__main__":
    main()
