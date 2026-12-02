#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
draw_path.py - draw the trajectory path of your dsr_special commands WITHOUT moving the robot.

It runs your demo script (default demo_special.py) in a simulation: every command (movej_deg,
moveline, movecircle, movearc, movehelix, movebspline) is planned by your own code
(dsr_special / home_line / ik_pieper), the joint waypoints that WOULD be sent to
move_spline_joint are captured, and the next command starts from the end of the previous one.
No ROS master and no robot are needed.

    python3 draw_path.py                          # demo_special.py, start at home [0,0,0,0,0,0]
    python3 draw_path.py my_demo.py               # any script that uses dsr_special
    python3 draw_path.py --start 0 -20 100 0 80 0 # start from other joint angles (deg)
    python3 draw_path.py --show                   # also open the interactive window (rotate the 3D plot)
    python3 draw_path.py --actual ~/ee_log.csv    # overlay a recorded path (ee_vel_acc_reader _log_csv,
                                                  # or live_monitor _log_csv) in black
    python3 draw_path.py --out my_path.png
    python3 draw_path.py --save-plan ~/plan.csv   # planned path for live_path.py (_plan:=~/plan.csv)

Output: one PNG with the 3D path, top view (XY), side view (XZ) and the joint angles, plus a
table of every command (length, waypoints, largest joint step, largest second difference).
The plotted path is the waypoint polyline (planned); the controller's spline is smoother.
"""
import os
import sys
import types
import argparse
import runpy

import numpy as np

# ---- run without ROS if it is not installed / sourced ----
try:
    import rospy  # noqa: F401
    from std_msgs.msg import Float64MultiArray  # noqa: F401
except ImportError:
    rospy = types.ModuleType("rospy")
    rospy.core = types.SimpleNamespace(is_initialized=lambda: True)
    rospy.init_node = lambda *a, **k: None
    sys.modules["rospy"] = rospy
    std_msgs = types.ModuleType("std_msgs")
    std_msgs.msg = types.ModuleType("std_msgs.msg")

    class _F64(object):
        def __init__(self, data=None):
            self.data = data or []
    std_msgs.msg.Float64MultiArray = _F64
    sys.modules["std_msgs"] = std_msgs
    sys.modules["std_msgs.msg"] = std_msgs.msg


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("demo", nargs="?", default="demo_special.py")
    ap.add_argument("--start", nargs=6, type=float, default=[0, 0, 0, 0, 0, 0], metavar="DEG")
    ap.add_argument("--out", default="trajectory_path.png")
    ap.add_argument("--show", action="store_true")
    ap.add_argument("--actual", default="", help="CSV with a recorded path to overlay")
    ap.add_argument("--save-plan", default="", help="write the planned flange path (x,y,z,command) to this CSV, for live_path.py")
    ap.add_argument("--dir", default=os.path.dirname(os.path.abspath(__file__)),
                    help="folder with dsr_special.py, home_line.py, doosan_paths.py, ik_pieper.py")
    a = ap.parse_args()

    sys.path.insert(0, os.path.abspath(a.dir))
    sys.path.insert(0, os.getcwd())
    import dsr_special as ds
    from ik_pieper import fk_dh, T_to_posx

    state = {"q": np.array(a.start, float)}
    segs, fails = [], []
    cur = {"name": "?"}

    # ---------- patches: no ROS, no waiting, nothing is sent ----------
    def fake_read_state():
        T = fk_dh(state["q"])
        return np.radians(state["q"]), np.array(T_to_posx(T), float), T[:3, :3].copy()

    def fake_send(Q_deg, vel, acc, time=0.0):
        Q = np.asarray(Q_deg, float)
        segs.append(dict(name=cur["name"], q0=state["q"].copy(), Q=Q))
        state["q"] = Q[-1].copy()
        return True

    def fake_movej(q, vel=15.0, acc=30.0, time=0.0, wait=True):
        q = np.asarray(q, float)
        Q = state["q"] + np.linspace(0, 1, 41)[1:, None] * (q - state["q"])
        segs.append(dict(name=cur["name"], q0=state["q"].copy(), Q=Q))
        state["q"] = q.copy()
        return True

    ds.init = lambda *args, **kw: None
    ds.read_state = fake_read_state
    ds.mwait = lambda *args, **kw: True
    ds._send = fake_send
    ds.movej_deg = fake_movej

    def wrap(fn, name):
        def inner(*args, **kw):
            cur["name"] = "%d %s" % (len(segs) + len(fails) + 1, name)
            try:
                return fn(*args, **kw)
            except Exception as e:                       # show which command cannot be planned
                fails.append((cur["name"], str(e)))
                print("[FAILED] %s: %s" % (cur["name"], e))
                return False
        return inner

    for n in ("movej_deg", "moveline", "movecircle", "movearc", "movehelix", "movebspline"):
        setattr(ds, n, wrap(getattr(ds, n), n))

    # ---------- run the demo (planning only) ----------
    demo = a.demo if os.path.exists(a.demo) else os.path.join(a.dir, a.demo)
    print("simulating", demo, "from q =", a.start, "\n")
    runpy.run_path(demo, run_name="__main__")

    if not segs:
        sys.exit("no command was planned")

    # ---------- Cartesian paths from the joint waypoints ----------
    paths, stats = [], []
    for s in segs:
        Qall = np.vstack([s["q0"], s["Q"]])
        P = np.array([fk_dh(q)[:3, 3] for q in Qall])
        paths.append(P)
        L = float(np.sum(np.linalg.norm(np.diff(P, axis=0), axis=1)))
        step = np.degrees(np.abs(np.diff(np.radians(Qall), axis=0))).max() if len(Qall) > 1 else 0.0
        kink = np.abs(Qall[2:] - 2 * Qall[1:-1] + Qall[:-2]).max() if len(Qall) > 2 else 0.0
        stats.append((s["name"], len(s["Q"]), L, step, kink))

    print("\n%-20s %9s %10s %12s %12s" % ("command", "waypoints", "length mm", "max step deg", "max kink deg"))
    for n, w, L, st, k in stats:
        print("%-20s %9d %10.1f %12.2f %12.2f" % (n, w, L, st, k))
    print("\nflange extent per command [mm]  (min .. max)")
    print("%-20s %17s %17s %17s" % ("command", "x", "y", "z"))
    for s_, P in zip(segs, paths):
        lo, hi = P.min(0), P.max(0)
        print("%-20s %7.0f .. %-7.0f %7.0f .. %-7.0f %7.0f .. %-7.0f" %
              (s_["name"], lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]))
    if fails:
        print("\n%d command(s) could not be planned:" % len(fails))
        for n, m in fails:
            print("  ", n, "->", m)

    if a.save_plan:
        rows = np.vstack([np.column_stack([P, np.full(len(P), i + 1)]) for i, P in enumerate(paths)])
        np.savetxt(os.path.expanduser(a.save_plan), rows, delimiter=",", header="x,y,z,command", comments="", fmt="%.3f")
        print("planned path saved to", os.path.expanduser(a.save_plan))

    actual = None
    if a.actual:
        d = np.genfromtxt(os.path.expanduser(a.actual), delimiter=",", names=True)
        for cols in (("pos_x", "pos_y", "pos_z"), ("x_x", "x_y", "x_z")):
            if all(c in d.dtype.names for c in cols):
                actual = np.column_stack([d[c] for c in cols])
                break
        if actual is None:
            print("[warn] --actual: no pos_x/pos_y/pos_z or x_x/x_y/x_z columns found")

    # ---------- plot ----------
    import matplotlib
    if not a.show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d import Axes3D  # noqa: F401

    cols = plt.cm.tab10(np.linspace(0, 1, 10))
    fig = plt.figure(figsize=(15, 10))
    ax3 = fig.add_subplot(2, 2, 1, projection="3d")
    axy = fig.add_subplot(2, 2, 2)
    axz = fig.add_subplot(2, 2, 3)
    axj = fig.add_subplot(2, 2, 4)

    allP = np.vstack(paths)
    for i, (s, P) in enumerate(zip(segs, paths)):
        c = cols[i % 10]
        lab = s["name"]
        ax3.plot(P[:, 0], P[:, 1], P[:, 2], color=c, lw=1.8, label=lab)
        axy.plot(P[:, 0], P[:, 1], color=c, lw=1.8, label=lab)
        axz.plot(P[:, 0], P[:, 2], color=c, lw=1.8, label=lab)
        ax3.scatter(*P[0], color=c, s=18)
        axy.plot(P[0, 0], P[0, 1], "o", color=c, ms=4)
        axz.plot(P[0, 0], P[0, 2], "o", color=c, ms=4)
    P0 = paths[0][0]
    ax3.scatter(*P0, color="green", s=70, marker="^", label="start")
    ax3.scatter(*paths[-1][-1], color="red", s=70, marker="s", label="end")
    axy.plot(P0[0], P0[1], "^", color="green", ms=9)
    axy.plot(paths[-1][-1, 0], paths[-1][-1, 1], "s", color="red", ms=8)
    axz.plot(P0[0], P0[2], "^", color="green", ms=9)
    axz.plot(paths[-1][-1, 0], paths[-1][-1, 2], "s", color="red", ms=8)
    if actual is not None:
        ax3.plot(actual[:, 0], actual[:, 1], actual[:, 2], "k-", lw=0.9, label="actual")
        axy.plot(actual[:, 0], actual[:, 1], "k-", lw=0.9)
        axz.plot(actual[:, 0], actual[:, 2], "k-", lw=0.9)

    # equal axes for the 3D plot
    ctr = (allP.max(0) + allP.min(0)) / 2
    half = max((allP.max(0) - allP.min(0)).max() / 2, 50.0)
    ax3.set_xlim(ctr[0] - half, ctr[0] + half)
    ax3.set_ylim(ctr[1] - half, ctr[1] + half)
    ax3.set_zlim(ctr[2] - half, ctr[2] + half)
    ax3.set_xlabel("x [mm]"); ax3.set_ylabel("y [mm]"); ax3.set_zlabel("z [mm]")
    ax3.set_title("flange path (3D)")
    ax3.legend(fontsize=7, loc="upper left")
    axy.set_aspect("equal", adjustable="datalim"); axy.grid(True)
    axy.set_xlabel("x [mm]"); axy.set_ylabel("y [mm]"); axy.set_title("top view (XY)")
    axz.set_aspect("equal", adjustable="datalim"); axz.grid(True)
    axz.set_xlabel("x [mm]"); axz.set_ylabel("z [mm]"); axz.set_title("side view (XZ)")

    # joint angles along the whole sequence (waypoint index)
    k = 0
    for i, s in enumerate(segs):
        Qall = np.vstack([s["q0"], s["Q"]])
        idx = np.arange(k, k + len(Qall))
        for j in range(6):
            axj.plot(idx, Qall[:, j], color=plt.cm.tab10(j), lw=1.2, label="J%d" % (j + 1) if i == 0 else None)
        axj.axvline(k, color="gray", lw=0.4, ls=":")
        k += len(Qall)
    axj.set_xlabel("waypoint index (dotted line = new command)"); axj.set_ylabel("joint angle [deg]")
    axj.set_title("joint angles"); axj.grid(True); axj.legend(ncol=6, fontsize=7)

    fig.tight_layout()
    fig.savefig(a.out, dpi=130)
    print("\nsaved", os.path.abspath(a.out))
    if a.show:
        plt.show()


if __name__ == "__main__":
    main()
