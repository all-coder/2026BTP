#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
live_path.py - track the flange (end effector) of the Doosan M1013 live and draw its path.

Run it in its own terminal while a motion script (demo_special.py, movesj ...) moves the robot:
    source ~/catkin_ws/devel/setup.bash
    python3 live_path.py
    python3 live_path.py _plan:=/home/shiv/plan.csv     # overlay the PLANNED path (gray)

Planned path file: python3 draw_path.py --save-plan ~/plan.csv   (no robot needed)

Window: 3D path, top view (XY), side view (XZ) and linear speed vs time.
  keys:  c = clear the drawn path     s = save a PNG now
On exit (close the window or Ctrl+C) it saves  _out (PNG) and  _csv (t, x, y, z, speed).

Options (ROS private params):  _ns:=dsr01m1013  _plan:=file.csv  _out:=~/live_path.png
                               _csv:=~/live_path.csv  _max_pts:=20000  _fps:=5

Source: /<ns>/state  current_posx [mm] and current_velx [mm/s]. The topic publishes at 100 Hz but
the data refreshes at ~10 Hz, so a point is added only when sync_time advances.
"""
import os
import csv
import threading
import time as _t

import numpy as np
import rospy
from dsr_msgs.msg import RobotState


class LivePath(object):
    def __init__(self):
        self.ns = rospy.get_param("~ns", "dsr01m1013")
        self.plan_file = os.path.expanduser(str(rospy.get_param("~plan", "")))
        self.out_png = os.path.expanduser(str(rospy.get_param("~out", "~/live_path.png")))
        self.out_csv = os.path.expanduser(str(rospy.get_param("~csv", "~/live_path.csv")))
        self.max_pts = int(rospy.get_param("~max_pts", 20000))
        self.fps = float(rospy.get_param("~fps", 5.0))

        self.lock = threading.Lock()
        self.t0 = None
        self.last_t = None
        self.T, self.X, self.Y, self.Z, self.V = [], [], [], [], []

        self.plan = None
        if self.plan_file:
            self.plan = np.genfromtxt(self.plan_file, delimiter=",", names=True)
            self.plan = np.column_stack([self.plan["x"], self.plan["y"], self.plan["z"]])
            print("planned path: %d points from %s" % (len(self.plan), self.plan_file))

        rospy.Subscriber("/%s/state" % self.ns, RobotState, self.cb, queue_size=1)

    # ---------- data ----------
    def cb(self, msg):
        t = msg.sync_time
        with self.lock:
            if self.last_t is not None and t <= self.last_t + 1e-6:
                return                                    # repeated sample
            self.last_t = t
            if self.t0 is None:
                self.t0 = t
            x, y, z = msg.current_posx[0], msg.current_posx[1], msg.current_posx[2]
            v = float(np.linalg.norm(msg.current_velx[:3]))
            self.T.append(t - self.t0); self.X.append(x); self.Y.append(y); self.Z.append(z); self.V.append(v)
            if len(self.T) > self.max_pts:
                for L in (self.T, self.X, self.Y, self.Z, self.V):
                    del L[0]

    def clear(self):
        with self.lock:
            self.T, self.X, self.Y, self.Z, self.V = [], [], [], [], []
            self.t0 = None

    def snapshot(self):
        with self.lock:
            return (np.array(self.T), np.array(self.X), np.array(self.Y), np.array(self.Z), np.array(self.V))

    # ---------- figure ----------
    def build(self):
        import matplotlib.pyplot as plt
        from mpl_toolkits.mplot3d import Axes3D  # noqa: F401
        self.plt = plt
        self.fig = plt.figure(figsize=(14, 9))
        self.a3 = self.fig.add_subplot(2, 2, 1, projection="3d")
        self.axy = self.fig.add_subplot(2, 2, 2)
        self.axz = self.fig.add_subplot(2, 2, 3)
        self.av = self.fig.add_subplot(2, 2, 4)
        if self.plan is not None:
            P = self.plan
            self.a3.plot(P[:, 0], P[:, 1], P[:, 2], color="0.65", lw=1.2, ls="--", label="planned")
            self.axy.plot(P[:, 0], P[:, 1], color="0.65", lw=1.2, ls="--")
            self.axz.plot(P[:, 0], P[:, 2], color="0.65", lw=1.2, ls="--")
        self.l3, = self.a3.plot([], [], [], "b-", lw=1.6, label="actual")
        self.p3, = self.a3.plot([], [], [], "ro", ms=7)
        self.lxy, = self.axy.plot([], [], "b-", lw=1.4)
        self.pxy, = self.axy.plot([], [], "ro", ms=6)
        self.lxz, = self.axz.plot([], [], "b-", lw=1.4)
        self.pxz, = self.axz.plot([], [], "ro", ms=6)
        self.lv, = self.av.plot([], [], "b-", lw=1.2)
        self.a3.set_xlabel("x [mm]"); self.a3.set_ylabel("y [mm]"); self.a3.set_zlabel("z [mm]")
        self.a3.legend(fontsize=8, loc="upper left")
        self.axy.set_xlabel("x [mm]"); self.axy.set_ylabel("y [mm]"); self.axy.set_title("top view (XY)")
        self.axz.set_xlabel("x [mm]"); self.axz.set_ylabel("z [mm]"); self.axz.set_title("side view (XZ)")
        self.av.set_xlabel("time [s]"); self.av.set_ylabel("|v| [mm/s]"); self.av.set_title("flange linear speed")
        for a in (self.axy, self.axz, self.av):
            a.grid(True)
        self.fig.tight_layout()
        self.fig.canvas.mpl_connect("key_press_event", self.on_key)
        return self.fig

    def on_key(self, ev):
        if ev.key == "c":
            self.clear()
        elif ev.key == "s":
            self.save(png_only=True)

    @staticmethod
    def _limits(pts):
        lo, hi = pts.min(0), pts.max(0)
        ctr = (lo + hi) / 2
        half = max((hi - lo).max() / 2, 50.0) * 1.08
        return ctr, half

    def update(self, _frame=None):
        T, X, Y, Z, V = self.snapshot()
        if len(T) < 1:
            return
        pts = np.column_stack([X, Y, Z])
        if self.plan is not None:
            pts = np.vstack([pts, self.plan])
        ctr, half = self._limits(pts)
        self.l3.set_data(X, Y); self.l3.set_3d_properties(Z)
        self.p3.set_data([X[-1]], [Y[-1]]); self.p3.set_3d_properties([Z[-1]])
        self.a3.set_xlim(ctr[0] - half, ctr[0] + half)
        self.a3.set_ylim(ctr[1] - half, ctr[1] + half)
        self.a3.set_zlim(ctr[2] - half, ctr[2] + half)
        self.lxy.set_data(X, Y); self.pxy.set_data([X[-1]], [Y[-1]])
        self.lxz.set_data(X, Z); self.pxz.set_data([X[-1]], [Z[-1]])
        for ax, (i, j) in ((self.axy, (0, 1)), (self.axz, (0, 2))):
            ax.set_xlim(ctr[i] - half, ctr[i] + half)
            ax.set_ylim(ctr[j] - half, ctr[j] + half)
            ax.set_aspect("equal", adjustable="box")
        self.lv.set_data(T, V)
        self.av.set_xlim(0, max(T[-1], 5.0))
        self.av.set_ylim(0, max(V.max() * 1.1, 10.0))
        self.a3.set_title("flange path (3D)   x=%.0f y=%.0f z=%.0f mm   |v|=%.0f mm/s" %
                          (X[-1], Y[-1], Z[-1], V[-1]))

    def save(self, png_only=False):
        T, X, Y, Z, V = self.snapshot()
        if len(T) == 0:
            return
        self.update()
        self.fig.savefig(self.out_png, dpi=130)
        print("saved", self.out_png)
        if not png_only:
            with open(self.out_csv, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["t", "x", "y", "z", "speed"])
                w.writerows(zip(T, X, Y, Z, V))
            print("saved", self.out_csv)


def main():
    rospy.init_node("live_path", anonymous=True)
    lp = LivePath()
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    fig = lp.build()
    anim = FuncAnimation(fig, lp.update, interval=int(1000.0 / lp.fps), cache_frame_data=False)  # noqa: F841
    print("tracking /%s/state ...  keys: c = clear path, s = save PNG; close the window to save and exit" % lp.ns)
    try:
        plt.show()
    except KeyboardInterrupt:
        pass
    lp.save()


if __name__ == "__main__":
    main()
