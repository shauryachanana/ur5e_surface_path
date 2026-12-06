#!/usr/bin/env python3
"""replay_trajectory.py <robot_ip> <final_trajectory.csv> [time_scale]
time_scale > 1 slows the motion down (5.0 = 5x slower). Default 5.0."""
import csv, sys
import numpy as np
import rtde_control

UR_ORDER = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
            "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]

ip, path = sys.argv[1], sys.argv[2]
time_scale = float(sys.argv[3]) if len(sys.argv) > 3 else 5.0

with open(path) as f:
    r = csv.reader(f)
    header = next(r)
    data = np.array([[float(x) for x in row] for row in r])

# reorder columns to the robot's joint order (in case MoveIt's order differs)
cols = [header.index(n) for n in UR_ORDER]
t = data[:, 0] * time_scale
q = data[:, cols]

# 2. stream the trajectory at 500 Hz (e-series control rate)
dt, lookahead, gain = 0.002, 0.1, 300
tk_all = np.arange(0.0, t[-1] + dt, dt)
targets = np.column_stack([np.interp(tk_all, t, q[:, j]) for j in range(6)])
print(f"{len(targets)} targets, replay takes {t[-1] / 60:.1f} min")

ctrl = rtde_control.RTDEControlInterface(ip)

# 1. move slowly to the first trajectory point
print("moveJ to start...")
ctrl.moveJ(q[0].tolist(), 0.2, 0.3)          # 0.2 rad/s, 0.3 rad/s^2

try:
    for target in targets:
        t0 = ctrl.initPeriod()
        ctrl.servoJ(target.tolist(), 0.5, 0.5, dt, lookahead, gain)
        ctrl.waitPeriod(t0)
finally:
    ctrl.servoStop()
    ctrl.stopScript()
print("done")