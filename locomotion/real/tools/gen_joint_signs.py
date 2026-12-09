#!/usr/bin/env python3
"""Compute, with the MuJoCo biped model, where the foot goes when each joint moves +0.3 rad.

Used to write ../joint_signs.md. Needs mujoco (robot PC only). Base frame: +x forward, +y left, +z up.
Points tracked (all fixed to the foot = ankle_roll body):
  heel-center : centre of the foot collision box
  toe         : 8 cm in front of the box centre (at the zero pose)
  outer edge  : 3 cm to the outside of the box centre (left foot +y, right foot -y)
"""
import os
import sys

import mujoco
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
from sim_fixed_cmd import DEFAULT_MJCF, load_model  # noqa: E402

DELTA = 0.3
m = load_model(DEFAULT_MJCF)
d = mujoco.MjData(m)
names = [m.actuator(i).name for i in range(m.nu)]


def foot_points(q, side):
    d.qpos[:] = 0
    d.qpos[3] = 1
    d.qpos[7:] = q
    mujoco.mj_kinematics(m, d)
    b = m.body(f"leg_{side}_ankle_roll").id
    g = [i for i in range(m.ngeom) if m.geom_bodyid[i] == b and m.geom_contype[i]][0]
    return b, g


def world_points(q, side, local_pts):
    b, _ = foot_points(q, side)
    R = d.xmat[b].reshape(3, 3)
    return [d.xpos[b] + R @ p for p in local_pts]


rows = []
for base_name, base_q in (("zero", np.zeros(12)),):
    for i, n in enumerate(names):
        side = "left" if "left" in n else "right"
        out = 1.0 if side == "left" else -1.0
        b, g = foot_points(base_q, side)
        R = d.xmat[b].reshape(3, 3)
        c = d.geom_xpos[g].copy()
        world0 = [c, c + np.array([0.08, 0, 0]), c + np.array([0, 0.03 * out, 0])]
        local = [R.T @ (p - d.xpos[b]) for p in world0]
        q1 = base_q.copy()
        q1[i] += DELTA
        world1 = world_points(q1, side, local)
        dlt = [np.round((w1 - w0) * 100, 1) for w0, w1 in zip(world0, world1)]
        rows.append((n, dlt))
        print(f"{i:2d} {n:30s} centre {dlt[0]} cm  toe {dlt[1]} cm  outer {dlt[2]} cm")
