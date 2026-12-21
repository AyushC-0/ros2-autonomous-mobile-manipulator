#!/usr/bin/env python3
"""Offline preview: assemble the generated STLs at their URDF joint transforms
(zero pose) and render with matplotlib. Headless-safe (Agg backend)."""
import os
import numpy as np
import trimesh
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

MESH = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                    "src", "mobile_manipulator", "meshes")


def T(x, y, z):
    m = np.eye(4); m[:3, 3] = [x, y, z]; return m


def Rrpy(r, p, y):
    cr, sr = np.cos(r), np.sin(r); cp, sp = np.cos(p), np.sin(p); cy, sy = np.cos(y), np.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    m = np.eye(4); m[:3, :3] = Rz @ Ry @ Rx; return m


def chain(*mats):
    out = np.eye(4)
    for m in mats:
        out = out @ m
    return out


# Build world transforms at zero joint configuration.
base = np.eye(4)
T_chassis = chain(base, T(0, 0, 0.155))
wheel_rpy = Rrpy(np.pi / 2, 0, 0)
wheels = {
    "front_left": chain(T_chassis, T(0.155, 0.235, -0.055), wheel_rpy),
    "rear_left": chain(T_chassis, T(-0.155, 0.235, -0.055), wheel_rpy),
    "front_right": chain(T_chassis, T(0.155, -0.235, -0.055), wheel_rpy),
    "rear_right": chain(T_chassis, T(-0.155, -0.235, -0.055), wheel_rpy),
}
T_pedestal = chain(T_chassis, T(0, 0, 0.195))
T_armbase = chain(T_pedestal, T(0, 0, 0.12))
T_shoulder = chain(T_armbase, T(0, 0, 0.08))
T_elbow = chain(T_shoulder, T(0.32, 0, 0))
T_wrist = chain(T_elbow, T(0.30, 0, 0))
T_lfinger = chain(T_wrist, T(0.04, 0.09, 0))
T_rfinger = chain(T_wrist, T(0.04, -0.09, 0))
T_llip = chain(T_lfinger, T(0.08, -0.009, -0.053))
T_rlip = chain(T_rfinger, T(0.08, 0.009, -0.053))
T_lidar = chain(T_chassis, T(0.245, 0, 0.11))
T_cmount = chain(T_chassis, T(0.21, -0.18, 0.325))
T_cam = chain(T_cmount, T(0, 0, 0.26), Rrpy(0, 0.32, 0.28))

# (mesh, world_transform, rgb colour)
YELLOW = (0.95, 0.66, 0.05); BLACK = (0.08, 0.08, 0.09)
RUBBER = (0.10, 0.10, 0.11); METAL = (0.62, 0.64, 0.67)
DGRAY = (0.30, 0.32, 0.35); WHITE = (0.92, 0.92, 0.94)
parts = [
    ("chassis.stl", T_chassis, YELLOW),
    ("bumper.stl", chain(T_chassis, T(0.30, 0, -0.01)), BLACK),
    ("bumper.stl", chain(T_chassis, T(-0.30, 0, -0.01)), BLACK),
    ("pedestal.stl", T_pedestal, DGRAY),
    ("arm_base.stl", chain(T_armbase, T(0, 0, 0.04)), WHITE),
    ("shoulder_beam.stl", chain(T_shoulder, T(0.16, 0, 0)), WHITE),
    ("shoulder_boss.stl", chain(T_shoulder, T(0.16, 0, 0)), BLACK),
    ("elbow_beam.stl", chain(T_elbow, T(0.15, 0, 0)), WHITE),
    ("elbow_boss.stl", chain(T_elbow, T(0.15, 0, 0)), BLACK),
    ("gripper_housing.stl", chain(T_wrist, T(0.02, 0, 0)), (0.20, 0.21, 0.24)),
    ("gripper_rails.stl", chain(T_wrist, T(0.02, 0, 0)), (0.80, 0.82, 0.85)),
    ("jaw.stl", chain(T_lfinger, T(0.08, 0, 0)), METAL),
    ("jaw_pad.stl", chain(T_lfinger, T(0.08, -0.00675, -0.0025)), RUBBER),
    ("claw_tip.stl", T_llip, (0.13, 0.13, 0.15)),
    ("jaw.stl", chain(T_rfinger, T(0.08, 0, 0)), METAL),
    ("jaw_pad.stl", chain(T_rfinger, T(0.08, 0.00675, -0.0025)), RUBBER),
    ("claw_tip.stl", chain(T_rlip, Rrpy(0, 0, np.pi)), (0.13, 0.13, 0.15)),
    ("lidar.stl", T_lidar, (0.13, 0.13, 0.15)),
    ("camera_mount.stl", T_cmount, DGRAY),
    ("camera.stl", T_cam, (0.10, 0.10, 0.12)),
    ("camera_lens.stl", T_cam, (0.58, 0.60, 0.63)),
    ("camera_glass.stl", T_cam, (0.05, 0.18, 0.34)),
]
for name, X in wheels.items():
    parts.append(("wheel_tire.stl", X, RUBBER))
    parts.append(("wheel_hub.stl", X, METAL))

# Load and transform triangles.
tris, cols = [], []
light = np.array([0.4, 0.3, 0.85]); light = light / np.linalg.norm(light)
for fname, X, rgb in parts:
    m = trimesh.load(os.path.join(MESH, fname))
    v = m.vertices @ X[:3, :3].T + X[:3, 3]
    f = m.faces
    tri = v[f]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    nn = np.linalg.norm(n, axis=1, keepdims=True); nn[nn == 0] = 1; n = n / nn
    shade = 0.45 + 0.55 * np.clip(n @ light, 0, 1)
    fc = np.clip(np.array(rgb)[None, :] * shade[:, None], 0, 1)
    tris.append(tri); cols.append(fc)
tris = np.vstack(tris); cols = np.vstack(cols)

views = [("iso", 22, -55), ("side", 8, 0), ("front", 8, -90), ("top", 55, -90)]
fig = plt.figure(figsize=(15, 4.2))
for i, (label, elev, azim) in enumerate(views, 1):
    ax = fig.add_subplot(1, 4, i, projection="3d")
    pc = Poly3DCollection(tris, facecolors=cols, edgecolors="none")
    ax.add_collection3d(pc)
    ax.set_xlim(-0.5, 0.9); ax.set_ylim(-0.5, 0.5); ax.set_zlim(0, 0.85)
    ax.set_box_aspect((1.4, 1.0, 0.85))
    ax.view_init(elev=elev, azim=azim)
    ax.set_title(label); ax.set_axis_off()
plt.tight_layout()
out = "/tmp/robot_preview.png"
plt.savefig(out, dpi=110, bbox_inches="tight")
print("saved", out, "triangles:", len(tris))
