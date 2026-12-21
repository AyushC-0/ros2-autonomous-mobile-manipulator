#!/usr/bin/env python3
"""Generate exact-fit STL meshes for the mobile_manipulator robot.

Every mesh is built in metres, centred on its link origin, so it drops into the
existing URDF <visual> slots without changing collision or inertia geometry.
"""
import os
import numpy as np
import trimesh

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                   "src", "mobile_manipulator", "meshes")
os.makedirs(OUT, exist_ok=True)

REPORT = []


def log(name, m, note=""):
    REPORT.append((name, len(m.faces), bool(m.is_watertight),
                   np.round(m.bounds, 4).tolist(), note))


def save(name, m):
    m.export(os.path.join(OUT, name))
    log(name, m)


def rbox(L, W, H, r=0.01, subdiv=2):
    """Rounded (filleted) box, full extents L x W x H, centred at origin."""
    a, b, c = L / 2 - r, W / 2 - r, H / 2 - r
    a, b, c = max(a, 1e-4), max(b, 1e-4), max(c, 1e-4)
    pts = []
    base = trimesh.creation.icosphere(subdivisions=subdiv, radius=r)
    for sx in (-1, 1):
        for sy in (-1, 1):
            for sz in (-1, 1):
                v = base.vertices.copy()
                v += np.array([sx * a, sy * b, sz * c])
                pts.append(v)
    pts = np.vstack(pts)
    return trimesh.PointCloud(pts).convex_hull


def cyl(radius, height, sections=40, axis="Z", center=True):
    m = trimesh.creation.cylinder(radius=radius, height=height, sections=sections)
    if axis == "Y":
        m.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0]))
    elif axis == "X":
        m.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [0, 1, 0]))
    if not center:
        m.apply_translation([0, 0, height / 2])
    return m


def box(L, W, H):
    return trimesh.creation.box(extents=[L, W, H])


def union(meshes):
    return trimesh.boolean.union(meshes, engine="manifold")


def difference(meshes):
    return trimesh.boolean.difference(meshes, engine="manifold")


# ----------------------------------------------------------------------------
# Chassis: safety-yellow rounded body with a recessed top tray and side grooves
# ----------------------------------------------------------------------------
def chassis():
    body = rbox(0.60, 0.40, 0.15, r=0.014)
    cuts = [box(0.50, 0.30, 0.03)]
    cuts[0].apply_translation([0, 0, 0.072])          # top tray recess
    for sy in (-1, 1):                                 # side accent grooves
        g = box(0.46, 0.02, 0.012)
        g.apply_translation([0, sy * 0.20, 0.0])
        cuts.append(g)
    m = difference([body] + cuts)
    save("chassis.stl", m)


def bumper():
    m = rbox(0.05, 0.44, 0.07, r=0.012)
    save("bumper.stl", m)


# ----------------------------------------------------------------------------
# Wheels: dark tire ring with circumferential tread grooves + metallic hub
# ----------------------------------------------------------------------------
def wheel_tire():
    tire = cyl(0.10, 0.055, sections=48)
    cuts = [cyl(0.072, 0.075, sections=40)]            # hollow for the hub
    for z in (-0.016, 0.0, 0.016):                     # tread grooves
        ring = difference([cyl(0.101, 0.006, sections=48),
                           cyl(0.093, 0.02, sections=48)])
        ring.apply_translation([0, 0, z])
        cuts.append(ring)
    m = difference([tire] + cuts)
    save("wheel_tire.stl", m)


def wheel_hub():
    hub = cyl(0.072, 0.05, sections=40)
    cap = cyl(0.022, 0.058, sections=24)
    parts = [hub, cap]
    for i in range(6):                                 # bolt bosses
        ang = i * np.pi / 3
        b = cyl(0.006, 0.054, sections=12)
        b.apply_translation([0.045 * np.cos(ang), 0.045 * np.sin(ang), 0])
        parts.append(b)
    save("wheel_hub.stl", union(parts))


# ----------------------------------------------------------------------------
# Pedestal: flanged cylindrical column (replaces the 0.11 x 0.11 x 0.24 box)
# ----------------------------------------------------------------------------
def pedestal():
    flange = cyl(0.075, 0.02, sections=40)
    flange.apply_translation([0, 0, -0.11])
    column = cyl(0.05, 0.24, sections=40)
    top = cyl(0.062, 0.016, sections=40)
    top.apply_translation([0, 0, 0.112])
    save("pedestal.stl", union([flange, column, top]))


# ----------------------------------------------------------------------------
# Arm base turret
# ----------------------------------------------------------------------------
def arm_base():
    turret = cyl(0.045, 0.08, sections=40)
    ring = cyl(0.05, 0.012, sections=40)
    ring.apply_translation([0, 0, -0.034])
    save("arm_base.stl", union([turret, ring]))


# ----------------------------------------------------------------------------
# Arm segments: white rounded beam + black joint bosses at each end
# ----------------------------------------------------------------------------
def arm_segment(prefix, length, w, h, boss_r, boss_h):
    beam = rbox(length, w, h, r=min(0.012, h / 2 - 1e-3))
    save(f"{prefix}_beam.stl", beam)
    bosses = []
    for sx in (-1, 1):
        b = cyl(boss_r, boss_h, sections=32, axis="Y")
        b.apply_translation([sx * (length / 2), 0, 0])
        bosses.append(b)
    save(f"{prefix}_boss.stl", union(bosses))


# ----------------------------------------------------------------------------
# Cradle claw (description/gripper.xacro). Each part stays inside its link's
# collision box, or within a few millimetres of it, so MoveIt's padded camera
# self-filter keeps removing the claw from the obstacle cloud. No part is red:
# the detector segments the red cube.
# ----------------------------------------------------------------------------
def rotated_cut(size, axis, centre):
    """Box rotated 45 degrees about one axis, used to chamfer an edge."""
    m = box(*size)
    m.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 4, axis))
    m.apply_translation(centre)
    return m


def gripper_housing():
    """Actuator housing with rod end plates and a lead-screw cover.

    Origin at the wrist link's collision centre (0.02 m ahead of the wrist
    axis). The jaw carriages ride in front of the housing face.
    """
    body = rbox(0.022, 0.20, 0.045, r=0.006)
    body.apply_translation([-0.009, 0, 0])
    parts = [body]
    for sy in (-1, 1):
        plate = rbox(0.04, 0.007, 0.045, r=0.0025)
        plate.apply_translation([0, sy * 0.103, 0])
        parts.append(plate)
    cover = rbox(0.008, 0.028, 0.016, r=0.002)
    cover.apply_translation([0.006, 0, 0])
    parts.append(cover)
    save("gripper_housing.stl", union(parts))


def gripper_rails():
    """Two guide rods and the central lead screw spanning the end plates."""
    parts = []
    for z in (-0.014, 0.014):
        rod = cyl(0.004, 0.206, sections=24, axis="Y")
        rod.apply_translation([0.0125, 0, z])
        parts.append(rod)
    screw = cyl(0.0025, 0.2, sections=16, axis="Y")
    screw.apply_translation([0.0125, 0, 0])
    parts.append(screw)
    save("gripper_rails.stl", union(parts))


def jaw():
    """Aluminium jaw: carriage block, chamfered tip and grip pad recesses.

    Origin at the jaw centre, 0.08 m along the finger link. The carriage
    reaches back over the rods into the housing's collision box.
    """
    plate = rbox(0.16, 0.016, 0.095, r=0.004)
    carriage = rbox(0.026, 0.017, 0.06, r=0.003)
    carriage.apply_translation([-0.083, 0, 0])
    cuts = [rotated_cut((0.028, 0.03, 0.028), [0, 1, 0], [0.08, 0, 0.0475])]
    for sy in (-1, 1):
        recess = box(0.09, 0.005, 0.065)
        recess.apply_translation([0, sy * 0.008, -0.0025])
        cuts.append(recess)
    save("jaw.stl", difference([union([plate, carriage])] + cuts))


def jaw_pad():
    """Ribbed rubber pad that sits flush in the jaw recess."""
    pad = box(0.09, 0.0025, 0.065)
    cuts = []
    for z in np.arange(-0.028, 0.0281, 0.008):
        for sy in (-1, 1):
            rib = box(0.092, 0.0016, 0.0025)
            rib.apply_translation([0, sy * 0.00125, z])
            cuts.append(rib)
    save("jaw_pad.stl", difference([pad] + cuts))


def claw_tip():
    """Support lip with cradle stops, built for the left jaw (inboard is -Y).

    The URDF turns it half a turn about Z for the right jaw.
    """
    plate = rbox(0.14, 0.034, 0.011, r=0.003)
    stops = []
    for sx in (-1, 1):
        s = rbox(0.01, 0.018, 0.0075, r=0.0015)
        s.apply_translation([sx * 0.065, -0.008, 0.00775])
        stops.append(s)
    edge = rotated_cut((0.15, 0.006, 0.006), [1, 0, 0], [0, -0.017, -0.0055])
    save("claw_tip.stl", difference([union([plate] + stops), edge]))


# ----------------------------------------------------------------------------
# LiDAR puck with a recessed sensor window band
# ----------------------------------------------------------------------------
def lidar():
    body = cyl(0.0375, 0.06, sections=48)
    base = cyl(0.04, 0.012, sections=48)
    base.apply_translation([0, 0, -0.029])
    top = trimesh.creation.icosphere(subdivisions=2, radius=0.0375)
    top.apply_scale([1, 1, 0.35])
    top.apply_translation([0, 0, 0.03])
    window = difference([cyl(0.0385, 0.014, sections=48),
                         cyl(0.033, 0.03, sections=48)])
    m = difference([union([body, base, top]), window])
    save("lidar.stl", m)


# ----------------------------------------------------------------------------
# Camera mast (T-slot extrusion) and camera body with lens
# ----------------------------------------------------------------------------
def camera_mount():
    pole = box(0.025, 0.025, 0.5)
    cuts = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            g = box(0.006, 0.006, 0.52)
            g.apply_translation([sx * 0.0125, sy * 0.0125, 0])
            cuts.append(g)
    save("camera_mount.stl", difference([pole] + cuts))


def camera():
    """Machine-vision camera: graphite body, metal lens rings and blue glass.

    Fits the camera_link collision box with the optics facing +X, where
    camera_optical_frame sits 0.025 m ahead of the link origin.
    """
    save("camera.stl", rbox(0.034, 0.078, 0.036, r=0.007))
    main_ring = cyl(0.015, 0.006, sections=48, axis="X")
    main_ring.apply_translation([0.017, 0, 0])
    aux_ring = cyl(0.007, 0.006, sections=36, axis="X")
    aux_ring.apply_translation([0.016, -0.026, 0])
    save("camera_lens.stl", union([main_ring, aux_ring]))
    main_glass = cyl(0.0115, 0.002, sections=48, axis="X")
    main_glass.apply_translation([0.018, 0, 0])
    aux_glass = cyl(0.005, 0.002, sections=36, axis="X")
    aux_glass.apply_translation([0.018, -0.026, 0])
    sensor_window = cyl(0.0035, 0.002, sections=24, axis="X")
    sensor_window.apply_translation([0.017, 0.026, 0])
    save("camera_glass.stl", union([main_glass, aux_glass, sensor_window]))


# ----------------------------------------------------------------------------
if __name__ == "__main__":
    chassis()
    bumper()
    wheel_tire()
    wheel_hub()
    pedestal()
    arm_base()
    arm_segment("shoulder", 0.32, 0.055, 0.055, 0.038, 0.062)
    arm_segment("elbow", 0.30, 0.05, 0.05, 0.035, 0.058)
    gripper_housing()
    gripper_rails()
    jaw()
    jaw_pad()
    claw_tip()
    lidar()
    camera_mount()
    camera()

    print(f"{'mesh':24s} {'tris':>7s} {'watertight':>10s}  bounds")
    total = 0
    for name, tris, wt, bounds, note in REPORT:
        total += tris
        print(f"{name:24s} {tris:7d} {str(wt):>10s}  {bounds}")
    print(f"\n{len(REPORT)} meshes, {total} triangles total -> {OUT}")
