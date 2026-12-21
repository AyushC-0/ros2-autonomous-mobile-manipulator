"""Arm and gripper geometry shared by the mission and the tests.

This module has no ROS imports so the kinematics can be checked anywhere.
description/gripper.xacro defines the same jaw dimensions, and
test/test_gripper.py checks that the two stay in agreement.
"""

from math import acos, atan2, cos, hypot, sin

# Arm, measured in base_link with every joint at zero.
SHOULDER_HEIGHT = 0.55
UPPER_ARM = 0.32
FOREARM = 0.30

# Cradle claw. The tool centre point (gripper_tcp) lies between the jaws,
# level with the wrist pitch axis.
TCP_OFFSET = 0.12
JAW_OPEN_Y = 0.09
JAW_THICKNESS = 0.016
JAW_STROKE = 0.055
CUBE_SIZE = 0.08
GRASP_CLEARANCE = 0.0002
# The cube rests on the support lips, which sit this far below the TCP.
LIP_DROP = 0.0475

OPEN = (0.0, 0.0)
_CLOSED = round(JAW_OPEN_Y - JAW_THICKNESS/2 - CUBE_SIZE/2 - GRASP_CLEARANCE, 4)
CLOSED = (_CLOSED, _CLOSED)

# Release target limits in base_link, inside the comfortable arm workspace.
RELEASE_REACH = (0.60, 0.70)
RELEASE_LATERAL = 0.08


def jaw_gap(travel):
    """Distance between the jaw faces for one finger joint position."""
    return 2*(JAW_OPEN_Y - travel - JAW_THICKNESS/2)


def arm_angles(x, y, height):
    """Solve the elbow-up branch with a horizontal gripper for a TCP target."""
    reach = hypot(x, y) - TCP_OFFSET
    down = SHOULDER_HEIGHT - height
    c = (reach**2 + down**2 - UPPER_ARM**2 - FOREARM**2) / (2*UPPER_ARM*FOREARM)
    if abs(c) > 1:
        raise RuntimeError('Target outside arm workspace')
    elbow = acos(c)
    shoulder = atan2(down, reach) - atan2(FOREARM*sin(elbow), UPPER_ARM+FOREARM*c)
    return [atan2(y, x), shoulder, elbow, -shoulder-elbow]


def to_base(pose, point):
    """Express a map point in base_link for a robot pose (x, y, yaw)."""
    x, y, yaw = pose
    dx, dy = point[0]-x, point[1]-y
    return cos(yaw)*dx + sin(yaw)*dy, -sin(yaw)*dx + cos(yaw)*dy


def release_point(pose, platform):
    """Aim the release at the platform centre within the arm's reach.

    Nav2 may stop anywhere inside its goal tolerance, so a fixed reach places
    the cube wherever the base happened to stop. Measuring the remaining
    distance and clamping it keeps the arm in its well-conditioned workspace.
    """
    ahead, left = to_base(pose, platform)
    return (min(max(ahead, RELEASE_REACH[0]), RELEASE_REACH[1]),
            min(max(left, -RELEASE_LATERAL), RELEASE_LATERAL))
