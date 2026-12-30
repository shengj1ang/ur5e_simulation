"""The arm's working pose in the rocking experiments, found by inverse
kinematics. No ROS in here; m and rad.

On the real robot tool0 was held about 0.65 m in front of the arm's base and
0.47 m above it. Photos of the robot show the rest: forearm level, wrist hanging
below it, the gripper level and pointing ahead, its jaws side by side. The
simulated chain ends in ee_link, whose x axis is tool0's z axis: the direction
the gripper points in. The jaws open along ee_link's y axis.
"""

import numpy as np

from sim_joint_compensation.kinematics import rotation_log

# Elbow up, forearm level, wrist below it: the branch the search starts from.
START = np.array([-0.25, -1.23, 1.22, 0.0, 1.32, 0.0])
WORKING = (0.65, 0.0, 0.47)
PARKED = (0.45, 0.0, 0.47)      # as in the photos: the upper arm leans back
CHASSIS_TO_ARM = 0.19           # base_link ahead of the point the chassis turns on
TOOL_RANGE = 0.82               # horizontal, from that point, when turning


def tool_ahead(heading=0.0):
    """ee_link's rotation with its x axis level along `heading` and its z axis
    down."""
    x = np.array([np.cos(heading), np.sin(heading), 0.0])
    y = np.array([np.sin(heading), -np.cos(heading), 0.0])
    return np.column_stack((x, y, np.cross(x, y)))


def turning_start(turn_rad):
    """Where the tool sits in base_link before turning by `turn_rad`, so that
    it passes straight ahead half way. The reach then stays 0.63 to 0.71 m."""
    half = 0.5 * turn_rad
    return (TOOL_RANGE * np.cos(half) - CHASSIS_TO_ARM, TOOL_RANGE * np.sin(half), WORKING[2])


def solve(chain, position, start=START, tolerance=1e-6):
    """Joint angles that put the chain's tip at `position`, the tool
    level and pointing away from the base. Raises ValueError if they cannot be found."""
    heading = np.arctan2(position[1], position[0])
    target, q = tool_ahead(heading), np.array(start, dtype=float)
    q[0] += heading
    for _ in range(200):
        rotation, tip, jacobian = chain.solve(q)
        error = np.concatenate((np.asarray(position) - tip, rotation_log(target @ rotation.T)))
        if np.linalg.norm(error) < tolerance:
            return q
        step = np.linalg.lstsq(jacobian, error, rcond=1e-3)[0]
        q = q + step * min(1.0, 0.2 / np.max(np.abs(step)))
    raise ValueError("no joint angles found for %s" % (position,))


def conditioning(chain, q):
    """Smallest singular value of the Jacobian."""
    return float(np.linalg.svd(chain.solve(q)[2], compute_uv=False)[-1])
