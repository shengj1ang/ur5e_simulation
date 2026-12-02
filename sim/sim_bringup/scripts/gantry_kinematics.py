"""World-frame kinematics of the gantry's intrinsic yaw, pitch, roll stack."""

import math

import numpy as np


def angular_motion(angles, rates, accelerations):
    """World angular velocity and acceleration from roll/pitch/yaw joint states."""
    _, pitch, yaw = angles
    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    yaw_axis = np.array([0.0, 0.0, 1.0])
    pitch_axis = np.array([-sy, cy, 0.0])
    roll_axis = np.array([cy*cp, sy*cp, -sp])
    yaw_velocity = rates[2]*yaw_axis
    pitch_velocity = rates[1]*pitch_axis
    roll_velocity = rates[0]*roll_axis
    velocity = yaw_velocity + pitch_velocity + roll_velocity
    acceleration = (accelerations[2]*yaw_axis + accelerations[1]*pitch_axis
                    + accelerations[0]*roll_axis + np.cross(yaw_velocity, pitch_velocity)
                    + np.cross(yaw_velocity + pitch_velocity, roll_velocity))
    return velocity, acceleration
