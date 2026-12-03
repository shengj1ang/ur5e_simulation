#!/usr/bin/env python3
"""Publish time-aligned, world-frame motion at the arm's base_link origin.

Pose, twist and acceleration are evaluated at the centre of a fit to the
Gazebo poses. The fit uses the reported physics timestamps.

WHY

The first version of this node published Gazebo's own twist and a first-order
backward difference of it. Both turned out to be unusable for anything that
multiplies them, and for two separate reasons, measured over the six
verification cases in docs/experiments/multisine_xyz:

  The reported twist is right in band and wrong above it. On the driven yaw
  axis its peak was 0.299 rad/s against 0.069 commanded, with 32 % of its
  power above 10 Hz, consistently across all three cases that drive yaw. A
  band-by-band comparison against the pose puts the reported rate at 0.96x
  the pose's own derivative from 0.5 to 3 Hz - exact, where it matters - and
  2.1 to 4.6x it in every band above 3 Hz. Roll and pitch peaked at 0.76 and
  1.1x commanded, so yaw was the outlier, and r_joint had the least damped
  position loop of the three.

  Differencing then multiplies that by frequency. A backward difference has
  no rejection above the band at all - it is a 2.5 ms delay with a gain that
  only droops, reaching -3 dB near 88 Hz - so white velocity noise comes out
  amplified by sqrt(2)/T = 283x at 200 Hz. That is how a 0.609 rad/s^2
  commanded yaw acceleration was reported as 53.5 rad/s^2.

The pose has none of this: over all six cases and all six axes it carried
0.0 % of its power above 10 Hz, with peaks 0.97 to 1.33x commanded. So the
pose is the only view worth differentiating, and this node differentiates it.

HOW

A five-sample window, least-squares quadratic per channel, evaluated at the
window's centre - a Savitzky-Golay filter of order 2, and the state is
published for the middle sample rather than the newest one. Three
consequences:

  Zero phase error. The window is symmetric about the sample being reported,
  so the filter's group delay relative to that sample is zero at every
  frequency. The header stamp is that sample's own Gazebo stamp, so the
  values are correctly timestamped; they simply arrive two samples (10 ms at
  200 Hz) after the fact. A consumer that needs the newest pose immediately
  should read /base_pose_ground_truth.

  One consistent set. Position, velocity and acceleration come from the same
  fit, so the velocity really is the derivative of the published position and
  the acceleration really is the derivative of that velocity. Differencing
  two independently reported quantities guarantees neither.

  Attenuation where the noise is. The fit is a low pass: it passes the
  commanded band essentially untouched and suppresses what the reported
  twist was carrying near Nyquist. Measured, the derived rate's power above
  10 Hz on the driven yaw axis falls from 32 % to 1.2 %.

The fit uses the samples' real timestamps rather than assuming a fixed
interval, so clock jitter is handled exactly instead of appearing as
acceleration.

ROTATION

Angles come from the reported quaternion as the intrinsic Z-Y-X triple
gantry_kinematics builds the gantry's stack in, so each one is the joint angle
the generator commanded. The fit gives each angle's rate and second
derivative, and gantry_kinematics.angular_motion maps those to the world
angular velocity and acceleration - including the yaw x pitch and
(yaw + pitch) x roll terms, which a per-axis difference of Euler angles would
drop. That is the same mapping /gantry/target_angular_acceleration is built
with, so the measured and commanded signals are comparable term by term.

CHOOSING THE WINDOW

The velocity is clean at any window - a first derivative barely amplifies
anything - but the second derivative multiplies by frequency squared, and the
pose does carry a little real high-frequency jitter (tens of microradians,
broadband, from the solver and the stiff position loops). Measured on the
recorded yaw pose, with the commanded peak at 0.609 rad/s^2:

   window   lag     peak alpha / commanded   power > 10 Hz   gain at 8 Hz
      5     10 ms            14.1                95.9 %         0.977
      9     20 ms             3.7                41.8 %         0.916
     15     35 ms             1.7                 4.5 %         0.774
     21     50 ms             1.4                 0.6 %         0.592
     31     75 ms             1.2                 0.0 %         0.283

15 is the default: the knee, where the out-of-band share has collapsed and
the lag is still small. Its in-band cost depends on the band - 0.1 % at
0.5 Hz, 1.2 % at 1.75 Hz (the top tone in the shipped six-axis
configurations), 3.5 % at 3 Hz, but 23 % at 8 Hz. So 15 is right for rotation
work and too long for a disturbance that reaches 8 Hz; use 5 or 9 for those
and accept the noise, or raise the polynomial order, which is not implemented
here - the fit is quadratic, and a quartic over a longer window would keep
the band and still suppress the top end.

Parameters (private):
  window        samples in the fit, odd and >= 5. Larger is smoother and
                later: the output lag is (window-1)/2 samples. See the table.
  max_interval  s, the largest gap between consecutive samples the fit will
                span. A longer gap restarts the fit and pauses output.
"""

import importlib.util
import math
import os

import numpy as np
import rospy
from nav_msgs.msg import Odometry
from sim_bringup.msg import BaseMotionState
from tf.transformations import quaternion_from_euler


def import_local(name):
    """Load a sibling by path, so this works installed or from the source tree."""
    module_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), name + '.py')
    spec = importlib.util.spec_from_file_location(name, module_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


kinematics = import_local('gantry_kinematics')


def components(vector):
    return vector.x, vector.y, vector.z


def angles_from_quaternion(q):
    """Intrinsic Z-Y-X roll, pitch, yaw, matching gantry_kinematics."""
    x, y, z, w = q
    return (math.atan2(2.0*(w*x + y*z), 1.0 - 2.0*(x*x + y*y)),
            math.asin(max(-1.0, min(1.0, 2.0*(w*y - z*x)))),
            math.atan2(2.0*(w*z + x*y), 1.0 - 2.0*(y*y + z*z)))


def unwrap(previous, angle):
    """Keep an angle continuous with the last one, so a wrap is not a spike."""
    if previous is None:
        return angle
    return angle + 2.0*math.pi*round((previous - angle)/(2.0*math.pi))


class BaseMotionPublisher:
    """Fit the pose over a window and publish its centre."""

    def __init__(self):
        self.window = int(rospy.get_param('~window', 15))
        if self.window < 5 or self.window % 2 == 0:
            rospy.logwarn('base_motion_state: window must be odd and at least 5, '
                          'got %d; using 5', self.window)
            self.window = 5
        self.max_interval = rospy.Duration.from_sec(rospy.get_param('~max_interval', 0.050))
        self.middle = self.window//2
        self.samples = []            # [(stamp, [x, y, z, roll, pitch, yaw])]
        self.last_angles = None
        self.publisher = rospy.Publisher('/gantry/base_motion_state', BaseMotionState,
                                         queue_size=1)
        self.fitted_odometry = rospy.Publisher('/gantry/base_odometry_fitted', Odometry, queue_size=1)
        rospy.loginfo('base_motion_state: fitting a quadratic over %d samples, '
                      'publishing the centre, so the output lags by %d samples',
                      self.window, self.middle)
        self.subscriber = rospy.Subscriber('/base_pose_ground_truth', Odometry, self.receive,
                                           queue_size=10, tcp_nodelay=True)

    def receive(self, odometry):
        if (odometry.header.frame_id.lstrip('/') != 'world'
                or odometry.child_frame_id.lstrip('/') != 'base_link'):
            rospy.logwarn_once('Expected world -> base_link odometry, received %s -> %s',
                               odometry.header.frame_id, odometry.child_frame_id)
            return
        pose = odometry.pose.pose
        position = components(pose.position)
        q = (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)
        if not all(map(math.isfinite, position + q)) or sum(v*v for v in q) <= 0.0:
            return
        stamp = odometry.header.stamp
        if self.samples:
            step = stamp - self.samples[-1][0]
            if step == rospy.Duration():
                return
            if step < rospy.Duration() or step > self.max_interval:
                # A gap the fit must not span. Start again, and say so: a
                # restart means the next few messages carry no derivatives.
                rospy.logwarn('base_motion_state: %.3f s timestamp jump, restarting the fit',
                              step.to_sec())
                self.samples = []
                self.last_angles = None
        angles = angles_from_quaternion(q)
        # Keep all polynomial inputs continuous across a full revolution.
        angles = tuple(unwrap(None if self.last_angles is None else self.last_angles[i],
                              angles[i]) for i in range(3))
        self.last_angles = angles
        self.samples.append((stamp, np.array(position + angles)))
        if len(self.samples) > self.window:
            self.samples.pop(0)

        if len(self.samples) < self.window:
            return
        centre_stamp = self.samples[self.middle][0]
        state = BaseMotionState(child_frame_id=odometry.child_frame_id)
        state.header = odometry.header
        state.header.stamp = centre_stamp
        self.fit(state, centre_stamp)
        if state.acceleration_valid:
            self.publisher.publish(state)
            fused = Odometry(header=state.header, child_frame_id=state.child_frame_id)
            fused.pose.pose = state.pose
            fused.twist.twist = state.twist
            self.fitted_odometry.publish(fused)

    def fit(self, state, centre_stamp):
        """Quadratic least squares over the window, evaluated at its centre."""
        times = np.array([(sample[0] - centre_stamp).to_sec() for sample in self.samples])
        values = np.vstack([sample[1] for sample in self.samples])
        # One fit per channel; at t = 0 the coefficients are the value, the
        # first derivative and half the second.
        coefficients = np.polyfit(times, values, 2)
        if not np.all(np.isfinite(coefficients)):
            return
        second, first, position = 2.0*coefficients[0], coefficients[1], coefficients[2]
        state.pose.position.x, state.pose.position.y, state.pose.position.z = position[:3]
        q = state.pose.orientation
        q.x, q.y, q.z, q.w = quaternion_from_euler(*position[3:])
        state.twist.linear.x, state.twist.linear.y, state.twist.linear.z = first[:3]
        state.acceleration.linear.x, state.acceleration.linear.y, \
            state.acceleration.linear.z = second[:3]
        # The joint angles' rates are not the world angular velocity: the
        # pitch and roll axes move with the stack. angular_motion carries the
        # cross terms, exactly as the commanded target is built.
        velocity, acceleration = kinematics.angular_motion(position[3:], first[3:], second[3:])
        state.twist.angular.x, state.twist.angular.y, state.twist.angular.z = velocity
        state.acceleration.angular.x, state.acceleration.angular.y, \
            state.acceleration.angular.z = acceleration
        state.acceleration_valid = True


if __name__ == '__main__':
    rospy.init_node('gantry_base_motion_state')
    publisher = BaseMotionPublisher()
    rospy.spin()
