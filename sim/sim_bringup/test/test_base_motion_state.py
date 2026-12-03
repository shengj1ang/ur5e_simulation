import importlib.util
from pathlib import Path
import unittest
from unittest.mock import Mock

import rospkg
import rospy
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion, quaternion_from_euler


SCRIPT = Path(rospkg.RosPack().get_path('sim_bringup'))/'scripts'/'base_motion_state.py'
SPEC = importlib.util.spec_from_file_location('base_motion_state', SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class BaseMotionFitTest(unittest.TestCase):
    def test_first_full_window_estimates_pose_and_derivatives_at_one_stamp(self):
        fit = MODULE.BaseMotionPublisher.__new__(MODULE.BaseMotionPublisher)
        fit.window, fit.middle = 5, 2
        fit.max_interval = rospy.Duration(0.05)
        fit.samples, fit.last_angles = [], None
        fit.publisher, fit.fitted_odometry = Mock(), Mock()

        for i in range(5):
            t = i*0.01
            odometry = Odometry(child_frame_id='base_link')
            odometry.header.stamp = rospy.Time(3, i*10000000)
            odometry.header.frame_id = 'world'
            odometry.pose.pose.position.x = 1.0 + 2.0*t + 3.0*t*t
            yaw = 0.1 + 0.2*t + 0.3*t*t
            orientation = odometry.pose.pose.orientation
            orientation.x, orientation.y, orientation.z, orientation.w = quaternion_from_euler(0, 0, yaw)
            fit.receive(odometry)

        fit.publisher.publish.assert_called_once()
        fit.fitted_odometry.publish.assert_called_once()
        state = fit.publisher.publish.call_args[0][0]
        self.assertEqual(state.header.stamp, rospy.Time(3, 20000000))
        self.assertTrue(state.acceleration_valid)
        self.assertAlmostEqual(state.pose.position.x, 1.0412)
        self.assertAlmostEqual(state.twist.linear.x, 2.12)
        self.assertAlmostEqual(state.acceleration.linear.x, 6.0)
        q = state.pose.orientation
        self.assertAlmostEqual(euler_from_quaternion((q.x, q.y, q.z, q.w))[2], 0.10412)
        self.assertAlmostEqual(state.twist.angular.z, 0.212)
        self.assertAlmostEqual(state.acceleration.angular.z, 0.6)
