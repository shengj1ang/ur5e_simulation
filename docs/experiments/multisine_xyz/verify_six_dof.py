#!/usr/bin/env python3
"""Smoke-test the six-axis launch against a running six-axis Gazebo bringup."""

import argparse
import copy
import csv
from pathlib import Path
import subprocess

import numpy as np
import rospkg
import rospy
from geometry_msgs.msg import Vector3Stamped
from sim_bringup.msg import BaseMotionState
from std_msgs.msg import Float64MultiArray
import tf
import yaml


def vector(value):
    return value.x, value.y, value.z


def save(path, header, rows):
    with path.open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(header)
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output_directory', type=Path)
    args = parser.parse_args()
    out = args.output_directory.resolve()
    out.mkdir(parents=True, exist_ok=True)
    package = Path(rospkg.RosPack().get_path('sim_bringup'))
    config = yaml.safe_load((package/'config'/'gantry_multisine_6dof.yaml').read_text())

    rospy.init_node('verify_six_dof', anonymous=True)
    listener = tf.TransformListener(True, rospy.Duration(20))
    states, commands, attitude_commands, targets = [], [], [], []
    rospy.Subscriber('/gantry/base_motion_state', BaseMotionState, states.append, queue_size=100)
    rospy.Subscriber('/gantry_velocity_controller/command', Float64MultiArray,
                     lambda msg: commands.append((rospy.Time.now().to_sec(), *msg.data)), queue_size=100)
    rospy.Subscriber('/gantry_attitude_controller/command', Float64MultiArray,
                     lambda msg: attitude_commands.append((rospy.Time.now().to_sec(), *msg.data)), queue_size=100)
    rospy.Subscriber('/gantry/target_angular_velocity', Vector3Stamped,
                     lambda msg: targets.append((msg.header.stamp.to_sec(), *vector(msg.vector))), queue_size=100)
    rospy.wait_for_message('/gantry/base_motion_state', BaseMotionState, timeout=20.0)
    rospy.sleep(4.0)

    summary = []
    for name, translate, rotation_axes in (
            ('translation', True, ()), ('roll', False, ('roll',)),
            ('pitch', False, ('pitch',)), ('yaw', False, ('yaw',)),
            ('rotation', False, ('roll', 'pitch', 'yaw')),
            ('mixed', True, ('roll', 'pitch', 'yaw'))):
        case = copy.deepcopy(config)
        if not translate:
            del case['axes']
        if rotation_axes:
            case['rotation']['axes'] = {axis: case['rotation']['axes'][axis] for axis in rotation_axes}
        else:
            del case['rotation']
        case_path = out/(name + '.yaml')
        case_path.write_text(yaml.safe_dump(case))
        state_index, command_index = len(states), len(commands)
        attitude_index, target_index = len(attitude_commands), len(targets)
        with (out/(name + '.log')).open('w') as log:
            subprocess.run(['roslaunch', str(package/'launch'/'gantry_disturbance.launch'),
                            'six_dof_gantry:=true', 'config:=' + str(case_path)],
                           stdout=log, stderr=subprocess.STDOUT, check=True, timeout=45)
        records = states[state_index:]
        sent = commands[command_index:]
        sent_attitudes = attitude_commands[attitude_index:]
        assert min(len(records), len(sent), len(sent_attitudes)) > 600, (name, 'missing samples')
        assert all(len(row) == 4 for row in sent + sent_attitudes), (name, 'command dimensions')
        assert all(msg.header.frame_id == 'world' and msg.child_frame_id == 'base_link'
                   for msg in records), (name, 'unexpected reference frames')
        first, last = sent[0][0], sent[-1][0]
        steady = [msg for msg in records if first + 1.25 <= msg.header.stamp.to_sec() <= last - 1.25]
        valid = [msg for msg in steady if msg.acceleration_valid]
        assert len(valid) > 600 and len(valid) > 0.90*len(steady), (name, 'missing accelerations')
        positions = np.array([vector(msg.pose.position) for msg in valid])
        angles = np.array([tf.transformations.euler_from_quaternion(
            (*vector(msg.pose.orientation), msg.pose.orientation.w)) for msg in valid])
        angular_rates = np.array([vector(msg.twist.angular) for msg in valid])
        rotations = np.ptp(angles, axis=0)
        translations = np.ptp(positions, axis=0)
        command_peaks = np.concatenate([np.max(np.abs(np.asarray(samples)[:, 1:]), axis=0)
                                        for samples in (sent, sent_attitudes)])
        active = ([True]*3 if translate else [False]*3) + [
            axis in rotation_axes for axis in ('yaw', 'pitch', 'roll')]
        for index, enabled in enumerate(active):
            minimum = 0.01 if index < 3 else 0.003
            assert (command_peaks[index] > minimum if enabled else command_peaks[index] == 0.0), (name, command_peaks)
        if translate:
            assert np.min(translations) > 0.002, (name, translations)
        target_samples = targets[target_index:]
        if rotation_axes:
            assert len(target_samples) > 600, (name, len(target_samples))
        excessive_coupling = []
        for index, axis in enumerate(('roll', 'pitch', 'yaw')):
            if axis in rotation_axes:
                assert rotations[index] > 0.005, (name, axis, rotations)
                assert np.ptp(angular_rates[:, index]) > 0.01, (name, axis, angular_rates)
            else:
                if rotations[index] >= 0.004:
                    excessive_coupling.append(axis)

        tf_offsets = []
        for msg in valid[len(valid)//4:3*len(valid)//4:40]:
            try:
                _, rotation = listener.lookupTransform('world', 'base_link', msg.header.stamp)
            except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
                continue
            pose_rotation = (*vector(msg.pose.orientation), msg.pose.orientation.w)
            offset = tf.transformations.quaternion_multiply(
                pose_rotation, tf.transformations.quaternion_inverse(rotation))
            tf_offsets.append(offset / np.linalg.norm(offset))
        assert len(tf_offsets) >= 5, (name, 'missing TF samples')
        tf_offsets = np.asarray(tf_offsets)
        absolute_error = 2*np.arccos(np.clip(np.abs(tf_offsets[:, 3]), 0, 1))
        dynamic_error = 2*np.arccos(np.clip(np.abs(tf_offsets @ tf_offsets[0]), 0, 1))
        assert np.max(dynamic_error) < 0.004, (name, 'TF orientation change', dynamic_error)

        state_rows = [(msg.header.stamp.to_sec(), *vector(msg.pose.position),
                       *vector(msg.pose.orientation), msg.pose.orientation.w,
                       *vector(msg.twist.linear), *vector(msg.twist.angular),
                       *vector(msg.acceleration.linear), *vector(msg.acceleration.angular), msg.acceleration_valid)
                      for msg in records]
        save(out/(name + '_state.csv'),
             ('time_s', 'x_m', 'y_m', 'z_m', 'qx', 'qy', 'qz', 'qw', 'vx', 'vy', 'vz', 'wx', 'wy', 'wz',
              'ax', 'ay', 'az', 'alpha_x', 'alpha_y', 'alpha_z', 'acceleration_valid'), state_rows)
        save(out/(name + '_command.csv'), ('received_s', 'vx', 'vy', 'vz'), sent)
        save(out/(name + '_attitude_command.csv'), ('received_s', 'yaw_rad', 'pitch_rad', 'roll_rad'), sent_attitudes)
        save(out/(name + '_target_angular_rate.csv'), ('time_s', 'wx', 'wy', 'wz'), target_samples)
        row = (name, len(valid), *(translations*1000), *(rotations*1000),
               np.max(absolute_error)*1000, np.max(dynamic_error)*1000)
        summary.append(row)
        print(name, 'base range mm', translations*1000, 'orientation range mrad', rotations*1000,
              'TF mismatch mrad, absolute and dynamic', row[-2:], flush=True)
        if excessive_coupling:
            print(name, 'inactive angular range exceeded 4 mrad on', ', '.join(excessive_coupling), flush=True)

    save(out/'summary.csv', ('case', 'valid_state_samples', 'range_x_mm', 'range_y_mm', 'range_z_mm',
                            'range_roll_mrad', 'range_pitch_mrad', 'range_yaw_mrad',
                            'max_tf_absolute_error_mrad', 'max_tf_dynamic_error_mrad'), summary)


if __name__ == '__main__':
    main()
