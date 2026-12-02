#!/usr/bin/env python3
"""Drive the gantry, to disturb the arm's base on purpose.

The arm is mounted on the gantry. Measure its end effector in world with
/ee_pose_ground_truth while the gantry moves. For a translating base, publish
the derivative of the velocity command on /gantry/base_linear_acceleration for
the arm's inertial feedforward, corrected for the gantry's own velocity loop so
that the topic carries what the base does rather than what it was asked for.
See BaseResponse.

Two waveforms, chosen by whether `config` is set:

SINGLE TONE (`config` empty, the default)
  One axis, one sinusoid. The velocity is ramped in and out over `ramp`
  seconds with a raised cosine, so that the run does not start with a step in
  base acceleration that tells you more about the step than about the
  controller.

  Parameters (private):
    axis        x | y | z | r         which gantry axis to move
    amplitude   m or rad              peak excursion, not peak velocity
    frequency   Hz
    duration    s, 0 for no limit
    ramp        s, raised cosine in and out
    rate        Hz, how often to publish

MULTISINE (`config` is a path to a YAML file)
  A random-phase multisine on any one, two or three of the translation axes at
  once, from multisine.py; see that module's docstring for the waveform and
  sim/sim_bringup/config/gantry_multisine*.yaml for the configuration. The
  file carries the whole waveform - frequencies, amplitudes, phases or seeds,
  duration, ramps, publish rate and the displacement/velocity/acceleration/
  jerk limits - so `axis`, `amplitude`, `frequency`, `duration`, `ramp` and
  `rate` are ignored and the node says so if any of them was set.

  Position, velocity, acceleration and jerk are analytic there, so the
  published acceleration is the waveform's own second derivative rather than
  a difference of velocity commands. Jerk is computed and bounded but not
  published: no consumer in this repository takes one, and the limit exists to
  keep the commanded acceleration differentiable rather than to feed anything.

  Parameters (private):
    config      path to the YAML. Empty selects the single tone above.
    on_exceed   error | scale | warn, overriding the file's. Empty uses the
                file's.

  The run lasts ramp_up + duration + ramp_down and the node then stops itself,
  whatever `duration` says.

Both waveforms (private):
  base_response_frequency  Hz, the gantry velocity loop's natural frequency.
                           One number for all three translation axes, or a
                           list of three in x, y, z order. <=0 on an axis
                           publishes that axis' commanded acceleration
                           uncorrected. Multisine uses the per-axis fits by
                           default. Single-tone runs default to the original
                           20.61 Hz and 0.25 model on all translation axes.
  base_response_damping    its damping ratio, same shape.

On exit it commands zero on all configured axes.
"""

import importlib.util
import math
import os
import xml.etree.ElementTree as ET

import numpy as np
import rospy
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray
from tf.transformations import quaternion_matrix

AXES = ['x', 'y', 'z', 'r']
# How many of AXES are translational, and so how many components a published
# linear acceleration has. r_joint, the last one, is rotational.
TRANSLATION_AXES = 3

# The gantry's velocity loop on Y, identified in
# docs/experiments/inertia_mapping_200hz. Kept as scalars under these names
# because docs/experiments/inertia_mapping_200hz/bench.py imports them, and
# that bench drives one axis at a time against archived results.
BASE_RESPONSE_FREQUENCY = 20.61
BASE_RESPONSE_DAMPING = 0.25

# Per axis, over TRANSLATION_AXES: (natural frequency in Hz, damping ratio),
# or (0, 0) for an axis that needs no correction at all. The three velocity
# loops are not the same and Y's model over-corrects the other two; measured
# and fitted per axis in docs/experiments/multisine_xyz - see
# make_base_response for what was measured and identify_base_response.py for
# how these were chosen. Worst in-band gain error against the measured plant
# over 1 to 8 Hz:
#
#            with this   with Y's model   with no correction
#     x         0.36 %           8.94 %               5.24 %
#     y         2.01 %           2.01 %              11.26 %
#     z         0.27 %          15.12 %               0.46 %
#
# Y keeps the archived model although a refit reaches 0.57 %: every archived
# result was taken with it, and 1.4 points of gain error is not worth making
# those comparisons unlike-for-like.
BASE_RESPONSE_PER_AXIS = (
    (20.85, 0.550),                                     # x, refitted
    (BASE_RESPONSE_FREQUENCY, BASE_RESPONSE_DAMPING),   # y, the archived model
    (27.15, 0.707),                                     # z, refitted
)


class BaseResponse:
    """The gantry's velocity loop, as the second-order low pass it measures as.

    This node knows the acceleration it asked the gantry for, not the one the
    base gets, and the two differ systematically. Measured over 0.5 to 8 Hz the
    base overshoots in amplitude and lags in phase, by 15.1 % and 12.5 degrees
    at 8 Hz, growing as about f squared and f respectively. The shape is the
    same at 20 and 30 mm of travel and the same whether the arm's own
    feedforward is on or off, so it is the gantry's linear response rather than
    an amplitude effect or a reaction from the arm.

    One natural frequency and one damping ratio account for all of it, to
    within 0.4 % and 0.4 degrees across that band. Passing the commanded
    acceleration through them leaves the velocity command alone - the
    disturbance itself is unchanged, so earlier measurements stay comparable -
    while the topic goes from 15 % wrong at the top of the band to 1.3 %,
    measured against the base's own motion in base-response-verification.csv.

    Integrated trapezoidally on the output and its rate, so a varying dt stays
    meaningful and the filter adds no delay of its own. At 200 Hz it tracks the
    continuous response to 0.002 and 0.1 degrees at 8 Hz; at 50 Hz that grows
    to 0.03 and 1.6 degrees, still far better than not correcting at all.

    Identified from docs/experiments/inertia_mapping_200hz/base-acceleration-
    comparison.csv at a 200 Hz publish rate. That fit folds in the hold on the
    velocity command, so re-identify it if `rate` changes much.
    """

    def __init__(self, frequency, damping):
        self.omega = 2.0 * math.pi * frequency
        self.damping = damping
        self.output = 0.0
        self.output_rate = 0.0
        self.last_input = None

    def __call__(self, acceleration, time_step):
        """The base's acceleration, given the one commanded of the gantry."""
        if self.last_input is None or time_step <= 0.0:
            self.last_input = acceleration
            return self.output
        half = 0.5 * time_step
        stiffness = half * self.omega * self.omega
        decay = 2.0 * half * self.damping * self.omega
        determinant = 1.0 + decay + half * stiffness
        first = self.output + half * self.output_rate
        second = (-stiffness * self.output + (1.0 - decay) * self.output_rate
                  + stiffness * (self.last_input + acceleration))
        self.output = ((1.0 + decay) * first + half * second) / determinant
        self.output_rate = (-stiffness * first + second) / determinant
        self.last_input = acceleration
        return self.output


class Driver:
    """The two topics this node drives, and the base orientation it needs.

    The gantry's three prismatic axes are world X, Y and Z - every joint
    between world and base_link has rpy 0, and the axes are (1,0,0), (0,1,0)
    and (0,0,1); see sim/sim_description/urdf/xacro/main.xacro - so a velocity
    or acceleration indexed by those axes is already a world vector. The arm's
    inertial feedforward wants the acceleration in base_link:
    world_to_base below is R(q)^T for the base orientation q that
    /base_pose_ground_truth reports in world.
    """

    def __init__(self, rotational, six_dof=False):
        self.rotational = rotational
        self.command_size = TRANSLATION_AXES if six_dof else len(AXES)
        self.pub = rospy.Publisher('/gantry_velocity_controller/command',
                                   Float64MultiArray, queue_size=1)
        self.attitude_pub = None
        if six_dof:
            self.attitude_pub = rospy.Publisher('/gantry_attitude_controller/command',
                                               Float64MultiArray, queue_size=1)
        self.acceleration_pub = rospy.Publisher('/gantry/base_linear_acceleration',
                                                Vector3Stamped, queue_size=1)
        self.base_orientation = None
        if rotational:
            rospy.loginfo('gantry_disturbance: rotation-only waveform')
        else:
            rospy.Subscriber('/base_pose_ground_truth', Odometry,
                             self.read_base_orientation, queue_size=1)

    def read_base_orientation(self, msg):
        if msg.header.frame_id.lstrip('/') != 'world':
            return
        orientation = msg.pose.pose.orientation
        q = [orientation.x, orientation.y, orientation.z, orientation.w]
        if all(math.isfinite(value) for value in q) and sum(value * value for value in q) > 0.0:
            self.base_orientation = (msg.header.stamp, quaternion_matrix(q)[:3, :3].T)

    def send(self, stamp, velocity, acceleration, attitude=(0.0, 0.0, 0.0)):
        """Command `velocity` over AXES, and publish `acceleration` over x/y/z.

        Velocity follows the controller order. Acceleration is a world vector.
        """
        msg = Float64MultiArray()
        msg.data = [float(value) for value in velocity]
        self.pub.publish(msg)
        if self.attitude_pub is not None:
            self.attitude_pub.publish(Float64MultiArray(data=[float(value) for value in attitude]))

        if self.rotational:
            return
        orientation = self.base_orientation
        if orientation is None:
            rospy.logwarn_once('gantry_disturbance: no valid base orientation received from /base_pose_ground_truth, '
                               'withholding linear acceleration')
            return
        orientation_stamp, world_to_base = orientation
        if not 0.0 <= (stamp - orientation_stamp).to_sec() <= 0.12:
            rospy.logwarn_once('gantry_disturbance: base orientation timestamp is stale or in the future, '
                               'withholding linear acceleration')
            return
        publish_vector(self.acceleration_pub, stamp, 'base_link', world_to_base @ acceleration)


def publish_vector(publisher, stamp, frame, vector):
    msg = Vector3Stamped()
    msg.header.stamp = stamp
    msg.header.frame_id = frame
    msg.vector.x, msg.vector.y, msg.vector.z = map(float, vector)
    publisher.publish(msg)


def per_axis(value, name, count=TRANSLATION_AXES):
    """One number for every axis, or one per axis. Returns a list of `count`.

    A scalar broadcasts, which is what every launch file and every archived
    command passes; a list of `count` is taken per axis, in AXES order.
    """
    if isinstance(value, (list, tuple)):
        if len(value) != count:
            raise ValueError('%s takes one number or %d, got %d'
                             % (name, count, len(value)))
        values = [float(entry) for entry in value]
    elif isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError('%s takes a number or a list of %d, got %r'
                         % (name, count, value))
    else:
        values = [float(value)] * count
    if not all(math.isfinite(entry) for entry in values):
        raise ValueError('%s must be finite, got %r' % (name, value))
    return values


def make_base_response(frequencies, dampings, names):
    """One velocity-loop correction per named axis, or None for one to go raw.

    The three loops are not the same, which is why this takes one pair per
    axis. BaseResponse's 20.61 Hz and 0.25 were identified on Y alone, and the
    first three-axis run showed Y's model over-correcting the other two. Each
    axis was then measured on its own, one tone at a time from 1 to 8 Hz with
    the correction off, so that what was measured was the plant: the base's
    acceleration over the one commanded of the gantry. The gains at 8 Hz:

        y  1.127   the velocity-loop overshoot the model exists to account for
        x  1.055   a third of Y's
        z  0.999   flat to 0.3 % - Z does not overshoot at all, but it lags

    Those three shapes need three different dampings, which is the part Y's
    model could not express: below resonance a damping under 1/sqrt(2)
    overshoots and one at 1/sqrt(2) is maximally flat, so no 0.25 model
    reproduces Z however its frequency is chosen. Hence Z at 0.707 and X at
    0.550, and the gain error over the band falls from 8.94 % to 0.36 % on X
    and from 15.12 % to 0.27 % on Z.

    What is fitted is one parameter per axis - the natural frequency, against
    magnitude only - with the damping chosen from a short grid. Over a band an
    octave or more below resonance the frequency and the damping are not
    separately identifiable, and the phase carries a clock offset of the same
    size as Z's whole lag; a fit that looks like it identifies both returns a
    different answer every time the noise moves.
    identify_base_response.py in docs/experiments/multisine_xyz has the
    argument and the numbers, base-response-measured.csv the measurement and
    base-response-fit.csv the fit. Read the frequencies here as equivalent
    in-band models over 0.5 to 8 Hz, not as physical resonances.

    A frequency of zero or less on an axis publishes that axis' commanded
    acceleration uncorrected.
    """
    filters = []
    for axis, frequency, damping in zip(names, frequencies, dampings):
        if frequency <= 0.0:
            rospy.logwarn('gantry_disturbance: publishing %s acceleration uncorrected; '
                          'on Y that measures 15 %% high and 12.5 degrees late at 8 Hz',
                          axis)
            filters.append(None)
        else:
            rospy.loginfo('gantry_disturbance: correcting %s for its velocity loop, '
                          '%.2f Hz at damping %.3f', axis, frequency, damping)
            filters.append(BaseResponse(frequency, damping))
    return filters


def correct(filters, acceleration, step):
    """Pass each component through its own filter, leaving a None axis alone."""
    return np.array([value if filtered is None else filtered(float(value), step)
                     for filtered, value in zip(filters, acceleration)])


def wait_for_clock(rate):
    """Hold until the clock runs, so a sim-time run does not start at t = 0."""
    while not rospy.is_shutdown() and rospy.Time.now().is_zero():
        rate.sleep()


def stop(driver):
    """Leave every axis stopped, and say so loudly enough to be seen in a log."""
    for _ in range(10):
        driver.send(rospy.Time.now(), [0.0]*driver.command_size, [0.0]*TRANSLATION_AXES)
        rospy.sleep(0.01)
    rospy.loginfo('gantry_disturbance: stopped')


def import_local(name):
    """Load a sibling when this file is imported by path by the archived bench.

    By path rather than by name because this script is itself imported by path
    - docs/experiments/inertia_mapping_200hz/bench.py takes BaseResponse from
    it - and then this directory is not on sys.path.
    """
    module_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), name + '.py')
    spec = importlib.util.spec_from_file_location(name, module_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def load_multisine(path, on_exceed):
    module = import_local('multisine')
    linear, angular = module.run_waveforms(module.read_config(path), on_exceed=on_exceed or None)
    return module, linear, angular


def run_multisine(module, linear, angular, six_dof, response_frequencies, response_dampings):
    """Send both waveform groups on one simulation clock."""
    for wave, unit in ((linear, 'm'), (angular, 'rad')):
        if wave is not None:
            for line in module.describe(wave, unit):
                rospy.loginfo('gantry_disturbance: %s', line)
            rospy.loginfo('gantry_disturbance: peaks %s', wave.report.summary(unit))
    if angular is not None:
        kinematics = import_local('gantry_kinematics')
        angular_velocity = rospy.Publisher('/gantry/target_angular_velocity', Vector3Stamped, queue_size=1)
        angular_acceleration = rospy.Publisher('/gantry/target_angular_acceleration', Vector3Stamped, queue_size=1)

    driver = Driver(rotational=linear is None, six_dof=six_dof)
    responses = make_base_response(response_frequencies, response_dampings,
                                   AXES[:TRANSLATION_AXES]) if linear is not None else None
    wave = linear if linear is not None else angular
    rate = rospy.Rate(wave.rate)
    wait_for_clock(rate)
    start = rospy.Time.now()
    last_t = None

    while not rospy.is_shutdown():
        stamp = rospy.Time.now()
        t = (stamp - start).to_sec()
        if wave.finished(t):
            break
        velocity = [0.0] * driver.command_size
        acceleration = np.zeros(TRANSLATION_AXES)
        attitude = (0.0, 0.0, 0.0)
        step = 0.0 if last_t is None else t - last_t
        last_t = t
        if linear is not None:
            sample = linear(t)
            velocity[:TRANSLATION_AXES] = sample.velocity.tolist()
            acceleration = correct(responses, sample.acceleration, step)
        if angular is not None:
            sample = angular(t)
            # The generator indexes roll/pitch/yaw. The controller follows the URDF chain.
            attitude = sample.position[::-1]
            omega, alpha = kinematics.angular_motion(sample.position, sample.velocity, sample.acceleration)
            publish_vector(angular_velocity, stamp, 'world', omega)
            publish_vector(angular_acceleration, stamp, 'world', alpha)
        driver.send(stamp, velocity, acceleration, attitude)
        rate.sleep()

    stop(driver)


def run_single_tone(axis, amplitude, frequency, duration, ramp, rate_hz,
                    response_frequencies, response_dampings, six_dof=False):
    """One axis, one sinusoid: the waveform this node has always driven."""
    index = AXES.index(axis)
    driver = Driver(rotational=axis == 'r', six_dof=six_dof)
    # Only this axis' filter is built, so the other axes' settings cannot
    # change a single-tone run or clutter its log.
    base_response = None if axis == 'r' else make_base_response(
        [response_frequencies[index]], [response_dampings[index]], [axis])[0]
    rate = rospy.Rate(rate_hz)

    omega = 2.0 * math.pi * frequency
    peak_velocity = amplitude * omega
    peak_acceleration = amplitude * omega * omega
    rospy.loginfo('gantry_disturbance: %s axis, %.4f %s at %.2f Hz '
                  '(peak velocity %.4f, peak acceleration %.4f), ramp %.1f s, '
                  'duration %s',
                  axis, amplitude, 'rad' if axis == 'r' else 'm', frequency,
                  peak_velocity, peak_acceleration, ramp,
                  '%.1f s' % duration if duration > 0.0 else 'unlimited')

    wait_for_clock(rate)
    start = rospy.Time.now()
    last_stamp = None

    while not rospy.is_shutdown():
        stamp = rospy.Time.now()
        t = (stamp - start).to_sec()
        if duration > 0.0 and t > duration + ramp:
            break

        # Raised cosine in, and out again over the last `ramp` seconds.
        envelope = 1.0
        envelope_rate = 0.0
        if ramp > 0.0:
            if t < ramp:
                envelope = 0.5 * (1.0 - math.cos(math.pi * t / ramp))
                envelope_rate = 0.5 * math.pi / ramp * math.sin(math.pi * t / ramp)
            elif duration > 0.0 and t > duration:
                angle = math.pi * (duration + ramp - t) / ramp
                envelope = 0.5 * (1.0 - math.cos(angle))
                envelope_rate = -0.5 * math.pi / ramp * math.sin(angle)

        velocity = peak_velocity * math.cos(omega * t)
        acceleration = -peak_acceleration * math.sin(omega * t)

        # The product rule, because the envelope is part of the motion.
        commanded_acceleration = envelope * acceleration + envelope_rate * velocity
        if base_response is None:
            published_acceleration = commanded_acceleration
        else:
            time_step = 0.0 if last_stamp is None else (stamp - last_stamp).to_sec()
            published_acceleration = base_response(commanded_acceleration, time_step)
        last_stamp = stamp

        command = [0.0] * driver.command_size
        command[index] = envelope * velocity
        published = [0.0] * TRANSLATION_AXES
        if axis != 'r':
            published[index] = published_acceleration
        driver.send(stamp, command, published)
        rate.sleep()

    stop(driver)


def response_parameters(configured_multisine):
    if configured_multisine:
        frequency, damping = map(list, zip(*BASE_RESPONSE_PER_AXIS))
    else:
        frequency, damping = BASE_RESPONSE_FREQUENCY, BASE_RESPONSE_DAMPING
    return (per_axis(rospy.get_param('~base_response_frequency', frequency),
                     'base_response_frequency'),
            per_axis(rospy.get_param('~base_response_damping', damping),
                     'base_response_damping'))


def main():
    rospy.init_node('gantry_disturbance')
    config_path = str(rospy.get_param('~config', '')).strip()
    six_dof = rospy.get_param('~six_dof_gantry', False)
    try:
        response_frequencies, response_dampings = response_parameters(bool(config_path))
        description = rospy.get_param('/robot_description', '')
        if description:
            joints = {joint.get('name') for joint in ET.fromstring(description).findall('joint')}
            if six_dof != {'pitch_joint', 'roll_joint'}.issubset(joints):
                raise ValueError('six_dof_gantry must match the running robot model')
    except (ValueError, ET.ParseError) as error:
        rospy.logerr('gantry_disturbance: %s', error)
        return

    if config_path:
        # The file carries the waveform, so the single-tone parameters cannot
        # also be in force. Say which were set rather than ignoring them
        # quietly: a launch that passes both is asking for one of two
        # different runs.
        overridden = [name for name in ('axis', 'amplitude', 'frequency', 'duration',
                                        'ramp', 'rate')
                      if rospy.has_param('~' + name)]
        if overridden:
            rospy.logwarn('gantry_disturbance: config is set, so %s %s ignored; the '
                          'waveform comes from %s', ', '.join(overridden),
                          'is' if len(overridden) == 1 else 'are', config_path)
        on_exceed = str(rospy.get_param('~on_exceed', '')).strip()
        try:
            module, linear, angular = load_multisine(config_path, on_exceed)
            if angular is not None and not six_dof:
                raise module.ConfigError('rotation requires six_dof_gantry:=true')
        except IOError as error:
            rospy.logerr('gantry_disturbance: cannot read %s: %s', config_path, error)
            return
        except Exception as error:                       # ConfigError, LimitError, yaml
            rospy.logerr('gantry_disturbance: %s in %s: %s',
                         type(error).__name__, config_path, error)
            return
        run_multisine(module, linear, angular, six_dof, response_frequencies, response_dampings)
        return

    axis = rospy.get_param('~axis', 'y')
    amplitude = float(rospy.get_param('~amplitude', 0.02))
    frequency = float(rospy.get_param('~frequency', 1.0))
    duration = float(rospy.get_param('~duration', 0.0))
    ramp = float(rospy.get_param('~ramp', 1.0))
    rate_hz = float(rospy.get_param('~rate', 200.0))

    if axis not in AXES:
        rospy.logerr("axis must be one of %s, got '%s'", AXES, axis)
        return
    if axis == 'r' and six_dof:
        rospy.logerr('Use a rotation.axes.yaw waveform for the six-axis position controller')
        return
    if not all(math.isfinite(value) for value in (amplitude, frequency, duration, ramp,
                                                  rate_hz)):
        rospy.logerr('amplitude, frequency, duration, ramp and rate must be finite')
        return
    if frequency <= 0.0 or rate_hz <= 0.0:
        rospy.logerr('frequency and rate must be positive, got %f and %f', frequency, rate_hz)
        return

    run_single_tone(axis, amplitude, frequency, duration, ramp, rate_hz,
                    response_frequencies, response_dampings, six_dof=six_dof)


if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
