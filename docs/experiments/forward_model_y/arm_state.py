#!/usr/bin/env python3
"""The arm's configuration, expressed the way the deployed feedforward sees it.

Two things are wanted from an arm pose, and they are not the same thing:

  where the mass is    the chain's centre of mass in `base_link`, and the
                       flange position that goes with it. For a base that
                       translates under a compliantly held arm, the moment the
                       arm applies about the base is mass times this offset,
                       so it is the geometric quantity the base actually feels.

  what a unit of base  the joint torque the arm needs if the base accelerates
  acceleration costs   one m/s^2 along an axis and the tool is to stay where it
                       is. This is not a shorthand for the above: it is the
                       arithmetic the running controller performs, from
                       cartesian_velocity_controller.cpp's computeInertialTorque,

                           tau_axis(q) = M(q) J#(q) (-e_axis) + G_axis(q)

                       with G_axis the gravity-form torque of KDL's own chain
                       model under a unit field along that axis. Taking its
                       norm gives one number per axis per configuration.

                       The controller adds one more term, M J# (-Jdot qdot),
                       which is the part of the required tip acceleration that
                       the arm's own motion already accounts for. The arm is
                       held still for every run of this experiment, so qdot is
                       zero and that term is zero with it: for a static pose
                       this is not an approximation of the shipped arithmetic
                       but the whole of it.

Feeding the model the second one is the point of the comparison the experiment
runs: the explicit feedforward applies exactly this torque, so if a network
given the same quantity does better, the difference is not that the network
knows something the model cannot be told.

The chain is `base_link` to `ee_link`, the same two frames the Cartesian
controllers are configured with, and the mass beyond the tip - the gripper - is
lumped into the tip segment the way chainWithTipPayload does it in
distal_inertia.h. Without that the model is wrong by about a kilogram at the
longest lever arm in the catalogue.

Needs PyKDL and urdf_parser_py, both of which the simulation VM already has.
It does *not* need kdl_parser_py, which the VM does not have: the twenty lines
that turn a URDF into a chain are below rather than a new dependency on the
machine that has to run the collection. `report()` degrades to the measured
joint angles alone if PyKDL is missing, because a collection session that
cannot compute these is still worth recording - the joint angles are enough for
the `joints` feature set, and the physical one simply becomes unavailable.

Usage:  arm_state.py [urdf-or-xacro]   print the table for every pose in
                                       profiles.POSES. With no argument it
                                       reads /robot_description if a master is
                                       up, else runs xacro on sim_description.
"""

from pathlib import Path
import subprocess
import sys
from xml.etree import ElementTree

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import profiles  # noqa: E402

# The chain the Cartesian controllers are configured with, and the arm joints
# in the order the collector commands them. Both live here rather than in
# collect.py so that there is one list and it cannot drift.
ROOT_LINK = "base_link"
TIP_LINK = "ee_link"
ARM_JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
              "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]

# Every column arm_poses.csv carries, in order. The `q` block is measured; the
# rest is computed from it.
FIELDS = (["pose", "role", "runs"]
          + ["q%d" % i for i in range(len(ARM_JOINTS))]
          + ["tip_x", "tip_y", "tip_z", "reach_xy",
             "com_x", "com_y", "com_z", "com_mass",
             "tau_per_a_x", "tau_per_a_y", "tau_per_a_z"])

# What the `physical` feature set hands the models: where the mass sits, and
# what a unit of base acceleration along the driven axis costs. `reach_xy` and
# the flange position are in the file to be read by a person, not fed in -
# reach_xy is a function of tip_x and tip_y, and a model given both learns
# nothing from the third.
PHYSICAL_FEATURES = ("com_x", "com_y", "com_z", "tau_per_a_y")

# The damped inverse has to be the controller's, not KDL's default, or the
# torque computed here is a different quantity that merely looks like it.
# These are `ik_sigma_min` and `ik_lambda` from the Cartesian controllers'
# configuration; KDL takes the first as the wdls solver's `eps`.
# sim_control/sim_cartesian_velocity_control/config/controllers.yaml
IK_EPS = 0.05
IK_LAMBDA = 0.2


def pose_positions(name, srdf=None):
    """One SRDF manipulator group state, in ARM_JOINTS order."""
    if srdf is None:
        import rospkg
        srdf = (Path(rospkg.RosPack().get_path("sim_moveit_config"))
                / "config" / "sim.srdf")
    tree = ElementTree.parse(str(srdf))
    pose = tree.find("./group_state[@name='%s'][@group='manipulator']" % name)
    if pose is None:
        raise ValueError("unknown manipulator pose: %s" % name)
    joints = {j.attrib["name"]: float(j.attrib["value"]) for j in pose.findall("joint")}
    return [joints[joint] for joint in ARM_JOINTS]


def _description(source=None):
    """The robot description as XML text."""
    if source:
        source = Path(source)
        if source.suffix == ".xacro":
            return subprocess.check_output(["xacro", str(source)]).decode()
        return source.read_text()
    try:
        import rospy
        return rospy.get_param("robot_description")
    except Exception:
        import rospkg
        xacro = (Path(rospkg.RosPack().get_path("sim_description"))
                 / "urdf" / "xacro" / "main.xacro")
        return subprocess.check_output(["xacro", str(xacro)]).decode()


def _frame(PyKDL, origin):
    """A URDF origin as a KDL frame."""
    xyz = origin.xyz if origin is not None and origin.xyz else (0.0, 0.0, 0.0)
    rpy = origin.rpy if origin is not None and origin.rpy else (0.0, 0.0, 0.0)
    return PyKDL.Frame(PyKDL.Rotation.RPY(*rpy), PyKDL.Vector(*xyz))


def _rigid_body(PyKDL, link):
    """One URDF link's inertia as a KDL rigid body in the link's own frame."""
    inertial = getattr(link, "inertial", None)
    if inertial is None or not inertial.mass or inertial.mass <= 0.0:
        return None
    moment = inertial.inertia
    tensor = PyKDL.RotationalInertia(moment.ixx, moment.iyy, moment.izz,
                                     moment.ixy, moment.ixz, moment.iyz)
    # URDF gives the tensor about the centre of mass in the *inertial* frame,
    # which the origin's rpy may rotate away from the link frame. Build the
    # body there and let KDL move it, rather than ignoring the rotation.
    body = PyKDL.RigidBodyInertia(inertial.mass, PyKDL.Vector(), tensor)
    return _frame(PyKDL, inertial.origin) * body


def _chain_from_urdf(PyKDL, model, root=ROOT_LINK, tip=TIP_LINK):
    """The KDL chain for root -> tip, converted the way kdl_parser does it.

    For each joint: a KDL joint whose origin and axis are expressed in the
    parent frame, the parent-to-joint origin as the segment's frame to its tip,
    and the *child* link's inertia. Getting any of those three wrong gives a
    chain that still solves and is quietly the wrong robot, so this follows
    kdl_parser.cpp line for line rather than being re-derived.
    """
    parents = {joint.child: joint for joint in model.joints}
    order, link = [], tip
    while link != root:
        joint = parents.get(link)
        assert joint is not None, "%s is not an ancestor of %s" % (root, tip)
        order.append(joint)
        link = joint.parent
    fixed = getattr(PyKDL.Joint, "None")
    zero = PyKDL.RigidBodyInertia.Zero()
    chain = PyKDL.Chain()
    for joint in reversed(order):
        origin = _frame(PyKDL, joint.origin)
        axis = PyKDL.Vector(*(joint.axis if joint.axis else (1.0, 0.0, 0.0)))
        if joint.type in ("revolute", "continuous"):
            kind = PyKDL.Joint(joint.name, origin.p, origin.M * axis,
                               PyKDL.Joint.RotAxis)
        elif joint.type == "prismatic":
            kind = PyKDL.Joint(joint.name, origin.p, origin.M * axis,
                               PyKDL.Joint.TransAxis)
        else:
            kind = PyKDL.Joint(joint.name, fixed)
        body = _rigid_body(PyKDL, model.link_map[joint.child])
        chain.addSegment(PyKDL.Segment(joint.child, kind, origin,
                                       body if body is not None else zero))
    return chain


def _with_tip_payload(PyKDL, model, chain):
    """Lump whatever hangs off the tip into the tip segment.

    The same thing chainWithTipPayload does in distal_inertia.h: the gripper is
    not in the kinematic chain, but its mass is on the end of the lever arm and
    leaving it out understates the longest poses by about a kilogram.
    """
    children = {}
    for joint in model.joints:
        children.setdefault(joint.parent, []).append(joint)
    zero = PyKDL.RigidBodyInertia.Zero()

    def walk(link_name, frame):
        total = zero
        for joint in children.get(link_name, []):
            here = frame * _frame(PyKDL, joint.origin)
            body = _rigid_body(PyKDL, model.link_map[joint.child])
            if body is not None:
                total = total + here * body
            total = total + walk(joint.child, here)
        return total

    payload = walk(TIP_LINK, PyKDL.Frame.Identity())
    if payload.getMass() <= 0.0:
        return chain, 0.0
    extended = PyKDL.Chain()
    last = chain.getNrOfSegments() - 1
    for index in range(last):
        extended.addSegment(chain.getSegment(index))
    tip = chain.getSegment(last)
    extended.addSegment(PyKDL.Segment(tip.getName(), tip.getJoint(),
                                      tip.getFrameToTip(),
                                      tip.getInertia() + payload))
    return extended, payload.getMass()


def load_model(source=None, quiet=False):
    """(PyKDL, chain) for the arm, or None if PyKDL is not installed."""
    try:
        import PyKDL
        from urdf_parser_py.urdf import URDF
    except ImportError as problem:
        print("arm_state: %s, so the physical columns are unavailable" % problem)
        return None
    model = URDF.from_xml_string(_description(source))
    chain = _chain_from_urdf(PyKDL, model)
    assert chain.getNrOfJoints() == len(ARM_JOINTS), (
        "%s to %s has %d joints, expected %d"
        % (ROOT_LINK, TIP_LINK, chain.getNrOfJoints(), len(ARM_JOINTS)))
    chain, payload = _with_tip_payload(PyKDL, model, chain)
    if not quiet:
        print("arm_state: %s to %s, %d joints in %d segments, %.4f kg beyond the tip"
              % (ROOT_LINK, TIP_LINK, chain.getNrOfJoints(),
                 chain.getNrOfSegments(), payload))
    return PyKDL, chain


def _jnt_array(PyKDL, values):
    array = PyKDL.JntArray(len(values))
    for index, value in enumerate(values):
        array[index] = float(value)
    return array


def _column(array, size):
    return np.array([array[index] for index in range(size)])


def quantities(q, loaded=None):
    """Every computed column for one configuration, as a dict.

    Returns NaN for the physical columns when PyKDL is unavailable, so that a
    caller can always write the same row.
    """
    blank = {name: float("nan") for name in FIELDS
             if name not in ("pose", "role", "runs")}
    blank.update({"q%d" % i: float(value) for i, value in enumerate(q)})
    if loaded is None:
        return blank
    PyKDL, chain = loaded
    size = chain.getNrOfJoints()
    joints = _jnt_array(PyKDL, q)

    forward = PyKDL.ChainFkSolverPos_recursive(chain)
    tip = PyKDL.Frame()
    assert forward.JntToCart(joints, tip) >= 0, "forward kinematics failed"

    # Centre of mass of the whole chain in the root frame, from the same link
    # inertias the dynamics model uses.
    mass, moment = 0.0, PyKDL.Vector()
    for index in range(chain.getNrOfSegments()):
        pose = PyKDL.Frame()
        assert forward.JntToCart(joints, pose, index + 1) >= 0
        inertia = chain.getSegment(index).getInertia()
        if inertia.getMass() <= 0.0:
            continue
        mass += inertia.getMass()
        moment = moment + inertia.getMass() * (pose * inertia.getCOG())
    centre = moment / mass if mass > 0.0 else PyKDL.Vector()

    # The torque a unit base acceleration along each axis costs, exactly as
    # computeInertialTorque builds it for a still arm.
    dynamics = PyKDL.ChainDynParam(chain, PyKDL.Vector(0.0, 0.0, 0.0))
    inertia_matrix = PyKDL.JntSpaceInertiaMatrix(size)
    assert dynamics.JntToMass(joints, inertia_matrix) >= 0, "mass matrix failed"
    matrix = np.array([[inertia_matrix[row, column] for column in range(size)]
                       for row in range(size)])
    inverse = PyKDL.ChainIkSolverVel_wdls(chain, IK_EPS)
    inverse.setLambda(IK_LAMBDA)
    torques = {}
    for axis, name in enumerate("xyz"):
        unit = [0.0, 0.0, 0.0]
        unit[axis] = 1.0
        direction = PyKDL.Vector(*unit)
        rates = PyKDL.JntArray(size)
        # The damped inverse reports trouble with a *positive* code, so the
        # sign of the return value says nothing; what matters is whether the
        # rates came back finite. A silent NaN here would travel all the way
        # into a feature column.
        code = inverse.CartToJnt(joints, PyKDL.Twist(-direction, PyKDL.Vector()),
                                 rates)
        accelerations = _column(rates, size)
        assert np.all(np.isfinite(accelerations)), (
            "the damped inverse gave no finite solution along %s (code %d)"
            % (name, code))
        gravity = PyKDL.JntArray(size)
        unit_field = PyKDL.ChainDynParam(chain, -direction)
        assert unit_field.JntToGravity(joints, gravity) >= 0, "gravity failed"
        torque = matrix @ accelerations + _column(gravity, size)
        assert np.all(np.isfinite(torque)), "the torque along %s is not finite" % name
        torques["tau_per_a_%s" % name] = float(np.linalg.norm(torque))

    row = dict(blank)
    row.update(tip_x=tip.p[0], tip_y=tip.p[1], tip_z=tip.p[2],
               reach_xy=float(np.hypot(tip.p[0], tip.p[1])),
               com_x=centre[0], com_y=centre[1], com_z=centre[2],
               com_mass=mass, **torques)
    return row


def report(measured, loaded=None):
    """One row per pose, from `measured`: pose -> dict(role, runs, q)."""
    if loaded is None:
        try:
            loaded = load_model()
        except Exception as problem:          # a bad description, a short chain
            print("arm_state: %s, so the physical columns are unavailable" % problem)
            loaded = None
    rows = []
    for pose, role in profiles.POSES:
        if pose not in measured:
            continue
        entry = measured[pose]
        row = dict(pose=pose, role=role, runs=entry.get("runs", 0))
        row.update(quantities(entry["q"], loaded))
        rows.append(row)
    return rows


def available(rows):
    """Whether the physical columns were actually computed."""
    return bool(rows) and all(np.isfinite(row["tau_per_a_y"]) for row in rows)


if __name__ == "__main__":
    source = sys.argv[1] if len(sys.argv) > 1 else None
    loaded = load_model(source)
    measured = {pose: dict(role=role, runs=0, q=pose_positions(pose))
                for pose, role in profiles.POSES}
    rows = report(measured, loaded)
    print("%-16s %-6s %24s %7s %24s %8s %9s"
          % ("pose", "role", "flange in base_link", "reach", "centre of mass",
             "mass", "tau/a_y"))
    for row in rows:
        print("%-16s %-6s (%+.3f %+.3f %+.3f) %7.3f (%+.3f %+.3f %+.3f) %8.3f %9.3f"
              % (row["pose"], row["role"], row["tip_x"], row["tip_y"], row["tip_z"],
                 row["reach_xy"], row["com_x"], row["com_y"], row["com_z"],
                 row["com_mass"], row["tau_per_a_y"]))
    print("\nthese are the SRDF targets, not a measured session; the collector "
          "writes\nthe measured configuration into arm_poses.csv")
