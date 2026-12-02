#!/usr/bin/env python3
"""The rigid-body model of the gantry and the arm it carries, from the URDF.

Stage 4 of ../../FORWARD_MODEL.zh-CN.md asks for the explicit route: take the
mass, centre of mass and rotational inertia of every link from the *expanded*
URDF, keep the load the arm's fixed pose puts on the gantry, and form the mass
matrix, the gravity term and the velocity terms. This module is that, and
nothing else: it knows no measurements and has no fitted parameters, so what it
says is what the shipped description says.

The quantity the feedforward needs is in `q = (q_g, q_a)` with the gantry block
first:

    M_gg(q) qg'' + M_ga(q) qa'' + h_g(q, q') + f_g(qg') = tau_g

With the arm held at a fixed pose, `qa'' = 0` and the second term drops, but the
pose still sets `M_gg`, the centre of mass and the cross terms, which is why the
pose is an argument everywhere rather than a constant.

How it is computed. The mass matrix is assembled from the per-link Jacobians in
the Lagrangian form

    M(q) = sum_i [ m_i Jv_i^T Jv_i + Jw_i^T R_i I_i R_i^T Jw_i ]

where `Jv_i` and `Jw_i` are the linear and angular Jacobians of link i's centre
of mass in the world frame. Written this way every term is a kinetic energy
contribution that can be checked against a hand calculation, which matters more
here than the speed of a recursive formulation: this runs once per pose, not in
a control loop. The gravity term is the gradient of the potential energy, and
the velocity term comes from the Christoffel symbols of M, differentiated
numerically - exact to the step size, and the only place in the module where a
numerical approximation enters.

`tau_g` is a force on the three prismatic axes and a torque on the yaw axis. The
URDF's `effort` limit on each axis is what Gazebo's joint motor may apply, so
comparing the two says whether a commanded motion is inside what the actuator
can deliver - the one thing in the explicit route that this simulation's
recording cannot show, because `gazebo_ros_control` reports no effort for a
`VelocityJointInterface` joint.

Usage:

    python3 dynamics.py expanded.urdf --pose init --peak-acceleration 4.0

where `expanded.urdf` comes from the shipped description:

    rosrun xacro xacro $(rospack find sim_description)/urdf/xacro/main.xacro \
        > expanded.urdf
"""

import argparse
import json
from pathlib import Path
from xml.etree import ElementTree

import numpy as np

GRAVITY = 9.8          # Gazebo's default, and no world file in this repository changes it
MOVABLE = ("revolute", "continuous", "prismatic")
GANTRY_JOINTS = ("x_joint", "y_joint", "z_joint", "r_joint")


def rotation(rpy):
    """Fixed-axis roll-pitch-yaw, the convention URDF origins are written in."""
    roll, pitch, yaw = rpy
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr]])


def axis_rotation(axis, angle):
    """Rodrigues, for a revolute joint about a unit axis in its own frame."""
    k = np.asarray(axis, dtype=float)
    k = k / np.linalg.norm(k)
    cross = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    return np.eye(3) + np.sin(angle) * cross + (1.0 - np.cos(angle)) * (cross @ cross)


def triple(text, default=(0.0, 0.0, 0.0)):
    if text is None:
        return np.array(default, dtype=float)
    return np.array([float(value) for value in text.split()], dtype=float)


class Link:
    def __init__(self, element):
        self.name = element.get("name")
        inertial = element.find("inertial")
        self.mass = 0.0
        self.com = np.zeros(3)
        self.inertia = np.zeros((3, 3))
        if inertial is None:
            return
        self.mass = float(inertial.find("mass").get("value"))
        origin = inertial.find("origin")
        self.com = triple(origin.get("xyz") if origin is not None else None)
        spin = rotation(triple(origin.get("rpy") if origin is not None else None))
        values = inertial.find("inertia").attrib
        tensor = np.array([
            [float(values["ixx"]), float(values["ixy"]), float(values["ixz"])],
            [float(values["ixy"]), float(values["iyy"]), float(values["iyz"])],
            [float(values["ixz"]), float(values["iyz"]), float(values["izz"])]])
        # The URDF writes the tensor about the centre of mass in the frame the
        # inertial origin's rpy defines; rotate it into the link's own frame.
        self.inertia = spin @ tensor @ spin.T


class Joint:
    def __init__(self, element):
        self.name = element.get("name")
        self.type = element.get("type")
        self.parent = element.find("parent").get("link")
        self.child = element.find("child").get("link")
        origin = element.find("origin")
        self.origin_xyz = triple(origin.get("xyz") if origin is not None else None)
        self.origin_rpy = triple(origin.get("rpy") if origin is not None else None)
        axis = element.find("axis")
        self.axis = (triple(axis.get("xyz"), (1.0, 0.0, 0.0)) if axis is not None
                     else np.array([1.0, 0.0, 0.0]))
        if np.linalg.norm(self.axis) > 0:
            self.axis = self.axis / np.linalg.norm(self.axis)
        limit = element.find("limit")
        self.effort = float(limit.get("effort")) if limit is not None else None
        self.lower = float(limit.get("lower")) if limit is not None and limit.get("lower") else None
        self.upper = float(limit.get("upper")) if limit is not None and limit.get("upper") else None

    @property
    def movable(self):
        return self.type in MOVABLE


class Model:
    """Links, joints and the dynamics that follow from them."""

    def __init__(self, links, joints, gravity=GRAVITY):
        self.links = {link.name: link for link in links}
        self.joints = {joint.name: joint for joint in joints}
        self.gravity_vector = np.array([0.0, 0.0, -float(gravity)])
        children = {joint.child for joint in joints}
        roots = [name for name in self.links if name not in children]
        assert len(roots) == 1, "expected one root link, found %s" % roots
        self.root = roots[0]
        self.order = self._topological()
        self.dofs = [name for name in self.order if self.joints[name].movable]
        self.index = {name: slot for slot, name in enumerate(self.dofs)}
        self._ancestors = self._ancestor_table()

    @classmethod
    def from_urdf(cls, path, gravity=GRAVITY):
        root = ElementTree.parse(str(path)).getroot()
        return cls([Link(element) for element in root.findall("link")],
                   [Joint(element) for element in root.findall("joint")],
                   gravity=gravity)

    def _topological(self):
        by_parent = {}
        for joint in self.joints.values():
            by_parent.setdefault(joint.parent, []).append(joint.name)
        order, stack = [], [self.root]
        while stack:
            link = stack.pop()
            for name in by_parent.get(link, []):
                order.append(name)
                stack.append(self.joints[name].child)
        assert len(order) == len(self.joints), "the joints do not form one tree"
        return order

    def _ancestor_table(self):
        """For every link, the movable joints between it and the root, in order."""
        table = {self.root: []}
        for name in self.order:
            joint = self.joints[name]
            path = list(table[joint.parent])
            if joint.movable:
                path.append(name)
            table[joint.child] = path
        return table

    # ------------------------------------------------------------------
    # kinematics
    # ------------------------------------------------------------------

    def configuration(self, values=None):
        """A full joint vector from a {name: value} mapping, zero elsewhere."""
        q = np.zeros(len(self.dofs))
        for name, value in (values or {}).items():
            if name in self.index:
                q[self.index[name]] = float(value)
        return q

    def frames(self, q):
        """World rotation and origin of every link, plus every joint's axis."""
        q = np.asarray(q, dtype=float)
        poses = {self.root: (np.eye(3), np.zeros(3))}
        axes = {}
        for name in self.order:
            joint = self.joints[name]
            parent_rotation, parent_origin = poses[joint.parent]
            fixed = rotation(joint.origin_rpy)
            spin = parent_rotation @ fixed
            origin = parent_origin + parent_rotation @ joint.origin_xyz
            axes[name] = spin @ joint.axis, origin
            if joint.type in ("revolute", "continuous"):
                spin = spin @ axis_rotation(joint.axis, q[self.index[name]])
            elif joint.type == "prismatic":
                origin = origin + axes[name][0] * q[self.index[name]]
            poses[joint.child] = (spin, origin)
        return poses, axes

    def jacobians(self, q):
        """Linear and angular Jacobian of every massive link's centre of mass."""
        poses, axes = self.frames(q)
        out = {}
        for name, link in self.links.items():
            if link.mass <= 0.0:
                continue
            spin, origin = poses[name]
            centre = origin + spin @ link.com
            linear = np.zeros((3, len(self.dofs)))
            angular = np.zeros((3, len(self.dofs)))
            for joint_name in self._ancestors[name]:
                joint = self.joints[joint_name]
                direction, pivot = axes[joint_name]
                slot = self.index[joint_name]
                if joint.type == "prismatic":
                    linear[:, slot] = direction
                else:
                    linear[:, slot] = np.cross(direction, centre - pivot)
                    angular[:, slot] = direction
            out[name] = dict(linear=linear, angular=angular, centre=centre,
                             inertia=spin @ link.inertia @ spin.T, mass=link.mass)
        return out

    def centre_of_mass(self, q):
        parts = self.jacobians(q)
        total = sum(part["mass"] for part in parts.values())
        weighted = sum(part["mass"] * part["centre"] for part in parts.values())
        return weighted / total, total

    # ------------------------------------------------------------------
    # dynamics
    # ------------------------------------------------------------------

    def inertia(self, q):
        """The joint-space mass matrix, as a sum of per-link kinetic energies."""
        size = len(self.dofs)
        matrix = np.zeros((size, size))
        for part in self.jacobians(q).values():
            linear, angular = part["linear"], part["angular"]
            matrix += part["mass"] * linear.T @ linear
            matrix += angular.T @ part["inertia"] @ angular
        # Symmetry is exact in the sum above; enforcing it costs nothing and
        # keeps round-off from making a solve asymmetric.
        return 0.5 * (matrix + matrix.T)

    def gravity_torque(self, q):
        """What each joint must apply to hold the pose against gravity."""
        total = np.zeros(len(self.dofs))
        for part in self.jacobians(q).values():
            total -= part["mass"] * part["linear"].T @ self.gravity_vector
        return total

    def velocity_torque(self, q, qd, step=1e-5):
        """C(q, q') q', from the Christoffel symbols of a numerically differentiated M."""
        q = np.asarray(q, dtype=float)
        qd = np.asarray(qd, dtype=float)
        size = len(self.dofs)
        derivative = np.zeros((size, size, size))
        for k in range(size):
            ahead, behind = q.copy(), q.copy()
            ahead[k] += step
            behind[k] -= step
            derivative[:, :, k] = (self.inertia(ahead) - self.inertia(behind)) / (2 * step)
        total = np.zeros(size)
        for i in range(size):
            christoffel = 0.5 * (derivative[i, :, :] + derivative[i, :, :].T
                                 - derivative[:, :, i])
            total[i] = qd @ christoffel @ qd
        return total

    def inverse_dynamics(self, q, qd, qdd):
        """tau = M(q) q'' + C(q, q') q' + G(q). No friction: the URDF sets none."""
        return (self.inertia(q) @ np.asarray(qdd, dtype=float)
                + self.velocity_torque(q, qd) + self.gravity_torque(q))

    # ------------------------------------------------------------------
    # the gantry's view of it
    # ------------------------------------------------------------------

    def slots(self, names=GANTRY_JOINTS):
        return [self.index[name] for name in names]

    def gantry_inertia(self, q, names=GANTRY_JOINTS):
        """The 4 x 4 block of the mass matrix the four gantry axes see."""
        slots = self.slots(names)
        return self.inertia(q)[np.ix_(slots, slots)]

    def carried_mass(self, joint):
        """The mass of everything below a joint: the moving mass of a linear axis."""
        total = 0.0
        stack = [self.joints[joint].child]
        descendants = {}
        for name in self.order:
            descendants.setdefault(self.joints[name].parent, []).append(
                self.joints[name].child)
        while stack:
            link = stack.pop()
            total += self.links[link].mass
            stack.extend(descendants.get(link, []))
        return total

    def effort_limits(self, names=GANTRY_JOINTS):
        return np.array([self.joints[name].effort for name in names], dtype=float)

    def axis_report(self, pose=None, peak_acceleration=4.0, names=GANTRY_JOINTS):
        """Everything the explicit route claims about the gantry at one arm pose."""
        q = self.configuration(pose)
        block = self.gantry_inertia(q, names)
        gravity = self.gravity_torque(q)[self.slots(names)]
        limits = self.effort_limits(names)
        rows = []
        for slot, name in enumerate(names):
            demand = block[slot, slot] * peak_acceleration
            rows.append(dict(
                axis=name, inertia=float(block[slot, slot]),
                carried_mass=float(self.carried_mass(name)),
                gravity=float(gravity[slot]), effort_limit=float(limits[slot]),
                demand=float(demand), total=float(abs(demand) + abs(gravity[slot])),
                margin=float(limits[slot] / (abs(demand) + abs(gravity[slot])))))
        return dict(pose=pose or {}, peak_acceleration=peak_acceleration,
                    total_mass=float(self.centre_of_mass(q)[1]),
                    centre_of_mass=self.centre_of_mass(q)[0].tolist(),
                    matrix=block.tolist(), axes=rows)


def srdf_pose(path, name, group="manipulator"):
    """The joint values of one named pose, as the SRDF the bringup loads has them."""
    root = ElementTree.parse(str(path)).getroot()
    state = root.find("./group_state[@name='%s'][@group='%s']" % (name, group))
    assert state is not None, "unknown pose %s" % name
    return {joint.get("name"): float(joint.get("value"))
            for joint in state.findall("joint")}


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("urdf", type=Path, help="the expanded URDF, gantry included")
    parser.add_argument("--srdf", type=Path,
                        default=Path(__file__).resolve().parents[3]
                        / "sim_planning/sim_moveit_config/config/sim.srdf")
    parser.add_argument("--pose", default="init")
    parser.add_argument("--peak-acceleration", type=float, default=4.0,
                        help="the catalogue's command acceleration cap, in m/s^2")
    parser.add_argument("--gravity", type=float, default=GRAVITY)
    parser.add_argument("--json", type=Path, help="also write the report here")
    args = parser.parse_args()

    model = Model.from_urdf(args.urdf, gravity=args.gravity)
    pose = srdf_pose(args.srdf, args.pose) if args.pose != "zero" else {}
    report = model.axis_report(pose, args.peak_acceleration)
    print("%d links, %d joints, %d degrees of freedom"
          % (len(model.links), len(model.joints), len(model.dofs)))
    print("arm pose %s, total mass %.3f kg, centre of mass %s"
          % (args.pose, report["total_mass"],
             np.array2string(np.array(report["centre_of_mass"]), precision=4)))
    print("\ngantry mass matrix (kg, kg m, kg m^2):")
    print(np.array2string(np.array(report["matrix"]), precision=4, suppress_small=True))
    print("\n%-9s %10s %10s %10s %10s %10s %7s"
          % ("axis", "inertia", "carried", "gravity", "demand", "limit", "margin"))
    for row in report["axes"]:
        print("%-9s %10.4f %10.3f %10.2f %10.2f %10.0f %7.1fx"
              % (row["axis"], row["inertia"], row["carried_mass"], row["gravity"],
                 row["demand"], row["effort_limit"], row["margin"]))
    if args.json:
        args.json.write_text(json.dumps(report, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()
