"""Forward kinematics and Jacobian of a serial chain, read from a URDF string."""

from xml.etree import ElementTree

import numpy as np


def skew(v):
    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])


def rotation_exp(vector):
    """The rotation matrix of a rotation vector."""
    angle = float(np.linalg.norm(vector))
    if angle < 1e-12:
        return np.eye(3) + skew(vector)
    k = skew(np.asarray(vector) / angle)
    return np.eye(3) + np.sin(angle) * k + (1.0 - np.cos(angle)) * (k @ k)


def rotation_log(matrix):
    """The rotation vector of a rotation matrix. Valid below pi, which is far
    beyond any one-cycle error this package corrects."""
    axis = 0.5 * np.array([matrix[2, 1] - matrix[1, 2],
                           matrix[0, 2] - matrix[2, 0],
                           matrix[1, 0] - matrix[0, 1]])
    sine = float(np.linalg.norm(axis))
    cosine = 0.5 * (np.trace(matrix) - 1.0)
    if sine < 1e-12:
        return axis
    return axis * (np.arctan2(sine, cosine) / sine)


def quaternion_matrix(x, y, z, w):
    q = np.array([x, y, z, w], dtype=float)
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _triple(element, name, default):
    text = element.get(name) if element is not None else None
    return np.array([float(v) for v in text.split()]) if text else np.array(default)


def _rpy_matrix(rpy):
    return (rotation_exp([0, 0, rpy[2]]) @ rotation_exp([0, rpy[1], 0])
            @ rotation_exp([rpy[0], 0, 0]))


class Chain:
    """`root` to `tip`, with the moving joints in the order given by `joints`."""

    def __init__(self, urdf, root, tip, joints):
        by_child = {j.find("child").get("link"): j
                    for j in ElementTree.fromstring(urdf).findall("joint")}
        self.segments = []
        link = tip
        while link != root:
            if link not in by_child:
                raise ValueError("%s is not an ancestor of %s" % (root, tip))
            joint = by_child[link]
            origin = joint.find("origin")
            axis = _triple(joint.find("axis"), "xyz", (1.0, 0.0, 0.0))
            kind = joint.get("type")
            if kind not in ("fixed", "revolute", "continuous"):
                raise ValueError("unsupported joint type %s on %s" % (kind, joint.get("name")))
            self.segments.append((
                joint.get("name") if kind != "fixed" else None,
                _rpy_matrix(_triple(origin, "rpy", (0.0, 0.0, 0.0))),
                _triple(origin, "xyz", (0.0, 0.0, 0.0)),
                axis / np.linalg.norm(axis)))
            link = joint.find("parent").get("link")
        self.segments.reverse()
        moving = [name for name, _, _, _ in self.segments if name]
        if moving != list(joints):
            raise ValueError("chain joints are %s, expected %s" % (moving, list(joints)))

    def solve(self, q):
        """(tip rotation, tip position, 6xN Jacobian), all in the root frame."""
        rotation, position = np.eye(3), np.zeros(3)
        origins, axes = [], []
        for name, fixed, offset, axis in self.segments:
            position = position + rotation @ offset
            rotation = rotation @ fixed
            if name:
                origins.append(position)
                axes.append(rotation @ axis)
                rotation = rotation @ rotation_exp(axis * q[len(axes) - 1])
        axes, arms = np.array(axes), position - np.array(origins)
        linear = np.column_stack((axes[:, 1] * arms[:, 2] - axes[:, 2] * arms[:, 1],
                                  axes[:, 2] * arms[:, 0] - axes[:, 0] * arms[:, 2],
                                  axes[:, 0] * arms[:, 1] - axes[:, 1] * arms[:, 0]))
        return rotation, position, np.vstack((linear.T, axes.T))
