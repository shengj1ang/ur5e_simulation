#!/usr/bin/env python3
"""Writes tracked_base.dae and gripper.dae, for looks only: the tracked robot
that carries the real UR5e, and its two-finger gripper.

Modelled by eye from photos of the robot, not from CAD. Measured numbers are the
size, about 1.0 x 0.7 m, the arm's base 0.38 m above the ground and 0.19 m ahead
of the centre, and the motion-capture markers 0.97 m up and 0.37 m behind.
Metres. Robot: x forward, y left, z up, the origin on the ground under the
centre. Gripper: ee_link's frame, x ahead, z down, the jaws along y.

    python3 make_mesh.py          # needs numpy and scipy
"""

from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull

# name: (diffuse, emission, specular, shininess)
MATERIALS = {
    "rubber": ((0.050, 0.052, 0.056), 0.0, 0.05, 5),
    "black": ((0.075, 0.077, 0.082), 0.0, 0.18, 20),
    "graphite": ((0.15, 0.155, 0.165), 0.0, 0.25, 25),
    "dark": ((0.015, 0.015, 0.017), 0.0, 0.02, 5),
    "hull": ((0.70, 0.715, 0.735), 0.0, 0.30, 30),
    "steel": ((0.62, 0.635, 0.655), 0.0, 0.50, 45),
    "white": ((0.90, 0.90, 0.88), 0.0, 0.20, 20),
    "red": ((0.80, 0.05, 0.05), 0.05, 0.25, 25),
    "blue": ((0.08, 0.20, 0.62), 0.0, 0.25, 25),
    "yellow": ((0.95, 0.72, 0.06), 0.0, 0.20, 20),
    "brass": ((0.78, 0.60, 0.25), 0.0, 0.50, 45),
    "lamp": ((0.93, 0.95, 1.00), 0.45, 0.30, 30),
    "mint": ((0.33, 0.86, 0.72), 0.10, 0.15, 15),
    "marker": ((0.66, 0.66, 0.64), 0.05, 0.30, 20),
}
triangles = {name: [] for name in MATERIALS}      # (3 points, 3 normals)


def add(material, points, normals):
    triangles[material].append((np.asarray(points, float), np.asarray(normals, float)))


def convex(material, points):
    points = np.asarray(points, float)
    hull = ConvexHull(points)
    for corner, plane in zip(hull.simplices, hull.equations):
        p, n = points[corner], plane[:3]
        if np.dot(np.cross(p[1] - p[0], p[2] - p[0]), n) < 0:
            p = p[[0, 2, 1]]
        add(material, p, [n] * 3)


def box(material, low, high, chamfer=0.0, turn=None, at=(0, 0, 0)):
    """An axis-aligned box, its edges cut by `chamfer`, then turned and moved."""
    low, high = np.array(low, float), np.array(high, float)
    middle, half = (low + high) / 2, (high - low) / 2
    points = []
    for s in np.array(np.meshgrid((-1, 1), (-1, 1), (-1, 1))).T.reshape(-1, 3):
        if chamfer <= 0:
            points.append(s * half)
        for k in range(3) if chamfer > 0 else ():
            cut = np.full(3, chamfer)
            cut[k] = 0.0
            points.append(s * (half - cut))
    points = np.array(points) + middle
    if turn is not None:
        points = points @ np.asarray(turn).T
    convex(material, points + np.asarray(at))


def cylinder(material, start, end, radius, top=None, sides=28):
    start, end = np.array(start, float), np.array(end, float)
    top = radius if top is None else top
    axis = (end - start) / np.linalg.norm(end - start)
    u = np.cross(axis, (1, 0, 0) if abs(axis[0]) < 0.9 else (0, 1, 0))
    u /= np.linalg.norm(u)
    v = np.cross(axis, u)
    a = np.linspace(0, 2 * np.pi, sides + 1)
    n = np.outer(np.cos(a), u) + np.outer(np.sin(a), v)
    for i in range(sides):
        a0, a1, b0, b1 = (start + radius * n[i], start + radius * n[i + 1],
                          end + top * n[i], end + top * n[i + 1])
        add(material, (a0, a1, b1), (n[i], n[i + 1], n[i + 1]))
        add(material, (a0, b1, b0), (n[i], n[i + 1], n[i]))
        add(material, (start, a1, a0), [-axis] * 3)
        add(material, (end, b0, b1), [axis] * 3)


def sphere(material, centre, radius, rings=8, sides=14):
    def point(i, j):
        t, p = np.pi * i / rings, 2 * np.pi * j / sides
        return np.array((np.sin(t) * np.cos(p), np.sin(t) * np.sin(p), np.cos(t)))
    for i in range(rings):
        for j in range(sides):
            a, b, c, d = point(i, j), point(i + 1, j), point(i + 1, j + 1), point(i, j + 1)
            for n in ((a, b, c), (a, c, d)):
                add(material, [np.asarray(centre) + radius * k for k in n], n)


def tube(material, points, radius, sides=6, smooth=6):
    """A cable through the points."""
    p = np.asarray(points, float)
    q = np.vstack((2 * p[0] - p[1], p, 2 * p[-1] - p[-2]))
    t = np.linspace(0, 1, smooth, endpoint=False)[:, None]
    path = np.vstack([0.5 * (2 * b + (c - a) * t + (2 * a - 5 * b + 4 * c - d) * t ** 2
                             + (3 * b - a - 3 * c + d) * t ** 3)
                      for a, b, c, d in zip(q, q[1:], q[2:], q[3:])] + [p[-1:]])
    tangent = np.gradient(path, axis=0)
    tangent /= np.linalg.norm(tangent, axis=1)[:, None]
    u = np.cross(tangent[0], (0, 0, 1) if abs(tangent[0][2]) < 0.9 else (1, 0, 0))
    a = np.linspace(0, 2 * np.pi, sides + 1)
    rings = []
    for w in tangent:
        u = u - w * np.dot(u, w)
        u /= np.linalg.norm(u)
        rings.append(np.outer(np.cos(a), u) + np.outer(np.sin(a), np.cross(w, u)))
    for c, d, m, n in zip(path, path[1:], rings, rings[1:]):
        for i in range(sides):
            add(material, (c + radius * m[i], c + radius * m[i + 1], d + radius * n[i + 1]),
                (m[i], m[i + 1], n[i + 1]))
            add(material, (c + radius * m[i], d + radius * n[i + 1], d + radius * n[i]),
                (m[i], n[i + 1], n[i]))


def coil(material, centre, radius, wire, turns=1, rise=0.0, sides=6):
    a = np.linspace(0, 2 * np.pi * turns, 20 * turns + 1)
    tube(material, np.column_stack((centre[0] + radius * np.cos(a), centre[1] + radius * np.sin(a),
                                    centre[2] + rise * a / (2 * np.pi))), wire, sides, 1)


def capsule(material, middle, along_, half, radius, low, high):
    """A flat rounded bar lying in the x-y plane."""
    d = np.asarray(along_, float) / np.linalg.norm(along_)
    a = np.linspace(0, 2 * np.pi, 24, endpoint=False)
    rim = np.column_stack((np.cos(a), np.sin(a))) * radius
    flat = np.vstack((np.asarray(middle) + d * half + rim, np.asarray(middle) - d * half + rim))
    convex(material, [(x, y, z) for x, y in flat for z in (low, high)])


def frame(direction):
    """Rotation about z that takes x to `direction` in the x-y plane."""
    c, s = np.asarray(direction, float) / np.linalg.norm(direction)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


# The wheels a track runs around, (x, z, r): the big one behind, two in front,
# a roller on top and the small ones on the ground.
WHEELS = [(-0.385, 0.140, 0.085), (0.335, 0.170, 0.075), (0.235, 0.085, 0.055),
          (-0.130, 0.228, 0.022)] + [(x, 0.060, 0.030) for x in np.linspace(-0.29, 0.15, 6)]


def loop(grow):
    a = np.linspace(0, 2 * np.pi, 96, endpoint=False)
    points = np.vstack([np.column_stack((x + (r + grow) * np.cos(a), z + (r + grow) * np.sin(a)))
                        for x, z, r in WHEELS])
    return points[ConvexHull(points).vertices]          # counter-clockwise


def along(path, count):
    """`count` evenly spaced (point, tangent) pairs around a closed path."""
    closed = np.vstack((path, path[:1]))
    s = np.concatenate(([0], np.cumsum(np.linalg.norm(np.diff(closed, axis=0), axis=1))))
    at = np.linspace(0, s[-1], count, endpoint=False)
    points = np.column_stack([np.interp(at, s, c) for c in closed.T])
    ahead = np.column_stack([np.interp((at + 0.004) % s[-1], s, c) for c in closed.T])
    tangent = ahead - points
    return points, tangent / np.linalg.norm(tangent, axis=1)[:, None]


def track(side):
    near, far = side * 0.17, side * 0.335
    y0, y1 = min(near, far), max(near, far)
    outer, tangent = along(loop(0.018), 120)
    inner, _ = along(loop(0.0), 120)
    # Pair each outer point with the nearest inner one, so the belt is even.
    inner = np.array([inner[np.argmin(np.linalg.norm(inner - p, axis=1))] for p in outer])
    normal = np.column_stack((tangent[:, 1], -tangent[:, 0]))
    for i in range(len(outer)):
        j = (i + 1) % len(outer)
        (p, q), (a, b) = (outer[i], outer[j]), (inner[i], inner[j])

        def at(point, y):
            return (point[0], y, point[1])
        n0, n1 = (normal[i][0], 0, normal[i][1]), (normal[j][0], 0, normal[j][1])
        m0, m1 = tuple(-np.array(n0)), tuple(-np.array(n1))
        add("rubber", (at(p, y1), at(q, y0), at(p, y0)), (n0, n1, n0))
        add("rubber", (at(p, y1), at(q, y1), at(q, y0)), (n0, n1, n1))
        add("rubber", (at(a, y0), at(b, y0), at(a, y1)), (m0, m1, m0))
        add("rubber", (at(b, y0), at(b, y1), at(a, y1)), (m1, m1, m0))
        for y, n in ((y0, (0, -1, 0)), (y1, (0, 1, 0))):
            s = [at(p, y), at(q, y), at(b, y), at(a, y)]
            order = ((0, 1, 2), (0, 2, 3)) if n[1] < 0 else ((0, 2, 1), (0, 3, 2))
            for o in order:
                add("rubber", [s[k] for k in o], [n] * 3)
    pads, tangent = along(loop(0.018), 50)
    for p, t in zip(pads, tangent):
        turn = np.array([[t[0], 0, t[1]], [0, 1, 0], [t[1], 0, -t[0]]]).T
        box("rubber", (-0.012, y0 + 0.002, -0.004), (0.012, y1 - 0.002, 0.012), 0.004,
            turn, (p[0], 0, p[1]))
    face = side * 0.322
    for k, (x, z, r) in enumerate(WHEELS):
        cylinder("black", (x, side * 0.19, z), (x, face, z), r)
        if k == 0 or k > 3:
            continue
        cylinder("graphite", (x, face, z), (x, face + side * 0.003, z), r * 0.93)
        cylinder("black", (x, face + side * 0.003, z), (x, face + side * 0.005, z), r * 0.74)
        cylinder("graphite", (x, face, z), (x, face + side * 0.012, z), r * 0.42)
        for a in np.arange(6) * np.pi / 3:
            c = (x + 0.29 * r * np.cos(a), z + 0.29 * r * np.sin(a))
            cylinder("steel", (c[0], face + side * 0.012, c[1]), (c[0], face + side * 0.0135, c[1]),
                     0.0035, sides=8)

    def plate(material, outline, y0, y1):
        convex(material, [(x, y, z) for x, z in outline for y in (side * y0, side * y1)])

    def screw(x, z, y, radius=0.0055):
        cylinder("steel", (x, side * y, z), (x, side * (y + 0.003), z), radius, sides=10)
    # The side plate with its bolts and arrow cuts, and the drive's cover.
    plate("black", ((-0.255, 0.185), (-0.215, 0.232), (0.205, 0.215), (0.235, 0.165), (0.150, 0.105),
                    (-0.050, 0.092), (-0.235, 0.120)), 0.29, 0.332)
    plate("graphite", ((-0.240, 0.180), (-0.205, 0.222), (0.196, 0.206), (0.222, 0.165), (0.144, 0.114),
                       (-0.050, 0.102), (-0.224, 0.126)), 0.33, 0.3335)
    for x, z in ((-0.200, 0.205), (-0.170, 0.160), (-0.215, 0.135), (-0.085, 0.115), (-0.030, 0.110),
                 (0.010, 0.165), (0.060, 0.125), (0.185, 0.190), (0.120, 0.122)):
        screw(x, z, 0.3335)
    for x0, z in ((-0.125, 0.190), (0.095, 0.180), (-0.035, 0.137)):
        for k in range(4):
            x = x0 + 0.014 * k
            for tip in (-1, 1):
                plate("dark", ((x, z + tip * 0.009), (x + 0.003, z + tip * 0.009),
                               (x + 0.010, z), (x + 0.007, z)), 0.3335, 0.3345)
    a = np.linspace(0, 2 * np.pi, 24, endpoint=False)
    outline = [(x + r * np.cos(b), z + r * np.sin(b)) for x, z, r in
               ((-0.400, 0.098, 0.058), (-0.235, 0.142, 0.040)) for b in a]
    plate("black", outline, 0.30, 0.345)
    plate("graphite", [(-0.3175 + 0.94 * (x + 0.3175), 0.12 + 0.92 * (z - 0.12)) for x, z in outline],
          0.345, 0.3475)
    for x, z in ((-0.395, 0.098), (-0.350, 0.110), (-0.300, 0.124)):
        screw(x, z, 0.3475, 0.0065)


FLOOR, RIM = 0.285, 0.425        # the hull's underside and upper edge


def hull():
    box("black", (-0.46, -0.17, 0.110), (0.42, 0.17, 0.290), 0.02)          # between the tracks
    box("dark", (-0.470, -0.335, FLOOR + 0.001), (0.40, 0.335, 0.300))
    for side in (-1, 1):
        y = sorted((side * 0.334, side * 0.350))
        box("hull", (-0.480, y[0], FLOOR), (0.402, y[1], RIM), 0.003)
        y = sorted((side * 0.215, side * 0.232))
        box("hull", (-0.470, y[0], 0.300), (0.375, y[1], RIM - 0.004), 0.002)
        y = sorted((side * 0.3490, side * 0.3512))
        box("dark", (-0.005, y[0], 0.315), (0.045, y[1], 0.362))            # side window
        y = sorted((side * 0.350, side * 0.354))
        box("graphite", (0.006, y[0], 0.318), (0.034, y[1], 0.350))
        for x in (0.095, 0.200, 0.305):                                     # louvres
            for z in (0.312, 0.337, 0.362):
                capsule_side(side, x + 0.036, z)
        for x in (-0.44, -0.24, -0.03, 0.15, 0.33):
            cylinder("dark", (x, side * 0.349, 0.412), (x, side * 0.3525, 0.412), 0.0045, sides=10)
    box("hull", (-0.482, -0.350, FLOOR), (-0.468, 0.350, RIM), 0.003)

    # The nose: cut corners, and a deck whose rear edge curves around the arm.
    def rear(y):
        return 0.372 + 0.040 * 0.5 * (1 + np.cos(np.pi * min(1.0, abs(y) / 0.17)))

    def front(y):
        return 0.520 - max(0.0, abs(y) - 0.225) * 0.115 / 0.125
    ys = np.concatenate((np.linspace(-0.35, -0.225, 4), np.linspace(-0.18, 0.18, 13),
                         np.linspace(0.225, 0.35, 4)))
    for a, b in zip(ys, ys[1:]):
        convex("hull", [(x, y, z) for y in (a, b) for x in (0.40, front(y)) for z in (FLOOR, RIM)])
        convex("hull", [(x, y, z) for y in (a, b) for x in (rear(y), front(y)) for z in (0.417, RIM)])
    convex("dark", [(x + 0.0012, y, z) for y in (-0.225, 0.225) for x in (0.40, 0.5195)
                    for z in (0.4035, 0.4060)])
    for y in (-0.15, 0.15):
        cylinder("dark", (0.519, y, 0.412), (0.5225, y, 0.412), 0.0045, sides=10)
    box("dark", (0.515, -0.032, 0.325), (0.5212, 0.032, 0.378))             # front camera
    box("graphite", (0.517, -0.022, 0.330), (0.526, 0.018, 0.366), 0.003)
    for side in (-1, 1):
        d = np.array([0.115, -side * 0.125])                                  # along the cut corner
        slot = np.array([0.432, side * 0.245])
        capsule("dark", slot, d, 0.043, 0.030, RIM - 0.002, RIM + 0.0008)
        turn = frame(d)
        box("steel", (-0.056, -0.017, 0.0), (0.056, 0.017, 0.0045), 0.002, turn, (*slot, RIM + 0.0008))
        for k in (-0.03, 0.03):
            c = slot + k * d / np.linalg.norm(d)
            cylinder("dark", (*c, RIM + 0.005), (*c, RIM + 0.0062), 0.0045, sides=10)
        # Headlight, looking ahead and a little outwards.
        out = np.array([0.94, side * 0.34, -0.03])
        at = np.array([0.452, side * 0.290, 0.343])
        cylinder("black", at, at + 0.075 * out, 0.031, 0.034)
        cylinder("graphite", at + 0.075 * out, at + 0.078 * out, 0.034)
        cylinder("lamp", at + 0.0775 * out, at + 0.0795 * out, 0.029)
        u = np.cross(out, (0, 0, 1)) / np.linalg.norm(np.cross(out, (0, 0, 1)))
        v = np.cross(u, out)
        for r, n in ((0.0, 1), (0.016, 6)):
            for a in np.arange(n) * 2 * np.pi / n:
                c = at + 0.0795 * out + r * (np.cos(a) * u + np.sin(a) * v)
                cylinder("steel", c, c + 0.001 * out, 0.0062, 0.004, sides=10)


def capsule_side(side, x, z):
    """One pressed louvre on the hull's side."""
    a = np.linspace(0, 2 * np.pi, 16, endpoint=False)
    points = []
    for scale, y in ((1.0, 0.3495), (0.8, 0.3535), (0.45, 0.3555)):
        for s_ in (-1, 1):
            points += [(x + s_ * 0.030 + scale * 0.0085 * np.cos(b), side * y, z + scale * 0.0085 * np.sin(b))
                       for b in a]
    convex("hull", points)
    y = sorted((side * 0.3495, side * 0.3522))
    box("graphite", (x - 0.034, y[0], z - 0.0110), (x + 0.034, y[1], z - 0.0085))


def arm_bay():
    """The black plate with the hole the arm stands in, and its coiled cable."""
    low, high = 0.392, 0.404
    box("black", (-0.030, -0.214, low), (0.068, 0.214, high))
    box("black", (0.312, -0.214, low), (0.405, 0.214, high))
    for y in ((-0.214, -0.130), (0.130, 0.214)):
        box("black", (0.066, y[0], low), (0.314, y[1], high))
    for x in ((0.060, 0.068), (0.312, 0.320)):          # the sides of the hole
        box("black", (x[0], -0.138, 0.300), (x[1], 0.138, low))
    for y in ((-0.138, -0.130), (0.130, 0.138)):
        box("black", (0.060, y[0], 0.300), (0.320, y[1], low))
    for x in (0.010, 0.095, 0.190, 0.285, 0.350):
        for side in (-1, 1):
            cylinder("dark", (x, side * 0.172, high), (x, side * 0.172, high + 0.0006), 0.0085, sides=16)
    for x, y in ((-0.012, -0.20), (0.050, -0.20), (0.050, 0.20), (0.330, -0.20), (0.330, 0.20), (-0.012, 0.20)):
        cylinder("steel", (x, y, high), (x, y, high + 0.003), 0.0055, sides=6)
    cylinder("black", (0.19, 0, 0.300), (0.19, 0, 0.372), 0.080, sides=32)
    cylinder("steel", (0.19, 0, 0.372), (0.19, 0, 0.380), 0.078, sides=32)
    rng = np.random.default_rng(3)
    for k in range(9):
        c = (0.19 + rng.uniform(-0.006, 0.006), rng.uniform(-0.006, 0.006), 0.306 + 0.010 * k)
        coil("rubber", c, rng.uniform(0.094, 0.108), 0.0052)


def electronics():
    rng = np.random.default_rng(7)

    def loom(count, start, end, spread, colours, lift=0.02, radius=0.0017):
        """Loose wires from one place to another."""
        start, end, spread = map(np.asarray, (start, end, spread))
        for k in range(count):
            t = np.linspace(0, 1, 5)[:, None]
            path = start + (end - start) * t + rng.normal(0, 1, (5, 3)) * spread
            path[:, 2] = np.maximum(path[:, 2] + lift * np.sin(np.pi * t[:, 0]) * rng.uniform(0.2, 1), 0.31)
            tube(colours[k % len(colours)], path, radius * rng.uniform(0.8, 1.4), 5, 4)
    both = ("red", "rubber")
    # Side bays: brackets, terminal blocks, a heat sink, and the looms.
    for side in (-1, 1):
        for x in (0.000, 0.205) if side < 0 else (-0.015, 0.110):
            y = sorted((side * 0.212, side * 0.336))
            box("steel", (x - 0.017, y[0], 0.408), (x + 0.017, y[1], 0.415), 0.001)
            for v in (0.222, 0.328):
                for dx in (-0.009, 0.009):
                    cylinder("dark", (x + dx, side * v, 0.415), (x + dx, side * v, 0.4165), 0.003, sides=8)
        for k in range(3):
            loom(4, (-0.15, side * (0.25 + 0.03 * k), 0.36), (0.33, side * (0.25 + 0.03 * k), 0.36),
                 (0.0, 0.008, 0.010), both)
    for i in range(12):                                                     # heat sink, left front
        box("steel", (0.215 + 0.012 * i, 0.240, 0.345), (0.219 + 0.012 * i, 0.328, 0.398))
    box("steel", (0.212, 0.238, 0.335), (0.355, 0.330, 0.350))
    for x in (0.035, 0.080):
        box("black", (x, 0.245, 0.320), (x + 0.032, 0.325, 0.385), 0.002)
        box("white", (x + 0.008, 0.262, 0.385), (x + 0.024, 0.308, 0.3862))
        for y in (0.253, 0.317):
            cylinder("brass", (x + 0.016, y, 0.385), (x + 0.016, y, 0.392), 0.005, sides=6)
    box("white", (0.260, -0.315, 0.330), (0.340, -0.265, 0.345), 0.002)
    # Between the arm and the cabinet: a plate with two finned drives and plugs.
    box("steel", (-0.225, -0.212, 0.380), (-0.032, 0.212, 0.388), 0.001)
    for y in (-0.150, 0.030):
        box("black", (-0.205, y, 0.388), (-0.105, y + 0.105, 0.425), 0.002)
        for i in range(9):
            box("graphite", (-0.202, y + 0.006 + 0.0113 * i, 0.425), (-0.108, y + 0.010 + 0.0113 * i, 0.437))
        for i in range(3):
            cylinder("steel", (-0.105, y + 0.022 + 0.030 * i, 0.408), (-0.080, y + 0.022 + 0.030 * i, 0.408),
                     0.009, sides=14)
    for x, y, m in ((-0.060, 0.120, "blue"), (-0.060, 0.165, "steel"), (-0.062, -0.180, "steel")):
        cylinder("black", (x, y, 0.388), (x, y, 0.402), 0.014, sides=16)
        cylinder(m, (x, y, 0.400), (x, y, 0.432), 0.010, sides=16)
        tube("rubber", ((x, y, 0.430), (x - 0.01, y, 0.460), (x - 0.06, y * 0.9, 0.450), (x - 0.12, y * 0.8, 0.440)),
             0.0042)
    loom(12, (-0.075, -0.17, 0.425), (-0.070, 0.17, 0.425), (0.020, 0.012, 0.007), both, 0.03)
    loom(8, (-0.200, -0.19, 0.430), (-0.050, -0.05, 0.420), (0.015, 0.020, 0.008), both, 0.03)
    loom(8, (-0.200, 0.19, 0.430), (-0.050, 0.05, 0.420), (0.015, 0.020, 0.008), both, 0.03)
    loom(6, (-0.120, -0.21, 0.425), (-0.02, -0.28, 0.390), (0.015, 0.012, 0.008), both, 0.03, 0.0025)
    loom(6, (-0.120, 0.21, 0.425), (-0.02, 0.28, 0.390), (0.015, 0.012, 0.008), both, 0.03, 0.0025)
    for x, y in ((-0.090, -0.075), (-0.055, -0.120), (-0.095, 0.095), (-0.150, -0.190)):
        box("yellow", (x, y, 0.440), (x + 0.020, y + 0.012, 0.450), 0.002, None)
    # A data cable, coiled, with its adapter.
    for k in range(4):
        coil("white", (0.020, -0.115 + 0.002 * k, 0.408 + 0.0045 * k), 0.032, 0.0026)
    box("blue", (0.050, -0.158, 0.405), (0.090, -0.128, 0.420), 0.003)
    box("steel", (0.090, -0.153, 0.407), (0.100, -0.133, 0.418), 0.001)
    # The arm's own cable, from the bay to the cabinet.
    tube("rubber", ((0.10, -0.06, 0.40), (0.02, -0.055, 0.425), (-0.09, -0.02, 0.450), (-0.20, 0.0, 0.445)), 0.006, 8)


def cabinet():
    """The black case behind the arm, its panels, and the markers on top."""
    x0, x1, half, low, top = -0.535, -0.225, 0.185, 0.452, 0.930
    box("black", (x0 - 0.015, -half - 0.015, low - 0.014), (x1 + 0.015, half + 0.015, low), 0.002)
    box("black", (x0, -half, low), (x1, half, top - 0.006), 0.003)
    box("graphite", (x0 - 0.004, -half - 0.004, top - 0.007), (x1 + 0.004, half + 0.004, top), 0.002)
    for x in (-0.46, -0.24):
        for side in (-1, 1):
            y = sorted((side * 0.150, side * 0.215))
            box("steel", (x, y[0], 0.415), (x + 0.03, y[1], 0.440), 0.002)
    # Holder on the right side.
    box("graphite", (-0.420, -half - 0.034, 0.590), (-0.345, -half - 0.024, 0.735), 0.004)
    box("graphite", (-0.395, -half - 0.026, 0.640), (-0.370, -half, 0.690), 0.002)
    for z in (0.572, 0.735):
        box("black", (-0.428, -half - 0.044, z), (-0.337, -half - 0.020, z + 0.016), 0.004)
    # Panels beside it: switches and sockets on the right, a meter on the left.
    for side in (-1, 1):
        y = sorted((side * 0.238, side * 0.338))
        box("black", (-0.470, y[0], 0.478), (-0.155, y[1], 0.486), 0.002)
        for x in (-0.470, -0.160):
            box("black", (x, y[0], 0.415), (x + 0.006, y[1], 0.482))
        box("black", (-0.470, y[0] if side > 0 else y[1] - 0.005, 0.425),
            (-0.155, y[0] + 0.005 if side > 0 else y[1], 0.482))
    y, z = -0.270, 0.486
    cylinder("steel", (-0.440, y, z), (-0.440, y, z + 0.006), 0.017)
    cylinder("red", (-0.440, y, z + 0.006), (-0.440, y, z + 0.024), 0.0145, 0.016)
    for x in (-0.400, -0.366, -0.332):
        cylinder("steel", (x, y, z), (x, y, z + 0.005), 0.0125)
        cylinder("white", (x, y, z + 0.005), (x, y, z + 0.006), 0.008)
    for x in (-0.294, -0.258, -0.222, -0.186):
        cylinder("graphite", (x, y, z), (x, y, z + 0.012), 0.0145)
    for x in (-0.42, -0.35, -0.28, -0.21):
        cylinder("brass", (x, -0.318, z), (x, -0.318, z + 0.010), 0.004, sides=10)
        box("white", (x + 0.010, -0.323, z), (x + 0.034, -0.313, z + 0.0008))
    box("white", (-0.330, 0.250, z), (-0.215, 0.326, z + 0.026), 0.004)
    box("blue", (-0.315, 0.262, z + 0.026), (-0.255, 0.314, z + 0.0275))
    box("graphite", (-0.248, 0.262, z + 0.026), (-0.225, 0.314, z + 0.0275))
    cylinder("steel", (-0.430, 0.288, z), (-0.430, 0.288, z + 0.022), 0.010)
    for x in (-0.395, -0.365):
        cylinder("graphite", (x, 0.288, z), (x, 0.288, z + 0.010), 0.011)
    # The perforated tailgate, folded up.
    down = np.array([-0.250, 0, -0.165]) / np.hypot(0.250, 0.165)
    turn = np.column_stack((down, (0, 1, 0), np.cross(down, (0, 1, 0))))
    box("black", (0, -0.205, -0.004), (0.290, 0.205, 0.004), 0.002, turn, (-0.545, 0, 0.690))
    normal = turn[:, 2] if turn[2, 2] > 0 else -turn[:, 2]
    for i in range(9):
        for j in range(13):
            c = np.array([-0.545, 0, 0.690]) + down * (0.025 + 0.030 * i) + (0, -0.18 + 0.030 * j, 0)
            cylinder("dark", c + 0.0036 * normal, c + 0.0046 * normal, 0.0065, sides=8)
    for side in (-1, 1):
        y = (side * 0.196, side * 0.204)
        convex("black", [(x, v, z) for x, z in ((-0.550, 0.686), (-0.650, 0.620), (-0.505, 0.330), (-0.470, 0.330),
                                               (-0.470, 0.380)) for v in y])
    # Markers: a mint frame on posts, a grey ball at the end of every arm.
    for x in (x0 + 0.030, x1 - 0.030):
        for side in (-1, 1):
            cylinder("black", (x, side * 0.150, top), (x, side * 0.150, top + 0.030), 0.009, 0.007, sides=14)
    z, middle = top + 0.016, -0.375
    box("mint", (middle - 0.045, -0.050, z), (middle + 0.045, 0.050, z + 0.007), 0.001)
    ends = []
    for k in (-1, 1):
        box("mint", (middle - 0.120, k * 0.050 - 0.009, z), (middle + 0.120, k * 0.050 + 0.009, z + 0.009), 0.001)
        box("mint", (middle + k * 0.052 - 0.009, -0.125, z), (middle + k * 0.052 + 0.009, 0.125, z + 0.009), 0.001)
        ends += [(middle - 0.112, k * 0.050), (middle + 0.112, k * 0.050),
                 (middle + k * 0.052, -0.117), (middle + k * 0.052, 0.117)]
    for x, y in ends + [(middle - 0.030, 0.030), (middle + 0.052, 0.0)]:
        cylinder("black", (x, y, z + 0.008), (x, y, z + 0.016), 0.005, sides=10)
        sphere("marker", (x, y, z + 0.024), 0.0095)


def gripper():
    """Two fingers on a flat black body. z is down, so the lid is at -z."""
    cylinder("steel", (0.000, 0, 0), (0.012, 0, 0), 0.0375, sides=36)
    cylinder("black", (0.012, 0, 0), (0.016, 0, 0), 0.0385, sides=36)
    cylinder("steel", (0.016, 0, 0), (0.040, 0, 0), 0.0370, 0.0345, sides=36)
    outline = ((0.036, 0.030), (0.052, 0.036), (0.092, 0.036), (0.118, 0.026), (0.128, 0.014))
    rim = [(x, k * y) for x, y in outline for k in (-1, 1)]
    convex("black", [(x, y, z) for x, y in rim for z in (-0.022, 0.022)])
    for z in (-0.0255, 0.0215):
        convex("graphite", [(0.042 + 0.92 * (x - 0.036), 0.86 * y, v) for x, y in rim for v in (z, z + 0.004)])
    for x, y in ((0.060, 0.0), (0.098, 0.018), (0.098, -0.018)):
        for z, d in ((-0.0255, -0.0012), (0.0255, 0.0012)):
            cylinder("dark", (x, y, z), (x, y, z + d), 0.004, sides=10)

    def link(material, a, b, width, z0, z1):
        middle, d = (np.array(a) + b) / 2, np.array(b) - a
        capsule(material, middle, d, np.linalg.norm(d) / 2, width, z0, z1)

    for side in (-1, 1):
        inner, outer = (0.108, side * 0.020), (0.078, side * 0.040)
        knee, heel = (0.142, side * 0.058), (0.118, side * 0.068)
        for z in (-0.017, 0.011):
            link("black", inner, knee, 0.0065, z, z + 0.006)
            link("black", outer, heel, 0.0070, z, z + 0.006)
        link("steel", (0.082, side * 0.041), (0.108, side * 0.058), 0.0050, -0.009, 0.009)
        link("black", heel, knee, 0.0075, -0.0125, 0.0125)
        link("black", knee, (0.166, side * 0.050), 0.0070, -0.0110, 0.0110)
        y = sorted((side * 0.041, side * 0.054))
        box("steel", (0.158, y[0], -0.0125), (0.212, y[1], 0.0125), 0.003)
        y = sorted((side * 0.0385, side * 0.0412))
        box("rubber", (0.170, y[0], -0.0110), (0.208, y[1], 0.0110), 0.001)
        for x, y in (inner, outer, knee, heel):
            for z, d in ((-0.017, -0.003), (0.017, 0.003)):
                cylinder("steel", (x, y, z), (x, y, z + d), 0.0042, sides=10)
        # Motion-capture balls on the flange.
        cylinder("steel", (0.028, side * 0.034, -0.006), (0.030, side * 0.046, -0.010), 0.003, sides=8)
        sphere("marker", (0.030, side * 0.053, -0.012), 0.0105)
    # Its cable: an elbow plug on the lid, then back along the wrist.
    cylinder("steel", (0.056, 0.022, -0.024), (0.056, 0.022, -0.036), 0.0065, sides=12)
    cylinder("black", (0.056, 0.022, -0.034), (0.056, 0.022, -0.052), 0.0075, sides=12)
    tube("rubber", ((0.056, 0.022, -0.046), (0.030, 0.022, -0.048), (0.000, 0.020, -0.047), (-0.030, 0.018, -0.050)),
         0.0036, 8)


def numbers(values):
    return " ".join(("%.5f" % v).rstrip("0").rstrip(".") for v in np.ravel(values)).replace("-0 ", "0 ")


def write(path):
    effects, materials, geometries, nodes = [], [], [], []
    for name, (colour, glow, specular, shininess) in MATERIALS.items():
        if not triangles[name]:
            continue
        def rgba(value):
            return "%.3f %.3f %.3f 1" % tuple(np.broadcast_to(value, 3))
        effects.append(
            '<effect id="%s-fx"><profile_COMMON><technique sid="common"><phong>'
            '<emission><color>%s</color></emission><ambient><color>%s</color></ambient>'
            '<diffuse><color>%s</color></diffuse><specular><color>%s</color></specular>'
            '<shininess><float>%g</float></shininess></phong></technique></profile_COMMON></effect>'
            % (name, rgba(glow * np.array(colour)), rgba(colour), rgba(colour), rgba(specular), shininess))
        materials.append('<material id="%s" name="%s"><instance_effect url="#%s-fx"/></material>'
                         % (name, name, name))
        points = np.array([p for p, _ in triangles[name]]).reshape(-1, 3).round(5)
        normals = np.array([n for _, n in triangles[name]]).reshape(-1, 3).round(3)
        points, pi = np.unique(points, axis=0, return_inverse=True)
        normals, ni = np.unique(normals, axis=0, return_inverse=True)
        index = np.column_stack((pi.ravel(), ni.ravel()))

        def source(kind, rows):
            return ('<source id="%s-%s"><float_array id="%s-%s-a" count="%d">%s</float_array>'
                    '<technique_common><accessor source="#%s-%s-a" count="%d" stride="3">'
                    '<param name="X" type="float"/><param name="Y" type="float"/>'
                    '<param name="Z" type="float"/></accessor></technique_common></source>'
                    % (name, kind, name, kind, rows.size, numbers(rows), name, kind, len(rows)))
        geometries.append(
            '<geometry id="%s-g"><mesh>%s%s<vertices id="%s-v"><input semantic="POSITION" '
            'source="#%s-p"/></vertices><triangles count="%d" material="m">'
            '<input semantic="VERTEX" source="#%s-v" offset="0"/>'
            '<input semantic="NORMAL" source="#%s-n" offset="1"/><p>%s</p></triangles></mesh></geometry>'
            % (name, source("p", points), source("n", normals), name, name, len(index) // 3,
               name, name, " ".join(map(str, index.ravel()))))
        nodes.append('<node id="%s-node"><instance_geometry url="#%s-g"><bind_material>'
                     '<technique_common><instance_material symbol="m" target="#%s"/>'
                     '</technique_common></bind_material></instance_geometry></node>' % (name, name, name))
    text = ('<?xml version="1.0" encoding="utf-8"?>\n'
            '<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">\n'
            '<asset><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>\n'
            '<library_effects>\n%s\n</library_effects>\n<library_materials>\n%s\n</library_materials>\n'
            '<library_geometries>\n%s\n</library_geometries>\n<library_visual_scenes>'
            '<visual_scene id="scene">\n%s\n</visual_scene></library_visual_scenes>\n'
            '<scene><instance_visual_scene url="#scene"/></scene>\n</COLLADA>\n'
            % tuple("\n".join(part) for part in (effects, materials, geometries, nodes)))
    Path(path).write_text(text, encoding="utf-8", newline="\n")


def save(name):
    everything = np.array([p for rows in triangles.values() for p, _ in rows]).reshape(-1, 3)
    out = Path(__file__).resolve().parent / name
    write(out)
    print("%s: %d triangles, %.0f kB, from %s to %s m"
          % (name, sum(map(len, triangles.values())), out.stat().st_size / 1e3,
             everything.min(0).round(3), everything.max(0).round(3)))
    for rows in triangles.values():
        rows.clear()


if __name__ == "__main__":
    for side_ in (-1, 1):
        track(side_)
    hull()
    arm_bay()
    electronics()
    cabinet()
    save("tracked_base.dae")
    gripper()
    save("gripper.dae")
