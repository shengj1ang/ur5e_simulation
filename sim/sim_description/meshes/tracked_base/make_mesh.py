#!/usr/bin/env python3
"""Writes tracked_base.dae: a tracked mobile robot, for looks only.

No CAD or photo of the real base was available; the proportions are made up
around four real numbers: about 1.0 x 0.7 m, the arm's base 0.38 m above the
ground and 0.19 m ahead of the centre, and the motion-capture markers 0.97 m
up and 0.37 m behind. Metres; x forward, y left, z up; the origin is on the
ground under the centre.

    python3 make_mesh.py          # needs numpy and scipy
"""

from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull

# name: (diffuse, emission, specular, shininess)
MATERIALS = {
    "rubber": ((0.055, 0.058, 0.062), 0.0, 0.05, 5),
    "pad": ((0.11, 0.115, 0.12), 0.0, 0.10, 8),
    "graphite": ((0.17, 0.18, 0.20), 0.0, 0.20, 20),
    "steel": ((0.55, 0.57, 0.60), 0.0, 0.45, 40),
    "shell": ((0.86, 0.87, 0.88), 0.0, 0.25, 30),
    "seam": ((0.30, 0.32, 0.35), 0.0, 0.10, 10),
    "accent": ((0.95, 0.42, 0.06), 0.0, 0.25, 30),
    "lamp": ((0.95, 0.97, 1.00), 0.8, 0.10, 10),
    "cyan": ((0.10, 0.75, 0.90), 0.6, 0.10, 10),
    "red": ((0.85, 0.06, 0.05), 0.15, 0.30, 30),
    "yellow": ((0.96, 0.78, 0.08), 0.0, 0.20, 20),
    "marker": ((0.93, 0.94, 0.96), 0.25, 0.60, 60),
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


# The path of a track in the x-z plane: a belt around these wheels (x, z, r).
WHEELS = [(-0.385, 0.165, 0.085), (0.385, 0.165, 0.085)] + [
    (x, 0.080, 0.050) for x in (-0.26, -0.13, 0.0, 0.13, 0.26)]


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
    near, far = side * 0.19, side * 0.35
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
    pads, tangent = along(loop(0.018), 56)
    for p, t in zip(pads, tangent):
        turn = np.array([[t[0], 0, t[1]], [0, 1, 0], [t[1], 0, -t[0]]]).T
        box("pad", (-0.014, y0 + 0.004, -0.004), (0.014, y1 - 0.004, 0.012), 0.004,
            turn, (p[0], 0, p[1]))

    out = side * 0.340
    for k, (x, z, r) in enumerate(WHEELS):
        cylinder("graphite", (x, side * 0.21, z), (x, out, z), r)
        cylinder("steel", (x, out, z), (x, out + side * 0.004, z), r * 0.72)
        cylinder("graphite", (x, out + side * 0.004, z), (x, out + side * 0.007, z), r * 0.52)
        cylinder("accent" if k < 2 else "steel", (x, out + side * 0.007, z),
                 (x, out + side * 0.014, z), r * 0.26)
        for a in np.arange(6) * np.pi / 3:
            c = (x + 0.62 * r * np.cos(a), z + 0.62 * r * np.sin(a))
            cylinder("graphite", (c[0], out + side * 0.004, c[1]),
                     (c[0], out + side * 0.007, c[1]), r * 0.07, sides=8)
        if k == 0:                                      # the driven sprocket
            for a in np.arange(12) * np.pi / 6:
                turn = [[np.cos(a), 0, -np.sin(a)], [0, 1, 0], [np.sin(a), 0, np.cos(a)]]
                box("steel", (r - 0.004, -0.02, -0.006), (r + 0.010, 0.02, 0.006), 0.0, turn,
                    (x, side * 0.315, z))
    for x in (-0.13, 0.13):                             # return rollers
        cylinder("steel", (x, side * 0.22, 0.222), (x, side * 0.335, 0.222), 0.026)
    y = sorted((side * 0.215, side * 0.305))
    box("graphite", (-0.33, y[0], 0.105), (0.33, y[1], 0.200), 0.015)
    box("accent", (-0.17, min(side * 0.305, side * 0.309), 0.155),
        (0.17, max(side * 0.305, side * 0.309), 0.170))


def body():
    box("graphite", (-0.43, -0.185, 0.075), (0.43, 0.185, 0.290), 0.025)
    # Fenders and deck.
    box("shell", (-0.485, -0.345, 0.288), (0.485, 0.345, 0.330), 0.012)
    box("seam", (-0.470, -0.348, 0.280), (0.470, 0.348, 0.290), 0.003)
    for side in (-1, 1):
        y = sorted((side * 0.3455, side * 0.3475))
        box("accent", (-0.44, y[0], 0.303), (0.10, y[1], 0.315))
        box("cyan", (0.14, y[0], 0.305), (0.44, y[1], 0.313))
        # Anti-slip strips and deck screws.
        for x in (0.02, 0.33):
            box("seam", (x, side * 0.27 - 0.045, 0.330), (x + 0.12, side * 0.27 + 0.045, 0.3315))
        for x in (-0.46, 0.0, 0.46):
            cylinder("steel", (x, side * 0.325, 0.330), (x, side * 0.325, 0.333), 0.006, sides=10)
    # Nose and tail.
    box("graphite", (0.425, -0.17, 0.115), (0.475, 0.17, 0.265), 0.018)
    box("graphite", (-0.475, -0.17, 0.115), (-0.425, 0.17, 0.265), 0.018)
    for side in (-1, 1):
        y = sorted((side * 0.20, side * 0.325))
        box("lamp", (0.4835, y[0], 0.300), (0.4875, y[1], 0.318))
        box("red", (-0.4875, y[0], 0.300), (-0.4835, y[1], 0.318))
        cylinder("lamp", (0.474, side * 0.12, 0.205), (0.478, side * 0.12, 0.205), 0.022)
        cylinder("steel", (0.470, side * 0.12, 0.205), (0.476, side * 0.12, 0.205), 0.028)
        cylinder("steel", (-0.474, side * 0.11, 0.17), (-0.500, side * 0.11, 0.17), 0.012)
    for i in range(6):                                  # hazard stripes
        y = -0.069 + 0.026 * i
        convex("accent", [(x, y + dy + 0.018 * k, 0.140 + 0.018 * k)
                          for x in (0.474, 0.4765) for dy in (0.0, 0.012) for k in (0, 1)])
    # The cabinet with battery and electronics, behind the arm.
    top = 0.475
    box("shell", (-0.440, -0.245, 0.325), (-0.030, 0.245, top), 0.022)
    box("graphite", (-0.445, -0.250, 0.328), (-0.025, 0.250, 0.345), 0.004)
    for side in (-1, 1):
        y = sorted((side * 0.2435, side * 0.2465))
        box("seam", (-0.236, y[0], 0.352), (-0.233, y[1], top - 0.026))
        for i in range(6):                              # vents
            box("seam", (-0.405, y[0], 0.365 + 0.014 * i), (-0.265, y[1], 0.371 + 0.014 * i))
        box("accent", (-0.205, y[0], 0.372), (-0.065, y[1], 0.440))      # sign
        y = sorted((side * 0.2460, side * 0.2475))
        box("shell", (-0.193, y[0], 0.394), (-0.077, y[1], 0.401))
        box("shell", (-0.193, y[0], 0.410), (-0.113, y[1], 0.417))
        for x in (-0.42, -0.05):
            y = sorted((side * 0.2435, side * 0.2475))
            cylinder("steel", (x, y[0], 0.358), (x, y[1], 0.358), 0.005, sides=10)
    box("seam", (-0.032, -0.18, 0.360), (-0.0285, 0.18, 0.450), 0.0)
    box("cyan", (-0.0295, -0.15, 0.436), (-0.0275, 0.15, 0.442))
    box("seam", (-0.300, -0.17, top - 0.001), (-0.090, 0.10, top + 0.002))        # hatch
    box("shell", (-0.292, -0.162, top), (-0.098, 0.092, top + 0.004), 0.002)
    for y in (-0.12, 0.05):                             # its handles
        cylinder("graphite", (-0.225, y, top + 0.018), (-0.165, y, top + 0.018), 0.005, sides=10)
        for x in (-0.225, -0.165):
            cylinder("graphite", (x, y, top), (x, y, top + 0.020), 0.005, sides=10)
    # Emergency stop.
    cylinder("yellow", (-0.095, 0.180, top), (-0.095, 0.180, top + 0.022), 0.032)
    cylinder("graphite", (-0.095, 0.180, top + 0.022), (-0.095, 0.180, top + 0.032), 0.013)
    cylinder("red", (-0.095, 0.180, top + 0.032), (-0.095, 0.180, top + 0.046), 0.024, 0.019)
    # Antennas and beacon.
    for side in (-1, 1):
        cylinder("graphite", (-0.405, side * 0.205, top), (-0.405, side * 0.205, top + 0.025), 0.011)
        cylinder("rubber", (-0.405, side * 0.205, top + 0.025), (-0.405, side * 0.205, top + 0.200),
                 0.006, 0.004, sides=12)
    cylinder("graphite", (-0.100, -0.185, top), (-0.100, -0.185, top + 0.012), 0.026)
    cylinder("accent", (-0.100, -0.185, top + 0.012), (-0.100, -0.185, top + 0.050), 0.021, 0.018)
    # Pedestal: its top is where base_link sits.
    box("graphite", (0.065, -0.125, 0.328), (0.315, 0.125, 0.345), 0.006)
    cylinder("shell", (0.19, 0, 0.345), (0.19, 0, 0.370), 0.105, 0.092, sides=40)
    cylinder("steel", (0.19, 0, 0.370), (0.19, 0, 0.380), 0.092, sides=40)
    for sx in (-1, 1):
        for sy in (-1, 1):
            cylinder("steel", (0.19 + sx * 0.105, sy * 0.105, 0.345),
                     (0.19 + sx * 0.105, sy * 0.105, 0.351), 0.009, sides=6)
    # A small lidar on the nose.
    cylinder("graphite", (0.405, 0, 0.330), (0.405, 0, 0.345), 0.040)
    cylinder("rubber", (0.405, 0, 0.345), (0.405, 0, 0.370), 0.036)
    cylinder("graphite", (0.405, 0, 0.370), (0.405, 0, 0.380), 0.038, 0.030)


def mast():
    x, top = -0.37, 0.97
    cylinder("steel", (x, 0, 0.474), (x, 0, 0.486), 0.034)
    cylinder("graphite", (x, 0, 0.480), (x, 0, top - 0.035), 0.011, sides=16)
    cylinder("accent", (x, 0, 0.700), (x, 0, 0.715), 0.0125, sides=16)
    box("graphite", (x - 0.008, -0.10, top - 0.041), (x + 0.008, 0.10, top - 0.031), 0.002)
    box("graphite", (x - 0.075, -0.008, top - 0.041), (x + 0.095, 0.008, top - 0.031), 0.002)
    for dx, dy, dz in ((0.0, 0.10, 0.0), (0.0, -0.10, 0.012), (0.09, 0.0, 0.004),
                       (-0.07, 0.0, -0.004), (0.0, 0.0, 0.045)):
        cylinder("steel", (x + dx, dy, top - 0.036), (x + dx, dy, top + dz), 0.003, sides=8)
        sphere("marker", (x + dx, dy, top + dz), 0.0125)


def numbers(values):
    return " ".join(("%.5f" % v).rstrip("0").rstrip(".") for v in np.ravel(values)).replace("-0 ", "0 ")


def write(path):
    effects, materials, geometries, nodes = [], [], [], []
    for name, (colour, glow, specular, shininess) in MATERIALS.items():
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


if __name__ == "__main__":
    for side in (-1, 1):
        track(side)
    body()
    mast()
    everything = np.array([p for rows in triangles.values() for p, _ in rows]).reshape(-1, 3)
    out = Path(__file__).resolve().parent / "tracked_base.dae"
    write(out)
    print("%d triangles, %.0f kB, from %s to %s m"
          % (sum(map(len, triangles.values())), out.stat().st_size / 1e3,
             everything.min(0).round(3), everything.max(0).round(3)))
