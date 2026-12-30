#!/usr/bin/env python3
"""Put two recorded panes, their tool paths in 3D and an end card into a 1080p mp4.

    assemble.py <spec.json>

spec: {"out": "x.mp4", "title": "...", "note": "...", "window_s": [4, 40],
       "reach_mm": 18, "grid_mm": 6, "still": 25.5, "crop": 0.5,
       "panes": [{"root": "<record.py out dir>", "caption": "..."}, ...],
       "ending": {"title": "...", "lines": [["...", "..."], ...], "note": "..."}}

Frames are cut by simulation time: Gazebo numbers them from the moment the
camera starts, 30 per simulated second. Under each pane is the offset of the
tool from its rest position in x, y and z, seen from the side the camera is on:
the last seconds bright, everything before faint, and the shadow on the floor.
crop says where the panes lose their spare height: 0 at the bottom, 1 at the top.
"""

import json
from pathlib import Path
import subprocess
import sys

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.interpolate import CubicSpline

FPS, WIDTH, HEIGHT, HEAD, PANE = 30, 1920, 1080, 80, (960, 580)
FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
BOLD = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
INK, SOFT, PAPER = (28, 32, 38), (96, 104, 114), (247, 248, 250)
COLOURS = ((209, 73, 91), (31, 119, 180))       # off, on
FINE = 2                                        # the 3D view is drawn twice as large, then shrunk
AZIMUTH, ELEVATION = np.radians(-66.0), np.radians(20.0)
SWING, PERIOD = np.radians(14.0), 24.0          # the view sways, which shows the depth
TRAIL = 3.0                                     # s drawn bright


def font(size, bold=False):
    return ImageFont.truetype(BOLD if bold and Path(BOLD).exists() else FONT, size, index=2)


def write(draw, x, y, text, face, fill, align):
    """Text placed by its left edge, middle or right edge; y is the middle.
    Pillow's own anchor argument is newer than the one in Ubuntu 20.04."""
    width, _ = draw.textsize(text, font=face) if hasattr(draw, "textsize") else (
        draw.textlength(text, font=face), 0)
    ascent, descent = face.getmetrics()
    draw.text((x - width * {"left": 0.0, "middle": 0.5, "right": 1.0}[align],
               y - 0.5 * (ascent + descent)), text, font=face, fill=fill)


def trace(root, name):
    rows = np.loadtxt(Path(root) / ("trial.%s.csv" % name), delimiter=",", skiprows=1)
    return rows[np.concatenate(([True], np.diff(rows[:, 0]) > 0))]


def tool_offset(root):
    """Time in s and the offset of the tool from its rest position in mm."""
    rows = trace(root, "tool")
    rest = rows[(rows[:, 0] > -1.0) & (rows[:, 0] < 0.0), 1:4].mean(axis=0)
    return rows[:, 0], 1e3 * (rows[:, 1:4] - rest)


def blend(colour, strength):
    return tuple(int(round(p + (c - p) * strength)) for c, p in zip(colour, PAPER))


class Space:
    """The 3D view under one pane."""

    def __init__(self, pane, colour, spec):
        t, path = tool_offset(pane["root"])     # 50 Hz: a curve through the samples, not corners
        self.t = np.arange(t[0], t[-1], 0.005)
        self.path = CubicSpline(t, path)(self.t)
        self.colour, self.reach, self.grid = colour, float(spec["reach_mm"]), float(spec["grid_mm"])
        self.begin = spec["window_s"][0]
        self.size = (PANE[0] * FINE, (HEIGHT - HEAD - PANE[1]) * FINE)
        self.scale = 0.335 * self.size[1] / self.reach
        self.centre = (0.60 * self.size[0], 0.50 * self.size[1])

    def project(self, points, azimuth):
        x, y, z = np.atleast_2d(points).T
        right = -x * np.sin(azimuth) + y * np.cos(azimuth)
        away = -x * np.cos(azimuth) - y * np.sin(azimuth)
        up = z * np.cos(ELEVATION) + away * np.sin(ELEVATION)
        return list(zip(self.centre[0] + self.scale * right, self.centre[1] - self.scale * up))

    def draw(self, t):
        image = Image.new("RGB", self.size, PAPER)
        pen = ImageDraw.Draw(image)
        azimuth = AZIMUTH + SWING * np.sin(2 * np.pi * (t - self.begin) / PERIOD)
        r = self.reach

        def line(points, fill, width):
            pen.line(self.project(points, azimuth), fill=fill, width=width)

        # The floor and the two walls behind the path.
        back_x, back_y = -r * np.sign(np.cos(azimuth)), -r * np.sign(np.sin(azimuth))
        for corners in (((-r, -r, -r), (r, -r, -r), (r, r, -r), (-r, r, -r)),
                        ((-r, back_y, -r), (r, back_y, -r), (r, back_y, r), (-r, back_y, r)),
                        ((back_x, -r, -r), (back_x, r, -r), (back_x, r, r), (back_x, -r, r))):
            pen.polygon(self.project(corners, azimuth), fill=(255, 255, 255))
        for g in np.arange(-r, r + 1e-6, self.grid):
            for ends in (((g, -r, -r), (g, r, -r)), ((-r, g, -r), (r, g, -r)),
                         ((g, back_y, -r), (g, back_y, r)), ((-r, back_y, g), (r, back_y, g)),
                         ((back_x, g, -r), (back_x, g, r)), ((back_x, -r, g), (back_x, r, g))):
                line(ends, (214, 219, 226), FINE)
        for name, point in (("x", (0, -1.17 * back_y, -r)), ("y", (-1.17 * back_x, 0, -r)),
                            ("z", (back_x, -1.12 * back_y, 0))):
            u, v = self.project(point, azimuth)[0]
            write(pen, u, v, name, font(20 * FINE), SOFT, "middle")

        now = np.array([np.interp(t, self.t, axis) for axis in self.path.T])
        old = self.path[(self.t >= self.begin) & (self.t <= t)]
        recent = (self.t > max(self.begin, t - TRAIL)) & (self.t < t)
        trail, ages = np.vstack((self.path[recent], now)), np.append(t - self.t[recent], 0.0)
        flat = np.array([1.0, 1.0, 0.0])
        floor = np.array([0.0, 0.0, -r])
        if len(trail) > 1:
            line(trail * flat + floor, (190, 196, 205), 2 * FINE)
        if len(old) > 1:
            line(old, blend(self.colour, 0.22), FINE)
        line((now, now * flat + floor), (190, 196, 205), FINE)
        cross = 0.12 * r
        for axis in np.eye(3):
            line((-cross * axis, cross * axis), (40, 44, 52), 2 * FINE)
        points = self.project(trail, azimuth)
        for k in range(len(points) - 1):
            strength = 0.25 + 0.75 * (1.0 - ages[k + 1] / TRAIL)
            pen.line(points[k:k + 2], fill=blend(self.colour, strength), width=int(3.5 * FINE))
        u, v = points[-1]
        dot = 8 * FINE
        pen.ellipse((u - dot, v - dot, u + dot, v + dot), fill=self.colour, outline=(255, 255, 255))

        # The number is renewed five times a second, or it cannot be read.
        held = self.begin + np.floor((t - self.begin) * 5 + 1e-6) / 5
        value = np.linalg.norm([np.interp(held, self.t, axis) for axis in self.path.T])
        write(pen, 235 * FINE, 0.44 * self.size[1], "%.*f" % (0 if r >= 100 else 1, value),
              font(76 * FINE, True), self.colour, "right")
        write(pen, 235 * FINE, 0.26 * self.size[1], "末端偏差", font(26 * FINE), SOFT, "right")
        write(pen, 250 * FINE, 0.48 * self.size[1], "mm", font(30 * FINE), SOFT, "left")
        write(pen, 60 * FINE, 0.90 * self.size[1], "每格 %g mm" % self.grid, font(20 * FINE), SOFT, "left")
        return np.asarray(image.resize((self.size[0] // FINE, self.size[1] // FINE), Image.LANCZOS))


class Frames:
    """Frame of a pane at a time after the start of the motion."""

    def __init__(self, root, crop):
        self.crop = crop
        self.facts = json.loads((Path(root) / "facts.json").read_text())
        files = (Path(root) / "frames" / self.facts["view"]).glob("*.jpg")
        self.files = {int(f.stem.rsplit("-", 1)[-1]): f for f in files}
        self.first = min(self.files)
        self.missing = 0

    def at(self, t):
        stamp = self.facts["begin"] + t - self.facts["spawned"]
        number = self.first + int(round(FPS * stamp))
        if number not in self.files:
            self.missing += 1
            number = min(self.files, key=lambda n: abs(n - number))
        image = cv2.imread(str(self.files[number]))[:, :, ::-1]
        # The panes were shot 4:3; keep the width and trim top and bottom.
        image = cv2.resize(image, (PANE[0], int(round(image.shape[0] * PANE[0] / image.shape[1]))),
                           interpolation=cv2.INTER_AREA)
        top = int(round(self.crop * (image.shape[0] - PANE[1])))
        return image[top:top + PANE[1]]


def main():
    spec = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
    begin, end = spec["window_s"]
    panes = spec["panes"]
    canvas = Image.new("RGB", (WIDTH, HEIGHT), PAPER)
    draw = ImageDraw.Draw(canvas)
    write(draw, 40, HEAD / 2, spec["title"], font(38, True), INK, "left")
    write(draw, WIDTH - 40, HEAD / 2, spec["note"], font(26), SOFT, "right")
    labels = []
    for pane, colour in zip(panes, COLOURS):
        t, offset = tool_offset(pane["root"])
        e = np.linalg.norm(offset, axis=1)
        keep = (t >= begin) & (t <= end)
        pane["rms"], pane["peak"] = float(np.sqrt(np.mean(e[keep] ** 2))), float(e[keep].max())
        width = 64 + 34 * len(pane["caption"])
        label = Image.new("RGB", (width, 60), colour)
        write(ImageDraw.Draw(label), width / 2, 30, pane["caption"], font(34, True), (255, 255, 255), "middle")
        labels.append(np.asarray(label))
    spaces = [Space(pane, colour, spec) for pane, colour in zip(panes, COLOURS)]
    base = np.asarray(canvas).copy()
    out = Path(spec["out"])
    encoder = subprocess.Popen(
        ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
         "-s", "%dx%d" % (WIDTH, HEIGHT), "-r", str(FPS), "-i", "-", "-c:v", "libx264",
         "-preset", "medium", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(out)],
        stdin=subprocess.PIPE)
    sources = [Frames(pane["root"], spec.get("crop", 0.5)) for pane in panes]
    for i in range(int(round((end - begin) * FPS))):
        t = begin + i / FPS
        frame = base.copy()
        for k, source in enumerate(sources):
            image = source.at(t).copy()
            image[:labels[k].shape[0], :labels[k].shape[1]] = labels[k]
            frame[HEAD:HEAD + PANE[1], k * PANE[0]:(k + 1) * PANE[0]] = image
            frame[HEAD + PANE[1]:, k * PANE[0]:(k + 1) * PANE[0]] = spaces[k].draw(t)
        frame[HEAD:, PANE[0] - 2:PANE[0] + 2] = PAPER
        if "still" in spec and i == int(round((spec["still"] - begin) * FPS)):
            Image.fromarray(frame).save(out.with_suffix(".png"))
        encoder.stdin.write(frame.tobytes())
    ending = spec["ending"]
    card = Image.new("RGB", (WIDTH, HEIGHT), PAPER)
    draw = ImageDraw.Draw(card)
    write(draw, WIDTH / 2, 270, ending["title"], font(48), SOFT, "middle")
    for k, ((left, right), colour) in enumerate(zip(ending["lines"], COLOURS)):
        write(draw, 0.46 * WIDTH - 30, 450 + 170 * k, left, font(52), INK, "right")
        write(draw, 0.46 * WIDTH + 30, 450 + 170 * k, right, font(92, True), colour, "left")
    write(draw, WIDTH / 2, 850, ending["note"], font(30), SOFT, "middle")
    card.save(out.with_suffix(".end.png"))
    for _ in range(int(FPS * ending.get("seconds", 4))):
        encoder.stdin.write(np.asarray(card).tobytes())
    encoder.stdin.close()
    assert encoder.wait() == 0
    print(out, "%.1f MB" % (out.stat().st_size / 1e6), "missing frames", [s.missing for s in sources],
          [(round(p["rms"], 3), round(p["peak"], 3)) for p in panes])


if __name__ == "__main__":
    main()
