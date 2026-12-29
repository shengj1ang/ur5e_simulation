#!/usr/bin/env python3
"""Put two recorded panes, their error curves and an end card into a 1080p mp4.

    assemble.py <spec.json>

spec: {"out": "x.mp4", "title": "...", "subtitle": "...", "window_s": [4, 40],
       "panes": [{"root": "<record.py out dir>", "caption": "..."}, ...],
       "ending": {"title": "...", "lines": ["...", ...], "note": "..."}}

Frames are cut by simulation time: Gazebo numbers them from the moment the
camera starts, 30 per simulated second. The numbers in the pane captions are
computed from that pane's own trace over the window shown.
"""

import json
from pathlib import Path
import subprocess
import sys

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import font_manager  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image, ImageDraw, ImageFont  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "sim_joint_compensation" / "src"))
from sim_joint_compensation.estimators import euler  # noqa: E402
from sim_joint_compensation.kinematics import quaternion_matrix  # noqa: E402

FPS, WIDTH, HEIGHT, HEAD, PANE = 30, 1920, 1080, 116, (960, 640)
FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
BOLD = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
INK, SOFT, PAPER = (28, 32, 38), (96, 104, 114), (247, 248, 250)
COLOURS = ("#d1495b", "#1f77b4")                # off, on
PITCH = "#6b7280"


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


def tool_error(root):
    rows = trace(root, "tool")
    rest = rows[(rows[:, 0] > -1.0) & (rows[:, 0] < 0.0), 1:4].mean(axis=0)
    return rows[:, 0], 1e3 * np.linalg.norm(rows[:, 1:4] - rest, axis=1)


def curves(spec, panes):
    """The curve strip, drawn once with and once without the lines."""
    begin, end = spec["window_s"]
    if hasattr(font_manager.fontManager, "addfont"):
        font_manager.fontManager.addfont(FONT)
    else:                                       # matplotlib before 3.2
        font_manager.fontManager.ttflist.extend(font_manager.createFontList([FONT]))
    plt.rcParams.update({"font.family": font_manager.FontProperties(fname=FONT).get_name(),
                         "font.size": 15, "axes.unicode_minus": False})
    height = HEIGHT - HEAD - PANE[1]
    images = []
    for visible in (True, False):
        figure, axes = plt.subplots(2, 1, figsize=(WIDTH / 100, height / 100), dpi=100, sharex=True,
                                    gridspec_kw=dict(height_ratios=(1.7, 1), hspace=0.14))
        figure.patch.set_facecolor(np.array(PAPER) / 255.0)
        figure.subplots_adjust(left=0.075, right=0.985, top=0.965, bottom=0.17)
        top = 0.0
        for pane, colour in zip(panes, COLOURS):
            t, e = tool_error(pane["root"])
            keep = (t >= begin) & (t <= end)
            top = max(top, e[keep].max())
            axes[0].plot(t[keep], e[keep], color=colour, lw=2.4, alpha=1.0 if visible else 0.0,
                         label=pane["short"])
        rows = trace(panes[0]["root"], "base")[::4]
        pitch = 1e3 * np.array([euler(quaternion_matrix(*q))[1] for q in rows[:, 4:]])
        keep = (rows[:, 0] >= begin) & (rows[:, 0] <= end)
        axes[1].plot(rows[keep, 0], pitch[keep], color=PITCH, lw=2.0, alpha=1.0 if visible else 0.0)
        axes[0].set_ylim(0, 1.35 * top)
        reach = 1.15 * np.abs(pitch[keep]).max()
        axes[1].set_ylim(-reach, reach)
        axes[0].set_ylabel("末端偏差\n(mm)")
        axes[1].set_ylabel("底盘俯仰\n(mrad)")
        axes[1].set_xlabel("时间 (s)", labelpad=1)
        legend = axes[0].legend(loc="upper left", ncol=2, frameon=False, fontsize=16,
                                bbox_to_anchor=(0.0, 1.06))
        for line in legend.get_lines():
            line.set_alpha(1.0)
            line.set_linewidth(4)
        for axis in axes:
            axis.set_xlim(begin, end)
            axis.set_facecolor("white")
            axis.grid(color="#e3e6ea", lw=1)
            axis.spines["top"].set_visible(False)
            axis.spines["right"].set_visible(False)
        figure.canvas.draw()
        images.append(np.asarray(figure.canvas.buffer_rgba())[:, :, :3].copy())
        box = axes[0].get_window_extent()
        plt.close(figure)
    return images[0], images[1], (box.x0, box.x1)


class Frames:
    """Frame of a pane at a time after the start of the motion."""

    def __init__(self, root):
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
        spare = image.shape[0] - PANE[1]
        return image[spare // 2:spare // 2 + PANE[1]]


def main():
    spec = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
    begin, end = spec["window_s"]
    panes = spec["panes"]
    canvas = Image.new("RGB", (WIDTH, HEIGHT), PAPER)
    draw = ImageDraw.Draw(canvas)
    draw.text((40, 12), spec["title"], font=font(42, True), fill=INK)
    draw.text((40, 70), spec["subtitle"], font=font(26), fill=SOFT)
    labels = []
    for pane, colour in zip(panes, COLOURS):
        t, e = tool_error(pane["root"])
        keep = (t >= begin) & (t <= end)
        rms, peak = float(np.sqrt(np.mean(e[keep] ** 2))), float(e[keep].max())
        pane["rms"], pane["peak"] = rms, peak
        label = Image.new("RGB", (PANE[0], 92), (255, 255, 255))
        pen = ImageDraw.Draw(label)
        pen.rectangle((0, 0, 12, 92), fill=colour)
        pen.text((30, 6), pane["caption"], font=font(31, True), fill=INK)
        pen.text((30, 50), "本段画面：末端偏差 RMS %.*f mm，最大 %.*f mm"
                 % ((1, rms, 1, peak) if peak >= 10 else (2, rms, 2, peak)), font=font(24), fill=SOFT)
        labels.append(np.asarray(label).astype(float))
    shown, blank, (x0, x1) = curves(spec, panes)
    base = np.asarray(canvas).copy()
    out = Path(spec["out"])
    encoder = subprocess.Popen(
        ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
         "-s", "%dx%d" % (WIDTH, HEIGHT), "-r", str(FPS), "-i", "-", "-c:v", "libx264",
         "-preset", "medium", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(out)],
        stdin=subprocess.PIPE)
    sources = [Frames(pane["root"]) for pane in panes]
    for i in range(int(round((end - begin) * FPS))):
        t = begin + i / FPS
        frame = base.copy()
        for k, source in enumerate(sources):
            image = source.at(t).astype(float)
            image[:92] = 0.12 * image[:92] + 0.88 * labels[k]
            frame[HEAD:HEAD + PANE[1], k * PANE[0]:(k + 1) * PANE[0]] = image.astype(np.uint8)
        frame[HEAD:HEAD + PANE[1], PANE[0] - 2:PANE[0] + 2] = PAPER
        x = int(round(x0 + (x1 - x0) * (t - begin) / (end - begin)))
        strip = blank.copy()
        strip[:, :x] = shown[:, :x]
        strip[8:-52, x:x + 2] = (150, 156, 165)
        frame[HEAD + PANE[1]:] = strip
        if "still" in spec and i == int(round((spec["still"] - begin) * FPS)):
            Image.fromarray(frame).save(out.with_suffix(".png"))
        encoder.stdin.write(frame.tobytes())
    ending = spec["ending"]
    card = Image.new("RGB", (WIDTH, HEIGHT), PAPER)
    draw = ImageDraw.Draw(card)
    write(draw, WIDTH / 2, 200, ending["title"], font(60, True), INK, "middle")
    y = 390
    for line in ending["lines"]:
        left, right = line
        write(draw, 0.4 * WIDTH - 30, y, left, font(40), SOFT, "right")
        write(draw, 0.4 * WIDTH + 30, y, right, font(46, True), INK, "left")
        y += 120
    for k, line in enumerate(ending["note"].split("\n")):
        write(draw, WIDTH / 2, 900 + 46 * k, line, font(28), SOFT, "middle")
    card.save(out.with_suffix(".end.png"))
    for _ in range(int(FPS * ending.get("seconds", 6))):
        encoder.stdin.write(np.asarray(card).tobytes())
    encoder.stdin.close()
    assert encoder.wait() == 0
    print(out, "%.1f MB" % (out.stat().st_size / 1e6), "missing frames", [s.missing for s in sources],
          [(round(p["rms"], 3), round(p["peak"], 3)) for p in panes])


if __name__ == "__main__":
    main()
