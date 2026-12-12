#!/usr/bin/env python3
"""Assemble recorded panes into one 1080p control-scheme comparison.

Each pane is one bringup recorded by record_scheme.sh, and the panes of a
comparison differ only in the controller setting the comparison is about. This
cuts the same simulated window out of each one, stacks them side by side at a
shared scale, and puts a shared error curve underneath.

Alignment is by simulation time, not by wall clock. Gazebo numbers saved frames
from the moment the sensor starts, so frame N of a pane is at RIG_SPAWNED +
N/30 simulated seconds, and the physics runs throttled below real time without
that changing which frame is which. The disturbance window itself is not
guessed from the footage: the driver starts every trial on a 40 ms grid offset
by that case's phase slot, which puts the first disturbed instant on a known
grid too, so the window is snapped to it and then checked - the position RMS
recomputed over the snapped window has to reproduce the one the experiment's
own trials.csv recorded. A pane whose window is wrong cannot pass that.

The RMS in each caption is recomputed here, from that pane's own footage window
and that pane's own latched target, by the same time-weighted formula
closed_loop.tip_metrics uses. It is not copied from the report. If a caption
and the report disagree, the caption is telling the truth about this footage,
and the disagreement is a reason to look rather than to relabel.

Usage:  assemble_1080.py <spec.json>
"""

import argparse
import csv
import glob
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

import numpy as np

FPS = 30
LEAD = 0.7              # simulated seconds of frame before the shake starts
TAIL = 0.3              # and after it ends
PRE_ROLL = 2.5          # closed_loop.PRE_ROLL, the driver's quiet lead-in
GRID_MS = 40            # the frame the physics step and the control loops share
# compare_combinations.py: slots = {name: 8 * index % 40}, in the order
# configurations() builds the cases.
SLOTS = {"translation_1": 0, "mixed_1": 8, "translation_2": 16, "mixed_2": 24}
FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
WIDTH, HEIGHT = 1920, 1080
HEADER = 124
BACKGROUND = "#111111"
# One colour per pane, used for both its caption and its curve, so a column and
# a line can be matched without reading either label.
COLOURS = ("#79b8ff", "#ffc868", "#86dca0")
GEOMETRY = {
    1: dict(pw=1280, ph=720, cap=72, iw=400, ih=225, title=30, value=27),
    2: dict(pw=960, ph=540, cap=66, iw=320, ih=180, title=27, value=25),
    3: dict(pw=640, ph=360, cap=58, iw=256, ih=144, title=23, value=21),
}


def read_trace(path):
    """A trace written by closed_loop.write_trace, as named float columns."""
    with Path(path).open() as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise ValueError("empty trace: %s" % path)
    return {key: np.array([float(row[key]) for row in rows]) for key in rows[0]}


def position_rms(tip, target, begin, end):
    """closed_loop.tip_metrics' position_rms_mm, over an explicit window."""
    inside = (tip["t"] >= begin) & (tip["t"] <= end)
    if np.count_nonzero(inside) < 5:
        raise ValueError("fewer than five tool samples in the window")
    time = tip["t"][inside]
    place = np.column_stack([tip[a][inside] for a in "xyz"])
    displacement = 1000.0 * np.linalg.norm(place - target, axis=1)
    span = time[-1] - time[0]
    return float(np.sqrt(np.trapz(displacement ** 2, time - begin) / span)), \
        time - begin, displacement


def rig_facts(root):
    text = (Path(root) / "rig.log").read_text()
    spawn = re.search(r"RIG_SPAWNED sim_time=([\d.]+)", text)
    if not spawn:
        raise ValueError("%s/rig.log has no RIG_SPAWNED" % root)
    offset = re.search(r"CENTRE_OFFSET_MM ([\d.]+)", text)
    scales = dict(re.findall(r"SCALE (\w+) ([\d.]+) mm_per_px", text))
    return dict(spawn=float(spawn.group(1)),
                centre_offset_mm=float(offset.group(1)) if offset else None,
                scales={k: float(v) for k, v in scales.items()})


def frame_pattern(root, camera):
    files = sorted(glob.glob(str(Path(root) / "frames" / camera / "*.jpg")))
    if not files:
        raise ValueError("no %s frames in %s" % (camera, root))
    first = os.path.basename(files[0])
    stem = re.sub(r"\d{4}\.jpg$", "", first)
    numbers = [int(re.search(r"(\d{4})\.jpg$", os.path.basename(f)).group(1))
               for f in files]
    return (str(Path(root) / "frames" / camera / ("%s%%04d.jpg" % stem)),
            min(numbers), max(numbers))


def reported_row(pane):
    path = Path(pane["root"]) / pane["mode"] / "trials.csv"
    with path.open() as stream:
        for row in csv.DictReader(stream):
            if (row["case"] == pane["case"] and row["estimator"] == pane["estimator"]
                    and row["residual"] == pane["residual"]):
                return row
    raise ValueError("%s has no row for %s/%s/%s"
                     % (path, pane["case"], pane["estimator"], pane["residual"]))


def snapped_window(pane, tip, target, command, reported, window):
    """The disturbance window, snapped to the driver's grid and then checked.

    The driver starts a trial at a whole 40 ms tick plus that case's phase slot
    and begins scoring PRE_ROLL later, so the first disturbed instant lies on a
    known grid. The first command sample is within one control step of the
    start, which is enough to pick the right tick; the recomputed RMS then has
    to reproduce the experiment's own, which is what makes this a check rather
    than an assumption.
    """
    slot = SLOTS[pane["case"]]
    phase = ((GRID_MS + 20 + slot) % GRID_MS) / 1000.0
    raw = float(command["t"][0]) + PRE_ROLL
    step = GRID_MS / 1000.0
    base = round((raw - phase) / step)
    expected = float(reported["position_rms_mm"])
    best = None
    for k in (base - 1, base, base + 1):
        begin = phase + k * step
        try:
            value, _, _ = position_rms(tip, target, begin, begin + window)
        except ValueError:
            continue
        error = abs(value - expected)
        if best is None or error < best[0]:
            best = (error, begin, value)
    if best is None:
        raise ValueError("no usable window for %s" % pane["root"])
    error, begin, value = best
    if error > 0.005 * max(expected, 1.0):
        raise ValueError(
            "the window does not reproduce the recorded score for %s: %.4f mm "
            "against trials.csv' %.4f mm. The footage and the trial are not "
            "the same run." % (pane["root"], value, expected))
    return begin, begin + window, value


def draw_curve(panes, path, plot_height, window, disturbance=None):
    """The shared error curve, on one time axis and one vertical axis.

    `disturbance`, when given, adds the base motion that drove the panes on a
    right-hand axis - a different quantity in different units, which is why it
    is a second axis and not a third curve on the first. It is drawn dim and
    underneath, because it is the input and the panes are the answer: the point
    of putting it there is to let a viewer see which way the carriage was going
    when the tool went the way it did, not to compare its height with theirs.
    Pass dict(time=, value=, axis_label=, legend=); leave it out and nothing
    about the figure changes.
    """
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager

    face = font_manager.FontProperties(fname=FONT, size=15)
    small = font_manager.FontProperties(fname=FONT, size=14)
    # The right margin has to hold a second axis' ticks and label when there
    # is one; at 28 px they are drawn off the edge of the figure.
    left, right, top, bottom = 112, 28 if disturbance is None else 108, 18, 54
    figure = plt.figure(figsize=(WIDTH / 100.0, plot_height / 100.0), dpi=100)
    figure.patch.set_facecolor(BACKGROUND)
    axes = figure.add_axes([left / WIDTH, bottom / plot_height,
                            (WIDTH - left - right) / WIDTH,
                            (plot_height - top - bottom) / plot_height])
    axes.set_facecolor("#171717")
    extra = []
    if disturbance is not None:
        twin = axes.twinx()
        extra = twin.plot(disturbance["time"], disturbance["value"],
                          color="#8a93a0", linewidth=1.0, alpha=0.8,
                          label=disturbance["legend"])
        limit = 1.30 * float(np.max(np.abs(disturbance["value"])))
        twin.set_ylim(-limit, limit)
        twin.set_ylabel(disturbance["axis_label"], fontproperties=small,
                        color="#9aa3af")
        twin.tick_params(colors="#9aa3af", labelsize=12)
        for spine in twin.spines.values():
            spine.set_color("#444444")
        # The error curves belong on top. Raising their axes also raises its
        # background, which would hide the line just drawn, so that background
        # goes away and the figure's own stays.
        axes.set_zorder(twin.get_zorder() + 1)
        axes.patch.set_visible(False)
        twin.set_facecolor("#171717")
    for pane, colour in zip(panes, COLOURS):
        axes.plot(pane["time"], pane["error"], color=colour, linewidth=1.5,
                  label="%s　%.2f mm" % (pane["legend"], pane["rms"]))
    axes.set_xlim(0.0, window)
    # Headroom for the legend, which sits top right and would otherwise be read
    # as part of whichever curve runs under it.
    peak = max(float(np.max(pane["error"])) for pane in panes)
    axes.set_ylim(0.0, peak * (1.30 if disturbance is None else 1.45))
    axes.set_xlabel("扰动窗口内的仿真时间（s）", fontproperties=small, color="#cfcfcf")
    axes.set_ylabel("末端偏离目标（mm）", fontproperties=small, color="#cfcfcf")
    axes.grid(True, color="#333333", linewidth=0.6)
    for spine in axes.spines.values():
        spine.set_color("#444444")
    axes.tick_params(colors="#cfcfcf", labelsize=13)
    handles = axes.get_lines() + list(extra)
    legend = axes.legend(handles=handles, labels=[h.get_label() for h in handles],
                         prop=face, loc="upper right", ncol=len(handles),
                         facecolor="#171717", edgecolor="#444444", framealpha=0.92)
    for text in legend.get_texts():
        text.set_color("#e8e8e8")
    figure.savefig(path, facecolor=BACKGROUND)
    plt.close(figure)
    return dict(left=left, width=WIDTH - left - right, top=top,
                height=plot_height - top - bottom)


def label_file(scratch, name, lines):
    # Written as a file and read back by drawtext, so no escape sequence has to
    # survive a shell, a Python literal and ffmpeg's own parser.
    target = Path(scratch) / ("%s.txt" % name)
    target.write_text("\n".join(lines), encoding="utf-8")
    return str(target)


def drawtext(textfile, size, colour, y):
    return ("drawtext=fontfile=%s:fontcolor=%s:fontsize=%d:line_spacing=6:"
            "expansion=none:x=(w-text_w)/2:y=%d:textfile=%s"
            % (FONT, colour, size, y, textfile))


def build(spec, panes, scratch):
    count = int(round((spec["window"] + LEAD + TAIL) * FPS))
    geometry = GEOMETRY[len(panes)]
    strip = geometry["ph"] + geometry["cap"]
    plot_height = HEIGHT - HEADER - strip
    if plot_height < 160:
        raise ValueError("no room left for the error curve")
    plot = Path(scratch) / "curve.png"
    box = draw_curve(panes, plot, plot_height, spec["window"],
                     spec.get("disturbance"))

    command = ["ffmpeg", "-y", "-loglevel", "error", "-filter_complex_threads", "1"]
    graph = []
    for index, pane in enumerate(panes):
        for camera in ("wide", "macro"):
            pattern, _, last = frame_pattern(pane["root"], camera)
            available = last - pane["frame"] + 1
            if available < count:
                raise ValueError(
                    "%s has %d %s frames from frame %d, and the window needs %d"
                    % (pane["root"], available, camera, pane["frame"], count))
            command += ["-framerate", str(FPS), "-start_number", str(pane["frame"]),
                        "-i", pattern]
        colour = COLOURS[index].replace("#", "0x")
        title = label_file(scratch, "title-%d" % index, [pane["caption"]])
        value = label_file(scratch, "value-%d" % index,
                           ["本次录像实测末端 RMS %.2f mm" % pane["rms"]])
        graph += [
            "[%d:v]scale=%d:%d[w%d]" % (2 * index, geometry["pw"], geometry["ph"], index),
            "[%d:v]crop=iw*0.72:ih*0.72,scale=%d:%d,pad=%d:%d:2:2:color=0xd0d7e1[c%d]"
            % (2 * index + 1, geometry["iw"] - 4, geometry["ih"] - 4,
               geometry["iw"], geometry["ih"], index),
            "[w%d][c%d]overlay=12:H-h-12:shortest=1,"
            "pad=%d:%d:0:%d:color=%s,%s,%s[p%d]"
            % (index, index, geometry["pw"], strip, geometry["cap"],
               BACKGROUND.replace("#", "0x"),
               drawtext(title, geometry["title"], colour, 7),
               drawtext(value, geometry["value"], "0xf0f0f0",
                        7 + geometry["title"] + 8),
               index),
        ]

    subtitle = spec["subtitle"]
    subtitle = [subtitle] if isinstance(subtitle, str) else list(subtitle)
    title = label_file(scratch, "title", [spec["title"]])
    note = label_file(scratch, "subtitle", subtitle)
    header = ("drawtext=fontfile=%s:fontcolor=0xffd890:fontsize=26:"
              "expansion=none:x=(w-text_w)/2:y=8:textfile=%s,"
              "drawtext=fontfile=%s:fontcolor=0xb9bec6:fontsize=19:line_spacing=6:"
              "expansion=none:x=(w-text_w)/2:y=42:textfile=%s"
              % (FONT, title, FONT, note))
    graph.append(
        "%shstack=inputs=%d,pad=%d:%d:0:%d:color=%s,%s[top]"
        % ("".join("[p%d]" % i for i in range(len(panes))), len(panes),
           WIDTH, HEADER + strip, HEADER, BACKGROUND.replace("#", "0x"), header))
    command += ["-i", str(plot)]
    graph.append("[%d:v]scale=%d:%d[curve]" % (2 * len(panes), WIDTH, plot_height))

    # The cursor sweeps the curve in step with the footage above it, so the
    # moment a column is showing can be read off the trace without redrawing
    # the curve for every frame. It is an overlay and not a drawbox because in
    # drawbox's geometry expressions `t` is the box's own thickness, not the
    # frame's timestamp - which silently pins the cursor at the clamp rather
    # than failing.
    duration = (count + 2) / float(FPS)
    command += ["-f", "lavfi", "-i",
                "color=c=0xf4f4f4:s=3x%d:d=%.3f:r=%d" % (box["height"], duration, FPS)]
    graph.append(
        "[top][curve]vstack=inputs=2[stacked];"
        "[stacked][%d:v]overlay=x='%d+clip((t-%.3f)/%.3f,0,1)*%d':y=%d:"
        "enable='gte(t,%.3f)'[v]"
        % (2 * len(panes) + 1, box["left"], LEAD, spec["window"], box["width"],
           HEIGHT - plot_height + box["top"], LEAD))

    command += ["-filter_complex", ";".join(graph), "-map", "[v]",
                "-frames:v", str(count), "-c:v", "libx264", "-threads", "2",
                "-preset", "medium", "-crf", "20", "-pix_fmt", "yuv420p",
                "-movflags", "+faststart", "-r", str(FPS), spec["out"]]
    subprocess.run(command, check=True)
    return count


def frame_count(path):
    probe = subprocess.check_output(
        ["ffprobe", "-v", "error", "-select_streams", "v:0", "-count_frames",
         "-show_entries", "stream=nb_read_frames,width,height", "-of", "json", str(path)])
    stream = json.loads(probe)["streams"][0]
    return int(stream["nb_read_frames"]), int(stream["width"]), int(stream["height"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("spec", type=Path)
    arguments = parser.parse_args()
    spec = json.loads(arguments.spec.read_text(encoding="utf-8"))
    spec.setdefault("window", 10.0)
    Path(spec["out"]).parent.mkdir(parents=True, exist_ok=True)

    panes = []
    for pane in spec["panes"]:
        root = Path(pane["root"])
        trial = root / pane["mode"] / "trials" / ("%s__%s__%s" % (
            pane["case"], pane["estimator"], pane["residual"]))
        tip = read_trace(trial / "tip.csv")
        target = read_trace(trial / "target.csv")
        target = np.array([target[a][0] for a in "xyz"])
        command = read_trace(trial / "command.csv")
        reported = reported_row(pane)
        facts = rig_facts(root)
        begin, end, rms = snapped_window(pane, tip, target, command, reported,
                                         spec["window"])
        _, time, error = position_rms(tip, target, begin, end)
        frame = int(round((begin - LEAD - facts["spawn"]) * FPS))
        if frame < 0:
            raise ValueError("%s: the rig spawned after the disturbance started" % root)
        panes.append(dict(pane, time=time, error=error, rms=rms, begin=begin,
                          end=end, frame=frame, reported=reported, rig=facts,
                          target=target, caption=pane["label"],
                          legend=pane.get("legend", pane["label"])))
        print("%-26s frame %5d  begin %10.3f  RMS %7.3f mm "
              "(trials.csv %7.3f)  pre-roll %5.3f mm  centre offset %s mm"
              % (root.name, frame, begin, rms,
                 float(reported["position_rms_mm"]),
                 float(reported["pre_roll_rms_mm"]),
                 "%.2f" % facts["centre_offset_mm"]
                 if facts["centre_offset_mm"] is not None else "-"), flush=True)

    scales = {tuple(sorted(p["rig"]["scales"].items())) for p in panes}
    if len(scales) != 1:
        raise ValueError("the panes were not recorded at the same camera scale")
    # Every pane's rig is aimed at that pane's own latched target, so the rod in
    # frame marks the point that pane's RMS is measured against and the tool
    # starts on the same pixel everywhere. What the panes do not share is where
    # that point sits in the world: a fresh bringup settles the torque-limited
    # arm a few millimetres from where the last one did. That spread is a
    # property of the rig, not of any scheme, and it belongs in the record.
    targets = np.array([p["target"] for p in panes])
    if len(panes) > 1:
        spread = max(float(np.linalg.norm(a - b))
                     for a in targets for b in targets)
        print("TARGET SPREAD %.2f mm, the widest gap between two panes' own "
              "latched targets" % (1000.0 * spread), flush=True)

    with tempfile.TemporaryDirectory(prefix="ur5e-1080-") as directory:
        count = build(spec, panes, directory)
    frames, width, height = frame_count(spec["out"])
    if (frames, width, height) != (count, WIDTH, HEIGHT):
        raise ValueError("expected %d frames at %dx%d, got %d at %dx%d"
                         % (count, WIDTH, HEIGHT, frames, width, height))
    print("WROTE %s: %d frames, %.2f s at %d fps, %dx%d"
          % (spec["out"], frames, frames / float(FPS), FPS, width, height), flush=True)

    manifest = Path(spec["out"]).with_suffix(".csv")
    fields = ["segment", "pane", "label", "case", "phase_seed", "profile", "mode",
              "residual", "estimator", "rms_mm", "trials_csv_rms_mm",
              "pre_roll_rms_mm", "start_offset_mm", "centre_offset_mm",
              "fallback_steps", "target_x_m", "target_y_m", "target_z_m",
              "first_frame", "begin_sim_s", "end_sim_s", "wide_mm_per_px",
              "macro_mm_per_px"]
    with manifest.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for pane in panes:
            writer.writerow(dict(
                segment=spec["title"], pane=Path(pane["root"]).name,
                label=pane["label"], case=pane["case"],
                phase_seed=pane["reported"]["phase_seed"],
                profile=pane.get("profile", ""), mode=pane["mode"],
                residual=pane["residual"], estimator=pane["estimator"],
                rms_mm="%.3f" % pane["rms"],
                trials_csv_rms_mm="%.3f" % float(pane["reported"]["position_rms_mm"]),
                pre_roll_rms_mm="%.3f" % float(pane["reported"]["pre_roll_rms_mm"]),
                start_offset_mm="%.3f" % float(pane["reported"]["start_offset_mm"]),
                centre_offset_mm=("%.3f" % pane["rig"]["centre_offset_mm"]
                                  if pane["rig"]["centre_offset_mm"] is not None else ""),
                fallback_steps=pane["reported"]["fallback_steps"],
                target_x_m="%.6f" % pane["target"][0],
                target_y_m="%.6f" % pane["target"][1],
                target_z_m="%.6f" % pane["target"][2],
                first_frame=pane["frame"], begin_sim_s="%.3f" % pane["begin"],
                end_sim_s="%.3f" % pane["end"],
                wide_mm_per_px="%.4f" % pane["rig"]["scales"]["wide"],
                macro_mm_per_px="%.4f" % pane["rig"]["scales"]["macro"]))
    print("WROTE %s" % manifest, flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
