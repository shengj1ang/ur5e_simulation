#!/usr/bin/env python3
"""Cut one recorded session into a side-by-side clip of two of its groups.

The session (video_session.sh) stages once and drives every group in turn, so
all the groups share one world target, one settled arm and one continuous frame
sequence. That is what makes two clips comparable: recording a group per
bringup gives each its own target, and the resulting clips can and did disagree
with the paired error tables.

Alignment. Gazebo numbers saved frames from the moment the sensor starts, on
the simulation clock, so frame N is at RIG_SPAWNED + N/30 simulated seconds.
Each group's window is found from the base trace inside that group's own
interval - the first and last instant the base was actually moving - rather
than assumed, and both sides are cut to the same length around their own start.

The RMS in each caption is computed here from that group's window of the shared
tool trace, against the same pre-disturbance reference for both. It is not
copied from the results table, so if the clip and the table disagree the clip
is telling the truth about its own footage - and a disagreement is a reason to
look, not to relabel.

Usage:  video_assemble.py <session dir> <left group> <right group> [--out FILE]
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

import numpy as np

FPS = 30
FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
LEAD = 0.7          # seconds of frame shown before the shake starts
LENGTH = 9.0        # seconds of clip


def trace(path):
    rows = list(csv.DictReader(open(path)))
    t = np.array([int(r.get("field.header.stamp") or r["%time"]) for r in rows], float) / 1e9
    xyz = np.array([[float(r["field.pose.pose.position.%s" % a]) for a in "xyz"]
                    for r in rows])
    return t, xyz


def spawn_time(root):
    text = (Path(root) / "stage.log").read_text()
    return float(re.search(r"RIG_SPAWNED sim_time=([\d.]+)", text).group(1))


def segments(root, axis=1, quiet=2.0, moved=0.002):
    """Each group's window, taken from the base trace rather than the clock.

    segments.csv records the order the groups were driven in; the boundaries
    come from the recording itself - the contiguous stretches where the base
    was actually moving, separated by the settle gap between groups. Deriving
    them rather than trusting a timestamp means the cut cannot be wrong in a
    way the footage would not show, and it survives the shell having recorded
    a zero because rospy.Time.now() reads zero until the first /clock arrives.
    """
    with (Path(root) / "segments.csv").open() as stream:
        order = [row["group"] for row in csv.DictReader(stream)]

    tb, base = trace(Path(root) / "base.csv")
    swing = np.abs(base[:, axis] - np.median(base[:, axis]))
    index = np.flatnonzero(swing > moved)
    assert len(index), "the base never moved anywhere in this session"
    breaks = np.flatnonzero(np.diff(tb[index]) > quiet)
    starts = [index[0]] + [index[b + 1] for b in breaks]
    ends = [index[b] for b in breaks] + [index[-1]]
    assert len(starts) == len(order), (
        "found %d bursts of base motion but %d groups were driven (%s)"
        % (len(starts), len(order), ", ".join(order)))
    return {group: (tb[s], tb[e]) for group, s, e in zip(order, starts, ends)}


def reference_pose(root, first_start):
    """Where the tool sat before anything shook, shared by every group."""
    te, tool = trace(Path(root) / "ee.csv")
    quiet = (te > first_start - 2.0) & (te < first_start - 0.2)
    assert quiet.sum() > 5, "no quiet stretch before the first disturbance"
    return tool[quiet].mean(axis=0)


def window(root, group, bounds, reference, axis):
    """That group's shake start in sim time, and its tool RMS."""
    tb, base = trace(Path(root) / "base.csv")
    te, tool = trace(Path(root) / "ee.csv")
    begin, end = bounds
    inside = (tb >= begin) & (tb <= end)
    swing = base[inside, axis] - base[inside, axis][0]
    moving = np.abs(swing) > 0.002
    assert moving.any(), "the base never moved during %s" % group
    times = tb[inside][moving]
    start, stop = times[0], times[-1]
    scored = (te >= start + 0.5) & (te <= stop - 0.3)
    distance = np.linalg.norm(tool[scored] - reference, axis=1)
    return start, 1000.0 * float(np.sqrt((distance ** 2).mean()))


def recorded_windows(root, condition):
    """Use driver timestamps for new sessions, including the full sweep."""
    with (root / "segments.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    if not rows or "disturbance_begin" not in rows[0]:
        raise ValueError("this recording has no driver timestamps")
    first = min(float(row["disturbance_begin"]) for row in rows)
    selected = [row for row in rows if row["condition"] == condition]
    windows = {row["group"]: (float(row["disturbance_begin"]), float(row["disturbance_end"]))
               for row in selected}
    if not windows or len(windows) != len(selected):
        raise ValueError("expected one take per model for %s" % condition)
    return windows, first


def recorded_rms(root, interval, reference):
    start, stop = interval
    time, tool = trace(root / "ee.csv")
    score = (time >= start + 1.0) & (time <= stop - 1.0)
    if np.count_nonzero(score) < 5:
        raise ValueError("not enough end-effector samples inside the recorded segment")
    distance = tool[score] - reference
    return float(1000 * np.sqrt(np.mean(np.sum(distance**2, axis=1))))


def frames(root, camera):
    """The frame name pattern and the highest frame number actually on disk."""
    files = sorted(glob.glob(str(Path(root) / "frames" / camera / "*.jpg")))
    assert files, "no %s frames in %s" % (camera, root)
    stem = re.sub(r"\d{4}\.jpg$", "", os.path.basename(files[0]))
    numbers = [int(re.search(r"(\d{4})\.jpg$", os.path.basename(f)).group(1))
               for f in files]
    return (str(Path(root) / "frames" / camera / ("%s%%04d.jpg" % stem)),
            max(numbers))


def label_file(root, name, lines):
    folder = Path(root) / "labels"
    folder.mkdir(parents=True, exist_ok=True)
    target = folder / ("%s.txt" % name)
    # Written as a file and joined here, so no escape sequence has to survive a
    # shell, a Python literal and ffmpeg's own parser.
    target.write_text("\n".join(lines), encoding="utf-8")
    return str(target)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("root")
    parser.add_argument("left")
    parser.add_argument("right")
    parser.add_argument("--out", default="")
    parser.add_argument("--camera", default="macro")
    parser.add_argument("--condition", help="select a pair by disturbance in a timed recording")
    parser.add_argument("--close-up-inset", action="store_true", help="show the wide camera with a close-up inset")
    parser.add_argument("--axis", type=int, default=1)
    parser.add_argument("--header", action="append", default=[])
    parser.add_argument("--left-title", action="append", default=[])
    parser.add_argument("--right-title", action="append", default=[])
    args = parser.parse_args()

    root = Path(args.root)
    if args.condition:
        bounds, first = recorded_windows(root, args.condition)
    else:
        bounds = segments(root)
        first = min(v[0] for v in bounds.values())
    for name in (args.left, args.right):
        assert name in bounds, "%s is not in this session (%s)" % (
            name, ", ".join(bounds))
    reference = reference_pose(root, first)
    spawn = spawn_time(root)

    sides = {}
    for name in (args.left, args.right):
        if args.condition:
            start = bounds[name][0]
            rms = recorded_rms(root, bounds[name], reference)
        else:
            start, rms = window(root, name, bounds[name], reference, args.axis)
        sides[name] = dict(
            start=max(int(round((start - LEAD - spawn) * FPS)), 0), rms=rms)

    labels = {
        "head": label_file(root, "head", args.header or ["comparison"]),
        "left": label_file(root, "left",
                           [line.format(rms=sides[args.left]["rms"])
                            for line in (args.left_title or ["{rms:.3f} mm"])]),
        "right": label_file(root, "right",
                            [line.format(rms=sides[args.right]["rms"])
                             for line in (args.right_title or ["{rms:.3f} mm"])]),
    }
    # expansion=none: drawtext otherwise reads '%' as a strftime escape and
    # silently drops the whole line.
    text = ("fontfile=%s:fontcolor=white:fontsize=25:line_spacing=8:"
            "expansion=none:x=(w-text_w)/2:y=14" % FONT)
    if args.close_up_inset:
        views = ("[0:v]crop=iw*0.72:ih*0.72,scale=384:216,pad=388:220:2:2:color=0xd0d7e1[lc];"
                 "[1:v]crop=iw*0.72:ih*0.72,scale=384:216,pad=388:220:2:2:color=0xd0d7e1[rc];"
                 "[2:v]scale=960:540[lw];[3:v]scale=960:540[rw];"
                 "[lw][lc]overlay=14:H-h-14:shortest=1[leftview];"
                 "[rw][rc]overlay=14:H-h-14:shortest=1[rightview];")
        left, right = "[leftview]", "[rightview]"
    else:
        views = ""
        left, right = "[0:v]scale=960:540,", "[1:v]scale=960:540,"
    graph = views + (
        "%spad=960:620:0:80:color=0x111111,"
        "drawtext=%s:textfile=%s[l];"
        "%spad=960:620:0:80:color=0x111111,"
        "drawtext=%s:textfile=%s[r];"
        "[l][r]hstack=inputs=2,pad=1920:724:0:104:color=0x111111,"
        "drawtext=fontfile=%s:fontcolor=0xffd080:fontsize=23:"
        "expansion=none:x=(w-text_w)/2:y=16:line_spacing=6:textfile=%s[v]"
        % (left, text, labels["left"], right, text, labels["right"], FONT, labels["head"]))

    output = Path(args.out or (root / ("%s_vs_%s.mp4" % (args.left, args.right))))
    # ffmpeg stops at the first missing frame and writes a short clip without
    # complaining. A group whose footage was never rendered would then appear
    # as a second of video next to a full one, which looks like a result.
    length = min(bounds[name][1] - bounds[name][0] for name in sides) + LEAD + 0.3 if args.condition else LENGTH
    needed = int(round(length * FPS))
    cameras = (args.camera, "wide") if args.close_up_inset else (args.camera,)
    command = ["ffmpeg", "-y", "-loglevel", "error", "-filter_complex_threads", "1"]
    for camera in cameras:
        source, last = frames(root, camera)
        for name in (args.left, args.right):
            start = sides[name]["start"]
            have = last - start + 1
            if have < needed:
                raise ValueError(f"{camera}/{name} needs {needed} frames from {start}; only {have} are on disk")
            command += ["-framerate", str(FPS), "-start_number", str(start), "-i", source]
    command += ["-filter_complex", graph, "-map", "[v]", "-frames:v", str(needed),
                "-c:v", "libx264", "-threads", "2", "-preset", "fast", "-crf", "20", "-pix_fmt", "yuv420p",
                "-movflags", "+faststart", str(output)]
    subprocess.run(command, check=True)
    probe = subprocess.check_output(["ffprobe", "-v", "error", "-show_streams", "-of", "json", str(output)])
    encoded = int(json.loads(probe)["streams"][0]["nb_frames"])
    if encoded != needed:
        raise ValueError(f"encoded {encoded} of {needed} expected video frames")
    print("left  %-10s RMS %.3f mm from frame %d" %
          (args.left, sides[args.left]["rms"], sides[args.left]["start"]))
    print("right %-10s RMS %.3f mm from frame %d" %
          (args.right, sides[args.right]["rms"], sides[args.right]["start"]))
    print("-> %s" % output)
    return 0


if __name__ == "__main__":
    sys.exit(main())
