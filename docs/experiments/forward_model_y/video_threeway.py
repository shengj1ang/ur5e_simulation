"""Assemble the historical, deployed and learned Gazebo camera recordings."""

import argparse
import csv
import json
from pathlib import Path
import subprocess
import tempfile

import numpy as np

from video_assemble import (FONT, FPS, LEAD, frames, label_file, recorded_rms,
                            recorded_windows, reference_pose, spawn_time, trace)


CASES = (("tone_5hz", "Y 轴 5 Hz 扰动"), ("sweep_0.5_8hz", "Y 轴 0.5–8 Hz 扫频"))


def panel(root, group, condition, title):
    bounds, first = recorded_windows(root, condition)
    begin, end = bounds[group]
    reference = reference_pose(root, first)
    base_time, base = trace(root / "base.csv")
    score = (base_time >= begin + 1.0) & (base_time <= end - 1.0)
    if np.count_nonzero(score) < 5:
        raise ValueError(f"missing base measurements for {group}/{condition}")
    return dict(root=root, group=group, title=title, start=begin, end=end,
                frame=max(0, int(round((begin - LEAD - spawn_time(root)) * FPS))),
                rms=recorded_rms(root, (begin, end), reference),
                base_y_travel_mm=1000 * np.ptp(base[score, 1]))


def frame_count(path):
    probe = subprocess.check_output(["ffprobe", "-v", "error", "-select_streams", "v:0",
                                     "-show_entries", "stream=nb_frames", "-of", "json", str(path)])
    return int(json.loads(probe)["streams"][0]["nb_frames"])


def assemble(panes, condition, title, scratch):
    duration = panes[0]["end"] - panes[0]["start"]
    if any(abs(side["end"] - side["start"] - duration) > 1e-4 for side in panes):
        raise ValueError(f"the disturbance duration differs between recordings for {condition}")
    count = int(round((duration + LEAD + 0.3) * FPS))
    cmd = ["ffmpeg", "-y", "-loglevel", "error", "-filter_complex_threads", "1"]
    graph = []
    for i, pane in enumerate(panes):
        for camera in ("wide", "macro"):
            pattern, last = frames(pane["root"], camera)
            if last - pane["frame"] + 1 < count:
                raise ValueError(f"insufficient {camera} frames for {condition}/{pane['group']}")
            cmd += ["-framerate", str(FPS), "-start_number", str(pane["frame"]), "-i", pattern]
        caption = label_file(scratch, f"caption-{i}",
                             [pane["title"], f'末端 RMS {pane["rms"]:.3f} mm'])
        graph += [
            f"[{2*i}:v]scale=640:360[w{i}]",
            f"[{2*i+1}:v]crop=iw*0.72:ih*0.72,scale=256:144,pad=260:148:2:2:color=0xd0d7e1[c{i}]",
            f"[w{i}][c{i}]overlay=12:H-h-12:shortest=1,pad=640:432:0:72:color=0x111111,"
            f"drawtext=fontfile={FONT}:fontcolor=white:fontsize=23:line_spacing=5:"
            f"expansion=none:x=(w-text_w)/2:y=8:textfile={caption}[p{i}]",
        ]

    header = label_file(scratch, "header", [f"Gazebo 三版本对比 · {title}",
                         "相同扰动指令 · 红杆标记固定目标 · 各栏左下角是夹爪特写"])
    graph.append("[p0][p1][p2]hstack=inputs=3,pad=1920:520:0:88:color=0x111111,"
                 f"drawtext=fontfile={FONT}:fontcolor=0xffd080:fontsize=24:line_spacing=6:"
                 f"expansion=none:x=(w-text_w)/2:y=12:textfile={header}[v]")
    clip = scratch / f"{condition}.mp4"
    cmd += ["-filter_complex", ";".join(graph), "-map", "[v]", "-frames:v", str(count),
            "-c:v", "libx264", "-threads", "2", "-preset", "fast", "-crf", "20",
            "-pix_fmt", "yuv420p", str(clip)]
    subprocess.run(cmd, check=True)
    if frame_count(clip) != count:
        raise ValueError(f"incomplete video segment: {condition}")
    return clip, count


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("historical", type=Path)
    parser.add_argument("current", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--condition", action="append", choices=[name for name, _ in CASES])
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    sources = ((args.historical, "none", "四年前版本"),
               (args.current, "deployed", "近期基线"),
               (args.current, "accel_timed", "新模型"))
    rows = []
    with tempfile.TemporaryDirectory(prefix="ur5e-video-") as directory:
        scratch = Path(directory)
        clips, total = [], 0
        cases = [case for case in CASES if args.condition is None or case[0] in args.condition]
        for condition, title in cases:
            panes = [panel(root, group, condition, name) for root, group, name in sources]
            clip, count = assemble(panes, condition, title, scratch)
            clips.append(f"file '{clip.name}'\n")
            total += count
            for pane in panes:
                rows.append(dict(condition=condition, version=pane["title"], group=pane["group"],
                                 capture=pane["root"].name, disturbance_begin=pane["start"],
                                 disturbance_end=pane["end"], initial_frame=pane["frame"],
                                 tool_rms_mm=pane["rms"], base_y_travel_mm=pane["base_y_travel_mm"]))
                print(f'{condition} / {pane["title"]}: {pane["rms"]:.3f} mm RMS', flush=True)
        manifest = scratch / "concat.txt"
        manifest.write_text("".join(clips), encoding="utf-8")
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0",
                        "-i", str(manifest), "-c", "copy", "-movflags", "+faststart",
                        str(args.output)], check=True)
        if frame_count(args.output) != total:
            raise ValueError("incomplete three-version comparison")
    with args.output.with_suffix(".csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
