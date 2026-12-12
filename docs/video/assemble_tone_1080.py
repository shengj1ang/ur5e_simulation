#!/usr/bin/env python3
"""Cut the old-versus-now panes into the 1080p layout.

assemble_1080.py builds that layout - a title block, each pane carrying its own
macro inset, and one shared error curve with a cursor that sweeps it in step
with the footage - out of the closed-loop driver's own trial files: a latched
Cartesian target, a trials.csv row to check the window against, a command trace
to snap that window onto the driver's 40 ms phase grid.

The old-versus-now panes have none of that, and cannot. They are not trials of
an experiment: the four-year-old workspace has no such harness, which is the
whole reason this comparison is recorded by hand. What they do have is the two
things the layout actually needs - the footage, and a world-frame tool trace -
so this measures the panes from those and hands them to the same build().

Three consequences, none of them hidden:

  * The error plotted and the RMS printed are the distance from TIP_WORLD, the
    tool position stage.py measured and printed once the arm had reached the
    pose, before any disturbance existed. scene.py puts the red rod there, so
    the datum on screen and the datum behind the numbers are one point. The
    side-by-side assembler instead averages the tool over the lead-in, which
    agrees with this to 0.001-0.068 mm on the six rigid-mount panes and breaks
    on the compliant-mount ones: there the arm is still moving when the lead-in
    begins, and in one pane the waveform's own ramp had started inside the
    stretch being averaged, which put that pane's datum 1.0 mm off and inflated
    its pre-roll figure to 4 mm. A fixed recorded point cannot drift like that.

  * The window is found from the recorded base trace - first and last instant
    the carriage is more than 2 mm from where it started - and then trimmed by
    1.5 s at the front and 1.0 s at the back to clear the waveform's ramps.
    There is no driver grid to snap to and no recorded score to check against,
    so the honest statement is that the window is measured, not verified.

  * Both panes of a segment are drawn over one window length, the shorter of
    the two, so the two curves share an axis.

Usage:  assemble_tone_1080.py [segment name ...]
"""

import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

import assemble
import assemble_1080

AXIS_Y = 1
MOVING_M = 0.002        # the carriage is moving once it is this far from rest
SETTLE = 1.5            # s of ramp skipped at the front of the window
TRAIL = 1.0             # s skipped at the back
QUIET_RAMP = 1.5        # s before the first motion. Everything earlier than this
                        # is certainly ahead of the waveform's ramp, and is what
                        # the reported pre-roll excursion is measured over
QUIET_GAP = 0.2         # the fallback, for a pane whose lead-in is shorter

BASELINE = "四年前的代码（基线 3888830）"
NOW = "现在的代码（同一刚性台座）"
CAVEAT = ("基线仍是另一套系统：关节由 gazebo_ros_control 运动学定位，基座位姿固定 50 Hz，"
          "故此段比的是两套系统，不只是两个控制器")

SEGMENTS = [
    dict(name="hd1_old_vs_now", left="hd1_old", right="hd1_rigid",
         title="四年前 vs 现在　同一刚性三轴台座",
         subtitle=["扰动：基座 Y 向单音，20 mm、1 Hz，10 s；同一波形、同一节点、同一参数注入两边",
                   "固定起始姿态 init（基线的增益只在该姿态稳定）· 仿真速率 250 · "
                   "广角 0.78 mm/像素 · 红杆为世界系固定基准，左下角为末端特写",
                   CAVEAT],
         left_label=BASELINE, right_label=NOW,
         left_legend="四年前", right_legend="现在"),
    dict(name="hd2_three_hz", left="hd2_old", right="hd2_rigid",
         title="同一对比，频率提到 3 Hz",
         subtitle=["扰动：基座 Y 向单音，10 mm、3 Hz（0.188 m/s、3.55 m/s²），10 s",
                   "刚性台座上老基线在 3 Hz 本身就是低通的：手臂跟不上，末端被动留在原地，"
                   "两边都只有零点几毫米，此段只排除「新代码只在低频好」",
                   CAVEAT],
         left_label=BASELINE, right_label=NOW,
         left_legend="四年前", right_legend="现在"),
    dict(name="hd3_machine", left="hd3_old", right="hd3_rigid",
         title="多正弦叠加　现在实验用的固定机器特征 drive",
         subtitle=["扰动：1.4 / 2.8 / 4.2 / 5.6 / 7.0 Hz 五音谐波叠加，相位为常量；"
                   "峰值 14.7 mm、0.200 m/s、2.241 m/s²，即实验网格的标称幅值",
                   "两边读同一个波形文件，由今天的发生器注入；老工作区未改一行代码 · "
                   "姿态 init · 仿真速率 250",
                   CAVEAT],
         left_label=BASELINE, right_label=NOW,
         left_legend="四年前", right_legend="现在"),
    dict(name="hd4_lag", left="hd4_ship", right="hd4_best",
         title="基座位姿滞后 35 ms 的代价　六轴柔性台座",
         subtitle=["两边都是今天的代码：同一被控对象、同一波形、惯性前馈同为 [1, 1, 1]；"
                   "唯一差别是 PID 从哪个话题读基座位姿 · 扰动：基座 Y 向单音，10 mm、3 Hz，10 s",
                   "分轴看：X 4.26 → 2.73、Y 5.26 → 2.90 mm 近乎减半，Z 6.45 → 7.17 mm 基本未动——"
                   "柔性台座的俯仰把误差大头压在竖直方向，所以三维距离始终不回零",
                   "配对的机器网格给的是 12.349 → 7.563 mm、28/28 更好、p = 0.0000；此处只是一对试次、"
                   "一个频率、一个相位的演示 · 姿态 1st_reco_start · 仿真速率 120"],
         left_label="拟合里程计，基座位姿滞后 35 ms", right_label="原始地面真值，零滞后",
         left_legend="滞后 35 ms", right_legend="零滞后"),
]


def facts(run):
    """The datum, when the carriage moved, and a stretch certainly before it."""
    text = (assemble.OUT / run / "stage.log").read_text()
    staged = [line for line in text.splitlines() if line.startswith("TIP_WORLD ")]
    if len(staged) != 1:
        raise ValueError("%s/stage.log has %d TIP_WORLD lines, want one"
                         % (run, len(staged)))
    tb, base = assemble.trace(assemble.OUT / run / "base.csv")
    te, tool = assemble.trace(assemble.OUT / run / "ee.csv")
    moving = np.abs(base[:, AXIS_Y] - base[0, AXIS_Y]) > MOVING_M
    if not moving.any():
        raise ValueError("%s: the carriage never moved" % run)
    start, end = float(tb[moving][0]), float(tb[moving][-1])
    # Where the carriage passes MOVING_M is already a little way into the
    # waveform's ramp, and the tool answers that ramp before the carriage has
    # travelled 2 mm, so a window ending at `start` is not quiet. This one ends
    # a ramp length earlier.
    quiet = te <= start - QUIET_RAMP
    if np.count_nonzero(quiet) < 5:
        quiet = te <= start - QUIET_GAP
    if np.count_nonzero(quiet) < 5:
        raise ValueError("%s: no lead-in to measure the pre-roll over" % run)
    return dict(run=run, start=start, end=end, t=te, tool=tool,
                tb=tb, base=base,
                reference=np.array([float(v) for v in staged[0].split()[1:4]]),
                quiet=quiet, spawn=assemble.spawn_time(run))


def pane(fact, window, label, legend):
    begin = fact["start"] + SETTLE
    inside = (fact["t"] >= begin) & (fact["t"] <= begin + window)
    error = 1000.0 * np.linalg.norm(fact["tool"][inside] - fact["reference"], axis=1)
    delta = 1000.0 * (fact["tool"][inside] - fact["reference"])
    axes = tuple(float(np.sqrt((delta[:, n] ** 2).mean())) for n in range(3))
    rest = fact["tool"][fact["quiet"]]
    quiet = 1000.0 * np.linalg.norm(rest - fact["reference"], axis=1)
    drift = 1000.0 * float(np.linalg.norm(rest.mean(axis=0) - fact["reference"]))
    frame = int(round((begin - assemble_1080.LEAD - fact["spawn"]) * assemble_1080.FPS))
    if frame < 0:
        raise ValueError("%s: the rig spawned after the disturbance started" % fact["run"])
    return dict(root=str(assemble.OUT / fact["run"]), frame=frame,
                time=fact["t"][inside] - begin, error=error,
                rms=float(np.sqrt((error ** 2).mean())),
                quiet_rms=float(np.sqrt((quiet ** 2).mean())), drift=drift,
                axes=axes,
                begin=begin, caption=label, legend=legend, label=label)


def carriage(fact, window):
    """The base motion that drove this pane, over the window it is cut to.

    Measured, not commanded: it is the carriage's own recorded Y, against where
    it sat while the arm was at rest. The two panes of a segment are driven by
    one waveform from one node, so this is drawn once - and how far the two
    recordings of it actually agree is printed rather than assumed.
    """
    begin = fact["start"] + SETTLE
    inside = (fact["tb"] >= begin) & (fact["tb"] <= begin + window)
    rest = fact["base"][fact["tb"] <= fact["start"] - QUIET_RAMP, AXIS_Y]
    origin = float(rest.mean()) if rest.size else float(fact["base"][0, AXIS_Y])
    return dict(time=fact["tb"][inside] - begin,
                value=1000.0 * (fact["base"][inside, AXIS_Y] - origin))


def segment(spec):
    both = [facts(spec["left"]), facts(spec["right"])]
    window = min((f["end"] - TRAIL) - (f["start"] + SETTLE) for f in both)
    window = float(np.floor(window * 100.0) / 100.0)
    panes = [pane(both[0], window, spec["left_label"], spec["left_legend"]),
             pane(both[1], window, spec["right_label"], spec["right_legend"])]
    drives = [carriage(f, window) for f in both]
    spans = [float(np.ptp(d["value"])) for d in drives]
    print("  drive: base Y peak to peak %.3f and %.3f mm, %.2f %% apart"
          % (spans[0], spans[1],
             100.0 * abs(spans[0] - spans[1]) / max(spans)), flush=True)
    drive = dict(drives[0], axis_label="基座 Y 位移（mm）",
                 legend="基座扰动（右轴）　峰峰 %.1f mm" % spans[0])
    out = assemble.OUT / ("%s.mp4" % spec["name"])
    build = dict(title=spec["title"], subtitle=spec["subtitle"],
                 window=window, out=str(out), disturbance=drive)
    with tempfile.TemporaryDirectory(prefix="ur5e-tone-1080-") as scratch:
        count = assemble_1080.build(build, panes, scratch)
    frames, width, height = assemble_1080.frame_count(out)
    if (frames, width, height) != (count, assemble_1080.WIDTH, assemble_1080.HEIGHT):
        raise ValueError("expected %d frames at %dx%d, got %d at %dx%d"
                         % (count, assemble_1080.WIDTH, assemble_1080.HEIGHT,
                            frames, width, height))
    for name, p in zip((spec["left"], spec["right"]), panes):
        print("  %-10s frame %4d  begin %9.3f  window %.2f s  RMS %8.3f mm  "
              "pre-roll %.3f mm about a datum %.3f mm away"
              % (name, p["frame"], p["begin"], window, p["rms"], p["quiet_rms"],
                 p["drift"]), flush=True)
        print("  %-10s by axis: x %.3f  y %.3f  z %.3f mm rms about the datum"
              % ("", p["axes"][0], p["axes"][1], p["axes"][2]), flush=True)
    print("%s: %d frames, %.2f s -> %s"
          % (spec["name"], frames, frames / float(assemble_1080.FPS), out), flush=True)
    return out


def main():
    asked = set(sys.argv[1:])
    chosen = [s for s in SEGMENTS if not asked or s["name"] in asked]
    unknown = asked - {s["name"] for s in SEGMENTS}
    if unknown:
        raise SystemExit("unknown segment(s): %s" % sorted(unknown))
    parts = [segment(spec) for spec in chosen]
    if len(parts) == len(SEGMENTS):
        listing = assemble.OUT / "concat_tone_1080.txt"
        listing.write_text("".join("file '%s'\n" % p for p in parts))
        final = assemble.OUT / "old_vs_now_1080.mp4"
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat",
                        "-safe", "0", "-i", str(listing), "-c", "copy", str(final)],
                       check=True)
        print("\nfinal: %s" % final)
    return 0


if __name__ == "__main__":
    sys.exit(main())
