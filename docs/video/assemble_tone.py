#!/usr/bin/env python3
"""Cut the recorded panes into the old-versus-now comparison.

Four segments. Within a segment both panes are driven by one waveform,
injected by the same node reading the same arguments or the same file, staged
to the same pose, filmed by one camera pinned to one centre, and run at one
physics rate.

  1  20 mm at 1 Hz, pose init, rigid three-axis mount. The four-year-old
     baseline against today's code on the plant the baseline has. This is a
     controller comparison, which is what "is it better" asks.

  2  10 mm at 3 Hz, same pair, same mount. 0.188 m/s and 3.55 m/s^2 of base
     motion, clear of the shoulder_pan servo mode at 1.954 Hz.

  3  The multisine, same pair and same mount: the fixed `drive` machine
     signature every current closed-loop grid is driven by - five harmonic
     tones at 1.4 to 7.0 Hz, constant phases, 14.7 mm, 0.200 m/s and
     2.241 m/s^2, which is the grid's own nominal peak. machine_drive.yaml
     carries it and both panes read that one file.

  4  10 mm at 3 Hz, pose 1st_reco_start, the six-axis compliant mount the
     recent work runs on. Both panes today's code: same plant, same waveform,
     same inertial feedforward at [1, 1, 1]. The only difference is which topic
     the PID reads the base pose from, and so whether that pose is 35 ms stale.
     The paired machine grid puts this pair at 12.349 -> 7.563 mm, 28 of 28
     trials better, and its feedback-only arm at 7.885 mm, so almost all of it
     is the staleness and not the feedforward.

Why segments 1 and 2 are single tones: the baseline workspace has only the
single-tone path of gantry_disturbance.py, ported into it for the first
comparison video, so a multisine looked like something the baseline could not
be driven by. That was a limit of the recording script, not of the baseline.
The stimulus is not part of what is being compared, and both workspaces'
disturbance nodes publish the same Float64MultiArray on
/gantry_velocity_controller/command - so segment 3 has today's generator read
the file and drive the baseline's own master, with nothing in ~/ur5e_old_ws
edited or rebuilt. The injected peaks are logged by the node on both sides and
the two recorded base traces agree to 0.4 %.

The amplitude was segment 3's open question: the baseline is only known to stay
bounded at segment 1's 0.790 m/s^2, and the grid's nominal is 2.241. It held -
5.205 mm of tool error against a pre-roll quiet of 0.014 mm - so the segment
runs at the amplitude the experiments use rather than at a scaled-down one.

Why segments 1 to 3 are on the rigid mount and not the compliant one: the
compliant six-axis mount is a deliberately harder plant, and at 3 Hz it
amplifies the disturbance (tool 8.26 mm out of 7.35 mm of base, 112 %) where
the rigid-mount baseline attenuates it (0.94 out of 6.94 mm, 13.5 %) simply
because its arm cannot follow 3 Hz base motion. Those two side by side would
compare plants and say nothing about control, and would read as the baseline
winning. Segment 4 is where the compliant mount belongs, with both panes on it.

Why the pose differs: the baseline is stable at the pose its gains were tuned
at and diverges past a metre at 1st_reco_start, so the segments it appears in
are staged at init. Segment 4, which it does not appear in, keeps the pose
every recent experiment ran at.

Why the rate differs: segments 1 to 3 run at max_update_rate 250, because the
baseline diverges at 120 - something in it is driven by wall time, so a slower
simulation starves it - and their wide camera sustains 98-99 % of the frames it
owes there. The near macro camera of segment 4 does not: alone at 250 it
renders 87-91 %, so segment 4 runs at 150, where it renders 99.6 %. Rate is
only a constraint within a segment, and no segment mixes two.

Alignment and the on-screen RMS come from assemble.py: frame N of a run is at
RIG_SPAWNED + N/30 simulated seconds, the shake start is read back out of that
run's recorded base trace rather than assumed, and each label's RMS is computed
from that run's own world-frame tool trace.
"""

import sys

import assemble

AXIS_Y = 1

BASELINE = "四年前的代码（基线 3888830）"
NOW = "现在的代码（同一刚性台座）"
# The header band is 104 px tall and drawtext starts at y=16, so three lines of
# 23 px with 6 px of spacing is what fits; a fourth silently runs into the
# panes. The pane labels get an 80 px band and take two lines the same way.
CAVEAT = "仍是两套系统：基线的关节由 gazebo_ros_control 运动学定位，基座位姿 50 Hz"


def main():
    parts = [
        assemble.build(
            "tone1_old_vs_now", "t1_old", "t1_rigid",
            ["第一段　四年前 vs 现在，同一刚性三轴台座　基座 Y 向 20 mm、1 Hz",
             "同一波形、同一姿态（init）、同一机位、同一仿真速率　广角 0.78 mm/像素",
             CAVEAT],
            [BASELINE, "末端三维位移 RMS {rms:.2f} mm"],
            [NOW, "末端三维位移 RMS {rms:.2f} mm"],
            "wide", AXIS_Y),
        assemble.build(
            "tone2_three_hz", "t2_old", "t2_rigid",
            ["第二段　同样两边，频率提到 3 Hz（Y 向 10 mm，0.188 m/s、3.55 m/s²）",
             "刚性台座上老基线在 3 Hz 本身就是低通的：它的手臂跟不上，末端留在原地",
             CAVEAT],
            [BASELINE, "末端三维位移 RMS {rms:.2f} mm"],
            [NOW, "末端三维位移 RMS {rms:.2f} mm"],
            "wide", AXIS_Y),
        assemble.build(
            "tone3_machine", "t4_old", "t4_rigid",
            ["第三段　多正弦叠加　现在实验用的固定机器特征 drive：1.4/2.8/4.2/5.6/7.0 Hz 五音，相位为常量",
             "峰值 14.7 mm、0.200 m/s、2.241 m/s²，即实验网格的标称幅值　同一姿态 init、同一刚性台座",
             "两边读同一个波形文件，由今天的发生器注入；老工作区未改一行代码　广角 0.78 mm/像素"],
            [BASELINE, "末端三维位移 RMS {rms:.2f} mm"],
            [NOW, "末端三维位移 RMS {rms:.2f} mm"],
            "wide", AXIS_Y),
        assemble.build(
            "tone4_lag", "tone_ship", "tone_best",
            ["第四段　换到现在真正在做的六轴柔性台座，两边都是今天的代码",
             "同一被控对象、同一波形、同样开着惯性前馈；唯一差别是基座位姿滞后 35 ms",
             "姿态 1st_reco_start　特写 0.195 mm/像素　此段速率 150，与前三段不同"],
            ["拟合里程计，滞后 35 ms —— 近期所有实验都跑在这上面",
             "末端三维位移 RMS {rms:.2f} mm"],
            ["原始地面真值，零滞后", "末端三维位移 RMS {rms:.2f} mm"],
            "macro", AXIS_Y),
    ]
    listing = assemble.OUT / "concat_tone.txt"
    listing.write_text("".join("file '%s'\n" % p for p in parts))
    final = assemble.OUT / "old_vs_now.mp4"
    assemble.subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat",
                             "-safe", "0", "-i", str(listing), "-c", "copy",
                             str(final)], check=True)
    print("\nfinal: %s" % final)
    return 0


if __name__ == "__main__":
    sys.exit(main())
