#!/usr/bin/env python3
"""Write the three comparisons' specs from the recorded panes, and assemble them.

Four files for three comparisons: the inertial feedforward gets one clip for the
pure Y translation and one for the same waveform with base rotation added, which
is the only way to show what the two conditions do differently.

Panes p2 and p3 each appear in two comparisons, deliberately: the same footage
and the same measured RMS stand for the same configuration wherever it is shown.

Usage:  build_segments.py <pane root> <output dir> [--only seg1 ...]
"""

import argparse
import json
from pathlib import Path
import subprocess
import sys

CASE_TEXT = {
    "translation_1": "扰动：纯 Y 平移，随机相位五音多正弦 0.58–3.61 Hz，峰值 0.20 m/s，10 s，种子 1154169960",
    "mixed_1": "扰动：上条 Y 平移多正弦叠加三轴转动多正弦（±0.008 rad），同一种子 1154169960",
}
# The deck writes the outer translational feedforward as N with a subscript p,
# U+209A. Neither the drawtext rasteriser nor matplotlib has that glyph in
# Noto Sans CJK, and both draw a tofu box for it rather than failing, so the
# video spells it "Np".
SHARED = ("固定起始姿态 1st_reco_start · 有限力矩关节伺服 · 基座观测 200 Hz · "
          "红杆固定标出该栏末端目标 · 左下角为夹爪特写")

SEGMENTS = {
    "seg1": dict(
        out="seg1_outer_loop_np.mp4",
        title="外环平移前馈 Np 对照",
        subtitle=["两侧共用优化后的世界系反馈，均关闭六轴惯性前馈与学习残差；仅切换 Np",
                  CASE_TEXT["translation_1"]],
        panes=[
            dict(pane="p1_feedback_only", profile="no_np", mode="off", residual="none",
                 case="translation_1", label="优化后世界系纯反馈（Np 关）", legend="世界系纯反馈"),
            dict(pane="p2_np", profile="np", mode="off", residual="none",
                 case="translation_1", label="＋外环平移前馈 Np（开）", legend="＋Np 外环前馈"),
        ]),
    "seg2t": dict(
        out="seg2_inertial_translation.mp4",
        title="六轴惯性前馈对照｜纯 Y 平移",
        subtitle=["两侧 Np 开、无学习残差；仅切换六轴惯性前馈",
                  CASE_TEXT["translation_1"]],
        panes=[
            dict(pane="p2_np", profile="np", mode="off", residual="none",
                 case="translation_1", label="六轴惯性前馈 关", legend="惯性前馈关"),
            dict(pane="p3_np_six_dof", profile="np", mode="six_dof", residual="none",
                 case="translation_1", label="六轴惯性前馈 开，增益 [1, 1, 1]", legend="惯性前馈开"),
        ]),
    "seg2m": dict(
        out="seg2_inertial_mixed.mp4",
        title="六轴惯性前馈对照｜叠加三轴转动的混合扰动",
        subtitle=["两侧 Np 开、无学习残差；仅切换六轴惯性前馈。线性分量与纯平移那条完全相同",
                  CASE_TEXT["mixed_1"]],
        panes=[
            dict(pane="p6_np_mixed", profile="np", mode="off", residual="none",
                 case="mixed_1", label="六轴惯性前馈 关", legend="惯性前馈关"),
            dict(pane="p7_np_six_dof_mixed", profile="np", mode="six_dof", residual="none",
                 case="mixed_1", label="六轴惯性前馈 开，增益 [1, 1, 1]", legend="惯性前馈开"),
        ]),
    "seg3": dict(
        out="seg3_residual.mp4",
        title="岭回归与 MLP 残差对照",
        subtitle=["三栏均 Np 开、六轴惯性前馈开 [1, 1, 1]，共用同一二阶基座模型；残差带限 20.61 Hz",
                  CASE_TEXT["translation_1"]],
        panes=[
            dict(pane="p3_np_six_dof", profile="np", mode="six_dof", residual="none",
                 case="translation_1", label="无残差", legend="无残差"),
            dict(pane="p4_np_six_dof_ridge", profile="np", mode="six_dof", residual="ridge",
                 case="translation_1", label="＋岭回归残差", legend="岭回归"),
            dict(pane="p5_np_six_dof_mlp128", profile="np", mode="six_dof", residual="mlp128",
                 case="translation_1", label="＋MLP-128 残差", legend="MLP-128"),
        ]),
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("panes", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--only", action="append", choices=sorted(SEGMENTS))
    arguments = parser.parse_args()
    arguments.output.mkdir(parents=True, exist_ok=True)
    assembler = Path(__file__).resolve().parent / "assemble_1080.py"

    chosen = arguments.only or sorted(SEGMENTS)
    for name in chosen:
        segment = SEGMENTS[name]
        spec = dict(
            title=segment["title"],
            subtitle=segment["subtitle"] + [SHARED],
            out=str(arguments.output / segment["out"]),
            window=10.0,
            panes=[dict(pane, root=str(arguments.panes / pane["pane"]),
                        estimator="second_order")
                   for pane in segment["panes"]])
        path = arguments.output / ("%s.spec.json" % name)
        path.write_text(json.dumps(spec, ensure_ascii=False, indent=2),
                        encoding="utf-8")
        print("=== %s -> %s" % (name, segment["out"]), flush=True)
        subprocess.run([sys.executable, str(assembler), str(path)], check=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
