#!/usr/bin/env python3
"""Read-only MORLA-XR capture and dual-hand offline evaluation. See docs/bimanual.md."""
from __future__ import annotations

import argparse
from datetime import datetime
from pathlib import Path
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
for package in (*ROOT.glob("src/common/*/package.xml"), *ROOT.glob("src/robots/*/*/package.xml")):
    sys.path.insert(0, str(package.parent))

from bimanual import clips
from bimanual.evaluate import PAIRS, calibrate, evaluate, _write_csv
from bimanual.pilot import run_pilot
from bimanual.record import add_record_arguments, capture
from bimanual.replay import add_replay_arguments, replay


def parser():
    top = argparse.ArgumentParser(
        description="MORLA 双手数据 · 采集、离线重定向、误差分析、MuJoCo 回放（不控制设备）"
    )
    cmds = top.add_subparsers(dest="cmd", required=True)
    for cmd, title in (
        ("pilot", "连续录制张掌标定和四个预实验动作"),
        ("record", "录制真实双手"),
        ("demo", "生成合成测试片段"),
        ("import-stage0", "导入同一会话的左右 Stage 0 原始文件"),
    ):
        p = cmds.add_parser(cmd, help=title)
        if cmd == "pilot":
            p.add_argument(
                "--output", type=Path, required=True, help="新目录，如 data/bimanual/pilot_01"
            )
        else:
            p.add_argument("--output", type=Path, help="新文件 .npz（默认 data/bimanual 下按时间命名）")
            p.add_argument("--label", help="片段标签，如 pilot_A_01")
            p.add_argument("--static-side", choices=clips.SIDES, help="指定任务中的静止侧，默认不限")
        p.add_argument("--max-skew-ms", type=float, default=8.0, help="双侧最大允许时差，默认 8 ms")
        p.add_argument("--gap-ms", type=float, default=100.0, help="超过此间隔则分段，默认 100 ms")
        if cmd in ("record", "pilot"):
            add_record_arguments(p, pilot=cmd == "pilot")
        elif cmd == "demo":
            p.add_argument("--frames", type=int, default=60)
        else:
            p.add_argument("--left", type=Path, required=True)
            p.add_argument("--right", type=Path, required=True)
    for cmd, title in (
        ("inspect", "查看录制质量与双手动作范围"),
        ("calibrate", "用独立张掌片段估计固定掌轴"),
        ("evaluate", "评估录制文件，或批量处理同目录的 NPZ"),
        ("replay", "用 MuJoCo 回放离线结果"),
    ):
        p = cmds.add_parser(cmd, help=title)
        p.add_argument("--input", type=Path, required=True)
        if cmd == "calibrate":
            p.add_argument("--output", type=Path, required=True)
        elif cmd == "evaluate":
            p.add_argument(
                "--pairs",
                nargs="+",
                type=str.upper,
                choices=(*PAIRS, "ALL"),
                default=["XX", "GG"],
                help="默认 XX GG，all 比较四种配对。首字母是左手",
            )
            p.add_argument("--calibration", type=Path, help="固定 palm axes JSON")
            p.add_argument("--static-side", choices=clips.SIDES, help="静止侧，默认沿用采集标记")
            p.add_argument("--robot-wrists", type=Path, help="可选同时间戳的外部双腕轨迹，详见文档")
            p.add_argument("--output", type=Path, help="新结果目录，默认同级 <输入名>_eval")
        elif cmd == "replay":
            p.add_argument("--pair", type=str.upper, choices=PAIRS, default="XX")
            add_replay_arguments(p)
    return top


def acquire(args):
    if not 0 < args.max_skew_ms < args.gap_ms < float("inf"):
        raise ValueError("需要 0 < max-skew-ms < gap-ms")
    if args.cmd == "pilot":
        return run_pilot(args)
    now = datetime.now().astimezone()
    path = args.output or ROOT / "data/bimanual" / now.strftime(f"{args.cmd}_%Y%m%d_%H%M%S.npz")
    if path.suffix != ".npz":
        raise ValueError("--output 需要 .npz 文件名")
    if path.exists():
        raise FileExistsError(f"文件已存在，不覆盖 {path}")
    path.parent.mkdir(parents=True, exist_ok=True)
    if args.cmd == "demo":
        if args.frames < 2:
            raise ValueError("至少需要两帧")
        raw = clips.demo_clip(args.frames)
        details = dict(source="demo", clock="synthetic", synthetic=True)
    elif args.cmd == "import-stage0":
        raw, details = clips.read_stage0(args.left, args.right)
        print("Stage 0 未记录会话与腕姿父坐标系，请确认两侧来自同一次标准输入录制。")
    else:
        raw = clips.RawClip()
        details = capture(args, raw.emit)
    details.update(label=args.label or path.stem, created=now.isoformat(), static_side=args.static_side)
    clips.save_clip(path, raw, details, args.max_skew_ms, args.gap_ms)


def evaluate_inputs(args):
    src = args.input.resolve()
    batch = src.is_dir()
    paths = sorted(src.glob("*.npz")) if batch else [src]
    if not paths or not all(p.is_file() for p in paths):
        raise ValueError(f"找不到输入片段 {src}")
    if batch and args.robot_wrists:
        raise ValueError("--robot-wrists 仅支持单个输入文件")
    pairs = PAIRS if "ALL" in args.pairs else tuple(dict.fromkeys(args.pairs))
    dest = args.output or src.with_name((src.name if batch else src.stem) + "_eval")
    if dest.exists():
        raise FileExistsError(f"结果目录已存在，请使用 --output 指向新目录：{dest}")
    dest.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=dest.parent, prefix=".morla-") as tmp:
        stage = Path(tmp) / "evaluated"
        index = []
        for path in paths:
            print(f"评估 {path}", flush=True)
            results = evaluate(
                path,
                stage / path.stem if batch else stage,
                pairs,
                args.calibration,
                args.static_side,
                args.robot_wrists,
            )
            index.extend(dict(clip=path.name, **row) for row in results)
        if batch:
            _write_csv(stage / "clips.csv", index)
        stage.rename(dest)
    print(f"评估完成：{dest / ('clips.csv' if batch else 'report.html')}")


def main(argv=None):
    args = parser().parse_args(argv)
    if args.cmd == "inspect":
        import numpy as np
        from bimanual.evaluate import human_geometry

        meta, data = clips.load_clip(args.input)
        clips.print_quality(meta)
        points = human_geometry(data)
        centers = points[:, :, [4, 8]].mean(axis=2)
        gap = np.linalg.norm(centers[:, 1] - centers[:, 0], axis=-1) * 1000
        print(
            f"人体捏合中心间距 {gap.min():.1f}–{gap.max():.1f} mm，最长帧间隔 "
            f"{meta['quality']['longest_gap_ms']:.1f} ms"
        )
        for i, side in enumerate(("左", "右")):
            opening = np.linalg.norm(points[:, i, 4] - points[:, i, 8], axis=-1) * 1000
            travel = np.linalg.norm(points[:, i, 0] - points[0, i, 0], axis=-1) * 1000
            print(
                f"{side}手拇食指间距 {opening.min():.1f}–{opening.max():.1f} mm，"
                f"腕部距首帧最远 {travel.max():.1f} mm"
            )
        if "counts" in meta:
            print("接收统计", meta["counts"])
    elif args.cmd == "calibrate":
        calibrate(args.input, args.output)
    elif args.cmd == "evaluate":
        evaluate_inputs(args)
    elif args.cmd == "replay":
        if args.input.is_dir():
            args.input = args.input / "result.npz"
        replay(args)
    else:
        acquire(args)


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, ValueError, KeyError, ImportError, IndexError) as exc:
        sys.exit("MORLA · " + str(exc))
