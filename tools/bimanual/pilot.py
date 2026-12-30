"""A hands-free, single-connection pilot. Clip windows use receiver time, not frame count."""

from __future__ import annotations

from copy import copy
from datetime import datetime
import math
import sys

from . import clips
from .evaluate import calibrate
from .record import capture


def windows(seconds):
    if not math.isfinite(seconds) or seconds <= 0:
        raise ValueError("每段时长必须为有限正数")
    start = 0.0
    plan = []
    for label, action, side in (
        ("neutral", "双手自然张开，手指伸直，保持静止", None),
        ("A_pinch", "双腕固定，双手拇指与食指缓慢捏合、松开", None),
        ("B_move", "双手同向平移，同时靠拢，再返回", None),
        ("C_left_still", "左手保持不动，右手靠近、远离", "left"),
        ("D_right_still", "右手保持不动，左手靠近、远离", "right"),
    ):
        start += 5.0
        end = start + (5.0 if label == "neutral" else seconds)
        plan.append(dict(label=label, action=action, static_side=side, start_s=start, end_s=end))
        start = end
    return plan


def run_pilot(args):
    plan = windows(args.duration)
    capture_args = copy(args)
    capture_args.duration = plan[-1]["end_s"]
    dest = args.output
    if dest.exists():
        raise FileExistsError(f"请为预实验指定一个新目录 {dest}")
    print(f"双手就绪后自动计时，共 {capture_args.duration:g} 秒。每项提前 5 秒提示。")
    for item in plan:
        print(f"{item['start_s']:5g}–{item['end_s']:5g} s　{item['action']}")
    cues = iter(
        [
            (item["start_s"] - lead, title + item["action"])
            for item in plan
            for lead, title in ((5, "准备 · "), (0, "开始 · "))
        ]
    )
    cue = next(cues)

    def prompt(elapsed):
        nonlocal cue
        while cue and elapsed >= cue[0]:
            print("\a" + cue[1], file=sys.stderr, flush=True)
            cue = next(cues, None)

    created = datetime.now().astimezone().isoformat()
    raw = clips.RawClip()
    info = capture(capture_args, raw.emit, on_progress=prompt)
    print("\a采集结束，正在保存。", file=sys.stderr, flush=True)
    dest.mkdir(parents=True)
    session = dest / "session.npz"
    clips.save_clip(
        session,
        raw,
        dict(info, created=created, label=dest.name, windows=plan),
        args.max_skew_ms,
        args.gap_ms,
    )
    errors = []
    for item in plan:
        if item["end_s"] > info["elapsed_s"]:
            errors.append(item["label"] + " 录制未完成")
            continue
        part = clips.RawClip()
        lo, hi = (info["start_mono_ns"] + round(item[k] * 1e9) for k in ("start_s", "end_s"))
        for side in clips.SIDES:
            part.samples[side] = [row for row in raw.samples[side] if lo <= row[3] < hi]
        neutral = item["label"] == "neutral"
        path = (dest if neutral else dest / "clips") / (item["label"] + ".npz")
        details = dict(
            item,
            created=created,
            source=info["source"],
            clock=info["clock"],
            frame=info["frame"],
            session=dest.name,
            requested_s=item["end_s"] - item["start_s"],
            window_clock="recv_ns",
        )
        try:
            if (
                not all(part.samples.values())
                or clips.pair(part.arrays(), args.max_skew_ms, args.gap_ms)["paired_frames"] < 2
            ):
                raise ValueError("双手有效帧不足")
            clips.save_clip(path, part, details, args.max_skew_ms, args.gap_ms)
            if neutral:
                calibrate(path, dest / "axes.json")
        except ValueError as exc:
            errors.append(f"{item['label']} {exc}")
    if errors:
        raise ValueError(f"预实验不完整，已保存连续记录 {session}。" + "，".join(errors))
    print(f"预实验已保存。评估时指定 --input {dest/'clips'} --calibration {dest/'axes.json'}")
