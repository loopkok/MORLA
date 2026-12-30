"""Loss-aware raw hand archives. All distances are metres and clocks are integer ns."""

from __future__ import annotations

import json
from pathlib import Path
import tempfile

import numpy as np

SIDES = ("left", "right")
SCHEMA = "morla.bimanual.raw.v1"


def write_npz(path: Path, **arrays):
    """Commit a complete file, never clobber an existing recording."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=path.parent, suffix=".tmp") as tmp:
        np.savez_compressed(tmp, **arrays)
        tmp.flush()
        path.hardlink_to(Path(tmp.name))


class RawClip:
    def __init__(self):
        self.samples = {s: [] for s in SIDES}

    def emit(self, side, wrist, landmarks, sent_ns, recv_ns, sequence, epoch, valid=True):
        self.samples[side].append(
            (
                np.array(wrist, dtype=float),
                np.array(landmarks, dtype=float),
                int(sent_ns),
                int(recv_ns),
                int(sequence),
                str(epoch),
                bool(valid),
            )
        )

    def arrays(self):
        arrays = {}
        for s, rows in self.samples.items():
            if not rows:
                raise ValueError(f"没有 {s} 样本，请确保双手均处于追踪范围。")
            for k, vals in zip(
                ("wrist", "landmarks", "sent_ns", "recv_ns", "seq", "epoch", "valid"), zip(*rows)
            ):
                arrays[f"{s}_{k}"] = np.asarray(vals)
        return arrays


def read_stage0(left, right):
    """Import simultaneous raw ROS Stage 0 clips only. Never pair by frame index."""
    raw = RawClip()
    topics = {}
    for side, path in zip(SIDES, (left, right)):
        with np.load(path, allow_pickle=False) as f:
            if str(f["side"].item()) != side:
                raise ValueError(f"{path} 的 side 与 {side} 不一致")
            topics[side] = str(f["source_topic"].item()) if "source_topic" in f else "unknown"
            if "raw_unity_landmarks" not in f or "wrist_pose" not in f:
                raise ValueError("需要包含 raw_unity_landmarks 和 wrist_pose 的 Stage 0 NPZ。")
            landmarks = f["raw_unity_landmarks"]
            n = len(landmarks)
            wrist = f["wrist_pose"]
            sent = f.get("quest_sent_ns", np.zeros(n, np.int64))
            recv = f["recv_mono_ns"]
            seq = f.get("quest_sequence", np.full(n, -1, np.int64))
            if any(len(a) != n for a in (wrist, sent, recv, seq)):
                raise ValueError(f"{path} 字段长度不一致")
            for w, lm, t, r, q in zip(wrist, landmarks, sent, recv, seq):
                raw.emit(side, w, lm, t, r, q, "stage0")
    synthetic = [topic == "demo_synthetic" for topic in topics.values()]
    if any(synthetic) and not all(synthetic):
        raise ValueError("不能将 Stage 0 合成数据与实录配对。")
    return raw, dict(
        source="stage0",
        left=Path(left).name,
        right=Path(right).name,
        topics=topics,
        clock="same_session_required",
        synthetic=all(synthetic),
    )


def valid_rows(wrist, points):
    if wrist.ndim != 2 or wrist.shape[1:] != (7,) or points.shape != (len(wrist), 21, 3):
        raise ValueError("腕姿应为 (N,7)，关键点应为 (N,21,3)")
    norm = np.linalg.norm(wrist[:, 3:], axis=1)
    finite = np.isfinite(wrist).all(axis=1) & np.isfinite(points).all(axis=(1, 2))
    local = points - points[:, :1]
    palm = np.cross(local[:, 5] - local[:, 17], local[:, 9])
    # Missing joints in the Unity streamer are emitted as zero triples.
    present = ~np.any(np.all(points[:, 1:] == 0.0, axis=2), axis=1)
    return finite & (np.abs(norm - 1.0) < 0.05) & present & (np.linalg.norm(palm, axis=1) > 1e-8)


def indices(left, right, tolerance_ns):
    """One-to-one, monotone nearest-neighbour pairing with a bounded look-ahead."""
    i = j = 0
    while i < len(left) and j < len(right):
        d = int(left[i]) - int(right[j])
        if d < -tolerance_ns or (
            d < 0 and i + 1 < len(left) and abs(int(left[i + 1]) - int(right[j])) < -d
        ):
            i += 1
        elif d > tolerance_ns or (
            d > 0 and j + 1 < len(right) and abs(int(left[i]) - int(right[j + 1])) < d
        ):
            j += 1
        else:
            yield i, j
            i += 1
            j += 1


def pair(arrays, skew_ms, gap_ms):
    """Keep rejected rows in the raw stream and reference accepted ones by index."""
    if not 0 < skew_ms < gap_ms or not np.isfinite(gap_ms):
        raise ValueError("需要 0 < max-skew-ms < gap-ms，单位毫秒")
    have_source = all(np.all(arrays[s + "_sent_ns"] > 0) for s in SIDES)
    field = "_sent_ns" if have_source else "_recv_ns"
    valid, ts, epoch = [], [], []
    quality = dict(clock_field=field[1:], max_skew_ms=skew_ms, gap_ms=gap_ms)
    for s in SIDES:
        t = arrays[s + field]
        if np.any(t <= 0):
            raise ValueError(f"{s} 缺少可比较的单调时间戳")
        eph = arrays[s + "_epoch"]
        if len(set(eph)) != 1:
            raise ValueError("检测到多次连接，请分会话采集。")
        epoch.append(eph[0])
        seq = arrays[s + "_seq"]
        flags = arrays[s + "_valid"]
        good = valid_rows(arrays[s + "_wrist"], arrays[s + "_landmarks"]) & flags
        seen = set()
        latest = -1
        for i, (stamp, number) in enumerate(zip(t, seq)):
            if stamp <= latest or (number >= 0 and number in seen):
                good[i] = False
            latest = max(stamp, latest)
            seen.add(number)
        arrays[s + "_usable"] = good
        valid.append(np.flatnonzero(good))
        ts.append(t[good])
        quality[s + "_rows"] = int(len(good))
        quality[s + "_usable"] = int(good.sum())
    if epoch[0] != epoch[1]:
        raise ValueError("两侧来源会话不同，无法配对。")
    match = np.array(list(indices(*ts, round(skew_ms * 1e6))), dtype=np.int64).reshape(-1, 2)
    rows = np.column_stack([valid[k][match[:, k]] for k in (0, 1)])
    l, r = [arrays[s + field][rows[:, i]] for i, s in enumerate(SIDES)]
    stamp = l + (r - l) // 2
    skew = (r - l) / 1e6
    cut = np.maximum(np.diff(l), np.diff(r)) > gap_ms * 1e6
    # A rejected pose invalidates the stateful retargeting filters across the gap.
    for k, s in enumerate(SIDES):
        missing = np.cumsum(
            ~arrays[s + "_valid"] | ~valid_rows(arrays[s + "_wrist"], arrays[s + "_landmarks"])
        )
        cut |= np.diff(missing[rows[:, k]]) > 0
    seg = np.zeros(len(rows), dtype=np.int64)
    seg[1:] = np.cumsum(cut)
    arrays.update(pair_indices=rows, paired_ns=stamp, skew_ms=skew, segment=seg)
    quality.update(
        paired_frames=len(stamp),
        segments=int(1 + sum(cut)) if len(stamp) else 0,
        paired_fraction=len(stamp) / max(quality["left_rows"], quality["right_rows"]),
        span_s=float((stamp[-1] - stamp[0]) / 1e9) if len(stamp) else 0.0,
        covered_s=float(np.diff(stamp)[~cut].sum() / 1e9),
        p95_skew_ms=float(np.percentile(abs(skew), 95)) if len(skew) else None,
        longest_gap_ms=float(np.max(np.diff(stamp)) / 1e6) if len(stamp) > 1 else None,
    )
    return quality


def save_clip(path, raw, info, skew_ms, gap_ms):
    arrays = raw.arrays()
    quality = pair(arrays, skew_ms, gap_ms)
    metadata = dict(
        info,
        schema=SCHEMA,
        quality=quality,
        wrist_format="xyz_m+xyzw",
        landmarks_frame="Unity wrist-local, m",
    )
    write_npz(path, metadata_json=json.dumps(metadata, ensure_ascii=False, allow_nan=False), **arrays)
    print(f"原始数据已保存至 {path}")
    print_quality(metadata)
    if quality["paired_frames"] < 2:
        raise ValueError("双侧有效配对不足两帧，已保留原始文件。请检查时钟、双手腕姿和跟踪状态。")


def print_quality(meta):
    q = meta["quality"]
    print(
        f"{meta['label']} | {meta['source']} | 左 {q['left_usable']}/{q['left_rows']} "
        f"右 {q['right_usable']}/{q['right_rows']} | 配对 {q['paired_frames']} 帧 "
        f"({q['paired_fraction']:.1%}) | {q['segments']} 段 | {q['span_s']:.2f} s"
    )
    if q["paired_frames"]:
        print(f"左右时差 P95 {q['p95_skew_ms']:.2f} ms | 时钟 {q['clock_field']}")
    expected = meta.get("requested_s", q["span_s"])
    covered = q.get("covered_s", q["span_s"])
    if expected:
        print(f"各段连续时长合计 {covered:.2f} s / 参考时长 {expected:.2f} s")
    if q["paired_fraction"] < 0.9 or q["segments"] > 1 or covered < expected * 0.9:
        print("注意：有漏配或断流，请结合采集记录检查。不会跨断流插值。")


def load_clip(path):
    with np.load(path, allow_pickle=False) as f:
        if "metadata_json" not in f:
            raise ValueError(f"{path} 不是双手录制。旧版两份 NPZ 请使用 import-stage0。")
        info = json.loads(f["metadata_json"].item())
        if info.get("schema") != SCHEMA:
            raise ValueError(f"无法识别记录版本 {path}")
        idx = f["pair_indices"]
        n = len(idx)
        if n < 2 or idx.shape != (n, 2) or (idx < 0).any() or (np.diff(idx, axis=0) <= 0).any():
            raise ValueError("双手配对缺失或索引不合法。")
        for i, s in enumerate(SIDES):
            if not f[s + "_usable"][idx[:, i]].all():
                raise ValueError("配对索引引用了已拒绝的样本")
        data = {k: f[k] for k in ("paired_ns", "skew_ms", "segment")}
        for key in ("wrist", "landmarks"):
            data[key] = np.stack([f[s + "_" + key][idx[:, i]] for i, s in enumerate(SIDES)], axis=1)
        if any(data[k].shape != (n,) for k in ("paired_ns", "skew_ms", "segment")):
            raise ValueError("录制时间轴与帧数不匹配")
        if (np.diff(data["paired_ns"]) <= 0).any():
            raise ValueError("录制时间戳必须单调")
        if "quality" in info:
            within = np.diff(data["segment"]) == 0
            info["quality"]["covered_s"] = float(np.diff(data["paired_ns"])[within].sum() / 1e9)
        for k in (0, 1):
            if not valid_rows(data["wrist"][:, k], data["landmarks"][:, k]).all():
                raise ValueError("配对帧包含无效腕姿或骨架")
        data["time_s"] = (data["paired_ns"] - data["paired_ns"][0]) / 1e9
        data["pair_indices"] = idx
        return info, data


def demo_clip(frames=60, fps=30):
    """Deterministic synthetic landmarks for pipeline checks only."""
    raw = RawClip()
    for i in range(frames):
        phase = i * 2 * np.pi / max(frames - 1, 1)
        for side, sign in zip(SIDES, (-1, 1)):
            curl = 0.5 - 0.5 * np.cos(phase + sign * 0.35)
            # Stage-0 palm convention: fingers +Z, right thumb -X.
            lm = np.zeros((21, 3))
            for f, (x0, z0, length) in enumerate(
                [
                    (-0.029, 0.086, 0.091),
                    (0.0, 0.094, 0.099),
                    (0.021, 0.087, 0.087),
                    (0.039, 0.076, 0.075),
                ]
            ):
                point = np.array([sign * x0, 0.0, z0])
                lm[5 + 4 * f] = point
                for j, ratio in enumerate((0.44, 0.31, 0.25)):
                    angle = curl * (0.9 + j * 0.72) * (1.0 if f == 0 else 0.66)
                    point = point + np.array([0.0, -np.sin(angle), np.cos(angle)]) * length * ratio
                    lm[6 + 4 * f + j] = point
            start = np.array([-sign * 0.023, -0.009, 0.026])
            end = (1 - curl) * np.array([-sign * 0.075, -0.025, 0.105]) + curl * (
                lm[8] + [0.0, -0.004, 0.0]
            )
            lm[1:5] = np.linspace(start, end, 4)
            a = 0.12 * np.sin(phase) * sign
            wrist = [
                sign * (0.19 - 0.07 * curl),
                0.29,
                0.41 + 0.04 * np.sin(phase),
                0.0,
                np.sin(a),
                0.0,
                np.cos(a),
            ]
            t = int(1e9 + round(1e9 * i / fps)) + (1_000_000 if sign > 0 else 0)
            raw.emit(side, wrist, lm, t, t + 2_000_000, 2 * i + 1, "synthetic")
    return raw
