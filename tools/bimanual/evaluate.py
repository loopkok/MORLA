"""Offline only: map each hand once and form matched comparisons in one world."""

from __future__ import annotations

import csv
import hashlib
from importlib.metadata import version
import json
import time

import numpy as np

from .clips import SIDES, load_clip, print_quality, write_npz

PAIRS = ("XX", "GG", "XG", "GX")
# Unity +X right, +Y up, +Z forward -> right-handed +X right, +Y forward, +Z up.
WORLD = np.eye(3)[[0, 2, 1]]
TIP_IDS = [4, 8, 12, 16, 20]


def _wrist_maps(wrist):
    from scipy.spatial.transform import Rotation

    if not np.isfinite(wrist).all() or np.any(abs(np.linalg.norm(wrist[..., 3:], axis=-1) - 1) > 0.05):
        raise ValueError("无效腕位姿")
    rotations = Rotation.from_quat(wrist[..., 3:].reshape(-1, 4)).as_matrix()
    return WORLD @ rotations.reshape(*wrist.shape[:2], 3, 3), wrist[..., :3] @ WORLD.T


def human_geometry(data):
    rot, pos = _wrist_maps(data["wrist"])
    lm = data["landmarks"]
    centered = lm - lm[:, :, :1, :]
    return centered @ rot.swapaxes(-2, -1) + pos[:, :, None, :]


def _unit(arr):
    return arr / np.maximum(np.linalg.norm(arr, axis=-1, keepdims=True), 1e-10)


def palm_basis(points, side):
    """Robust, constant palm axes for a separate neutral-pose clip, never fit to fingertips."""
    z = _unit(points[:, 9] - points[:, 0])
    y = (points[:, 5] - points[:, 17]) * (1 if side == "right" else -1)
    x = _unit(np.cross(z, y))  # reflection: Unity is left-handed
    y = _unit(np.cross(x, z))
    basis = np.median(np.stack([x, y, z], axis=2), axis=0)
    u, s, vt = np.linalg.svd(basis)
    if s.min() < 0.75 or np.linalg.det(u @ vt) > 0:
        raise ValueError("掌面方向不稳定，请保持手掌张开再录制标定片段。")
    return u @ vt


def calibrate(path, output):
    meta, data = load_clip(path)
    if len(data["paired_ns"]) < 10:
        raise ValueError("标定需要至少 10 帧有效数据。")
    result = {
        "source": str(path),
        "source_sha256": digest(path),
        "type": "fixed_palm_axes_v1",
        "synthetic": meta.get("synthetic", False),
        "hands": {},
    }
    for i, side in enumerate(SIDES):
        matrix = palm_basis(data["landmarks"][:, i], side)
        for family in ("X", "G"):
            result["hands"][family + "_" + side] = dict(
                root_to_wrist=matrix.tolist(), offset_m=[0.0, 0.0, 0.0]
            )
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("x", encoding="utf8") as f:
        json.dump(result, f, ensure_ascii=False, allow_nan=False, indent=2)
    print(f"已保存固定掌轴 {output}，未估计物理安装偏移。")


def digest(path):
    with path.open("rb") as f:
        h = hashlib.sha256()
        for block in iter(lambda: f.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


def _model_data(key, model, landmarks, seg, rotations, wrists, calibration):
    matrix = np.array(calibration.get("root_to_wrist", model.root_to_wrist), float)
    offset = np.array(calibration.get("offset_m", model.offset_m), float)
    if (
        matrix.shape != (3, 3)
        or not np.allclose(matrix.T @ matrix, np.eye(3), atol=1e-6)
        or np.linalg.det(matrix) > 0
        or offset.shape != (3,)
        or not np.isfinite(offset).all()
    ):
        raise ValueError(f"{key} 需要正交且 det=-1 的 root_to_wrist 和三维 offset_m")
    n = len(seg)
    root = np.tile(np.eye(4), (n, 1, 1))
    root[:, :3, :3] = rotations @ matrix
    root[:, :3, 3] = wrists + rotations @ offset
    q = np.empty((n, len(model.names)))
    tips = np.empty((n, 5, 3))
    duration = np.empty(n)
    for i, pts in enumerate(landmarks):
        if i and seg[i] != seg[i - 1]:
            model.reset()
        start = time.perf_counter()
        try:
            q[i] = model.retarget(pts.copy())
            local = model.fingertips(q[i])
            tips[i] = local @ root[i, :3, :3].T + root[i, :3, 3]
            if not np.isfinite(tips[i]).all():
                raise ValueError("非有限指尖坐标")
        except Exception as exc:
            raise RuntimeError(f"{key} 第 {i} 帧重定向或 FK 失败，未发布不完整结果：{exc}") from exc
        duration[i] = (time.perf_counter() - start) * 1000
    return dict(
        q=q,
        names=np.array(model.names),
        root=root,
        tips=tips,
        compute_ms=duration,
        root_to_wrist=matrix,
        offset_m=offset,
    )


def _mm(x):
    return np.linalg.norm(x, axis=-1) * 1000


def _rms(x):
    return float(np.sqrt(np.mean(np.square(x))))


def metrics(human, robot, segment, static_side=None, wrist_delta=None):
    """human and robot are (T, left/right, thumb..little, xyz), in metres."""
    anchor = np.maximum.accumulate(
        np.where(np.r_[True, np.diff(segment) != 0], np.arange(len(segment)), 0)
    )
    target = human[:, :, :2].mean(axis=2)
    pred = robot[:, :, :2].mean(axis=2)
    err = pred - target
    rel = err[:, 1] - err[:, 0]
    mid = err.mean(axis=1)
    per_tip = _mm(robot - human)
    values = dict(
        relative_motion_mm=_mm(rel - rel[anchor]),
        relative_absolute_mm=_mm(rel),
        midpoint_motion_mm=_mm(mid - mid[anchor]),
        midpoint_absolute_mm=_mm(mid),
        target_separation_mm=_mm(target[:, 1] - target[:, 0]),
        model_separation_mm=_mm(pred[:, 1] - pred[:, 0]),
        fingertip_mm=np.sqrt(np.mean(per_tip**2, axis=(1, 2))),
        pinch_center_mm=np.sqrt(np.mean(_mm(err) ** 2, axis=1)),
    )
    for i, s in enumerate(SIDES):
        for j, digit in enumerate(("thumb", "index", "middle", "ring", "little")):
            values[f"{s}_{digit}_mm"] = per_tip[:, i, j]
        values[s + "_pinch_mm"] = _mm(err[:, i])
        h_open = _mm(human[:, i, 0] - human[:, i, 1])
        r_open = _mm(robot[:, i, 0] - robot[:, i, 1])
        values[s + "_human_opening_mm"] = h_open
        values[s + "_robot_opening_mm"] = r_open
        values[s + "_opening_error_mm"] = abs(h_open - r_open)
    if static_side:
        i = SIDES.index(static_side)
        values["still_drift_mm"] = _mm(pred[:, i] - pred[anchor, i])
        values["human_still_drift_mm"] = _mm(target[:, i] - target[anchor, i])
    if wrist_delta is not None:
        values["wrist_mm"] = np.sqrt(np.mean(_mm(wrist_delta) ** 2, axis=1))
    summary = {
        k[:-3] + "_rmse_mm": _rms(v)
        for k, v in values.items()
        if not k.endswith(("opening_mm", "separation_mm", "drift_mm"))
    }
    for field in ("wrist_rmse_mm", "still_drift_max_mm", "human_still_drift_max_mm"):
        summary.setdefault(field, None)
    if static_side:
        for stem in ("still_drift", "human_still_drift"):
            summary[stem + "_max_mm"] = float(max(values[stem + "_mm"]))
    summary["relative_motion_p95_mm"] = float(np.percentile(values["relative_motion_mm"], 95))
    summary["anchor_absolute_max_mm"] = float(max(values["relative_absolute_mm"][anchor]))
    return values, summary


def _write_csv(path, rows):
    it = iter(rows)
    first = next(it)
    with path.open("x", encoding="utf-8-sig", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(first))
        writer.writeheader()
        writer.writerow(first)
        writer.writerows(it)


def _per_frame(data, all_values):
    for pair, series in all_values.items():
        for k, stamp in enumerate(data["paired_ns"]):
            yield dict(
                pair=pair,
                frame=k,
                time_s=data["time_s"][k],
                paired_ns=stamp,
                segment=data["segment"][k],
                left_idx=data["pair_indices"][k, 0],
                right_idx=data["pair_indices"][k, 1],
                skew_ms=data["skew_ms"][k],
                **{name: vector[k] for name, vector in series.items()},
            )


def evaluate(path, out, pairs, calibration=None, static_side=None, wrist_track=None):
    from .models import HandModel
    from .plots import report

    meta, raw = load_clip(path)
    print_quality(meta)
    static_side = static_side or meta.get('static_side')
    settings = {} if not calibration else json.loads(calibration.read_text(encoding="utf8"))
    if calibration and (
        not isinstance(settings.get("hands"), dict) or settings.get("type") != "fixed_palm_axes_v1"
    ):
        raise ValueError("校准文件需要由 calibrate 生成")
    if settings.get("synthetic") and not meta.get("synthetic"):
        raise ValueError("实测输入不能使用演示数据的标定")
    info = dict(
        input_file=path.name,
        input_sha256=digest(path),
        capture=meta,
        pairs=pairs,
        static_side=static_side,
        world="right-handed [Unity x, Unity z, Unity y] metres",
        hand_solver="DexPilot",
        wrist_source="human_proxy",
        model_assets={},
        calibration=settings or "default_stage0_axes_zero_offset",
        versions={k: version(k) for k in ["numpy", "scipy", "pin", "dex-retargeting", "torch"]},
    )
    if calibration:
        info["calibration_sha256"] = digest(calibration)
        if info["input_sha256"] == settings.get("source_sha256"):
            print("注意：输入与标定片段相同，不用于正式统计。")
    n = len(raw["time_s"])
    arrays = {k: raw[k] for k in ("time_s", "paired_ns", "skew_ms", "segment", "pair_indices")}
    human = human_geometry(raw)
    arrays.update(human_points=human, human_tips=human[:, :, TIP_IDS], human_wrist=raw["wrist"])
    wrist_track_error = None
    wrist = raw["wrist"]
    if wrist_track:
        with np.load(wrist_track, allow_pickle=False) as f:
            if not np.array_equal(f["paired_ns"], raw["paired_ns"]) or f["wrist"].shape != wrist.shape:
                raise ValueError("腕部反馈须与 paired_ns 逐帧一致，wrist 为 (N,2,7)")
            wrist = f["wrist"]
        arrays["robot_wrist"] = wrist
        wrist_track_error = wrist[..., :3] - raw["wrist"][..., :3]
        info.update(wrist_source="external", wrist_sha256=digest(wrist_track))
    rotations, pos = _wrist_maps(wrist)
    for i, side in enumerate(SIDES):
        for family in sorted({p[i] for p in pairs}):
            key = family + "_" + side
            if calibration and key not in settings["hands"]:
                raise ValueError(f"标定文件缺少 {key}")
            print(f"{key} · {n} 帧 · DexPilot + FK", flush=True)
            model = HandModel(family, side)
            info["model_assets"][key] = {
                name: dict(filename=asset.name, sha256=digest(asset))
                for name, asset in model.assets.items()
            }
            results = _model_data(
                key,
                model,
                raw["landmarks"][:, i],
                raw["segment"],
                rotations[:, i],
                pos[:, i],
                settings.get("hands", {}).get(key, {}),
            )
            arrays.update({key + "_" + name: val for name, val in results.items()})
    rows = []
    all_values = {}
    for p in pairs:
        robot = np.stack([arrays[p[k] + "_" + s + "_tips"] for k, s in enumerate(SIDES)], axis=1)
        vals, score = metrics(
            arrays["human_tips"], robot, raw["segment"], static_side, wrist_track_error
        )
        all_values[p] = vals
        quality = meta["quality"]
        rows.append(
            dict(
                pair=p,
                frames=n,
                segments=quality["segments"],
                source=meta["source"],
                synthetic=meta.get("synthetic", False),
                static_side=static_side,
                wrist_source=info["wrist_source"],
                paired_fraction=quality["paired_fraction"],
                span_s=quality["span_s"],
                covered_s=quality.get("covered_s"),
                requested_s=meta.get("requested_s"),
                longest_gap_ms=quality["longest_gap_ms"],
                p95_skew_ms=quality["p95_skew_ms"],
                **score,
            )
        )
        print(
            f"{p} · 相对运动 {score['relative_motion_rmse_mm']:.2f} mm · "
            f"未消初值的相对误差 {score['relative_absolute_rmse_mm']:.2f} mm · "
            f"两手中点运动 {score['midpoint_motion_rmse_mm']:.2f} mm"
        )
    out.mkdir(parents=True, exist_ok=True)
    write_npz(out / "result.npz", **arrays)
    _write_csv(out / "frames.csv", _per_frame(raw, all_values))
    _write_csv(out / "summary.csv", rows)
    (out / "meta.json").write_text(
        json.dumps(dict(info, summary=rows), ensure_ascii=False, indent=2, allow_nan=False),
        encoding="utf8",
    )
    report(out, arrays, info, all_values, rows)
    return rows
