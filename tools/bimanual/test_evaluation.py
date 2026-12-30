"""Geometry invariants, identical input across pairings and CLI output checks."""

import csv
import json
from pathlib import Path
import sys

import numpy as np
import pytest

from . import clips
from .evaluate import metrics, human_geometry, palm_basis


def test_known_motion_drift_and_segment_anchors():
    human = np.zeros((4, 2, 5, 3))
    robot = human.copy()
    robot[:, 0, :, 0] = np.array([1, 1, 4, 5])[:, None] * 0.001
    robot[:, 1, :, 0] = np.array([1, 3, 10, 14])[:, None] * 0.001
    vals, summary = metrics(human, robot, np.array([0, 0, 1, 1]), "left")
    np.testing.assert_allclose(vals["relative_motion_mm"], [0, 2, 0, 3])
    np.testing.assert_allclose(vals["midpoint_motion_mm"], [0, 1, 0, 2.5])
    np.testing.assert_allclose(vals["relative_absolute_mm"], [0, 2, 6, 9])
    assert summary["relative_motion_rmse_mm"] == pytest.approx(np.sqrt(13 / 4))
    assert summary["still_drift_max_mm"] == pytest.approx(1.0)
    assert summary["human_still_drift_max_mm"] == summary["left_opening_error_rmse_mm"] == 0.0
    assert summary["wrist_rmse_mm"] is None


def test_wrist_rotation_and_basis():
    pytest.importorskip("scipy")
    wrist = np.zeros((1, 2, 7))
    wrist[..., :3] = [1, 2, 3]
    wrist[..., 3:] = np.array([0, 0, 1, 1]) / np.sqrt(2)
    points = np.zeros((1, 2, 21, 3))
    points[:, :, 4, :] = [0.02, 0, 0]
    world = human_geometry(dict(wrist=wrist, landmarks=points))
    np.testing.assert_allclose(world[0, 0, 4], [1, 3, 2.02])
    data = clips.demo_clip(10).arrays()
    for side in clips.SIDES:
        basis = palm_basis(data[side + "_landmarks"], side)
        assert np.linalg.det(basis) == pytest.approx(-1.0)
        np.testing.assert_allclose(basis.T @ basis, np.eye(3), atol=1e-10)


def test_cli_batch_and_external_wrist(tmp_path, monkeypatch):
    for package in ("torch", "dex_retargeting", "matplotlib"):
        pytest.importorskip(package)
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]))
    from bimanual_cli import main

    folder = tmp_path / "clips"
    main(["demo", "--output", str(tmp_path / "open.npz"), "--frames", "12"])
    axes = str(tmp_path / "axes.json")
    main(["calibrate", "--input", str(tmp_path / "open.npz"), "--output", axes])
    for name in ("A", "B"):
        main(["demo", "--output", str(folder / (name + ".npz")), "--frames", "4", "--label", "<test>"])
    main(["evaluate", "--input", str(folder), "--pairs", "all", "--calibration", axes])
    dest = tmp_path / "clips_eval"
    with (dest / "clips.csv").open(encoding="utf-8-sig") as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 8 and {r["pair"] for r in rows} == {"XX", "GG", "XG", "GX"}
    assert all(r["synthetic"] == "True" and r["wrist_rmse_mm"] == "" for r in rows)
    assert all(r["still_drift_max_mm"] == "" for r in rows)
    assert "&lt;test&gt;" in (dest / "A/report.html").read_text()
    assert (dest / "A/curves.png").stat().st_size > 1000
    with (dest / "A/frames.csv").open(encoding="utf-8-sig") as f:
        frames = list(csv.DictReader(f))
        assert len(frames) == 16 and len({r["paired_ns"] for r in frames}) == 4
    with np.load(dest / "A/result.npz") as f:
        assert f["G_right_q"].shape == (4, 16) and f["X_left_q"].shape == (4, 12)
        wrist, ts = f["human_wrist"], f["paired_ns"]
    with pytest.raises(FileExistsError):
        main(["evaluate", "--input", str(folder)])
    extra = tmp_path / "wrist.npz"
    opts = [
        "evaluate",
        "--input",
        str(folder / "A.npz"),
        "--pairs",
        "XG",
        "--static-side",
        "left",
        "--robot-wrists",
        str(extra),
        "--output",
        str(tmp_path / "external"),
    ]
    np.savez(extra, paired_ns=ts + 1, wrist=wrist)
    with pytest.raises(ValueError, match="paired_ns"):
        main(opts)
    assert not (tmp_path / "external").exists()
    wrist[..., 0] += 0.01
    np.savez(extra, paired_ns=ts, wrist=wrist)
    main(opts)
    meta = json.loads((tmp_path / "external/meta.json").read_text())
    assert meta["summary"][0]["wrist_rmse_mm"] == pytest.approx(10.0)
    assert meta["summary"][0]["still_drift_max_mm"] > 0
    assert set(meta["model_assets"]) == {"X_left", "G_right"}
