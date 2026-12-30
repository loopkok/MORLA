"""Pairing, dropout boundaries, legacy import, and the guided pilot."""

import json
from pathlib import Path
from types import SimpleNamespace
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src/common/morla_input"))
from . import clips, pilot


def test_closest_no_reuse_or_extrapolation():
    assert list(clips.indices([1, 8, 19, 30], [7, 20, 30, 31, 99], 7)) == [(1, 0), (2, 1), (3, 2)]
    assert list(clips.indices([10, 20, 30], [2, 9, 20, 28], 3)) == [(0, 1), (1, 2), (2, 3)]
    assert not list(clips.indices([1], [10], 8))


def test_bad_rows_duplicate_and_gap(tmp_path):
    raw = clips.demo_clip(10)
    a = raw.arrays()
    a["left_wrist"][1, 3:] = 0
    a["right_landmarks"][3, 8] = 0
    a["right_seq"][5] = a["right_seq"][4]
    a["right_valid"][7] = False
    for side in clips.SIDES:
        a[side + "_sent_ns"][9] += 200_000_000
    q = clips.pair(a, 8.0, 100.0)
    assert q["paired_frames"] == 6 and q["segments"] == 5
    np.testing.assert_array_equal(a["pair_indices"][:, 1], [0, 2, 4, 6, 8, 9])
    np.testing.assert_array_equal(a["segment"], [0, 1, 2, 2, 3, 4])
    assert q["p95_skew_ms"] == 1.0 and q["longest_gap_ms"] > 200
    target = tmp_path / "raw.npz"
    clips.write_npz(target, metadata_json=json.dumps({"schema": clips.SCHEMA}), **a)
    with pytest.raises(FileExistsError):
        clips.write_npz(target, wrong=True)
    _, data = clips.load_clip(target)
    assert data["landmarks"].shape == (6, 2, 21, 3)
    with np.load(target) as f:
        assert len(f["left_landmarks"]) == 10
    a["right_epoch"] = np.full(10, "another")
    with pytest.raises(ValueError, match="会话不同"):
        clips.pair(a, 8.0, 100.0)


def test_stage0(tmp_path):
    a = clips.demo_clip(4).arrays()
    left, right = [tmp_path / (side + ".npz") for side in clips.SIDES]

    def write(side, path, topic, offset=0):
        np.savez(
            path,
            side=side,
            wrist_pose=a[side + "_wrist"],
            source_topic=topic,
            raw_unity_landmarks=a[side + "_landmarks"],
            recv_mono_ns=a[side + "_recv_ns"] + offset,
        )

    write("left", left, "demo_synthetic")
    write("right", right, "real")
    with pytest.raises(ValueError, match="side"):
        clips.read_stage0(right, left)
    with pytest.raises(ValueError, match="合成"):
        clips.read_stage0(left, right)
    write("right", right, "demo_synthetic")
    raw, info = clips.read_stage0(left, right)
    assert info["synthetic"]
    assert clips.pair(raw.arrays(), 8, 100)["clock_field"] == "recv_ns"
    write("right", right, "demo_synthetic", 1_000_000_000)
    raw, info = clips.read_stage0(left, right)
    output = tmp_path / "no_pairs.npz"
    with pytest.raises(ValueError, match="配对不足"):
        clips.save_clip(output, raw, dict(info, label="lost"), 8, 100)
    with np.load(output) as f:
        assert len(f["right_wrist"]) == 4 and f["pair_indices"].shape == (0, 2)


@pytest.mark.parametrize("interrupted", [True, False])
def test_pilot_keeps_session_and_completed_actions(tmp_path, monkeypatch, interrupted):
    dest = tmp_path / "pilot"
    args = SimpleNamespace(output=dest, duration=15, max_skew_ms=8, gap_ms=100)

    def simulated_stream(opts, emit, on_progress):
        assert opts.duration == 90
        seconds = 35 if interrupted else 90
        data = clips.demo_clip(seconds * 12, fps=12)
        for i in range(seconds * 12):
            on_progress(i / 12)
            for side in clips.SIDES:
                emit(side, *data.samples[side][i])
        return dict(
            start_mono_ns=1_000_000_000,
            elapsed_s=seconds,
            frame="world",
            source="simulation",
            clock="test",
        )

    monkeypatch.setattr(pilot, "capture", simulated_stream)
    if interrupted:
        with pytest.raises(ValueError, match="预实验不完整"):
            pilot.run_pilot(args)
    else:
        pilot.run_pilot(args)
        meta, data = clips.load_clip(dest / "clips/D_right_still.npz")
        assert meta["static_side"] == "right" and len(data["wrist"]) == 180
    assert (dest / "session.npz").exists() and (dest / "axes.json").exists()
    assert len(list((dest / "clips").glob("*.npz"))) == (1 if interrupted else 4)
    with pytest.raises(FileExistsError):
        pilot.run_pilot(args)
