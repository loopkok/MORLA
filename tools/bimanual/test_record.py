"""Replay the actual XR envelope and ROS v3 publishers without ROS or a headset."""

from argparse import ArgumentParser
import json
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src/common/morla_input"))
from morla_input.quest_snapshot import QuestSnapshotPublisher
from .record import _Recorder, _Stop, _Wire, _WORLD, add_record_arguments, capture


def settings(*argv):
    parser = ArgumentParser()
    add_record_arguments(parser)
    return parser.parse_args(argv)


POSE = [0.1, 0.2, 0.3, 0, 0, 0, 1]
POINTS = [[0.002 * i, 0.005 * i, 0.0] for i in range(21)]


def test_two_hands_clock_and_sequence():
    out = []
    rec = _Recorder(settings(), lambda *sample: out.append(sample))
    wire = _Wire(rec)
    replies = []
    # The per-stream sequence is independent of the frame id in a debug header.
    for i, side in enumerate(("Left", "Right")):
        start = 1_000_000_000 + i * 2_000_000
        wire.line(f"@q3m test 4 100000|{side} wrist:, 0", i, start, replies.append)
        nonce = replies[-1].decode().split()[1]
        us = start // 1000 - 900_000
        wire.line(f"@q3sync_ack test {nonce} {us} {us}", i, start + 10_000, replies.append)
        for seq, kind, values in [(8, "wrist", POSE), (7, "landmarks", np.ravel(POINTS))]:
            debug = " | f = 1 | t = 990123" if side == "Left" else ""
            line = f"@q3m test {seq} {us + 1000}|{side} {kind}{debug}:, " + ", ".join(map(str, values))
            wire.line(line, i, start + 1_020_000, replies.append)
            wire.line(line, i, start + 1_020_000, replies.append)  # guard deduplication
    assert [s[0] for s in out] == ["left", "right"]
    assert [s[3] for s in out] == [101_000_000, 103_000_000]
    assert out[0][5:] == (7, "test", True)
    np.testing.assert_allclose(out[0][1], POSE)
    np.testing.assert_allclose(out[1][2], POINTS)
    with pytest.raises(_Stop, match="unsupported_frame"):
        wire.line("@q3m test 1 105000|Body:, 1", 0, 1_005_010_000, replies.append)


def test_snapshot_no_stale_pose_or_landmarks():
    publisher = QuestSnapshotPublisher()
    out = []
    rec = _Recorder(settings("--source", "ros2"), lambda *sample: out.append(sample))

    def send(side, kind, t, values, frame=_WORLD):
        row = publisher.update(
            epoch="A",
            side=side,
            source="hand",
            kind=kind,
            frame_id=frame if kind == "pose" else f"hand_{side}",
            sent_ns=t,
            basis="unity_left_handed_v1",
            values=values,
        )
        rec.snapshot(json.dumps(row), side, 5_000 + t)

    for side in ("left", "right"):
        send(side, "pose", 1, POSE)
        send(side, "landmarks", 2, POINTS)
        send(side, "pose", 3, POSE)  # snapshot still contains old landmarks
    assert len(out) == 2
    send("left", "landmarks", 10_000_000, POINTS)
    assert rec.counts["unmatched_wrist"] == 1
    assert len(out) == 2
    send("left", "pose", 10_000_001, POSE)
    send("left", "landmarks", 10_000_002, POINTS[:-1] + [[0, 0, 0]])
    assert len(out) == 3 and not out[-1][-1]
    with pytest.raises(_Stop, match="unsupported_frame"):
        send("right", "pose", 20_000_000, POSE, "quest3_operator_body_unity")


def test_requires_concurrent_bare_hands_and_session():
    out = []
    rec = _Recorder(settings(), lambda *sample: out.append(sample))
    rec.sample("left", POSE, POINTS, 100, 100, 1, "A")
    rec.sample("right", POSE, POINTS, 100_000_000, 100_000_000, 2, "A")
    assert not out
    rec.sample("left", POSE, POINTS, 100_000_100, 100_000_100, 3, "A")
    assert len(out) == 2
    with pytest.raises(_Stop, match="source_session_changed"):
        rec.sample("left", POSE, POINTS, 100_000_200, 100_000_200, 4, "B")
    with pytest.raises(ValueError):
        capture(settings("--duration", "nan"), lambda *args: None)


def test_periodic_handshake_keeps_best_sample_fresh():
    """A low-RTT early sample should not interrupt an otherwise healthy stream."""
    rec = _Recorder(settings(), lambda *sample: None)
    wire = _Wire(rec)
    replies = []
    for i in range(400):
        now = 1_000_000_000 + 51_000_000 * i
        us = now // 1000 - 500_000
        wire.line(f"@q3m live {i} {us}|Head pose:, 0", 0, now, replies.append)
        if replies:
            nonce = replies.pop().decode().split()[1]
            wire.line(f"@q3sync_ack live {nonce} {us} {us}", 0, now + 100_000 + i, replies.append)
    assert rec.counts["guard_rejected"] == 1  # before the first clock reply
    assert rec.counts["sync_ack"] > 10
