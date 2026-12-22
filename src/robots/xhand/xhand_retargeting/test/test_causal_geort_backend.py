"""Unit tests for XHandCausalGeoRTBackend (left & right V1 checkpoints, causality, safety, thumb remap, sightline)."""

from __future__ import annotations

import numpy as np
import pytest

from xhand_retargeting.causal_geort_backend import (
    XHAND_CANONICAL_JOINTS,
    XHandCausalGeoRTBackend,
    compute_palm_view_cos_np,
    compute_sightline_occlusion_np,
    remap_quest3_thumb_workspace_np,
)


def _sample_canonical_hand(side: str = "right", curl: float = 0.0) -> np.ndarray:
    y_sign = 1.0 if side == "right" else -1.0
    pts = np.zeros((21, 3), dtype=np.float32)
    pts[1] = [0.005, y_sign * 0.028, 0.025]
    pts[2] = [0.012, y_sign * 0.048, 0.048]
    pts[3] = [0.015, y_sign * 0.062, 0.072]
    pts[4] = [0.018, y_sign * 0.072, 0.095]
    ys = [0.030, 0.008, -0.014, -0.034]
    zs = [0.085, 0.090, 0.084, 0.075]
    lens = [0.092, 0.100, 0.092, 0.074]
    for fi, (y, z0, L) in enumerate(zip(ys, zs, lens)):
        j0 = 5 + fi * 4
        pts[j0] = [0.0, y_sign * y, z0]
        pts[j0 + 1] = [0.015 * curl, y_sign * y, z0 + 0.45 * L]
        pts[j0 + 2] = [0.038 * curl, y_sign * y, z0 + 0.75 * L - 0.01 * curl]
        pts[j0 + 3] = [0.062 * curl, y_sign * y, z0 + 1.00 * L - 0.035 * curl]
    return pts


@pytest.mark.parametrize("side", ["right", "left"])
def test_bundled_v1_causal_geort_loads_and_tracks_open_to_curl(side: str) -> None:
    backend = XHandCausalGeoRTBackend(
        side=side,
        device="cpu",
        use_safety=True,
        thumb_remap=True,
        use_sightline=True,
        enable_ros_pose_listener=False,
    )
    expected_names = tuple(f"{side}_hand_{j}" for j in XHAND_CANONICAL_JOINTS)
    assert backend.joint_names == expected_names

    q_open = backend.retarget(_sample_canonical_hand(side, curl=0.0), dt=1.0 / 84.0)
    assert q_open.shape == (12,)
    assert np.isfinite(q_open).all()
    # Open four fingers should stay near straight (< 0.45 rad)
    assert float(np.max(q_open[4:])) < 0.45

    backend.reset()
    q_curl = backend.retarget(_sample_canonical_hand(side, curl=1.0), dt=1.0 / 84.0)
    # Curled middle/ring/pinky should flex substantially compared to open
    assert float(np.mean(q_curl[[6, 8, 10]])) > float(np.mean(q_open[[6, 8, 10]])) + 0.30
    backend.close()


def test_causal_geort_safety_suppresses_single_finger_spike() -> None:
    backend_safe = XHandCausalGeoRTBackend(
        side="right",
        device="cpu",
        use_safety=True,
        thumb_remap=False,
        use_sightline=False,
        enable_ros_pose_listener=False,
    )
    backend_raw = XHandCausalGeoRTBackend(
        side="right",
        device="cpu",
        use_safety=False,
        thumb_remap=False,
        use_sightline=False,
        enable_ros_pose_listener=False,
    )
    calm = _sample_canonical_hand("right", curl=0.0)
    for _ in range(5):
        q_s0 = backend_safe.retarget(calm, dt=1.0 / 84.0)
        q_r0 = backend_raw.retarget(calm, dt=1.0 / 84.0)

    # Inject 90 mm occlusion jump on ring finger
    spiked = calm.copy()
    spiked[[14, 15, 16], 0] += 0.090
    spiked[[15, 16], 2] -= 0.060
    q_s1 = backend_safe.retarget(spiked, dt=1.0 / 84.0)
    q_r1 = backend_raw.retarget(spiked, dt=1.0 / 84.0)

    assert backend_safe.last_diagnostics["uncertainty"][3] > 0.85
    step_safe = float(np.max(np.abs(q_s1[[8, 9]] - q_s0[[8, 9]])))
    step_raw = float(np.max(np.abs(q_r1[[8, 9]] - q_r0[[8, 9]])))
    assert step_safe < 0.08
    assert step_safe < step_raw


def test_thumb_remap_and_sightline_helpers() -> None:
    pts = _sample_canonical_hand("right", curl=0.0)
    np.testing.assert_allclose(remap_quest3_thumb_workspace_np(pts, side="right"), pts, atol=1e-6)

    wp = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0], dtype=np.float64)
    hp = np.array([0.5, 0.0, 0.1, 0.0, 0.0, 0.0, 1.0], dtype=np.float64)
    raw = pts.copy()
    raw[4] = raw[16] + np.array([0.04, 0.0, 0.0], dtype=np.float32)
    u_ray, d_mm = compute_sightline_occlusion_np(raw, wp, hp)
    assert u_ray[3] > 0.90 and d_mm[3] < 10.0
    cv = compute_palm_view_cos_np(raw, wp, hp, side="right")
    assert -1.0 <= cv <= 1.0


def test_causal_geort_dedup_and_fast_deliberate_motion_zero_lag() -> None:
    backend = XHandCausalGeoRTBackend(
        side="right",
        device="cpu",
        use_safety=True,
        thumb_remap=False,
        use_sightline=False,
        enable_ros_pose_listener=False,
    )
    open_pts = _sample_canonical_hand("right", curl=0.0)
    q0 = backend.retarget(open_pts, dt=0.006)
    # Repeated identical frames (e.g. interleaved pose-only QuestSnapshotPublisher updates)
    # must be deduplicated without advancing the causal buffer or triggering freeze brakes.
    for _ in range(10):
        q_dup = backend.retarget(open_pts, dt=0.006)
        np.testing.assert_allclose(q_dup, q0, atol=1e-7)
    assert backend.last_diagnostics["dedup_skipped"] == 10

    # Immediate brisk deliberate curl (~12 mm/frame @ 84 Hz = ~1.0 m/s) after pause must NOT brake!
    curl_step = _sample_canonical_hand("right", curl=0.20)
    _ = backend.retarget(curl_step, dt=1.0 / 84.0)
    assert max(backend.last_diagnostics["uncertainty_safety"]) < 0.05
    backend.close()


def test_causal_geort_v3_streaming_reset_and_occlusion_diagnostics() -> None:
    backend = XHandCausalGeoRTBackend(
        side="right",
        device="cpu",
        use_safety=True,
        thumb_remap=True,
        use_sightline=True,
        enable_ros_pose_listener=False,
    )
    assert backend.is_v3 is True
    assert backend.arch == "v3_spatiotemporal"
    assert backend.outputs_hardware_index_bend is True

    open_pts = _sample_canonical_hand("right", curl=0.0)
    q_first = backend.retarget(open_pts, dt=1.0 / 84.0)
    assert isinstance(backend.last_diagnostics.get("pinch_prob"), list)
    assert len(backend.last_diagnostics["pinch_prob"]) == 4

    # Simulate 12 frames where ring finger is sightline-occluded behind thumb and frozen while index moves
    wp = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0], dtype=np.float64)
    hp = np.array([0.50, 0.0, 0.10, 0.0, 0.0, 0.0, 1.0], dtype=np.float64)
    for k in range(12):
        pts = open_pts.copy()
        pts[4] = pts[16] + np.array([0.040, 0.0, 0.0], dtype=np.float32)
        pts[8, 0] += 0.002 * (k + 1)
        _ = backend.retarget(pts, raw_unity=pts, wrist_pose=wp, head_pose=hp, c_view=0.90, dt=1.0 / 84.0)

    assert backend.last_diagnostics["u_ray"][3] > 0.85
    assert backend.last_diagnostics["u_by_thumb"][3] > 0.85
    assert backend.last_diagnostics["u_finger_freeze"][3] > 0.40
    assert backend.last_diagnostics["uncertainty_safety"][1] < 0.05

    # Reset MUST restore exact deterministic initial streaming state (no lingering VG-GRU drift)
    backend.reset()
    q_after_reset = backend.retarget(open_pts, dt=1.0 / 84.0)
    np.testing.assert_allclose(q_after_reset, q_first, atol=1e-6)
    backend.close()
