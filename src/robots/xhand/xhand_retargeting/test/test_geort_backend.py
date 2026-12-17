from __future__ import annotations

import json
import os
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from xhand_retargeting.geort_backend import (  # noqa: E402
    XHAND_CANONICAL_JOINTS,
    XHandGeoRTBackend,
    parse_geort_config,
)
from xhand_retargeting.preprocess import preprocess_xhand_geort_landmarks  # noqa: E402


def _make_unity_right_hand(curled: bool = False) -> np.ndarray:
    """Synthetic Unity LH right-hand landmarks (X right, Y up, Z forward)."""
    u = np.zeros((21, 3), dtype=np.float64)
    u[0] = [0.0, 0.0, 0.0]
    u[1] = [-0.025, 0.005, 0.0]
    u[2] = [-0.043, 0.032, 0.018]
    u[3] = [-0.044, 0.059, 0.035]
    u[5] = [-0.017, 0.087, 0.0]
    u[9] = [0.0, 0.092, 0.0]
    u[13] = [0.017, 0.084, 0.0]
    u[17] = [0.034, 0.072, 0.0]
    if curled:
        u[4] = [-0.022, 0.075, 0.055]
        u[8] = [-0.018, 0.070, 0.055]
        u[12] = [0.000, 0.072, 0.060]
        u[16] = [0.017, 0.068, 0.052]
        u[20] = [0.034, 0.065, 0.045]
    else:
        u[4] = [-0.085, 0.075, 0.015]
        u[8] = [-0.022, 0.153, 0.000]
        u[12] = [0.000, 0.165, 0.000]
        u[16] = [0.018, 0.145, 0.000]
        u[20] = [0.036, 0.132, 0.000]
    return u


def _geort_hand_to_canonical(pts: np.ndarray) -> np.ndarray:
    z = pts[9] - pts[0]
    z /= np.linalg.norm(z)
    y_aux = pts[5] - pts[13]
    y_aux /= np.linalg.norm(y_aux)
    x = np.cross(y_aux, z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    y /= np.linalg.norm(y)
    rot = np.stack([x, y, z], axis=1)
    return (pts - pts[0:1, :]) @ rot


def test_geort_preprocess_matches_geort_canonical_frame_at_unit_scale():
    unity = _make_unity_right_hand(curled=True)
    before = unity.copy()
    actual = preprocess_xhand_geort_landmarks(unity, "right")
    np.testing.assert_array_equal(unity, before)

    rh = unity.copy()
    rh[:, 0] *= -1.0
    expected = _geort_hand_to_canonical(rh)
    np.testing.assert_allclose(actual, expected, rtol=0.0, atol=1e-12)
    # Verify +X palm normal, +Y thumb, +Z middle
    assert actual[8, 0] > 0.04
    assert actual[5, 1] > 0.01
    assert actual[9, 2] > 0.08


def test_geort_preprocess_respects_explicit_basis_and_rejects_bad_input():
    unity = _make_unity_right_hand(curled=False)
    identity = preprocess_xhand_geort_landmarks(unity, "right", input_basis=np.eye(3))
    default = preprocess_xhand_geort_landmarks(unity, "right")
    assert not np.allclose(identity, default)
    with pytest.raises(ValueError):
        preprocess_xhand_geort_landmarks(unity, "middle")
    with pytest.raises(ValueError):
        preprocess_xhand_geort_landmarks(np.zeros((20, 3)), "right")
    with pytest.raises(ValueError):
        preprocess_xhand_geort_landmarks(np.full((21, 3), np.nan), "right")


def test_parse_geort_config_validates_bundled_xhand_right_config():
    cfg_path = (
        Path(__file__).resolve().parents[1]
        / "models"
        / "geort"
        / "xhand_right"
        / "config.json"
    )
    parsed = parse_geort_config(json.loads(cfg_path.read_text(encoding="utf-8")), side="right")
    assert parsed["joint_order"] == tuple("right_hand_" + n for n in XHAND_CANONICAL_JOINTS)
    assert parsed["human_ids"] == (4, 8, 12, 16, 20)
    assert np.all(parsed["lower"] < parsed["upper"])

    bad = json.loads(cfg_path.read_text(encoding="utf-8"))
    bad["joint"]["lower"][0] = bad["joint"]["upper"][0]
    with pytest.raises(ValueError, match="strictly less"):
        parse_geort_config(bad, side="right")


def test_bundled_xhand_right_geort_backend_inference_and_limits():
    pytest.importorskip("torch")
    backend = XHandGeoRTBackend(side="right", device="cpu")
    assert backend.device == "cpu"
    assert backend.joint_names == tuple("right_hand_" + n for n in XHAND_CANONICAL_JOINTS)

    open_pts = preprocess_xhand_geort_landmarks(_make_unity_right_hand(curled=False), "right")
    curled_pts = preprocess_xhand_geort_landmarks(_make_unity_right_hand(curled=True), "right")

    q_open = backend.retarget(open_pts)
    q_curled = backend.retarget(curled_pts)

    assert q_open.shape == (12,) and np.isfinite(q_open).all()
    assert q_curled.shape == (12,) and np.isfinite(q_curled).all()
    assert np.all(q_open >= backend.lower_limits - 1e-6)
    assert np.all(q_open <= backend.upper_limits + 1e-6)
    assert np.all(q_curled >= backend.lower_limits - 1e-6)
    assert np.all(q_curled <= backend.upper_limits + 1e-6)

    # Curled pose should flex index/middle/ring joints significantly more than open pose
    assert q_curled[4] + q_curled[5] > q_open[4] + q_open[5] + 0.5
    assert q_curled[6] + q_curled[7] > q_open[6] + q_open[7] + 0.5
    assert q_curled[8] + q_curled[9] > q_open[8] + q_open[9] + 0.5

    backend.reset()
    np.testing.assert_allclose(backend.retarget(curled_pts), q_curled, atol=1e-6)

    with pytest.raises(ValueError):
        backend.retarget(np.zeros((20, 3)))
    with pytest.raises(ValueError):
        backend.retarget(np.full((21, 3), np.nan))


def test_geort_backend_fails_loudly_for_missing_left_checkpoint():
    with pytest.raises(FileNotFoundError, match="side='left'"):
        XHandGeoRTBackend(side="left", device="cpu")
