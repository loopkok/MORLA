"""Check solver state isolation and compare fingertip FK with independent models."""

from pathlib import Path

import numpy as np
import pytest

from .models import HandModel


ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture(scope="module", params=["left", "right"])
def side(request):
    pytest.importorskip("dex_retargeting")
    pytest.importorskip("torch")
    paths = [
        "tools",
        "src/common/morla_teleop",
        "src/robots/xhand/morla_xhand_hand",
        "src/robots/xhand/xhand_retargeting",
        "src/robots/stellarobot/morla_gaiahand_driver",
    ]
    with pytest.MonkeyPatch.context() as m:
        for path in paths:
            m.syspath_prepend(str(ROOT / path))
        yield request.param


@pytest.fixture(scope="module", params=["X", "G"])
def model(side, request):
    return HandModel(request.param, side)


def test_motion_and_state_reset(model):
    model.reset()
    side = model.side
    hand = np.zeros((21, 3))
    for digit in range(5):
        for j in range(4):
            hand[1 + 4 * digit + j] = [
                (digit - 2) * 0.022,
                0.0,
                (0.04 if digit == 0 else 0.09) + j * 0.025,
            ]
    if side == "left":
        hand[:, 0] *= -1
    pinch = hand.copy()
    pinch[4] = pinch[8] + [0.0, -0.003, 0.0]
    q = model.retarget(hand)
    assert len(q) == len(model.names) == (12 if model.family == "X" else 16)
    assert not np.allclose(model.retarget(pinch), q)
    model.reset()
    np.testing.assert_allclose(model.retarget(hand), q, atol=1e-4)
    # Neutral extension projects forward, with index to little spacing
    # in the correct direction in the Quest wrist frame.
    tips = model.fingertips(np.zeros_like(q)) @ model.root_to_wrist.T
    assert np.linalg.det(model.root_to_wrist) == pytest.approx(-1)
    assert (tips[1:, 2] > 0.08).all()
    assert (tips[1, 0] - tips[4, 0]) * (1 if side == "left" else -1) > 0.02
    with pytest.raises(ValueError):
        model.fingertips(np.full_like(q, np.nan))


def test_reference_fk(model):
    side = model.side
    q = np.linspace(0.05, 0.6, len(model.names))
    if model.family == "X":
        from xhand_ch3_metrics import HAND_JOINT_NAMES, XHandURDFFK

        assert tuple(model.names) == HAND_JOINT_NAMES
        urdf = ROOT / f"src/robots/xhand/xhand_description/urdf/xhand/xhand_{side}.urdf"
        expected = XHandURDFFK(side=side, urdf_path=urdf).fingertips(q)[0]
    else:
        mj = pytest.importorskip("mujoco")
        path = ROOT / f"src/robots/stellarobot/gaiahand_description/mjcf/gaiahand20_{side}.xml"
        scene = mj.MjModel.from_xml_path(str(path))
        data = mj.MjData(scene)
        fingers = ("thumb", "index", "middle", "ring", "little")
        for name, angle in zip(model.names, q):
            data.joint(f"{side}_{name}").qpos[:] = angle
        for finger in fingers[1:]:
            data.joint(f"{side}_{finger}_joint_4").qpos[:] = data.joint(f"{side}_{finger}_joint_3").qpos
        mj.mj_forward(scene, data)
        expected = np.stack([data.body(f"{side}_{x}_tip_link").xpos for x in fingers])
    np.testing.assert_allclose(model.fingertips(q), expected, atol=1e-7)
