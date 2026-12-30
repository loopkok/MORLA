"""Mixed-pair MJCF replay checked against the URDF FK on moving wrist frames."""

from pathlib import Path

import numpy as np
import pytest

from .models import HandModel
from .replay import HandReplay


@pytest.mark.parametrize("pair", ["XG", "GX"])
def test_kinematic_replay(pair, monkeypatch):
    pytest.importorskip("mujoco")
    pytest.importorskip("dex_retargeting")
    pytest.importorskip("torch")
    from scipy.spatial.transform import Rotation

    root = Path(__file__).resolve().parents[2]
    for pattern in ("src/common/*/package.xml", "src/robots/*/*/package.xml"):
        for package in root.glob(pattern):
            monkeypatch.syspath_prepend(str(package.parent))

    rng = np.random.default_rng(20261229)
    frames = 4
    arr = dict(time_s=np.array([0.0, 0.03, 0.13, 0.16]), human_tips=rng.normal(size=(frames, 2, 5, 3)))
    for side, family in zip(("left", "right"), pair):
        model = HandModel(family, side)
        q = rng.uniform(0, 0.3, (frames, len(model.names)))
        transforms = np.tile(np.eye(4), (frames, 1, 1))
        transforms[:, :3, :3] = Rotation.from_rotvec(rng.normal(size=(frames, 3))).as_matrix()
        transforms[:, :3, 3] = rng.normal(size=(frames, 3))
        tips = np.stack([model.fingertips(row) for row in q])
        prefix = family + "_" + side + "_"
        # Reverse the serialized joint order. Replay must use names for routing.
        arr[prefix + "names"] = np.array(model.names[::-1])
        arr[prefix + "q"] = q[:, ::-1]
        arr[prefix + "tips"] = (
            tips @ transforms[:, :3, :3].transpose(0, 2, 1) + transforms[:, None, :3, 3]
        )
        arr[prefix + "root"] = transforms

    scene = HandReplay(arr, pair)
    scene.verify()
    assert scene.model.nq == 32
    assert scene.model.neq == 4
    np.testing.assert_allclose(
        scene.data.mocap_pos[scene.human_ids], arr["human_tips"][-1].reshape(-1, 3)
    )
    scene.tips[0, 0, 0] += 0.01
    with pytest.raises(ValueError, match="1 mm"):
        scene.verify()
