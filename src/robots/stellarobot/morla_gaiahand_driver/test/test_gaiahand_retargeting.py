from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from morla_gaiahand_driver.retargeting import GaiaHandRetargetController


def landmarks(side, curl=0., spread=1.):
    points = np.zeros((21, 3))
    for i in range(5):
        for k in range(4):
            points[1 + i*4 + k] = [(i - 2)*.022*spread, -curl*k*.02,
                                   (.04 if i == 0 else .09) + k*.025*(1-curl)]
    if side == 'left':
        points[:, 0] *= -1
    return points


@pytest.mark.parametrize('index', [0, 1])
def test_named_mapping(dual, index):
    instance = dual['instances'][index]
    names = [j['urdf_name'] for j in instance['joints']]
    solver = SimpleNamespace(joint_names=['passive'] + names[::-1],
                             optimizer=SimpleNamespace(target_link_human_indices=np.array([[0], [9]])),
                             retarget=Mock(return_value=[0., 3.] + [0.]*15), reset=Mock())
    controller = GaiaHandRetargetController(instance, solver)
    points = landmarks(instance['parameters']['side'])
    result = controller(points, [], .02, {})
    assert result == [0.]*15 + [instance['joints'][-1]['upper']]
    for bad in (points[:20], np.full_like(points, np.nan), points*0):
        with pytest.raises(ValueError):
            controller(bad, [], .02, {})
    controller.reset()
    solver.reset.assert_called_once()


@pytest.mark.parametrize('index', [0, 1])
def test_dexpilot(dual, index):
    pytest.importorskip('torch')
    pytest.importorskip('dex_retargeting')
    instance = dual['instances'][index]
    controller = GaiaHandRetargetController(instance)
    side = instance['parameters']['side']
    poses = [landmarks(side), landmarks(side, 1), landmarks(side, spread=1.4)]
    for tip in (8, 12, 16, 20):
        pinch = landmarks(side)
        pinch[4] = pinch[tip] + [0, .005, 0]
        poses.append(pinch)
    outputs = [controller(p, [], .02, {}) for p in poses]
    assert np.isfinite(outputs).all() and np.shape(outputs) == (7, 16)
    assert not np.allclose(outputs[0], outputs[1])
    controller.reset()
    np.testing.assert_allclose(controller(poses[0], [], .02, {}), outputs[0], atol=.001)


def test_quest_deadman_and_epoch(tmp_path):
    pytest.importorskip('torch')
    pytest.importorskip('dex_retargeting')
    from pathlib import Path
    from morla_core.composition import compile_system, load_document
    from morla_input.adapters.normalized import InputFrame
    from morla_runtime import RuntimeSession
    from morla_teleop.engine import BindingEngine

    path = Path(__file__).resolve().parents[1] / 'config/assembly.dual.quest.fake.yaml'
    runtime = RuntimeSession(compile_system(load_document(path)), resource_root=tmp_path)
    runtime.start()
    engine = BindingEngine(runtime)
    try:
        def targets(seq, epoch, left, right, curl=0.):
            ports = dict(left_hold=left, right_hold=right,
                         left_landmarks=landmarks('left', curl).tolist(),
                         right_landmarks=landmarks('right', curl).tolist())
            frame = InputFrame('quest', epoch, seq, runtime.clock(), 'wrist', ports,
                               input_basis_id='unity_left_handed_v1')
            return {t['component_id']: t for t in engine.targets(frame)}

        # First-time solver loading can exceed the input freshness budget.
        targets(0, 'warmup', True, True)
        initial = targets(0, 'one', True, True)
        assert set(initial) == {'left_hand', 'right_hand'}
        for key, target in initial.items():
            runtime.adapters[key].activate()
            assert runtime.adapters[key].submit(target)['accepted']
        assert set(targets(1, 'one', True, False, 1.)) == {'left_hand'}
        assert targets(2, 'one', False, False) == {}
        for seq, epoch in [(3, 'one'), (0, 'two')]:
            result = targets(seq, epoch, True, False)
            np.testing.assert_allclose(result['left_hand']['values'], initial['left_hand']['values'], atol=.001)
    finally:
        engine.close()
        runtime.stop()


@pytest.mark.parametrize('legacy', [SimpleNamespace(), SimpleNamespace(reset=Mock(), filter=object())])
def test_legacy_reset_rebuilds_solver(dual, monkeypatch, legacy):
    controller = GaiaHandRetargetController(dual['instances'][0], legacy)
    fresh = object()
    monkeypatch.setattr(controller, '_build', lambda: fresh)
    controller.reset()
    assert controller.retargeter is fresh
