import copy
from types import SimpleNamespace
import numpy as np
import pytest
from morla_core.composition import compile_system
from morla_teleop.controllers import ControllerRegistry
from morla_teleop.retargeting import XHandRetargetController,WujiRetargetController,install_controller_plugin,controller_availability,RetargetingUnavailable


def instance(plugin,side='left'):
    return compile_system({'assembly_version':1,'assembly_id':'retarget','revision':1,'instances':{'hand':{'plugin':plugin,'parameters':{'side':side,'enable_thumb_fix':False}}}})['instances'][0]


def landmarks():
    rng=np.random.default_rng(91)
    return rng.normal(size=(21,3))*.02


class DexStub:
    def __init__(self,names):
        self.joint_names=list(reversed(names));self.calls=[];self.resets=0
        self.optimizer=SimpleNamespace(target_link_human_indices=np.array([[0,0],[4,8]]),retargeting_type='VECTOR')
    def retarget(self,references):
        self.calls.append(references.copy());return np.arange(len(self.joint_names),dtype=float)/100
    def reset(self):self.resets+=1


@pytest.mark.parametrize('side',['left','right'])
def test_xhand_reuses_legacy_preprocess_named_reorder_and_sign(side):
    from xhand_retargeting.preprocess import preprocess_xhand_landmarks
    hand=instance('morla.xhand.hand',side);names=[joint['name'] for joint in hand['joints']]
    stub=DexStub([side+'_hand_'+name for name in names]);controller=XHandRetargetController(hand,stub)
    raw=landmarks();before=raw.copy();output=controller(raw,[0]*12,.01,{})
    expected_points=preprocess_xhand_landmarks(raw,side,'legacy_xhand_pinky')
    np.testing.assert_allclose(stub.calls[0],expected_points[[4,8]]-expected_points[[0,0]])
    np.testing.assert_array_equal(raw,before)
    expected=dict(zip(stub.joint_names,np.arange(12)/100))
    assert output[0]==pytest.approx(expected[side+'_hand_'+names[0]])
    assert output[3]==pytest.approx(expected[side+'_hand_'+names[3]]*(-1 if side=='right' else 1))
    controller.reset();assert stub.resets==1
    with pytest.raises(ValueError):controller(np.zeros((20,3)),[0]*12,.01,{})
    with pytest.raises(ValueError):controller(np.full((21,3),np.nan),[0]*12,.01,{})


def test_wuji_named_mapping_limits_no_scalar_expansion():
    hand=instance('morla.wuji.hand');hand['joints'].reverse()
    backend=SimpleNamespace(retarget=lambda points:np.arange(20,dtype=float)/100,reset=lambda:None)
    controller=WujiRetargetController(hand,backend)
    result=controller(landmarks(),[0]*20,.01,{})
    assert len(result)==20
    # Descriptor is reversed, bridge uses stable finger-joint names.
    limits=hand['joints'][0]['limits'];assert result[0]==pytest.approx(np.clip(.19,*limits))
    backend.retarget=lambda points:np.array([.5])
    with pytest.raises(ValueError,match='all 20'):controller(landmarks(),[0]*20,.01,{})


def test_hand_binding_basis_overrides_the_hand_default():
    from xhand_retargeting.preprocess import preprocess_xhand_landmarks
    hand=instance('morla.xhand.hand','left');names=[joint['name'] for joint in hand['joints']]
    stub=DexStub(['left_hand_'+name for name in names])
    controller=XHandRetargetController(hand,stub)
    raw=landmarks();basis=np.eye(3)
    controller(raw,[0]*12,.01,{'input_basis':basis.reshape(-1).tolist()})
    expected=preprocess_xhand_landmarks(raw,'left','legacy_xhand_pinky',input_basis=basis)
    np.testing.assert_allclose(stub.calls[0],expected[[4,8]]-expected[[0,0]])


def test_wuji_applies_its_declared_unity_to_hand_basis():
    M=np.array([[-1.,0,0],[0,0,-1.],[0,1.,0]])
    hand=instance('morla.wuji.hand')
    calls=[]
    backend=SimpleNamespace(retarget=lambda points:calls.append(np.asarray(points).copy()) or
                            np.zeros(20),reset=lambda:None)
    controller=WujiRetargetController(hand,backend)
    raw=landmarks()
    controller(raw,[0]*20,.01,{})
    # Unconfigured: the topic's own convention passes through untouched.
    np.testing.assert_array_equal(calls[-1],raw)
    controller(raw,[0]*20,.01,{'input_basis':M.reshape(-1).tolist()})
    np.testing.assert_allclose(calls[-1],(M@raw.T).T)
    with pytest.raises(ValueError):
        controller(raw,[0]*20,.01,{'input_basis':np.ones((3,3)).reshape(-1).tolist()})


def test_selected_controller_plugin_only_loads_selected(monkeypatch):
    import importlib.metadata
    loaded=[]
    class Entry:
        def __init__(self,name):self.name=name
        def load(self):
            loaded.append(self.name)
            return lambda context:lambda value,measured,dt,parameters:[context['value']]
    monkeypatch.setattr(importlib.metadata,'entry_points',lambda **kwargs:[Entry('lab.selected'),Entry('lab.other')])
    registry=ControllerRegistry();install_controller_plugin(registry,'lab.selected',{'value':.2})
    assert loaded==['lab.selected']
    assert registry.apply('lab.selected',None,[0],.01,{})==[.2]
    with pytest.raises(RetargetingUnavailable):install_controller_plugin(registry,'unknown')
    assert loaded==['lab.selected']

def test_missing_optional_dependency_preflight_is_explicit(monkeypatch):
    import importlib.util
    monkeypatch.setattr(importlib.util,'find_spec',lambda name:None)
    report=controller_availability('morla.xhand.retarget',instance('morla.xhand.hand'))
    assert report['available'] is False
    assert 'dex_retargeting' in report['missing_dependencies']
    assert report['configuration_probe_performed'] is False


def test_xhand_geort_backend_retargets_right_hand_and_respects_basis():
    from xhand_retargeting.preprocess import preprocess_xhand_geort_landmarks

    hand = compile_system({
        'assembly_version': 1,
        'assembly_id': 'retarget_geort',
        'revision': 1,
        'instances': {
            'hand': {
                'plugin': 'morla.xhand.hand',
                'parameters': {
                    'side': 'right',
                    'retarget_backend': 'geort',
                    'geort_device': 'cpu',
                    'enable_thumb_fix': False,
                },
            }
        },
    })['instances'][0]
    names = [joint['name'] for joint in hand['joints']]

    class GeortStub:
        def __init__(self):
            self.joint_names = tuple('right_hand_' + name for name in reversed(names))
            self.calls = []
            self.resets = 0

        def retarget(self, canonical_points):
            self.calls.append(canonical_points.copy())
            return np.arange(12, dtype=float) / 100.0

        def reset(self):
            self.resets += 1

    stub = GeortStub()
    controller = XHandRetargetController(hand, stub)
    raw = landmarks()
    basis = np.eye(3)
    output = controller(raw, [0] * 12, .01, {'input_basis': basis.reshape(-1).tolist()})
    expected_points = preprocess_xhand_geort_landmarks(raw, 'right', input_basis=basis)
    np.testing.assert_allclose(stub.calls[0], expected_points)
    expected = dict(zip(stub.joint_names, np.arange(12) / 100.0))
    assert output[0] == pytest.approx(expected['right_hand_' + names[0]])
    assert output[3] == pytest.approx(expected['right_hand_' + names[3]] * -1.0)
    controller.reset()
    assert stub.resets == 1


def test_xhand_geort_bundled_right_model_and_preflight(monkeypatch):
    import importlib.util

    right_geort = compile_system({
        'assembly_version': 1,
        'assembly_id': 'retarget_geort_live',
        'revision': 1,
        'instances': {
            'hand': {
                'plugin': 'morla.xhand.hand',
                'parameters': {'side': 'right', 'retarget_backend': 'geort', 'geort_device': 'cpu'},
            }
        },
    })['instances'][0]

    # Preflight checks torch, not dex_retargeting, when retarget_backend='geort'.
    real_find_spec = importlib.util.find_spec
    monkeypatch.setattr(
        importlib.util,
        'find_spec',
        lambda name: None if name == 'dex_retargeting' else real_find_spec(name),
    )
    report = controller_availability('morla.xhand.retarget', right_geort)
    assert report['missing_dependencies'] == [] if real_find_spec('torch') is not None else 'torch' in report['missing_dependencies']
    assert 'dex_retargeting' not in report['missing_dependencies']

    pytest.importorskip('torch')
    controller = XHandRetargetController(right_geort)
    out = controller(landmarks(), [0] * 12, .01, {})
    assert len(out) == 12 and np.isfinite(out).all()
    for val, joint in zip(out, right_geort['joints']):
        lo, hi = joint['limits']
        assert lo - 1e-9 <= val <= hi + 1e-9

    # Left hand has no bundled GeoRT checkpoint yet -> explicit RetargetingUnavailable.
    left_geort = compile_system({
        'assembly_version': 1,
        'assembly_id': 'retarget_geort_left',
        'revision': 1,
        'instances': {
            'hand': {
                'plugin': 'morla.xhand.hand',
                'parameters': {'side': 'left', 'retarget_backend': 'geort'},
            }
        },
    })['instances'][0]
    with pytest.raises(RetargetingUnavailable, match="side='left'"):
        XHandRetargetController(left_geort)


@pytest.mark.parametrize('side', ['left', 'right'])
def test_xhand_causal_geort_bundled_both_sides_and_preflight(side, monkeypatch):
    import importlib.util

    hand = compile_system({
        'assembly_version': 1,
        'assembly_id': f'retarget_causal_geort_{side}',
        'revision': 1,
        'instances': {
            'hand': {
                'plugin': 'morla.xhand.hand',
                'parameters': {
                    'side': side,
                    'retarget_backend': 'causal_geort',
                    'geort_device': 'cpu',
                    'causal_geort_use_safety': True,
                    'causal_geort_thumb_remap': True,
                    'causal_geort_use_sightline': False,
                },
            }
        },
    })['instances'][0]

    real_find_spec = importlib.util.find_spec
    monkeypatch.setattr(
        importlib.util,
        'find_spec',
        lambda name: None if name == 'dex_retargeting' else real_find_spec(name),
    )
    report = controller_availability('morla.xhand.retarget', hand)
    assert report['missing_dependencies'] == [] if real_find_spec('torch') is not None else 'torch' in report['missing_dependencies']
    assert 'dex_retargeting' not in report['missing_dependencies']

    pytest.importorskip('torch')
    controller = XHandRetargetController(hand)
    assert controller.backend == 'causal_geort'
    raw = landmarks()
    out1 = controller(raw, [0] * 12, 1.0 / 84.0, {})
    assert len(out1) == 12 and np.isfinite(out1).all()
    for val, joint in zip(out1, hand['joints']):
        lo, hi = joint['limits']
        assert lo - 1e-9 <= val <= hi + 1e-9
    controller.reset()
    out2 = controller(raw, [0] * 12, 1.0 / 84.0, {})
    np.testing.assert_allclose(out2, out1, atol=1e-6)
