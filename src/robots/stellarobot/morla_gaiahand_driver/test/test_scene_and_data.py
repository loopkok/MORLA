from copy import deepcopy
from pathlib import Path
import time

import numpy as np
import pytest

from morla_gaiahand_driver.adapter import create_adapter
from morla_runtime import RuntimeSession
from morla_runtime.sim_mujoco import MujocoDeviceSession


def test_mimic_scene(dual, tmp_path):
    pytest.importorskip('mujoco')
    resolved = deepcopy(dual)
    for row in resolved['instances']:
        row['backend'] = 'sim'
    scene = MujocoDeviceSession(RuntimeSession(resolved, resource_root=tmp_path))
    scene.mode = 'kinematic'
    try:
        scene.configure()
        assert (scene.model.njnt, scene.model.nu, scene.model.neq) == (40, 32, 8)
        scene.activate('left_hand')
        scene.submit('left_hand', {'values': [0.]*6 + [.45] + [0.]*9})
        for _ in range(100):
            if scene.data.joint('left_hand__left_index_joint_4').qpos[0] == .45:
                break
            time.sleep(.005)
        assert scene.data.joint('left_hand__left_index_joint_4').qpos[0] == .45
        assert scene.data.joint('right_hand__right_index_joint_4').qpos[0] == 0
    finally:
        scene.close()


def test_capture(dual, tmp_path):
    h5py = pytest.importorskip('h5py')
    pq = pytest.importorskip('pyarrow.parquet')
    from morla_data_collect.composable_recorder import ComposableRecorder
    from morla_data_collect.pipeline.align_data import align_episode
    from morla_data_collect.pipeline.validate_data import validate_episode
    from morla_data_collect.pipeline.convert_to_lerobot import convert_session

    recorder = ComposableRecorder(dual['capture_schema'], str(tmp_path / 'raw'))
    episode = Path(recorder.start('gaia20'))
    for n, row in enumerate(dual['instances']):
        adapter = create_adapter(row, {})
        adapter.configure({'session_id': 'test'})
        adapter.activate()
        prefix = row['instance_id'] + '__'
        for frame in range(91):
            stamp = 1700000000. + frame / 30
            values = [.001 * frame * (n+1)] + [0.] * 15
            adapter.submit(dict(mode='position', names=[j['name'] for j in row['joints']],
                                values=values, units=['rad'] * 16))
            sample = adapter.read(frame)['ports']
            recorder.append_stream(prefix+'position', sample['position']['values'], stamp,
                                   provenance=dict(source='fake', synthetic=True, measured=False, valid=True))
            recorder.append_stream(prefix+'position_target', values, stamp)
            recorder.append_sensor(prefix+'motor_telemetry', dict(sample['motor_telemetry']['fields'], valid=True), stamp)
        adapter.close()
    recorder.stop()
    with h5py.File(episode / 'robot_data.h5') as raw:
        for side in ('left', 'right'):
            group = raw[f'sensors/{side}_hand__motor_telemetry']
            assert group.attrs['codec'] == 'named_fields_v1'
            assert group['temp'].shape == (91, 16) and group['temp'].attrs['unit'] == 'degC'
            assert group['online'].dtype == np.bool_ and group['fsm_state'].dtype == np.int16
    align_episode(episode, log=lambda _: None)
    report = validate_episode(str(episode), min_duration_s=0, require_aligned=True)
    assert report.status != 'fail', report.issues
    with h5py.File(episode / 'aligned_data.h5') as aligned:
        state, action = aligned['observation/state'][:], aligned['action'][:]
        assert state.shape == action.shape == (91, 32)
        np.testing.assert_allclose(state[-1, [0, 16]], [.09, .18], atol=.001)
    export = tmp_path / 'export'
    convert_session(str(episode.parent), str(export), robot_type='gaiahand20_dual', log=lambda _: None)
    table = pq.read_table(next((export / 'data').rglob('*.parquet')))
    np.testing.assert_array_equal(table['action'].to_pylist(), action)


def test_web_presets(tmp_path):
    pytest.importorskip('fastapi')
    from fastapi.testclient import TestClient
    from morla_web_manager.composable_api import create_app
    with TestClient(create_app(tmp_path / 'store', resource_root=tmp_path / 'locks')) as client:
        plugins = client.get('/api/v2/components').json()['components']
        assert any(p['plugin_id'] == 'morla.stellarobot.gaiahand20' for p in plugins)
        for key in ('gaiahand-dual-fake', 'gaiahand-dual-quest-fake'):
            response = client.get('/api/v2/templates/' + key)
            assert response.status_code == 200, response.text
            assert response.json()['instances']['left_hand']['parameters']['side'] == 'left'


def test_arm_mount_and_physics():
    mj = pytest.importorskip('mujoco')
    from morla_core.composition import compile_system, load_document
    from morla_runtime.composable_scene import build_scene
    assembly = load_document(Path(__file__).resolve().parents[1] / 'config/assembly.dual.sim.yaml')
    assembly['instances']['arm'] = dict(plugin='morla.nero.arm', backend='sim')
    assembly['mounts'][0].update(parent='arm.flange', transform=[0, 0, .01, 0, 0, 0, 1])
    scene = build_scene(compile_system(assembly))
    model = mj.MjModel.from_xml_string(scene['xml'])
    parent = model.body('left_hand__mount').parentid[0]
    assert model.body(parent).name.startswith('arm__')
    data = mj.MjData(model)
    data.ctrl[model.actuator('right_hand__right_middle_joint_3_servo').id] = .45
    mj.mj_step(model, data, nstep=500)
    assert np.isfinite(data.qpos).all()
    assert data.joint('right_hand__right_middle_joint_4').qpos[0] == pytest.approx(.45, abs=.04)
