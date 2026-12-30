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
    from morla_core.composition import compile_system, load_document
    from morla_web_manager.composable_api import create_app

    cfg_dir = Path(__file__).resolve().parents[1] / 'config'
    with TestClient(create_app(tmp_path / 'store', resource_root=tmp_path / 'locks')) as client:
        plugins = client.get('/api/v2/components').json()['components']
        assert any(p['plugin_id'] == 'morla.stellarobot.gaiahand20' for p in plugins)
        listed = {row['id'] for row in client.get('/api/v2/templates').json()}
        assert {
            'gaiahand-dual-fake',
            'gaiahand-dual-quest-fake',
            'gaiahand-right-quest-sim',
            'gaiahand-right-quest-real',
        }.issubset(listed)
        for key in ('gaiahand-dual-fake', 'gaiahand-dual-quest-fake'):
            response = client.get('/api/v2/templates/' + key)
            assert response.status_code == 200, response.text
            payload = response.json()
            assert payload['instances']['left_hand']['parameters']['side'] == 'left'
            bindings = payload.get('bindings', [])
            if key == 'gaiahand-dual-quest-fake':
                assert bindings
            assert all(isinstance(b.get('parameters'), dict) for b in bindings)

        sim_resp = client.get('/api/v2/templates/gaiahand-right-quest-sim')
        assert sim_resp.status_code == 200, sim_resp.text
        sim_doc = sim_resp.json()
        assert sim_doc['instances']['right_hand']['backend'] == 'sim'
        assert sim_doc['instances']['quest']['parameters']['side'] == 'right'
        assert sim_doc['capture']['images'] == {'scene': 'scene_camera.rgb'}
        assert all(isinstance(b.get('parameters'), dict) for b in sim_doc['bindings'])

        real_resp = client.get('/api/v2/templates/gaiahand-right-quest-real')
        assert real_resp.status_code == 200, real_resp.text
        real_doc = real_resp.json()
        assert real_doc['instances']['right_hand']['backend'] == 'real'
        assert real_doc['instances']['right_hand']['parameters']['connection_mode'] == 'slcan'
        assert real_doc['instances']['quest']['backend'] == 'real'
        assert all(isinstance(b.get('parameters'), dict) for b in real_doc['bindings'])
        real_dep = load_document(cfg_dir / 'deployment.right.quest.real.yaml')
        real_resolved = compile_system(real_doc, real_dep)
        assert real_resolved['feature_contract']['action_dim'] == 16
        assert any('serial:usb-ElmueSoft__netcult.ch_elmue__CANable_2.5_Slcan_2053337C51435015-if00'
                   in s['resources'] for s in real_resolved['device_sessions'])

        # Strip camera when testing headless Web sim session start/retargeting.
        sim_headless = deepcopy(sim_doc)
        sim_headless['instances'].pop('scene_camera')
        sim_headless['capture']['images'] = {}
        sim_headless['mounts'] = [m for m in sim_headless['mounts'] if not m['child'].startswith('scene_camera.')]
        saved = client.post('/api/v2/assemblies', json={'assembly': sim_headless, 'expected_revision': 0})
        assert saved.status_code == 200, saved.text
        resolved = saved.json()['resolved']
        assert resolved['feature_contract']['action_dim'] == 16

        mujoco = pytest.importorskip('mujoco')
        del mujoco
        from morla_runtime.composable_scene import build_scene
        assert 'scene_camera__rgb' in build_scene(compile_system(sim_doc))['xml']


def test_web_right_quest_sim_runtime(tmp_path):
    pytest.importorskip('fastapi')
    pytest.importorskip('mujoco')
    pytest.importorskip('torch')
    pytest.importorskip('dex_retargeting')
    from fastapi.testclient import TestClient
    from morla_input.adapters.normalized import InputStream
    from morla_web_manager.composable_api import create_app

    points = np.zeros((21, 3))
    for finger in range(5):
        for k in range(4):
            points[1 + finger * 4 + k] = [
                (finger - 2) * .022,
                -k * .02,
                (.04 if finger == 0 else .09),
            ]
    with TestClient(create_app(tmp_path / 'store', resource_root=tmp_path / 'locks')) as client:
        sim_doc = client.get('/api/v2/templates/gaiahand-right-quest-sim').json()
        sim_headless = deepcopy(sim_doc)
        sim_headless['instances'].pop('scene_camera')
        sim_headless['capture']['images'] = {}
        sim_headless['mounts'] = [m for m in sim_headless['mounts'] if not m['child'].startswith('scene_camera.')]
        saved = client.post('/api/v2/assemblies', json={'assembly': sim_headless, 'expected_revision': 0})
        assert saved.status_code == 200, saved.text
        resolved = saved.json()['resolved']
        started = client.post('/api/v2/sessions', json={
            'assembly_id': sim_headless['assembly_id'],
            'revision': 1,
            'assembly_hash': resolved['assembly_hash'],
            'request_id': 'start-right-sim',
        })
        assert started.status_code == 200, started.text
        sid = started.json()['session_id']
        for op in ('prepare', 'activate'):
            reply = client.post(f'/api/v2/sessions/{sid}/operations', json={'operation': op, 'request_id': op})
            assert reply.status_code == 200, reply.text
            for _ in range(200):
                if reply.json()['status'] != 'RUNNING':
                    break
                time.sleep(0.01)
                reply = client.get(f'/api/v2/sessions/{sid}/operations/{op}')
            assert reply.json()['status'] == 'SUCCEEDED', reply.text
        svc = client.app.state.composable
        svc.operator.device_activated()
        source = InputStream('quest')
        source.reconnect()
        frame = source.accept({'right_landmarks': points.tolist(), 'right_hold': True},
                              1, epoch=source.epoch, input_basis_id='unity_left_handed_v1')
        ingested = svc.ingest_frame(sid, frame)
        assert ingested['accepted'], ingested
        for _ in range(100):
            if np.max(np.abs(svc.session.adapters['right_hand'].read(svc.clock())['values'])) > 0.05:
                break
            time.sleep(0.01)
        assert np.max(np.abs(svc.session.adapters['right_hand'].read(svc.clock())['values'])) > 0.05
        stop = client.post(f'/api/v2/sessions/{sid}/operations', json={'operation': 'stop', 'request_id': 'stop'})
        assert stop.status_code == 200, stop.text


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
