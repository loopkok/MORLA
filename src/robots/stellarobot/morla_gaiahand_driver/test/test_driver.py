from itertools import chain, repeat
from pathlib import Path
import sys
import time
from unittest.mock import Mock

import pytest

from morla_core.composition import compile_system, load_document
from morla_core.composition.diagnostics import CompilationError
from morla_core.plugins.conformance import exercise_fake_adapter
from morla_runtime import RuntimeSession
from morla_gaiahand_driver.adapter import create_adapter, GaiaHandAdapter
from morla_gaiahand_driver.constants import CANONICAL_JOINTS
from morla_gaiahand_driver.transport import GaiaHandTransport

CONFIG = Path(__file__).resolve().parents[1] / 'config'


def test_quest_and_real_probe(tmp_path, monkeypatch):
    monkeypatch.setitem(sys.modules, 'hand', None)
    assembly = load_document(CONFIG / 'assembly.dual.quest.fake.yaml')
    assert len(compile_system(assembly)['bindings']) == 2
    dep = load_document(CONFIG / 'deployment.dual.real.example.yaml')
    resolved = compile_system(assembly, dep)
    probe = RuntimeSession(resolved, resource_root=tmp_path).preflight()
    assert all('hand' in c['missing'] for c in probe['components'] if c['instance_id'].endswith('_hand'))
    dep['instances']['right_hand']['resources'] = dep['instances']['left_hand']['resources']
    with pytest.raises(CompilationError, match='resource collision'):
        compile_system(assembly, dep)


@pytest.mark.parametrize('index', [0, 1])
def test_fake_contract(dual, index):
    row = dual['instances'][index]
    exercise_fake_adapter(create_adapter(row, {}), row)
    fake = create_adapter(row, {})
    fake.configure({'session_id': 'test'})
    fake.activate()
    target = dict(mode='position', units=['rad'] * 16, names=list(reversed(CANONICAL_JOINTS)),
                  values=[1.] + [0.] * 15)
    fake.submit(target)
    assert fake.values == [0.] * 15 + [0.15]
    for invalid in (dict(names=target['names'][1:]), dict(names=['x'] * 16),
                    dict(mode='velocity'), dict(units=['deg'] * 16),
                    *(dict(values=[v] * 16) for v in [float('nan'), float('inf'), 10])):
        with pytest.raises(ValueError):
            fake.submit(dict(target, **invalid))
    for method in (fake.release, fake.stop):
        method()
        with pytest.raises(RuntimeError):
            fake.submit(target)
        assert fake.values[-1] == 0.15
        fake.activate()
    fake.close()


def packet(key):
    # Deliberately reverse both finger and motor order on the wire.
    def groups(offset):
        return {i: [offset + j / 100 for j in range(start, stop)]
                for i, start, stop in [(5, 13, 16), (4, 10, 13), (3, 7, 10),
                                       (2, 4, 7), (1, 0, 4)]}
    return {key: groups(0), key+2: groups(1)}


def device(key, detailed=True):
    sdk = Mock()
    sdk.get_joints_pos_vel.return_value = packet(key)
    sdk.get_motor_status.return_value = {
        i: dict(online=True, temp=i, bus_voltage=12., fsm_state=3, angle=90.) if detailed else True
        for i in range(16, 0, -1)}
    sdk.emergency_stop.return_value = False
    return sdk


def real_instance(row, mode='serial'):
    return dict(row, backend='real', resources=['serial:test'],
                parameters=dict(row['parameters'], port='/dev/serial/by-id/test', connection_mode=mode))


def wait_until(predicate):
    deadline = time.monotonic() + 2
    while not predicate():
        assert time.monotonic() < deadline
        time.sleep(.005)


@pytest.mark.parametrize('index, key', [(0, 4), (1, 3)])
def test_real_boundary(dual, index, key):
    row = real_instance(dual['instances'][index], 'slcan' if index else 'serial')
    sdk = device(key)
    now = [1000]
    clock = lambda: now[0]
    transport = GaiaHandTransport(row['parameters'], lambda *a, **kw: sdk, clock=clock)
    adapter = GaiaHandAdapter(row, {'clock': clock}, lambda p: transport)
    adapter.configure({})
    try:
        wait_until(lambda: adapter.health(clock())['ready'])
        assert adapter.prepare()
        sample = adapter.read(clock())
        assert sample['values'] == [i/100 for i in range(16)]
        assert sample['ports']['velocity']['values'] == [1+i/100 for i in range(16)]
        assert sample['ports']['motor_telemetry']['fields']['temp'] == list(range(1, 17))
        assert not adapter.health(501_000_000)['ready']
        for method in (adapter.activate, lambda: adapter.operate('home'), lambda: adapter.submit({})):
            with pytest.raises(RuntimeError):
                method()
        adapter.release()
        now[0] += 100_000_000
        wait_until(lambda: adapter.health(clock())['sample_ns'] == clock())
        assert adapter.read(clock())['ports']['motor_telemetry']['sample_ns'] == 1000
        assert sdk.get_motor_status.call_count == 1
        sdk.get_motor_status.return_value[4]['online'] = False
        now[0] += 150_000_000
        wait_until(lambda: not adapter.health(clock())['ready'])
        failed = adapter.health(clock())
        assert not failed['online'][3] and not failed['ports'] and 'values' not in failed
        assert adapter.thread.is_alive()
        adapter.stop()
    finally:
        adapter.close()
    for method in (sdk.move_joints_pos, sdk.enable_all_motors_broadcast, sdk.hand_zero, sdk.emergency_stop):
        method.assert_not_called()
    sdk.close.assert_called_once()


def test_missing_feedback(dual):
    params = real_instance(dual['instances'][0])['parameters']
    sdk = device(4)
    params['motor_status_timeout_s'] = .25
    transport = GaiaHandTransport(params, lambda *a, **kw: sdk)
    for error in (None, float('nan'), float('inf')):
        frame = packet(4)
        frame[6][2][0] = error
        sdk.get_joints_pos_vel.return_value = frame
        with pytest.raises(ValueError):
            transport.read()
    for frame in (None, {4: {}}, {4: [0.]*16, 6: [0.]*16}, packet(3),
                  {4: dict(packet(4)[4], **{'6': []}), 6: packet(4)[6]}):
        sdk.get_joints_pos_vel.return_value = frame
        with pytest.raises((TimeoutError, ValueError)):
            transport.read()
    frame = packet(4)
    frame[4][1].pop()
    frame[4][2].append(.3)
    sdk.get_joints_pos_vel.return_value = frame
    with pytest.raises(ValueError):
        transport.read()
    assert sdk.get_motor_status.call_args.kwargs['timeout'] == .25
    transport.close()
    with pytest.raises(ValueError):
        GaiaHandTransport(dict(params, port='/dev/ttyUSB0'))


def test_audit_nested_frame(monkeypatch, capsys):
    import json
    from morla_gaiahand_driver.audit import main
    sdk = device(4, detailed=False)
    sdk.get_joint_limits.return_value = {'thumb': {'JOINT1': [-.7, .7]}}
    monkeypatch.setitem(sys.modules, 'hand', Mock(create_hand=Mock(return_value=sdk)))
    monkeypatch.setattr(sys, 'argv', ['gaiahand_audit', '--side', 'left', '--port',
                        '/dev/serial/by-id/test', '--connection-mode', 'serial',
                        '--baudrate', '921600', '--has-main-board', '--samples', '1'])
    main()
    limits, sample = map(json.loads, capsys.readouterr().out.splitlines())
    assert limits['comparison']['thumb_joint_1']['delta'] == [0., 0.]
    assert sample['values'] == [i/100 for i in range(16)]
    assert sample['fields'] == {'online': [True]*16}
    sdk.close.assert_called_once()
    sdk.emergency_stop.assert_not_called()


def test_web_defaults_runtime_cleanup_and_recovery(tmp_path, monkeypatch):
    assembly = load_document(CONFIG / 'assembly.dual.fake.yaml')
    dep = {'instances': {side+'_hand': dict(backend='real', device_id=side,
            parameters={'port': '/dev/serial/by-id/'+side}) for side in ('left', 'right')}}
    resolved = compile_system(assembly, dep)
    assert {s['resource_key'] for s in resolved['device_sessions']} == {'serial:left', 'serial:right'}
    hands = {'left': device(4, False), 'right': device(3)}
    hands['left'].get_joints_pos_vel.side_effect = chain([TimeoutError(), None], repeat(packet(4)))
    hands['right'].get_motor_status.side_effect = chain([TimeoutError()], repeat(device(3).get_motor_status.return_value))
    def factory(model, side, **kwargs):
        assert model == 'gaia20' and kwargs['port'].endswith('/'+side)
        return hands[side]
    monkeypatch.setitem(sys.modules, 'hand', Mock(create_hand=factory))
    adapters = {r['instance_id']: create_adapter(r, {'clock': time.monotonic_ns})
                for r in resolved['instances']}
    runtime = RuntimeSession(resolved, adapters=adapters, resource_root=tmp_path)
    runtime.start()
    try:
        wait_until(lambda: all(a.health(time.monotonic_ns())['ready'] for a in adapters.values()))
        sample = adapters['left_hand'].read(time.monotonic_ns())
        assert sample['online'] == [True]*16 and 'motor_telemetry' not in sample['ports']
        assert hands['left'].get_joints_pos_vel.call_count > hands['left'].get_motor_status.call_count
        assert hands['right'].get_motor_status.call_count >= 2
    finally:
        result = runtime.stop()
    assert result['result']['errors'] == [] and runtime.status == 'STOPPED'
    for sdk in hands.values():
        sdk.close.assert_called_once()
        for method in (sdk.emergency_stop, sdk.enable_all_motors_broadcast, sdk.hand_zero, sdk.move_joints_pos):
            method.assert_not_called()
    dep['instances']['right_hand'].update(resource_key='serial:left',
                                          parameters={'port': '/dev/serial/by-id/left'})
    with pytest.raises(CompilationError, match='resource collision'):
        compile_system(assembly, dep)


def test_injected_factory_cannot_bypass_resource_validation(dual):
    row = real_instance(dual['instances'][0])
    factory = Mock()
    adapter = GaiaHandAdapter(dict(row, resources=['serial:other']), {'clock': time.monotonic_ns}, factory)
    with pytest.raises(ValueError, match='by-id basename'):
        adapter.configure({})
    factory.assert_not_called()


@pytest.fixture
def motion(dual, monkeypatch, tmp_path):
    import json
    monkeypatch.setattr(Path, 'home', lambda: tmp_path)
    row = real_instance(dual['instances'][1])
    record = dict(port=row['parameters']['port'], side='right', evidence='test',
                  enable_safe=True, stop_verified=True, watchdog_verified=True,
                  feedback_verified=True, signs=[-1]+[1]*15, offsets_rad=[0.]*16,
                  disabled_fsm=0, enabled_fsm=2, motor_firmware='test')
    path = tmp_path / '.config/morla/gaiahand20/test.json'
    path.parent.mkdir(parents=True)
    path.write_text(json.dumps(record))
    sdk = device(3, False)
    sdk.get_joints_pos_vel.return_value = {k: {i: [0.]*len(g) for i, g in groups.items()}
                                          for k, groups in packet(3).items()}
    limits = {}
    for joint in row['joints']:
        finger, number = joint['name'].split('_joint_')
        limits.setdefault(finger, {})['JOINT' + number] = joint['limits']
    sdk.get_joint_limits.return_value = limits
    state = [0]

    def status(motor_id, **kwargs):
        if motor_id is None:
            return sdk.get_motor_status.return_value
        return dict(online=True, motor_id=motor_id, error_code=0,
                    soft_version='test', fsm_state=state[0])

    def enable(value):
        state[0] = 2
        return 'enable_all_motors_broadcast_16'

    def stop():
        state[0] = 0
        return True

    sdk.get_motor_status.side_effect = status
    sdk.enable_all_motors_broadcast.side_effect = enable
    sdk.emergency_stop.side_effect = stop
    sdk.move_joints_pos.return_value = True
    adapter = GaiaHandAdapter(row, {'clock': time.monotonic_ns},
                              lambda params: GaiaHandTransport(params, lambda *a, **kw: sdk))
    adapter.configure({})
    try:
        wait_until(lambda: adapter.health(time.monotonic_ns())['ready'])
        yield adapter, sdk
    finally:
        adapter.close()


def test_motion_lifecycle(motion):
    adapter, sdk = motion
    adapter.prepare()
    sdk.enable_all_motors_broadcast.assert_not_called()
    adapter.activate()
    # Pre-enable hold seeds clamped current pose to overwrite stale targets while disabled.
    sdk.move_joints_pos.assert_called_once_with([0.]*16, speed=.8, use_broadcast=True)
    health = adapter.health(time.monotonic_ns())
    assert health['software_dispatch_authorized'] and health['motor_enabled_verified'] and health['physical_stop_verified']
    sdk.move_joints_pos.reset_mock()
    command = dict(names=list(reversed(CANONICAL_JOINTS)), mode='position',
                   units=['rad']*16, values=[0.]*15+[.5])
    adapter.submit(command)
    wait_until(lambda: sdk.move_joints_pos.called)
    assert sdk.move_joints_pos.call_args.args[0] == [-.15]+[0.]*15
    adapter.release()
    assert not adapter.health(time.monotonic_ns())['software_dispatch_authorized']
    with pytest.raises(RuntimeError, match='DISARMED'):
        adapter.submit(command)
    wait_until(lambda: sdk.move_joints_pos.call_count >= 2)
    assert sdk.move_joints_pos.call_args.args[0] == [-.15]+[0.]*15
    adapter.stop()
    sdk.emergency_stop.assert_called_once()
    assert not adapter.health(time.monotonic_ns())['motor_enabled_verified']
    # Simulate the hand resting at index_joint_2 = 0.2 rad and slightly noisy zero on activate().
    stopped_packet = packet(3)
    for k in stopped_packet[3]:
        stopped_packet[3][k] = [0.]*len(stopped_packet[3][k])
    stopped_packet[3][2][1] = .2
    stopped_packet[3][1][2] = -.004
    sdk.get_joints_pos_vel.return_value = stopped_packet
    wait_until(lambda: abs(adapter.health(time.monotonic_ns())['values'][5] - .2) < 1e-6)
    sdk.move_joints_pos.reset_mock()
    adapter.activate()
    time.sleep(.05)
    expected_hold = [0.]*5 + [.2] + [0.]*10
    sdk.move_joints_pos.assert_called_once_with(expected_hold, speed=.8, use_broadcast=True)
    with pytest.raises(RuntimeError, match='home'):
        adapter.operate('home')
    sdk.hand_zero.assert_not_called()


def test_delayed_enable_settle_and_timeout(motion):
    adapter, sdk = motion
    adapter.enable_settle_timeout_s = .5
    polls = [0]

    def delayed_status(motor_id, **kwargs):
        if motor_id is None:
            return sdk.get_motor_status.return_value
        if sdk.emergency_stop.called:
            return dict(online=True, motor_id=motor_id, error_code=0, soft_version='test', fsm_state=0)
        if motor_id == 1:
            polls[0] += 1
        return dict(online=True, motor_id=motor_id, error_code=0, soft_version='test',
                    fsm_state=2 if polls[0] >= 3 else 0)

    sdk.get_motor_status.side_effect = delayed_status
    adapter.activate()
    assert polls[0] >= 3 and adapter.health(time.monotonic_ns())['motor_enabled_verified']
    # Oversized negative feedback beyond tolerance still faults & stops safely.
    bad = packet(3)
    for k in bad[3]:
        bad[3][k] = [0.]*len(bad[3][k])
    bad[3][1][2] = -.05
    sdk.get_joints_pos_vel.return_value = bad
    wait_until(lambda: sdk.emergency_stop.called and not adapter.health(time.monotonic_ns())['ready'])


def test_enable_must_be_confirmed(motion):
    adapter, sdk = motion
    adapter.enable_settle_timeout_s = .12
    sdk.enable_all_motors_broadcast.side_effect = lambda enabled: 'enable_all_motors_broadcast_16'
    with pytest.raises(RuntimeError, match='state unconfirmed'):
        adapter.activate()
    sdk.emergency_stop.assert_called_once()
    assert not adapter.active


def test_feedback_fault_stops_motion(motion):
    adapter, sdk = motion
    adapter.activate()
    sdk.get_joints_pos_vel.return_value = None
    wait_until(lambda: sdk.emergency_stop.called)
    assert not adapter.active
    sdk.hand_zero.assert_not_called()


def test_failed_write_stops_motion(motion):
    adapter, sdk = motion
    adapter.activate()
    sdk.move_joints_pos.return_value = False
    adapter.submit(dict(names=CANONICAL_JOINTS, mode='position', units=['rad']*16, values=[.1]*16))
    wait_until(lambda: sdk.emergency_stop.called)
    assert not adapter.active
    sdk.hand_zero.assert_not_called()


def test_ambiguous_fsm_rejected(dual):
    from morla_gaiahand_driver.calibration import MotionCalibration
    params = real_instance(dual['instances'][1])['parameters']
    data = dict(port=params['port'], side='right', evidence='test',
                enable_safe=True, stop_verified=True, watchdog_verified=True,
                feedback_verified=True, signs=[1]*16, offsets_rad=[0.]*16,
                disabled_fsm=0, enabled_fsm=0, motor_firmware='v1.4.5')
    with pytest.raises(ValueError, match='Distinct'):
        MotionCalibration(data, params)


def test_stateless_fsm_flags_honest(dual, monkeypatch, tmp_path):
    import json
    monkeypatch.setattr(Path, 'home', lambda: tmp_path)
    row = real_instance(dual['instances'][1])
    record = dict(port=row['parameters']['port'], side='right', evidence='stateless-fw',
                  enable_safe=True, stop_verified=True, watchdog_verified=True,
                  feedback_verified=True, enable_state_feedback=False,
                  signs=[1]*16, offsets_rad=[0.]*16,
                  disabled_fsm=0, enabled_fsm=0, motor_firmware='test')
    path = tmp_path / '.config/morla/gaiahand20/test.json'
    path.parent.mkdir(parents=True)
    path.write_text(json.dumps(record))
    sdk = device(3, False)
    sdk.get_joints_pos_vel.return_value = {k: {i: [0.]*len(g) for i, g in groups.items()}
                                          for k, groups in packet(3).items()}
    limits = {}
    for joint in row['joints']:
        finger, number = joint['name'].split('_joint_')
        limits.setdefault(finger, {})['JOINT' + number] = joint['limits']
    sdk.get_joint_limits.return_value = limits
    sdk.get_motor_status.side_effect = lambda motor_id, **kwargs: (
        dict(online=True, motor_id=motor_id, error_code=0, soft_version='test', fsm_state=0)
        if motor_id is not None else sdk.get_motor_status.return_value)
    sdk.enable_all_motors_broadcast.return_value = 'enable_all_motors_broadcast_1'
    sdk.emergency_stop.return_value = True
    sdk.move_joints_pos.return_value = True
    adapter = GaiaHandAdapter(row, {'clock': time.monotonic_ns},
                              lambda p: GaiaHandTransport(p, lambda *a, **kw: sdk))
    adapter.configure({})
    try:
        wait_until(lambda: adapter.health(time.monotonic_ns())['ready'])
        adapter.activate()
        health = adapter.health(time.monotonic_ns())
        assert (health['software_dispatch_authorized']
                and not health['motor_enabled_verified']
                and not health['physical_stop_verified'])
    finally:
        adapter.close()


def test_stop_failure_is_latched(motion):
    adapter, sdk = motion
    adapter.activate()
    sdk.emergency_stop.return_value = False
    sdk.emergency_stop.side_effect = None
    with pytest.raises(RuntimeError, match='stop unconfirmed'):
        adapter.stop()
    assert not adapter.health(time.monotonic_ns())['ready']
    with pytest.raises(RuntimeError, match='inspection'):
        adapter.activate()
    # Simulate a confirmed retry for fixture cleanup.
    sdk.emergency_stop.side_effect = lambda: True
    sdk.get_motor_status.side_effect = lambda motor_id, **kwargs: (
        dict(online=True, motor_id=motor_id, error_code=0, soft_version='test', fsm_state=0)
        if motor_id is not None else sdk.get_motor_status.return_value)
    with pytest.raises(RuntimeError, match='stop unconfirmed'):
        adapter.stop()
    adapter._stop_error = None
