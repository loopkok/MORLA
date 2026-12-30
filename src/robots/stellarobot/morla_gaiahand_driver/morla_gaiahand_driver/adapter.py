"""Independent single-hand instances. Motion requires per-device bench calibration."""
import time

from morla_runtime.adapters import FakeAdapter
from morla_runtime.cached_actuator import CachedActuatorAdapter

from .calibration import load_calibration
from .constants import CANONICAL_JOINTS, ordered_target


class FakeGaiaHand(FakeAdapter):
    def __init__(self, instance):
        super().__init__(instance)
        initial = instance['parameters'].get('initial_positions')
        if initial is not None:
            self.values = self._target(dict(names=CANONICAL_JOINTS, values=initial,
                                            mode='position', units=['rad'] * 16), initial)

    def read(self, now_ns):
        sample = super().read(now_ns)
        sample['ports']['motor_telemetry']['fields']['online'] = [self.configured] * 16
        sample.update(
            software_dispatch_authorized=bool(self.active),
            motor_enabled_verified=False,
            physical_stop_verified=False,
        )
        return sample

    def _target(self, target, previous):
        return ordered_target(target, self.instance['joints'], previous,
                              self.instance['parameters']['max_joint_step_rad'])

    def submit(self, command):
        if not self.active:
            raise RuntimeError('ADAPTER_DISARMED')
        values = self._target(command, self.values)
        return super().submit(dict(command, names=list(CANONICAL_JOINTS), values=values))

    def close(self):
        self.active = False
        super().close()


class GaiaHandAdapter(CachedActuatorAdapter):
    supports_watchdog = False
    activation_error = 'Gaia20 read-only: missing host bench calibration'
    enable_settle_timeout_s = 2.5
    stop_settle_timeout_s = 0.5
    stop_wait_s = 1.5

    def __init__(self, instance, context, transport_factory=None):
        super().__init__(instance, context, transport_factory)
        self.calibration = None
        self.enabled = False
        self._generation = 0
        self._checked_status = None
        self._stop_error = None

    def validate_configuration(self):
        params = self.parameters
        if not 1 <= params['rate_hz'] <= 100 or not 0 < params['max_sample_age_ms'] <= 500:
            raise ValueError('Invalid Gaia20 rate or feedback age')
        port_id = params.get('port', '').rsplit('/', 1)[-1]
        if not port_id or not {port_id, 'serial:' + port_id}.intersection(self.instance['resources']):
            raise ValueError('Gaia20 serial resource must match the by-id basename')

        if not 0 < params['move_speed'] <= 1 or not 0 < params['max_joint_step_rad'] <= 0.5:
            raise ValueError('Invalid Gaia20 motion parameters')
        self.calibration = load_calibration(params)

    def _check_limits(self):
        limits = self.transport.hand.get_joint_limits()
        for joint, sign, offset in zip(self.instance['joints'], self.calibration.signs,
                                       self.calibration.offsets):
            finger, number = joint['name'].split('_joint_')
            lo, hi = limits[finger]['JOINT' + number]
            bounds = sorted(sign * (value - offset) for value in joint['limits'])
            if not lo <= bounds[0] <= bounds[1] <= hi:
                raise ValueError('Calibrated range exceeds SDK limits: ' + joint['name'])

    def make_transport(self, parameters):
        from .transport import GaiaHandTransport
        return GaiaHandTransport(parameters, clock=self.clock)

    def _status_flags(self):
        cal = self.calibration
        state_verified = bool(cal and cal.enable_state_feedback)
        return {
            'software_dispatch_authorized': bool(self.active),
            'motor_enabled_verified': bool(self.enabled and state_verified and self._checked_status is not None),
            'physical_stop_verified': bool(state_verified and not self._stop_error),
        }

    def _clamped_positions(self, values):
        return [min(joint['upper'], max(joint['lower'], float(value)))
                for joint, value in zip(self.instance['joints'], values)]

    def _verify_state(self, enabled):
        cal = self.calibration
        state = cal.enabled_fsm if (enabled and cal.enable_state_feedback) else cal.disabled_fsm
        self.transport.verify_motors(state, cal.firmware)

    def _wait_verified_state(self, enabled, timeout_s, *, generation=None):
        deadline = time.monotonic() + timeout_s
        while True:
            if generation is not None:
                with self.lock:
                    if generation != self._generation or self.shutdown.is_set():
                        raise RuntimeError('Gaia20 activation cancelled')
            try:
                self._verify_state(enabled)
                return
            except RuntimeError:
                if time.monotonic() >= deadline:
                    raise
                time.sleep(0.05)

    def prepare(self):
        if self.calibration is None:
            return super().prepare()
        with self.io:
            if self.enabled:
                raise RuntimeError('Already enabled')
            self._poll()
            super().prepare()
            self._verify_state(False)
            self._check_limits()
            self.transport.prepare(self.parameters['smooth_level'])
        return True

    def activate(self):
        if self.calibration is None:
            raise RuntimeError(self.activation_error)
        with self.lock:
            generation = self._generation
        with self.io:
            if self._stop_error or self.shutdown.is_set():
                raise RuntimeError('Gaia20 requires inspection before restarting')
            try:
                self._poll()
                super().prepare()
                if not self.enabled:
                    self._verify_state(False)
                    self._check_limits()
                    self.transport.prepare(self.parameters['smooth_level'])
                    hold = self._clamped_positions(self.sample['values'])
                    # Overwrite any stale firmware setpoint before enabling torque.
                    self.transport.write(self.calibration.target(hold))
                    # A failed RPC can still have reached the motors.
                    self.enabled = True
                    self.transport.enable()
                    self._wait_verified_state(True, self.enable_settle_timeout_s, generation=generation)
                else:
                    hold = None
                self._checked_status = None
                self._poll()
                super().prepare()
                with self.lock:
                    if generation != self._generation or self.shutdown.is_set():
                        raise RuntimeError('Gaia20 activation cancelled')
                    self.pending = self.released = None
                    self.last_command = list(self.sample['values'] if hold is None else hold)
                    self.active = True
            except Exception:
                self._hard_stop()
                raise
        return True

    def submit(self, target):
        with self.lock:
            if not self.active or self.shutdown.is_set():
                raise RuntimeError('ADAPTER_DISARMED')
            if not self._fresh(self.sample, self.clock()):
                raise RuntimeError('Fresh feedback required')
            self.pending = ordered_target(target, self.instance['joints'], self.last_command,
                                          self.parameters['max_joint_step_rad'])
            self.released = None
        return {'accepted': True, 'completed': False, 'phase': 'queued'}

    def release_target(self):
        with self.lock:
            self.pending = None
            if self.enabled and self.last_command is not None:
                self.released = list(self.last_command)

    def release(self):
        with self.lock:
            self._generation += 1
            self.active = False
            self.pending = None
            if not self.enabled:
                return True
            if self._fresh(self.sample, self.clock()) and self.last_command is not None:
                self.released = list(self.last_command)
                return True
        return self.stop()

    def _clear_commands(self):
        with self.lock:
            self._generation += 1
            self.active = False
            self.pending = self.released = self.last_command = None

    def _hard_stop(self):
        # Caller holds the I/O lock. Never issue a zero target on cleanup.
        self._clear_commands()
        if self.enabled:
            try:
                self.transport.stop()
                self._wait_verified_state(False, self.stop_settle_timeout_s)
            except Exception as exc:
                self._stop_error = str(exc)
                raise
            self.enabled = False
            self._checked_status = None
        if self._stop_error:
            raise RuntimeError(self._stop_error)

    def stop(self):
        self._clear_commands()
        with self.io:
            self._hard_stop()
        return True

    def operate(self, operation):
        if operation == 'disable':
            return self.stop()
        if operation != 'home' or not self.calibration or not self.calibration.home_verified:
            raise RuntimeError('Gaia20 home requires separate bench verification')
        with self.io:
            with self.lock:
                if not self.active or not self._fresh(self.sample, self.clock()):
                    raise RuntimeError('Gaia20 home requires active, fresh feedback')
                self.pending = self.released = None
            try:
                self.transport.home()
                self._poll()
                super().prepare()
                with self.lock:
                    self.last_command = list(self.sample['values'])
            except Exception:
                self._hard_stop()
                raise
        return {'completed': False, 'phase': 'home_dispatched'}

    def _poll(self):
        frame = self.transport.read()
        fields = frame['fields']
        if not all(fields['online']):
            with self.lock:
                self.sample.update(ready=False, fault=True, reason='Motor offline',
                                   online=fields['online'], ports={}, **self._status_flags())
            return
        if self.enabled and frame['status_ns'] != self._checked_status:
            self._verify_state(True)
            self._checked_status = frame['status_ns']
            frame = self.transport.read()
            fields = frame['fields']
            if not all(fields['online']):
                with self.lock:
                    self.sample.update(ready=False, fault=True, reason='Motor offline',
                                       online=fields['online'], ports={}, **self._status_flags())
                return
        if self.calibration:
            frame['values'] = self.calibration.positions(frame['values'])
            frame['velocity'] = self.calibration.velocities(frame['velocity'])
            tol = self.calibration.feedback_tolerance_rad
            for joint, value in zip(self.instance['joints'], frame['values']):
                if not joint['lower'] - tol <= value <= joint['upper'] + tol:
                    raise ValueError('Feedback outside joint limits: ' + joint['name'])
        stamp = frame['sample_ns']
        meta = dict(sample_ns=stamp, received_ns=stamp, source='hardware',
                    measured=True, synthetic=False, valid=True)
        ports = {
            'position': dict(meta, values=frame['values'], unit='rad'),
            'velocity': dict(meta, values=frame['velocity'], unit='rad/s'),
        }
        # Online-only reports cannot populate the fixed named_fields_v1 schema.
        if 'temp' in fields:
            ports['motor_telemetry'] = dict(meta, sample_ns=frame['status_ns'],
                                            received_ns=frame['status_ns'], fields=fields)
        with self.lock:
            self.sample = dict(meta, ready=True, values=frame['values'], ports=ports,
                               online=fields['online'], status_ns=frame['status_ns'],
                               **self._status_flags())

    def _cycle(self):
        if self.enabled and not self.health(self.clock())['ready']:
            raise RuntimeError('Gaia20 feedback expired')
        self._poll()
        if not self.enabled:
            return
        with self.lock:
            if not self._fresh(self.sample, self.clock()):
                raise RuntimeError('Gaia20 feedback unavailable')
            target = self.pending if self.pending is not None else self.released
            self.pending = None
            if target is None:
                return
            # A command may arrive while the SDK call is in progress. Bound it
            # against the target now being sent, never an older measurement.
            self.last_command = target
        self.transport.write(self.calibration.target(target))

    def _run(self):
        period = 1 / self.parameters['rate_hz']
        while not self.shutdown.is_set():
            start = time.monotonic()
            with self.io:
                try:
                    self._cycle()
                except Exception as exc:
                    with self.lock:
                        self.sample.update(ready=False, fault=True, reason=str(exc), ports={})
                    if self.enabled:
                        try:
                            self._hard_stop()
                        except Exception as stop_error:
                            with self.lock:
                                self.sample['stop_error'] = str(stop_error)
                            return
            self.shutdown.wait(max(0, period - (time.monotonic() - start)))

    def _fresh(self, sample, now_ns):
        return (sample.get('ready') and not self._stop_error
                and 0 <= now_ns - sample['sample_ns'] <= self.parameters['max_sample_age_ms'] * 1e6
                and 0 <= now_ns - sample.get('status_ns', 0) <= 500_000_000)

    def health(self, now_ns):
        result = super().health(now_ns)
        with self.lock:
            result.update(self._status_flags())
        if not self._fresh(result, now_ns):
            result.update(ready=False, valid=False, ports={})
            result.pop('values', None)
        return result

    def close(self):
        self.shutdown.set()
        self._clear_commands()
        if self.thread is not None:
            self.thread.join(timeout=2)
            if self.thread.is_alive():
                raise TimeoutError('Gaia20 worker did not exit')
        if self.transport is not None:
            try:
                self.stop()
            finally:
                self.transport.close()


def create_adapter(instance, context):
    if tuple(j['name'] for j in instance['joints']) != CANONICAL_JOINTS:
        raise ValueError('Gaia20 joint contract mismatch')
    if instance['backend'] == 'fake':
        return FakeGaiaHand(instance)
    if instance['backend'] == 'real':
        return GaiaHandAdapter(instance, context)
    raise ValueError('Unsupported Gaia20 backend')
