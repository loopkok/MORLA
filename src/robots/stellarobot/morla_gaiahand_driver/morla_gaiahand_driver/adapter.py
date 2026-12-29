"""Independent single-hand instances. Real motion remains gated pending M1."""
import time

from morla_runtime.adapters import FakeAdapter
from morla_runtime.cached_actuator import CachedActuatorAdapter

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
    activation_error = 'Gaia20 read-only: motor direction, enable, stop and watchdog unverified'

    def validate_configuration(self):
        params = self.parameters
        if not 1 <= params['rate_hz'] <= 100 or not 0 < params['max_sample_age_ms'] <= 500:
            raise ValueError('Invalid Gaia20 rate or feedback age')
        port_id = params.get('port', '').rsplit('/', 1)[-1]
        if not port_id or not {port_id, 'serial:' + port_id}.intersection(self.instance['resources']):
            raise ValueError('Gaia20 serial resource must match the by-id basename')

    def make_transport(self, parameters):
        from .transport import GaiaHandTransport
        return GaiaHandTransport(parameters, clock=self.clock)

    def activate(self):
        raise RuntimeError(self.activation_error)

    def submit(self, target):
        raise RuntimeError('ADAPTER_DISARMED')

    def operate(self, operation):
        raise RuntimeError(self.activation_error)

    def release(self):
        # A read-only session has never enabled the hand. Never queue a hold.
        return True

    def stop(self):
        # Runtime invokes stop during normal cleanup as well as disarm/reset.
        # This read-only adapter has no motor authority or pending writes.
        return True

    def _poll(self):
        with self.io:
            frame = self.transport.read()
        fields = frame['fields']
        if not all(fields['online']):
            with self.lock:
                self.sample.update(ready=False, fault=True, reason='Motor offline',
                                   online=fields['online'], ports={})
            return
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
                               online=fields['online'], status_ns=frame['status_ns'])

    def _run(self):
        period = 1 / self.parameters['rate_hz']
        while not self.shutdown.is_set():
            start = time.monotonic()
            try:
                self._poll()
            except Exception as exc:
                with self.lock:
                    self.sample.update(ready=False, fault=True, reason=str(exc), ports={})
            self.shutdown.wait(max(0, period - (time.monotonic() - start)))

    def health(self, now_ns):
        result = super().health(now_ns)
        if (now_ns - result['sample_ns'] > self.parameters['max_sample_age_ms'] * 1e6
                or now_ns - result.get('status_ns', 0) > 500_000_000):
            result['ready'] = False
        if not result['ready']:
            result.update(valid=False, ports={})
            result.pop('values', None)
        return result


def create_adapter(instance, context):
    if tuple(j['name'] for j in instance['joints']) != CANONICAL_JOINTS:
        raise ValueError('Gaia20 joint contract mismatch')
    if instance['backend'] == 'fake':
        return FakeGaiaHand(instance)
    if instance['backend'] == 'real':
        return GaiaHandAdapter(instance, context)
    raise ValueError('Unsupported Gaia20 backend')
