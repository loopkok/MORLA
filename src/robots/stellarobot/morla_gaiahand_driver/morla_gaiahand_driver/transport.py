"""HandSDK boundary. Import the binary only on explicit real open."""
import re
import time
from copy import deepcopy

from .constants import FEEDBACK_KEYS, vector


def _joint_vector(groups):
    """HandSDK 1.1.1 groups both position and velocity by 1-based finger ID."""
    if not isinstance(groups, dict) or set(groups) != set(range(1, 6)):
        raise ValueError('Expected finger IDs 1..5')
    values = []
    for finger, width in enumerate((4, 3, 3, 3, 3), 1):
        group = groups[finger]
        if not isinstance(group, (list, tuple)) or len(group) != width:
            raise ValueError(f'Expected {width} values for finger {finger}')
        values.extend(group)
    return vector(values)


def _motor_fields(status):
    if not isinstance(status, dict) or set(status) != set(range(1, 17)):
        raise ValueError('Expected motor IDs 1..16')
    rows = [status[i] for i in range(1, 17)]
    online = [row.get('online') if isinstance(row, dict) else row for row in rows]
    if any(type(value) is not bool for value in online):
        raise ValueError('Expected boolean motor online flags')
    fields = {'online': online}
    if not all(online) or any(isinstance(row, bool) for row in rows):
        return fields
    for key in ('temp', 'bus_voltage'):
        fields[key] = vector([row.get(key) for row in rows])
    states = vector([row.get('fsm_state') for row in rows])
    if any(not s.is_integer() or not -32768 <= s <= 32767 for s in states):
        raise ValueError('Invalid motor FSM state')
    fields['fsm_state'] = list(map(int, states))
    return fields


class GaiaHandTransport:
    def __init__(self, parameters, factory=None, *, clock=time.monotonic_ns):
        self.clock = clock
        self._status_timeout = parameters.get('motor_status_timeout_s', 0.1)
        if not 0 < self._status_timeout <= 0.4:
            raise ValueError('Invalid motor status timeout')
        self._fields = None
        self._next_status_ns = 0
        self._status_ns = 0
        self.speed = parameters.get('move_speed', 0.8)
        self.side = parameters['side']
        self.keys = FEEDBACK_KEYS[self.side]
        port = parameters.get('port', '')
        if not re.fullmatch(r'/dev/serial/by-id/[A-Za-z0-9_-][\w.:-]*', port) or 'REPLACE' in port:
            raise ValueError('Explicit /dev/serial/by-id device required')
        options = dict(port=port, has_main_board=parameters['has_main_board'])
        if parameters['connection_mode'] == 'slcan' and options['has_main_board']:
            options.update(use_slcan=True)
            for key in ('slcan_tty_baudrate', 'slcan_arbitration_bitrate', 'slcan_data_bitrate'):
                options[key] = parameters[key]
        elif parameters['connection_mode'] == 'serial':
            options['baudrate'] = parameters['baudrate']
        else:
            raise ValueError('Expected serial or main-board SLCAN')
        if factory is None:
            from hand import create_hand
            factory = create_hand
        self.hand = factory('gaia20', self.side, **options)
        try:
            if self.hand.connect() is False or not self.hand.is_connected():
                raise ConnectionError('Gaia20 connection failed')
        except Exception:
            self.close()
            raise

    def read(self):
        if not self.hand.is_connected():
            self._fields = None
            raise ConnectionError('Gaia20 disconnected')
        # Keep calls serialized until the vendor confirms thread safety. Never
        # stamp the slow channel with the time of a later position sample.
        now = self.clock()
        if now >= self._next_status_ns:
            self._fields = None
            try:
                status = self.hand.get_motor_status(motor_id=None, sync=True, timeout=self._status_timeout)
            finally:
                # Leave time for position reads even after a slow status RPC.
                self._next_status_ns = max(now + 250_000_000, self.clock() + 50_000_000)
            self._fields = _motor_fields(status)
            self._status_ns = now
        if self._fields is None or self.clock() - self._status_ns > 500_000_000:
            raise TimeoutError('No fresh motor status')
        stamp = self.clock()
        frame = self.hand.get_joints_pos_vel(timeout=0.05)
        pos, vel = self.keys
        if not isinstance(frame, dict) or pos not in frame or vel not in frame:
            raise TimeoutError('Missing position/velocity frame')
        return dict(values=_joint_vector(frame[pos]), velocity=_joint_vector(frame[vel]),
                    sample_ns=stamp, status_ns=self._status_ns, fields=deepcopy(self._fields))

    def verify_motors(self, state, firmware):
        # The broadcast status API returns only online flags on HandSDK 1.1.1.
        for motor_id in range(1, 17):
            row = self.hand.get_motor_status(motor_id=motor_id, sync=True, timeout=0.05)
            if (not isinstance(row, dict) or row.get('motor_id') != motor_id
                    or row.get('online') is not True or row.get('error_code') != 0
                    or row.get('soft_version') != firmware or row.get('fsm_state') != state):
                raise RuntimeError(f'Gaia20 motor {motor_id} state unconfirmed')

    def prepare(self, level):
        if not self.hand.is_joint_limit_enabled():
            raise RuntimeError('Gaia20 SDK joint limits disabled')
        if not self.hand.config_pos_lpf_lv(device_id=255, level=level):
            raise RuntimeError('Gaia20 LPF configuration failed')

    def enable(self):
        result = self.hand.enable_all_motors_broadcast(True)
        # HandSDK 1.1.1 can return a queued command ID. The adapter must
        # independently verify all motors before accepting a target.
        if result is not True and not (isinstance(result, str) and
                                       re.fullmatch(r'enable_all_motors_broadcast_\d+', result)):
            raise RuntimeError('Gaia20 enable failed')

    def write(self, values):
        if self.hand.move_joints_pos(vector(values), speed=self.speed, use_broadcast=True) is not True:
            raise RuntimeError('Gaia20 position command failed')

    def stop(self):
        if self.hand.emergency_stop() is not True:
            raise RuntimeError('Gaia20 emergency stop unconfirmed')

    def home(self):
        if self.hand.hand_zero() is not True:
            raise RuntimeError('Gaia20 home command failed')

    def close(self):
        self.hand.close()
