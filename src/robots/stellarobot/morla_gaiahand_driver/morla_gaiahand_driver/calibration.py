"""Motion authorization is local to the robot host and the physical port."""
import json
import math
from numbers import Real
from pathlib import Path

from .constants import vector


class MotionCalibration:
    def __init__(self, data, params):
        if data.get('port') != params['port'] or data.get('side') != params['side']:
            raise ValueError('Gaia20 calibration does not match device')
        if not isinstance(data.get('evidence'), str) or not data['evidence'].strip():
            raise ValueError('Gaia20 bench evidence required')
        for check in ('enable_safe', 'stop_verified', 'watchdog_verified', 'feedback_verified'):
            if data.get(check) is not True:
                raise ValueError('Gaia20 missing bench verification: ' + check)
        self.signs = vector(data['signs'])
        self.offsets = vector(data['offsets_rad'])
        if any(s not in (-1, 1) for s in self.signs):
            raise ValueError('Expected joint signs +/-1')
        self.enable_state_feedback = data.get('enable_state_feedback', True)
        if type(self.enable_state_feedback) is not bool:
            raise ValueError('Expected boolean enable_state_feedback')
        self.enabled_fsm = data['enabled_fsm']
        self.disabled_fsm = data['disabled_fsm']
        if type(self.enabled_fsm) is not int or type(self.disabled_fsm) is not int:
            raise ValueError('Integer enabled and disabled FSM values required')
        if self.enable_state_feedback and self.enabled_fsm == self.disabled_fsm:
            raise ValueError('Distinct measured enabled and disabled FSM values required')
        if not self.enable_state_feedback and self.enabled_fsm != self.disabled_fsm:
            raise ValueError('Stateless FSM calibration requires matching idle/enabled FSM values')
        tolerance = data.get('feedback_tolerance_rad', 0.02)
        if (isinstance(tolerance, bool) or not isinstance(tolerance, Real)
                or not math.isfinite(tolerance) or not 0 <= tolerance <= 0.1):
            raise ValueError('Invalid feedback_tolerance_rad')
        self.feedback_tolerance_rad = float(tolerance)
        self.firmware = data['motor_firmware']
        if not isinstance(self.firmware, str) or not self.firmware.strip():
            raise ValueError('Missing measured motor firmware')
        self.home_verified = data.get('home_verified') is True

    def positions(self, values):
        return [s * v + offset for s, v, offset in zip(self.signs, values, self.offsets)]

    def velocities(self, values):
        return [s * v for s, v in zip(self.signs, values)]

    def target(self, values):
        return [s * (v - offset) for s, v, offset in zip(self.signs, values, self.offsets)]


def load_calibration(params):
    port = Path(params['port'])
    path = Path.home() / '.config/morla/gaiahand20' / (port.name + '.json')
    try:
        data = json.loads(path.read_text())
    except FileNotFoundError:
        return None
    return MotionCalibration(data, params)
