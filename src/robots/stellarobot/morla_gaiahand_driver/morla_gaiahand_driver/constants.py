"""Gaia20 SDK vector order. Hardware signs and offsets await bench validation."""
import math
from numbers import Real

CANONICAL_JOINTS = tuple(
    f'{finger}_joint_{i}'
    for finger in ('thumb', 'index', 'middle', 'ring', 'little')
    for i in range(1, 5 if finger == 'thumb' else 4)
)
FEEDBACK_KEYS = {'left': (4, 6), 'right': (3, 5)}


def vector(values):
    if len(values) != 16 or any(isinstance(v, bool) or not isinstance(v, Real)
                                or not math.isfinite(v) for v in values):
        raise ValueError('Expected 16 finite joint values')
    return list(map(float, values))


def ordered_target(target, joints, previous, step):
    names = target['names']
    if len(names) != 16 or set(names) != set(CANONICAL_JOINTS):
        raise ValueError('Expected each active joint exactly once')
    if target.get('mode') != 'position' or list(target.get('units', ())) != ['rad'] * 16:
        raise ValueError('Gaia20 requires position in rad')
    requested = dict(zip(names, vector(target['values'])))
    if not math.isfinite(step) or not 0 < step <= 0.5:
        raise ValueError('Invalid joint step')
    result = []
    for joint, old in zip(joints, vector(previous)):
        value = requested[joint['name']]
        if not joint['lower'] <= value <= joint['upper']:
            raise ValueError('Outside joint limits: ' + joint['name'])
        result.append(min(old + step, max(old - step, value)))
    return result
