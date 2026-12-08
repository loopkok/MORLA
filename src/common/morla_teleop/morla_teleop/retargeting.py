"""Selected-only retargeting bridges reuse existing calibrated hand pipelines.

No ROS node, motor, or vendor SDK is imported during catalogue discovery. Building
one of these bridges is an explicit preflight/selection action and may require
installed dex-retargeting or Wuji SDK and installed robot model assets.
"""
from __future__ import annotations
import importlib.metadata
import importlib.util
import numpy as np

class RetargetingUnavailable(RuntimeError):
    pass



def _landmarks(value):
    points=np.asarray(value,dtype=np.float64)
    if points.shape==(63,):points=points.reshape(21,3)
    if points.shape!=(21,3) or not np.isfinite(points).all():raise ValueError('retargeting requires exactly 21 finite xyz hand landmarks')
    return points.copy()


def _joint_names(instance):
    names=[joint['name'] for joint in instance['joints']]
    if len(names)!=len(set(names)):raise ValueError('ambiguous canonical hand joints')
    return names


def _bounded(instance,names,values):
    values=np.asarray(values,dtype=float)
    if values.shape!=(len(names),) or not np.isfinite(values).all():raise ValueError('retargeting returned invalid joint values')
    joints={joint['name']:joint for joint in instance['joints']}
    limits=[joints[name].get('limits',[joints[name].get('lower'),joints[name].get('upper')]) for name in names]
    if any(len(pair)!=2 or pair[0] is None or pair[1] is None for pair in limits):raise ValueError('retargeting requires explicit per-joint limits')
    return np.clip(values,[pair[0] for pair in limits],[pair[1] for pair in limits]).tolist()


def _hand_input_basis(parameters,instance_parameters):
    """Resolve this hand's Unity -> hand-frame matrix, binding first."""
    value=parameters.get('input_basis',instance_parameters.get('input_basis'))
    if value is None:return None
    from morla_core.coordinates import validate_basis_change
    return validate_basis_change(np.asarray(value,dtype=float).reshape(3,3))


def _controller_entries(group, plugin_id):
    matches = [entry for entry in importlib.metadata.entry_points(group=group) if entry.name == plugin_id]
    if matches:
        return matches
    import json
    from morla_core.resource_locator import ResourceLookupError, morla_source_root
    try:
        source = morla_source_root() / 'src' / 'robots'
    except ResourceLookupError:
        return []
    for manifest in sorted(source.glob('*/*/controller_entry_points.json')):
        target = json.loads(manifest.read_text()).get(group, {}).get(plugin_id)
        if target:
            matches.append(importlib.metadata.EntryPoint(plugin_id, target, group))
    return matches


def install_controller_plugin(registry, plugin_id, context=None):
    """Load a selected registered factory, never a path supplied by a binding."""
    candidates = _controller_entries('morla.controllers', plugin_id)
    if len(candidates) != 1:
        raise RetargetingUnavailable('Selected controller is missing or ambiguous: ' + plugin_id)
    controller = candidates[0].load()(context or {})
    if not callable(controller):
        raise RetargetingUnavailable('Installed controller factory did not return callable')
    registry.register(plugin_id, controller)
    return controller


def controller_availability(plugin_id, instance):
    matches = _controller_entries('morla.controllers', plugin_id)
    if len(matches) != 1:
        return {'controller': plugin_id, 'available': False, 'reason': 'missing or ambiguous installed controller'}
    checks = _controller_entries('morla.controller_dependencies', plugin_id)
    if len(checks) != 1:
        return {'controller': plugin_id, 'available': not checks,
                'reason': 'ambiguous dependency probe' if checks else None}
    missing = [name for name in checks[0].load()(instance) if importlib.util.find_spec(name) is None]
    return {'controller': plugin_id, 'available': not missing,
            'missing_dependencies': missing, 'configuration_probe_performed': False}


def install_retargeting(registry, instance):
    """Compatibility entry point used by callers that pass a hand instance."""
    from morla_core.plugins.registry import default_catalog
    selected = [row['plugin_id'] for row in default_catalog().list()
                if row['kind'] == 'controller'
                and instance['plugin_id'] in row.get('controller_types', {}).get('target_plugins', ())
                and _controller_entries('morla.controller_dependencies', row['plugin_id'])]
    if len(selected) != 1:
        raise RetargetingUnavailable('No unique retarget bridge for ' + instance['plugin_id'])
    return install_controller_plugin(registry, selected[0], {'instance': instance})


def __getattr__(name):
    if name == 'XHandRetargetController':
        from morla_xhand_hand.retargeting import XHandRetargetController
        return XHandRetargetController
    if name == 'WujiRetargetController':
        from morla_wuji_hand.retargeting import WujiRetargetController
        return WujiRetargetController
    raise AttributeError(name)
