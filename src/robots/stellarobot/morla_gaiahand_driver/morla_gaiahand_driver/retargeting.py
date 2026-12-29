"""Quest wrist-local landmarks to the Gaia20 palm (+X flexion, +Z distal)."""
import numpy as np

from morla_teleop.retargeting import (
    RetargetingUnavailable, _bounded, _hand_input_basis, _joint_names, _landmarks,
)


def palm_points(value, side, basis):
    points = _landmarks(value)
    points -= points[0].copy()
    if basis is not None:
        return points @ basis.T
    # Change Unity handedness, then infer palm axes from the MCP landmarks.
    points[:, 0] *= -1
    z = points[9]
    y = (points[5] - points[17]) * (1 if side == 'right' else -1)
    x = np.cross(y, z)
    if np.linalg.norm(x) < 1e-8:
        raise ValueError('Degenerate palm landmarks')
    x /= np.linalg.norm(x)
    z = z / np.linalg.norm(z)
    return points @ np.column_stack((x, np.cross(z, x), z))


class GaiaHandRetargetController:
    synchronous_reanchor = True
    release_on_input_loss = True

    def __init__(self, instance, retargeter=None):
        self.instance = instance
        self.names = _joint_names(instance)
        self.parameters = instance['parameters']
        side = self.parameters['side']
        if side not in ('left', 'right') or self.parameters.get('retarget_backend', 'dexpilot') != 'dexpilot':
            raise ValueError('Invalid Gaia20 retarget configuration')
        self.required = [side + '_' + name for name in self.names]
        self.retargeter = retargeter if retargeter is not None else self._build()

    def _build(self):
        side = self.parameters['side']
        try:
            import yaml
            from dex_retargeting.retargeting_config import RetargetingConfig
            from morla_core.resource_locator import resolve_plugin_resource
            path = resolve_plugin_resource('morla_gaiahand_driver', f'config/gaiahand20_{side}_dexpilot.yml')
            config = yaml.safe_load(path.read_text())['retargeting']
            config['urdf_path'] = str(resolve_plugin_resource('gaiahand_description', 'urdf/' + config['urdf_path']))
            return RetargetingConfig.from_dict(config).build()
        except Exception as exc:
            raise RetargetingUnavailable(f'Gaia20 DexPilot unavailable: {exc}') from exc

    def reset(self):
        engine = self.retargeter
        low_pass = getattr(engine, 'filter', None)
        if not callable(getattr(engine, 'reset', None)) or (
                low_pass is not None and not callable(getattr(low_pass, 'reset', None))):
            self.retargeter = self._build()
            return
        engine.reset()
        if low_pass is not None:
            low_pass.reset()
        projected = getattr(engine.optimizer, 'projected', None)
        if projected is not None:
            if not callable(getattr(projected, 'fill', None)):
                self.retargeter = self._build()
                return
            projected.fill(False)

    def __call__(self, value, measured, dt, parameters):
        basis = _hand_input_basis(parameters, self.parameters)
        points = palm_points(value, self.parameters['side'], basis)
        engine = self.retargeter
        start, end = engine.optimizer.target_link_human_indices
        output = np.asarray(engine.retarget(points[end] - points[start]), dtype=float)
        names = list(engine.joint_names)
        if len(set(names)) != len(names) or output.shape != (len(names),) or not np.isfinite(output).all():
            raise ValueError('Invalid DexPilot output')
        lookup = dict(zip(names, output))
        if not set(self.required).issubset(lookup):
            raise ValueError('Missing active joints')
        return _bounded(self.instance, self.names, [lookup[name] for name in self.required])


def create_controller(context):
    return GaiaHandRetargetController(context['instance'])


def preflight(instance):
    return ['dex_retargeting', 'torch', 'yaml', 'six']
