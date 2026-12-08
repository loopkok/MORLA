"""Controller bridge owned by the wuji device package."""
import numpy as np

from morla_teleop.retargeting import (
    RetargetingUnavailable, _bounded, _hand_input_basis, _joint_names, _landmarks,
)

_WUJI=tuple(f'finger{finger}_joint{joint}' for finger in range(1,6) for joint in range(1,5))


class WujiRetargetController:
    synchronous_reanchor=True
    """Reuse selected official/Wuji DexPilot backend and its 5x4 named layout."""
    def __init__(self,instance,backend=None):
        self.instance=instance;self.parameters=instance.get('parameters',{});self.side=self.parameters.get('side','left')
        if self.side not in {'left','right'}:raise ValueError('hand side must be left/right')
        self.names=_joint_names(instance)
        if set(self.names)!=set(_WUJI):raise ValueError('Wuji requires all 20 named joints')
        if backend is None:
            try:
                selected=self.parameters.get('retarget_backend','official')
                if selected=='official':
                    from wujihand_retargeting.backends.official import OfficialRetargetBackend
                    backend=OfficialRetargetBackend(self.side)
                elif selected=='dexpilot':
                    from wujihand_retargeting.backends.dexpilot import DexPilotRetargetBackend
                    backend=DexPilotRetargetBackend(self.side)
                else:raise ValueError('unsupported Wuji retarget backend')
            except Exception as exc:raise RetargetingUnavailable('Wuji retargeting unavailable: '+str(exc)) from exc
        self.backend=backend;self._needs_reset=False
        self._rebuild_on_reset=self.parameters.get('retarget_backend','official')=='dexpilot'
    def reset(self):
        if self._rebuild_on_reset:self._needs_reset=True
        elif hasattr(self.backend,'reset'):self.backend.reset()
        else:self._needs_reset=True
    def __call__(self,value,measured,dt,parameters):
        if self._needs_reset:
            self.backend=type(self)(self.instance).backend;self._needs_reset=False
        points=_landmarks(value)
        # Landmarks arrive raw Unity. The backend expects the historical
        # canonical axes, so the shipped Quest configs declare M here; an
        # unconfigured hand passes the points through untouched (the glove
        # publisher on the same topic keeps its own convention).
        basis=_hand_input_basis(parameters,self.parameters)
        if basis is not None:points=(basis@points.T).T
        output=np.asarray(self.backend.retarget(points),dtype=float)
        if output.shape!=(20,) or not np.isfinite(output).all():raise ValueError('Wuji backend must return all 20 finite joints')
        lookup=dict(zip(_WUJI,output))
        return _bounded(self.instance,self.names,[lookup[name] for name in self.names])


def create_controller(context):
    return WujiRetargetController(context['instance'])


def preflight(instance):
    return ['wujihand_retargeting', 'wuji_sdk' if instance.get('parameters', {}).get('retarget_backend', 'official') == 'official' else 'dex_retargeting']
