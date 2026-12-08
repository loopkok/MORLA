"""Controller bridge owned by the xhand device package."""
import numpy as np

from morla_teleop.retargeting import (
    RetargetingUnavailable, _bounded, _hand_input_basis, _joint_names, _landmarks,
)

_XHAND=('thumb_bend_joint','thumb_rota_joint1','thumb_rota_joint2','index_bend_joint','index_joint1','index_joint2','mid_joint1','mid_joint2','ring_joint1','ring_joint2','pinky_joint1','pinky_joint2')


class XHandRetargetController:
    """Raw Unity landmarks -> established XHand MANO/DexPilot."""
    synchronous_reanchor=True
    def __init__(self,instance,retargeter=None):
        self.instance=instance;self.parameters=instance.get('parameters',{})
        self.side=self.parameters.get('side','left')
        if self.side not in {'left','right'}:raise ValueError('hand side must be explicit left/right')
        self.names=_joint_names(instance)
        if set(self.names)!=set(_XHAND):raise ValueError('XHand canonical joint set differs from established hardware mapping')
        if retargeter is None:
            try:
                import yaml
                from dex_retargeting.retargeting_config import RetargetingConfig
                from morla_core.resource_locator import resolve_package_resource, resolve_plugin_resource
                path=resolve_package_resource('xhand_retargeting',f'config/xhand_{self.side}_dexpilot.yml')
                config=yaml.safe_load(path.read_text())['retargeting']
                config['urdf_path']=str(resolve_plugin_resource('xhand_description', f'urdf/xhand/xhand_{self.side}.urdf'))
                retargeter=RetargetingConfig.from_dict(config).build()
            except Exception as exc:raise RetargetingUnavailable('XHand retargeting unavailable: '+str(exc)) from exc
        self.retargeter=retargeter
        self._factory=None
        self._needs_reset=False

    def reset(self):
        if hasattr(self.retargeter,'reset'):self.retargeter.reset()
        elif hasattr(self.retargeter,'optimizer'):
            # dex SeqRetargeting retains LP state in last_qpos. Its public reset
            # method is preferred; never carry hidden filters across input epochs.
            self._needs_reset=True

    def __call__(self,value,measured,dt,parameters):
        from xhand_retargeting.preprocess import preprocess_xhand_landmarks
        if self._needs_reset:
            # A selected production controller can be rebuilt deterministically
            # from installed config; injected tests/backends must expose reset.
            fresh=type(self)(self.instance)
            self.retargeter=fresh.retargeter;self._needs_reset=False
        # The receiver publishes raw Unity; each hand owns its Unity -> hand
        # matrix. Binding parameters win over the hand instance so one shared
        # hand instance can serve different rigs.
        basis=_hand_input_basis(parameters,self.parameters)
        points=preprocess_xhand_landmarks(_landmarks(value),self.side,
                                          self.parameters.get('preprocess_mode','legacy_xhand_pinky'),
                                          input_basis=basis)
        optimizer=self.retargeter.optimizer;indices=optimizer.target_link_human_indices
        references=points[indices,:] if optimizer.retargeting_type=='POSITION' else points[indices[1,:],:]-points[indices[0,:],:]
        output=np.asarray(self.retargeter.retarget(references),dtype=float)
        names=list(map(str,self.retargeter.joint_names))
        if output.shape!=(len(names),) or len(set(names))!=len(names) or not np.isfinite(output).all():raise ValueError('XHand backend output/names invalid')
        lookup=dict(zip(names,output));prefix=f'{self.side}_hand_'
        if any(prefix+name not in lookup for name in _XHAND):raise ValueError('XHand backend omitted required named joint')
        result={name:float(lookup[prefix+name]) for name in _XHAND}
        sign=self.parameters.get('index_bend_sign',-1.0 if self.side=='right' else 1.0)
        if sign not in {-1.0,1.0}:raise ValueError('index_bend_sign must be +/-1')
        result['index_bend_joint']*=sign
        if self.parameters.get('enable_thumb_fix',True):
            mcp,ip,tip=points[2],points[3],points[4]
            straightness=float(np.linalg.norm(tip-mcp))/max(float(np.linalg.norm(ip-mcp)+np.linalg.norm(tip-ip)),.001)
            if straightness>.85:result['thumb_rota_joint2']*=1-(straightness-.85)/.15*.3
        return _bounded(self.instance,self.names,[result[name] for name in self.names])


def create_controller(context):
    return XHandRetargetController(context['instance'])


def preflight(instance):
    return ['xhand_retargeting', 'dex_retargeting', 'ament_index_python']
