"""A passive equality may reduce the command dimension only for retained followers."""
import xml.etree.ElementTree as ET

import pytest

from morla_runtime import composable_scene


@pytest.mark.parametrize('constraint, actuator, accepted', [
    ('joint2="driver"', '', True),
    ('joint2="other"', '', False),
    ('joint2="driver" active="false"', '', False),
    ('joint2="driver"', '<position joint="tip"/>', False),
    ('joint2="tip"', '', False),
])
def test_passive_joint_contract(tmp_path, monkeypatch, constraint, actuator, accepted):
    source = ET.fromstring(f"""
        <mujoco>
          <worldbody><body name="root">
            <joint name="driver"/><body name="finger"><joint name="tip"/></body>
          </body></worldbody>
          <actuator>{actuator}</actuator>
          <equality><joint joint1="tip" {constraint}/></equality>
        </mujoco>""")
    path = tmp_path / 'model.xml'
    path.write_bytes(ET.tostring(source))
    monkeypatch.setattr(composable_scene, '_source_component',
                        lambda instance, side: (source, path, source.find('worldbody/body'), 'root'))
    resolved = dict(assembly_id='demo', instances=[
        dict(instance_id='unit', plugin_id='test.gripper', kind='actuator',
             joints=[dict(name='opening', mjcf_name='driver')])])
    if not accepted:
        with pytest.raises(ValueError):
            composable_scene.build_scene(resolved)
        return
    scene = composable_scene.build_scene(resolved)
    assert scene['joint_map'] == {'unit': {'opening': 'unit__driver'}}
    model = ET.fromstring(scene['xml'])
    assert [a.get('joint') for a in model.find('actuator')] == ['unit__driver']
    assert model.find('equality/joint').get('joint1') == 'unit__tip'
