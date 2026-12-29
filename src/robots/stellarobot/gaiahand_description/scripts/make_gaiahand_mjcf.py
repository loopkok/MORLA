"""Generate standalone MJCFs and refresh the MORLA model catalog."""
import json
import xml.etree.ElementTree as ET

import mujoco
from scipy.spatial.transform import Rotation

from patch_gaiahand_urdf import ROOT, digest


def generate(path, side):
    robot = ET.parse(path)
    model = ET.Element('mujoco', model=path.stem)
    ET.SubElement(model, 'compiler', angle='radian', meshdir='../meshes/' + path.stem)
    ET.SubElement(model, 'option', integrator='implicitfast')
    assets = ET.SubElement(model, 'asset')
    world = ET.SubElement(model, 'worldbody')
    equality = ET.SubElement(model, 'equality')
    servos = ET.SubElement(model, 'actuator')

    def add_link(parent, name, joint=None):
        body = ET.SubElement(parent, 'body', name=name)
        if joint is not None:
            origin = joint.find('origin')
            rotation = Rotation.from_euler('xyz', list(map(float, origin.get('rpy').split())))
            x, y, z, w = rotation.as_quat()
            body.set('quat', f'{w} {x} {y} {z}')
            body.set('pos', origin.get('xyz'))
            if joint.get('type') == 'fixed':
                return
            jid = joint.get('name')
            limit = joint.find('limit')
            bounds = limit.get('lower') + ' ' + limit.get('upper')
            ET.SubElement(body, 'joint', name=jid, axis=joint.find('axis').get('xyz'),
                          range=bounds, damping='0.01', armature='0.0001')
            mimic = joint.find('mimic')
            if mimic is None:
                ET.SubElement(servos, 'position', name=jid + '_servo', joint=jid,
                              ctrlrange=bounds, kp='2', kv='0.04')
            else:
                ET.SubElement(equality, 'joint', joint1=jid, joint2=mimic.get('joint'),
                              polycoef='0 1 0 0 0')
        link = robot.find(f"link[@name='{name}']")
        tensor = link.find('inertial/inertia')
        ET.SubElement(body, 'inertial', pos=link.find('inertial/origin').get('xyz'),
                      mass=link.find('inertial/mass').get('value'),
                      fullinertia=' '.join(tensor.get(k) for k in 'ixx iyy izz ixy ixz iyz'.split()))
        ET.SubElement(assets, 'mesh', name=name, file=name + '.STL')
        ET.SubElement(body, 'geom', type='mesh', mesh=name, contype='0', conaffinity='0')
        for child in robot.findall('joint'):
            if child.find('parent').get('link') == name:
                add_link(body, child.find('child').get('link'), child)

    add_link(world, side + '_base_link')
    output = ROOT / 'mjcf' / (path.stem + '.xml')
    ET.indent(model)
    ET.ElementTree(model).write(output, encoding='utf-8')
    compiled = mujoco.MjModel.from_xml_path(str(output))
    assert (compiled.njnt, compiled.nu, compiled.neq) == (20, 16, 4)
    return output


if __name__ == '__main__':
    records = []
    for side in ('left', 'right'):
        path = ROOT / 'urdf' / f'gaiahand20_{side}.urdf'
        for fmt, file in [('urdf', path), ('mjcf', generate(path, side))]:
            records.append(dict(model_id=path.stem, path=str(file.relative_to(ROOT)),
                                format=fmt, side=side, sha256=digest(file),
                                plugins=['morla.stellarobot.gaiahand20@1.0.0']))
    (ROOT / 'models.json').write_text(json.dumps(records, indent=2) + '\n')
