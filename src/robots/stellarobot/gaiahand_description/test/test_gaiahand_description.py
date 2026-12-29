import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]


def test_models():
    catalog = json.loads((ROOT / 'models.json').read_text())
    assert len(catalog) == 4
    for model in catalog:
        path = ROOT / model['path']
        assert hashlib.sha256(path.read_bytes()).hexdigest() == model['sha256']
        if model['format'] != 'urdf':
            continue
        robot = ET.parse(path)
        assert len(robot.findall('joint/mimic')) == 4
        assert len(robot.findall("joint[@type='fixed']")) == 5
        for mesh in robot.iter('mesh'):
            assert (ROOT / mesh.get('filename').split('gaiahand_description/')[1]).is_file()
        for inertia in robot.iter('inertia'):
            assert all(float(inertia.get(k)) > 0 for k in ('ixx', 'iyy', 'izz'))
        for limit in robot.iter('limit'):
            assert min(float(limit.get(k)) for k in ('effort', 'velocity')) > 0


@pytest.mark.parametrize('side', ['left', 'right'])
def test_fk(side):
    mj = pytest.importorskip('mujoco')
    from scipy.spatial.transform import Rotation
    robot = ET.parse(ROOT / 'urdf' / f'gaiahand20_{side}.urdf')
    model = mj.MjModel.from_xml_path(str(ROOT / 'mjcf' / f'gaiahand20_{side}.xml'))
    data = mj.MjData(model)
    rng = np.random.default_rng(2026)
    for _ in range(8):
        poses = {side + '_base_link': np.eye(4)}
        angles = {}
        for joint in robot.findall('joint'):
            link = joint.find('child').get('link')
            origin = joint.find('origin')
            transform = np.eye(4)
            transform[:3, 3] = np.fromstring(origin.get('xyz'), sep=' ')
            rotation = Rotation.from_euler('xyz', np.fromstring(origin.get('rpy'), sep=' '))
            if joint.get('type') != 'fixed':
                name = joint.get('name')
                limit = joint.find('limit')
                mimic = joint.find('mimic')
                angle = (rng.uniform(float(limit.get('lower')), float(limit.get('upper')))
                         if mimic is None else angles[mimic.get('joint')])
                angles[name] = angle
                data.joint(name).qpos[:] = angle
                rotation *= Rotation.from_rotvec(angle * np.fromstring(joint.find('axis').get('xyz'), sep=' '))
            transform[:3, :3] = rotation.as_matrix()
            poses[link] = poses[joint.find('parent').get('link')] @ transform
        mj.mj_forward(model, data)
        for name, pose in poses.items():
            np.testing.assert_allclose(data.body(name).xpos, pose[:3, 3], atol=1e-7)
            np.testing.assert_allclose(data.body(name).xmat.reshape(3, 3), pose[:3, :3], atol=1e-6)
