"""Run with the vendor 03.URDF directory as the sole argument."""
import csv
import hashlib
import json
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parents[1]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def patch(source, side):
    model = 'gaiahand20_' + side
    original = source / model / 'urdf' / model
    table = original.with_suffix('.csv')
    urdf = original.with_suffix('.urdf')
    hashes = {p.name: digest(p) for p in (table, urdf)}
    with table.open(encoding='utf-8-sig') as stream:
        rows = {r['Link Name']: r for r in csv.DictReader(stream)}
    robot = ET.parse(urdf)
    meshes = ROOT / 'meshes' / model
    meshes.mkdir(parents=True, exist_ok=True)
    for link in robot.findall('link'):
        name = link.get('name')
        if side == 'right' and not any(map(float, link.find('inertial/inertia').attrib.values())):
            inertia = link.find('inertial/inertia')
            for key in inertia.attrib:
                inertia.set(key, rows[name]['Moment ' + key.capitalize()])
        path = source / model / 'meshes' / (name + '.STL')
        hashes[path.name] = digest(path)
        shutil.copyfile(path, meshes / path.name)
        for mesh in link.iter('mesh'):
            mesh.set('filename', f'package://gaiahand_description/meshes/{model}/{path.name}')
        link.find('visual/material').set('name', name + '_material')
        if name.endswith('_link_4'):
            # Binary STL triangle record: normal, three xyz vertices, attribute.
            triangles = np.fromfile(path, dtype='(3,)f4,(3,3)f4,u2', offset=84)
            vertices = triangles['f1'].reshape(-1, 3)
            tip = (vertices.min(0) + vertices.max(0)) / 2
            tip[0] = vertices[:, 0].max()
            prefix = name.removesuffix('_link_4')
            ET.SubElement(robot.getroot(), 'link', name=prefix + '_tip_link')
            fixed = ET.SubElement(robot.getroot(), 'joint', name=prefix + '_tip', type='fixed')
            ET.SubElement(fixed, 'parent', link=name)
            ET.SubElement(fixed, 'child', link=prefix + '_tip_link')
            ET.SubElement(fixed, 'origin', xyz=' '.join(map(str, tip)), rpy='0 0 0')
    for limit in robot.iter('limit'):
        for key in ('velocity', 'effort'):
            if float(limit.get(key)) <= 0:
                limit.set(key, '2')
    ET.indent(robot)
    robot.write(ROOT / 'urdf' / urdf.name, encoding='utf-8', xml_declaration=True)
    return hashes


if __name__ == '__main__':
    data = dict(source='星际光年/03.URDF', license='Vendor package.xml BSD, redistribution pending vendor confirmation',
                notes='Different CAD revisions. Zero right tensors from CSV only. Zero effort/velocity replaced by 2. Tips estimated at STL +X. Signs, collision and dynamics unverified.',
                scripts=['patch_gaiahand_urdf.py', 'make_gaiahand_mjcf.py'],
                inputs={s: patch(Path(sys.argv[1]), s) for s in ('left', 'right')})
    (ROOT / 'PROVENANCE.json').write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n')
