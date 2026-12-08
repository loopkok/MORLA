"""Extract a standalone Nero arm from the frozen Nero/XHand workstation URDF."""
import argparse
from pathlib import Path
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]


def extract(source, side):
    combined = ET.parse(source).getroot()
    arm = ET.Element('robot', name=f'nero_{side}')
    names = [f'{side}_base_link', *(f'{side}_link{i}' for i in range(1, 8)), f'{side}_gripper_flange']
    for name in names:
        link = combined.find(f"link[@name='{name}']")
        if link is None:
            raise ValueError(f'missing Nero link {name}')
        for mesh in link.iter('mesh'):
            filename = mesh.attrib['filename']
            prefix = 'package://robot_description/meshes/nero/'
            if not filename.startswith(prefix):
                raise ValueError(f'unexpected Nero mesh URI {filename}')
            mesh.set('filename', filename.replace(prefix, 'package://nero_description/meshes/nero/', 1))
        arm.append(link)
    for name in [*(f'{side}_joint{i}' for i in range(1, 8)), f'{side}_gripper_flange_joint']:
        joint = combined.find(f"joint[@name='{name}']")
        if joint is None:
            raise ValueError(f'missing Nero joint {name}')
        arm.append(joint)
    ET.indent(arm)
    return ET.tostring(arm, encoding='unicode') + '\n'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('workstation_urdf', type=Path)
    args = parser.parse_args()
    for side in ('left', 'right'):
        path = ROOT / 'urdf' / 'standalone' / f'nero_{side}.urdf'
        path.write_text(extract(args.workstation_urdf, side))


if __name__ == '__main__':
    main()
