from glob import glob
import json
from pathlib import Path
from setuptools import setup

name = 'morla_gaiahand_driver'
entries = json.loads(Path('controller_entry_points.json').read_text())
setup(
    name=name, version='0.1.0', packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/ament_index/resource_index/morla_components', ['resource/morla_components_index/' + name]),
        ('share/' + name, ['package.xml', 'README.md', 'PROVENANCE.json', 'controller_entry_points.json']),
        ('share/' + name + '/config', glob('config/*')),
        ('share/' + name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools', 'numpy', 'PyYAML'],
    entry_points={
        **{group: [f'{key} = {target}' for key, target in mapping.items()]
           for group, mapping in entries.items()},
        'morla.adapters': [f'morla.stellarobot.gaiahand20:{backend} = {name}.adapter:create_adapter'
                           for backend in ('fake', 'real')],
        'console_scripts': [
            f'gaiahand_driver = {name}.node:main',
            f'gaiahand_audit = {name}.audit:main',
        ],
    },
)
