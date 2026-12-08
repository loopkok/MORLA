"""Check model ownership and frozen aliases without loading hardware factories."""
import hashlib
from pathlib import Path

import pytest

from morla_core.plugins.models import model_catalog, resolve_declared_model, simulation_model
from morla_core.plugins.registry import default_catalog
from morla_core.resource_locator import ResourceLookupError, resolve_plugin_resource, resolve_robot_asset


ROOT = Path(__file__).resolve().parents[1]


def test_description_index_includes_and_resolves_expected_models():
    result = model_catalog(default_catalog())
    assert not result['diagnostics']
    owners = {row['package'] for row in result['models']}
    assert {'astral_description', 'cr5_description', 'fr3_description', 'mmk2_description',
            'morla_wuji_description', 'nero_description', 'xhand_description',
            'xnero_workstation_description'} <= owners
    for row in result['models']:
        if row.get('sha256'):
            path = resolve_plugin_resource(row['package'], row['path'])
            assert hashlib.sha256(path.read_bytes()).hexdigest() == row['sha256']
    assert resolve_robot_asset('cr5_arm') == resolve_declared_model('cr5_arm', format='urdf')
    assert resolve_declared_model('cr5_arm', format='mjcf') == resolve_plugin_resource(
        'cr5_description', 'mjcf/cr5/cr5.xml')


def test_compatibility_paths_are_aliases_to_the_owning_package():
    refs = ('urdf/cr5/cr5.urdf', 'mjcf/wuji/left.xml', 'urdf/nero/xhand_nero_description.urdf')
    for relative in refs:
        expected = (ROOT / relative).read_bytes()
        assert resolve_plugin_resource('robot_description', relative).read_bytes() == expected
    with pytest.raises(ResourceLookupError):
        resolve_plugin_resource('robot_description', 'urdf/cr5/../nero/xhand_nero_description.urdf')


def test_migrated_device_descriptors_keep_working_simulation_references():
    catalog = default_catalog()
    for plugin in ('morla.astral.arm', 'morla.nero.arm', 'morla.xhand.hand', 'morla.wuji.hand'):
        descriptor = catalog.get(plugin)
        for side in ('left', 'right'):
            path = simulation_model(dict(descriptor, parameters={'side': side}))
            assert path.is_file()
            assert not path.is_relative_to(ROOT)


@pytest.mark.parametrize('side', ['left', 'right'])
def test_nero_standalone_urdf_keeps_frozen_arm_geometry(side):
    import xml.etree.ElementTree as ET

    old = ET.parse(resolve_robot_asset(f'nero_{side}_arm')).getroot()
    standalone = ET.parse(resolve_robot_asset(f'nero_{side}_standalone')).getroot()
    joints = standalone.findall('joint')
    assert [joint.get('name') for joint in joints if joint.get('type') == 'revolute'] == [
        f'{side}_joint{i}' for i in range(1, 8)]
    for joint in joints:
        original = old.find(f"joint[@name='{joint.get('name')}']")
        assert joint.attrib == original.attrib
        assert [(child.tag, child.attrib) for child in joint] == [
            (child.tag, child.attrib) for child in original]
    for mesh in standalone.iter('mesh'):
        uri = mesh.get('filename')
        assert uri.startswith('package://nero_description/')
        assert resolve_plugin_resource('nero_description', uri.removeprefix('package://nero_description/')).is_file()
