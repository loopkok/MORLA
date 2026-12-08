"""Resolve the FR3 URDF using the shared package resource loader."""
from morla_core.resource_locator import resolve_plugin_resource


def urdf_path():
    return resolve_plugin_resource('fr3_description', 'urdf/fairino3_v6.urdf')
