"""Static model catalog for installed robot descriptions and component plugins."""
from pathlib import Path
from string import Formatter

from morla_core.resource_locator import (
    ResourceLookupError, legacy_asset_owner, morla_source_root, resolve_plugin_resource,
)
from .manifest_loader import _relative, _rows


def _model_manifests():
    indexed = set()
    try:
        from ament_index_python.resources import get_resource, get_resources
    except ImportError:
        pass
    else:
        try:
            available = get_resources('morla_models')
        except OSError:  # ament_index_python present with no sourced ROS prefix
            available = {}
        for package in sorted(available):
            indexed.add(package)
            path, _ = get_resource('morla_models', package)
            yield package, path.strip(), None
    try:
        source = morla_source_root() / 'src' / 'robots'
    except ResourceLookupError:
        return
    for manifest in sorted(source.glob('*/*/models.json')):
        if manifest.parent.name not in indexed:
            yield manifest.parent.name, manifest.name, manifest


def _variants(path):
    fields = [field for _, field, _, _ in Formatter().parse(path) if field is not None]
    if any(field != 'side' for field in fields):
        raise ValueError('only the side placeholder is supported in a model path')
    return [(side, path.format(side=side)) for side in ('left', 'right')] if fields else [(None, path)]


def model_catalog(catalog):
    """Return model entries and diagnostics without importing device factories."""
    resources = {}
    diagnostics = []

    def add(package, row, plugin=None):
        path = row['path']
        model_id, kind = row['model_id'], row['format']
        if not isinstance(model_id, str) or not model_id or kind not in ('urdf', 'mjcf'):
            raise ValueError('invalid model identity or format')
        plugins = row.get('plugins', [])
        if not isinstance(plugins, list) or any(not isinstance(name, str) for name in plugins):
            raise ValueError('model plugins must be a list of plugin identifiers')
        for side, relative in _variants(path):
            _relative(relative)
            owner = (legacy_asset_owner(relative) or package) if package == 'robot_description' else package
            key = (model_id, kind, owner, relative)
            entry = resources.setdefault(key, {
                'model_id': model_id, 'format': kind, 'package': owner, 'path': relative,
                'plugins': [],
            })
            if side is not None or row.get('side') is not None:
                entry['side'] = side or row['side']
            if row.get('sha256'):
                entry['sha256'] = row['sha256']
            entry['plugins'].extend(plugins)
            if plugin and plugin not in entry['plugins']:
                entry['plugins'].append(plugin)

    for package, path, source in _model_manifests():
        try:
            for row in _rows(source if source is not None else resolve_plugin_resource(package, path)):
                add(package, row)
        except (ResourceLookupError, OSError, ValueError, KeyError, TypeError) as exc:
            diagnostics.append({'origin': package, 'message': str(exc)})

    for descriptor in catalog.list():
        plugin = f"{descriptor['plugin_id']}@{descriptor['plugin_version']}"
        geometry = descriptor.get('geometry', {})
        for field, kind in (('simulation', 'mjcf'), ('kinematics', 'urdf')):
            spec = geometry.get(field) or {}
            if not isinstance(spec, dict) or 'package' not in spec or 'path' not in spec:
                continue
            try:
                for side, relative in _variants(spec['path']):
                    owner = spec['package']
                    if owner == 'robot_description':
                        owner = legacy_asset_owner(relative) or owner
                    mapped = [e for e in resources.values()
                              if (e['format'], e['package'], e['path']) == (kind, owner, relative)]
                    if mapped:
                        for entry in mapped:
                            entry['plugins'].append(plugin)
                    else:
                        add(owner, {'model_id': geometry.get('model_id') or descriptor['plugin_id'],
                                    'path': relative, 'format': kind, 'side': side}, plugin)
            except (ResourceLookupError, ValueError, KeyError, TypeError) as exc:
                diagnostics.append({'origin': plugin, 'message': str(exc)})
    identities = {}
    for entry in resources.values():
        key = entry['model_id'], entry['format'], entry.get('side', '')
        identities.setdefault(key, []).append(entry['package'])
    for (model_id, kind, _), owners in sorted(identities.items()):
        if len(owners) > 1:
            diagnostics.append({'origin': model_id, 'message': f'ambiguous {kind} model: {", ".join(sorted(owners))}'})
    return {'models': [dict(resources[key], plugins=sorted(set(resources[key]['plugins'])))
                       for key in sorted(resources)], 'diagnostics': diagnostics}


def resolve_declared_model(model_id, *, format=None, package=None, side=None):
    """Resolve a declared model, rejecting ambiguous identities."""
    from .registry import default_catalog
    matches = [row for row in model_catalog(default_catalog())['models']
               if row['model_id'] == model_id and (format is None or row['format'] == format)
               and (package is None or row['package'] == package)
               and (side is None or row.get('side') == side)]
    if not matches:
        return None
    if format is None and len(matches) > 1:
        # Historically a bare model ID selects the URDF when it exists.
        matches = [row for row in matches if row['format'] == 'urdf'] or matches
    if len(matches) != 1:
        raise ResourceLookupError(f'ambiguous declared model: {model_id!r}')
    row = matches[0]
    return resolve_plugin_resource(row['package'], row['path'])


def simulation_model(instance):
    """Resolve the selected instance's standard MJCF resource."""
    spec = instance.get('geometry', {}).get('simulation') or {}
    side = instance.get('parameters', {}).get('side', 'left')
    if side not in ('left', 'right') or 'package' not in spec or 'path' not in spec:
        raise ResourceLookupError('invalid or missing simulation model reference')
    return resolve_plugin_resource(spec['package'], spec['path'].format(side=side))
