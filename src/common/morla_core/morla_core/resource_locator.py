"""Package-share and source-checkout resource lookup with traversal guards."""
from __future__ import annotations

from pathlib import Path


class ResourceLookupError(RuntimeError):
    pass


def package_share(package_name: str) -> Path:
    """Return an installed ament package share path (imports ROS index lazily)."""
    if not package_name or "/" in package_name or package_name in {".", ".."}:
        raise ResourceLookupError(f"invalid package name {package_name!r}")
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory(package_name)).resolve()
    except Exception as exc:  # import and index errors become a stable core error
        raise ResourceLookupError(f"ament package {package_name!r} is not installed") from exc


def _inside_named_package(target: Path, package_name: str) -> bool:
    """True when the path lives in a directory that is this package's own tree.

    colcon --symlink-install installs data files as symlinks back into the
    build/source tree, so a legitimate resource resolves outside the share.
    Accept that only when an enclosing directory carries the package name and
    build metadata; symlinks into arbitrary locations stay rejected.
    """
    for parent in target.parents:
        if parent.name == package_name and any(
                (parent / marker).is_file()
                for marker in ("package.xml", "setup.py", "CMakeLists.txt")):
            return True
    return False


def resolve_package_resource(package_name: str, relative_path: str, *, must_exist: bool = True) -> Path:
    """Resolve a relative path inside a package share, rejecting path escape."""
    relative = Path(relative_path)
    if relative.is_absolute() or ".." in relative.parts:
        raise ResourceLookupError(f"resource path must stay within package share: {relative_path!r}")
    base = package_share(package_name)
    target = (base / relative).resolve()
    if not target.is_relative_to(base) and not _inside_named_package(target, package_name):
        raise ResourceLookupError(f"resource symlink escapes package share: {relative_path!r}")
    if must_exist and not target.exists():
        raise ResourceLookupError(f"resource does not exist: {package_name}/{relative_path}")
    return target


def morla_source_root(start: str | Path | None = None) -> Path:
    """Find this source checkout without referring to Astral/XNero workspaces."""
    candidates = [Path(start).resolve()] if start is not None else [Path(__file__).resolve()]
    for candidate in candidates:
        for parent in (candidate, *candidate.parents):
            if (parent / "docs" / "MIGRATION_PLAN.md").is_file() and (parent / "src").is_dir():
                return parent
    raise ResourceLookupError("MORLA source root not found; set MORLA_WS for installed tools")


def resolve_source_resource(package_path: str | Path, relative_path: str) -> Path:
    """Resolve a path within a source package, rejecting path traversal."""
    base = Path(package_path).resolve()
    relative = Path(relative_path)
    if relative.is_absolute() or ".." in relative.parts:
        raise ResourceLookupError(f"resource path must be relative: {relative_path!r}")
    target = (base / relative).resolve()
    if not target.is_relative_to(base):
        raise ResourceLookupError(f"resource symlink escapes package source: {relative_path!r}")
    if not target.exists():
        raise ResourceLookupError(f"source resource does not exist: {target}")
    return target


def resolve_robot_asset(model_id: str) -> Path:
    """Resolve a declared model, falling back to the frozen legacy manifest."""
    if not model_id or not isinstance(model_id, str):
        raise ResourceLookupError("robot asset model_id must be a non-empty string")
    from morla_core.plugins.models import resolve_declared_model
    declared = resolve_declared_model(model_id)
    if declared is not None:
        return declared
    manifest_relative = "config/asset_manifest.yaml"
    try:
        import yaml
        manifest_path = resolve_plugin_resource("robot_description", manifest_relative)
        manifest = yaml.safe_load(manifest_path.read_text(encoding="utf-8"))
    except ResourceLookupError:
        raise
    except Exception as exc:  # keep optional parser errors behind a stable API
        raise ResourceLookupError("failed to load robot_description asset manifest") from exc
    # Supplemental catalogs add independent models without rewriting the frozen
    # manifest revision referenced by existing robot profiles.
    models = list(manifest.get("models", []))
    catalog_root = manifest_path.parent.parent
    for supplement in sorted((catalog_root / "config" / "asset_manifests").glob("*.yaml")):
        resolved = supplement.resolve()
        if not resolved.is_relative_to(catalog_root):
            raise ResourceLookupError("supplemental model manifest escapes package share")
        try:
            extra = yaml.safe_load(resolved.read_text(encoding="utf-8"))
            if extra.get("package") != "robot_description" or extra.get("schema_version") != 1:
                raise ValueError("unsupported supplemental manifest")
            models.extend(extra.get("models", []))
        except Exception as exc:
            raise ResourceLookupError("failed to load supplemental model manifest") from exc
    matches = [
        item
        for item in models
        if isinstance(item, dict) and item.get("model_id") == model_id
    ]
    if len(matches) != 1:
        raise ResourceLookupError(
            f"asset manifest must contain exactly one model_id {model_id!r}; found {len(matches)}"
        )
    relative = matches[0].get("path")
    if not relative:
        raise ResourceLookupError(f"robot model {model_id!r} has no standalone asset path")
    return resolve_plugin_resource("robot_description", str(relative))


def legacy_asset_owner(relative_path: str) -> str | None:
    """Match a frozen resource path against aliases declared by its owner."""
    relative = Path(relative_path)
    if relative.is_absolute() or ".." in relative.parts:
        raise ResourceLookupError(f"invalid legacy model path: {relative_path!r}")
    manifests = {}
    try:
        from ament_index_python.resources import get_resource, get_resources
    except ImportError:
        pass
    else:
        try:
            available = get_resources('morla_legacy_assets')
        except OSError:  # ament_index_python present with no sourced ROS prefix
            available = {}
        for name in available:
            manifests[name] = get_resource('morla_legacy_assets', name)[0]
    try:
        source = morla_source_root() / 'src' / 'robots'
    except ResourceLookupError:
        source = None
    if source is not None:
        for marker in source.glob('*/*/legacy_assets.txt'):
            if marker.parent.name not in manifests:
                manifests[marker.parent.name] = marker.read_text()
    matches = [
        (len(alias.parts), name) for name, contents in manifests.items()
        for line in contents.splitlines() if line.strip()
        if (alias := Path(line.strip())).parts and not alias.is_absolute() and '..' not in alias.parts
        and relative.is_relative_to(alias) and name != 'robot_description'
    ]
    if not matches:
        return None
    specificity = max(size for size, _ in matches)
    owners = {name for size, name in matches if size == specificity}
    if len(owners) != 1:
        raise ResourceLookupError(f"ambiguous legacy model path: {relative_path!r}")
    return owners.pop()


def resolve_plugin_resource(package_name: str, relative_path: str) -> Path:
    """Installed resource first; source package lookup only if not installed.

    Used for static descriptor assets/templates. Never accepts assembly-selected
    module names, never masks a broken installed resource with a source copy.
    """
    import re
    import xml.etree.ElementTree as ET
    if not re.fullmatch(r'[a-z][a-z0-9_]*', package_name):
        raise ResourceLookupError('invalid plugin resource package')
    if package_name == 'robot_description':
        owner = legacy_asset_owner(relative_path)
        if owner:
            return resolve_plugin_resource(owner, relative_path)
    try:
        package_share(package_name)
    except ResourceLookupError:
        from morla_core.plugins.manifest_loader import wheel_resource
        try:
            wheel_path = wheel_resource(package_name, relative_path)
        except (OSError, ValueError) as exc:
            raise ResourceLookupError(str(exc)) from exc
        if wheel_path is not None:
            return wheel_path
        matches = [p.parent for p in (morla_source_root()/'src').rglob('package.xml')
                   if p.parent.name == package_name and ET.parse(p).findtext('name') == package_name]
        if len(matches) != 1:
            raise ResourceLookupError('plugin resource package not found: '+package_name)
        return resolve_source_resource(matches[0], relative_path)
    return resolve_package_resource(package_name, relative_path)
