import hashlib
import json
import os
import stat
import xml.etree.ElementTree as ET
from pathlib import Path

PKG_DIR = Path(__file__).resolve().parent.parent
MODELS_DIR = PKG_DIR / 'models'
WORLDS_DIR = PKG_DIR / 'worlds'
ASSETS_DIR = MODELS_DIR / 'npu_visual_assets'
MANIFEST_PATH = ASSETS_DIR / 'assets.json'
MAX_ASSET_BYTES = 50 * 1024 * 1024
REQUIRED_FIELDS = {
    'id', 'purpose', 'source_type', 'source_url', 'owner',
    'model_or_package', 'version', 'license', 'license_file',
    'files', 'sha256', 'modifications',
}
PAYLOAD_SUFFIXES = {
    '.dae', '.obj', '.stl', '.png', '.jpg', '.jpeg', '.bmp', '.tga',
    '.mtl', '.material', '.glsl',
}
FORBIDDEN_SUFFIXES = {
    '.py', '.sh', '.so', '.dll', '.dylib', '.sdf', '.world',
    '.launch', '.urdf', '.xacro',
}


def _load_manifest():
    with MANIFEST_PATH.open() as f:
        return json.load(f)


def _safe_path(relative):
    path = Path(relative)
    assert not path.is_absolute(), f'absolute asset path: {relative}'
    assert '..' not in path.parts, f'path traversal: {relative}'
    resolved = (ASSETS_DIR / path).resolve()
    assert resolved == ASSETS_DIR.resolve() or ASSETS_DIR.resolve() in resolved.parents
    return resolved


def _sha256(path):
    digest = hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda: f.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def _assert_texture_reference(source, reference):
    reference = reference.strip()
    if not reference or reference.startswith(('data:', '#')):
        return
    assert not reference.startswith(('http://', 'https://', 'package://')), (
        f'non-local texture {reference} in {source}')
    candidate = Path(reference)
    assert not candidate.is_absolute(), f'absolute texture {reference} in {source}'
    if reference.startswith('model://npu_visual_assets/'):
        resolved = _safe_path(reference.removeprefix('model://npu_visual_assets/'))
        assert resolved.is_file(), f'missing texture {reference} referenced by {source}'
        return
    assert 'model://' not in reference, f'unexpected model URI {reference} in {source}'
    direct = (source.parent / candidate).resolve()
    if direct.is_file():
        assert ASSETS_DIR.resolve() in direct.parents
        return
    matches = list(ASSETS_DIR.rglob(candidate.name))
    assert len(matches) == 1, (
        f'texture {reference} in {source} resolved to {len(matches)} candidates')


def test_manifest_schema_and_unique_ids():
    manifest = _load_manifest()
    assert manifest['schema_version'] == 1
    assets = manifest['assets']
    assert assets
    ids = [asset['id'] for asset in assets]
    assert len(ids) == len(set(ids))
    for asset in assets:
        assert REQUIRED_FIELDS <= set(asset)
        assert asset['purpose'] in ('drone', 'robot', 'environment')
        assert asset['source_type'] in ('fuel', 'local_package', 'generated')
        assert asset['source_url'].startswith(('https://', 'http://'))
        assert str(asset['version'])
        assert isinstance(asset['files'], list) and asset['files']
        assert isinstance(asset['modifications'], list)


def test_files_hashes_licenses_and_size_budget():
    manifest = _load_manifest()
    seen = {}
    total_bytes = 0
    for asset in manifest['assets']:
        assert asset['license_file'] in asset['files'], (
            f'{asset["id"]}: license file must be hashed and listed')
        assert len(asset['files']) == len(set(asset['files'])), (
            f'{asset["id"]}: duplicate file in asset entry')
        for relative in asset['files']:
            path = _safe_path(relative)
            assert path.is_file(), f'missing asset file: {relative}'
            assert not path.is_symlink(), f'symlink is not allowed: {relative}'
            digest = _sha256(path)
            assert asset['sha256'][relative] == digest, (
                f'hash mismatch: {relative}')
            if relative in seen:
                assert relative == asset['license_file'], (
                    f'non-license file shared by multiple entries: {relative}')
                assert seen[relative] == digest
            else:
                seen[relative] = digest
                total_bytes += path.stat().st_size
        license_path = _safe_path(asset['license_file'])
        assert license_path.stat().st_size > 0
    assert manifest['total_payload_bytes'] == total_bytes
    assert total_bytes <= MAX_ASSET_BYTES, (
        f'asset budget exceeded: {total_bytes} > {MAX_ASSET_BYTES}')


def test_all_payload_files_are_manifested_and_static():
    manifest = _load_manifest()
    manifested = {
        relative
        for asset in manifest['assets']
        for relative in asset['files']
    }
    for path in ASSETS_DIR.rglob('*'):
        if not path.is_file():
            continue
        relative = path.relative_to(ASSETS_DIR).as_posix()
        suffix = path.suffix.lower()
        assert suffix not in FORBIDDEN_SUFFIXES, f'forbidden runtime file: {relative}'
        mode = path.stat().st_mode
        assert not mode & (stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH), (
            f'executable asset: {relative}')
        if suffix in PAYLOAD_SUFFIXES:
            assert relative in manifested, f'unmanifested payload: {relative}'


def test_sdf_resource_uris_are_local_and_resolve():
    files = list(MODELS_DIR.rglob('*.sdf')) + list(MODELS_DIR.rglob('*.sdf.template'))
    files += list(WORLDS_DIR.rglob('*.sdf'))
    assert files
    for source in files:
        root = ET.parse(source).getroot()
        for element in root.iter('uri'):
            uri = (element.text or '').strip()
            if not uri:
                continue
            assert not uri.startswith(('http://', 'https://', 'package://')), (
                f'non-local URI {uri} in {source}')
            assert not uri.startswith(('/', '/tmp/', '/home/')), (
                f'absolute URI {uri} in {source}')
            if uri.startswith('model://npu_visual_assets/'):
                relative = uri.removeprefix('model://npu_visual_assets/')
                assert _safe_path(relative).exists(), (
                    f'unresolved URI {uri} in {source}')


def test_collada_texture_references_resolve():
    for source in ASSETS_DIR.rglob('*.dae'):
        root = ET.parse(source).getroot()
        for element in root.iter():
            if element.tag.rsplit('}', 1)[-1] == 'init_from':
                _assert_texture_reference(source, element.text or '')


def test_obj_material_texture_references_resolve():
    for source in ASSETS_DIR.rglob('*.mtl'):
        for line in source.read_text(errors='strict').splitlines():
            fields = line.strip().split()
            if fields and fields[0].startswith('map_'):
                _assert_texture_reference(source, fields[-1])


def test_ogre_material_texture_references_resolve():
    for source in ASSETS_DIR.rglob('*.material'):
        for line in source.read_text(errors='strict').splitlines():
            fields = line.strip().split()
            if len(fields) >= 2 and fields[0] == 'texture':
                _assert_texture_reference(source, fields[1])
