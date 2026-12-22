#!/usr/bin/env python3
"""Check every shipped Gazebo URI, mesh image and Ogre texture offline."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET
from urllib.parse import unquote

ROOT = Path(__file__).resolve().parents[1]
NS = {'c': 'http://www.collada.org/2005/11/COLLADASchema'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--write-manifest', action='store_true')
    args = parser.parse_args()
    packages = {p.parent.name: p.parent for p in (ROOT/'src').rglob('package.xml')}
    models = {p.parent.name: p.parent for p in (ROOT/'src').rglob('model.config')}
    errors = []
    counts = dict(xml_files=0, model_uris=0, image_references=0, material_textures=0)
    assets = []

    def exists(path, source):
        if not path.exists():
            errors.append('{}: missing {}'.format(source.relative_to(ROOT), path))

    def uri(value, source):
        if not value:
            return
        value = unquote(value.strip())
        if value.startswith('model://'):
            counts['model_uris'] += 1
            name, _, rest = value[8:].partition('/')
            if name not in models:
                errors.append('{}: unknown model {}'.format(source.relative_to(ROOT), name))
            else:
                exists(models[name]/rest, source)
        elif value.startswith('package://'):
            name, _, rest = value[10:].partition('/')
            if name not in packages:
                errors.append('{}: unknown package {}'.format(source.relative_to(ROOT), name))
            else:
                exists(packages[name]/rest, source)
        elif value.startswith(('file:///', '/home/', '/mnt/', 'C:', 'http://', 'https://')):
            errors.append('{}: nonportable asset {}'.format(source.relative_to(ROOT), value))
        elif not value.startswith('$('):
            exists(source.parent/value, source)

    for path in sorted((ROOT/'src').rglob('*')):
        if not path.is_file():
            continue
        if path.suffix in ['.sdf', '.world', '.config', '.xml', '.launch', '.xacro', '.dae']:
            counts['xml_files'] += 1
            try:
                doc = ET.parse(str(path))
            except ET.ParseError as exc:
                errors.append('{}: {}'.format(path.relative_to(ROOT), exc))
                continue
            for node in doc.findall('.//uri'):
                uri(node.text, path)
            for node in doc.findall('.//mesh'):
                if node.get('filename'):
                    uri(node.get('filename'), path)
            for node in doc.findall('.//c:library_images/c:image/c:init_from', NS):
                counts['image_references'] += 1
                uri(node.text, path)
        if path.suffix == '.material':
            for texture in re.findall(r'^\s*texture\s+([^\s{}]+)', path.read_text(), re.M):
                counts['material_textures'] += 1
                candidates = [path.parent/texture, path.parent.parent/'textures'/texture]
                if not any(p.is_file() for p in candidates):
                    errors.append('{}: missing texture {}'.format(path.relative_to(ROOT), texture))
        if 'models' in path.parts or path.suffix in ['.dae', '.xacro']:
            assets.append(path)
    manifest_path = ROOT/'docs/ASSET_MANIFEST.json'
    manifest = {p.relative_to(ROOT).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest() for p in assets}
    if args.write_manifest and not errors:
        manifest_path.write_text(json.dumps(manifest, indent=2, ensure_ascii=False)+'\n', encoding='utf-8')
    elif manifest_path.exists():
        expected = json.loads(manifest_path.read_text(encoding='utf-8'))
        for name in sorted(set(expected)|set(manifest)):
            if expected.get(name) != manifest.get(name):
                errors.append('Asset checksum mismatch: '+name)
    else:
        errors.append('Missing docs/ASSET_MANIFEST.json')
    for path in ROOT.rglob('*'):
        if not path.is_file() or '.git' in path.parts or '.verification' in path.parts:
            continue
        if path.suffix.lower() in ['.mp4', '.mov']:
            with path.open('rb') as stream:
                if stream.read(80).startswith(b'version https://git-lfs.github.com/spec/'):
                    errors.append('LFS content missing: '+str(path.relative_to(ROOT)))
        if path.stat().st_size >= 100*1024*1024:
            errors.append('File exceeds ordinary GitHub file limit: '+str(path.relative_to(ROOT)))
    print(json.dumps(dict(packages=sorted(packages), models=len(models), assets=len(assets),
                          checks=counts, errors=errors), ensure_ascii=False, indent=2))
    return bool(errors)


if __name__ == '__main__':
    sys.exit(main())
