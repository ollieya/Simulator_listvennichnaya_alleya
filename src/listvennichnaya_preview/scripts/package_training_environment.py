#!/usr/bin/env python3
"""Keep the original campus intact; store all route edits in a private variant."""
from pathlib import Path
import json,shutil,hashlib,copy,xml.etree.ElementTree as ET
from generate_preview import indent

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'data/training_sources'
BASE=ROOT/'models/listvennichnaya_preview_environment'
VARIANT=ROOT/'models/listvennichnaya_training_environment'
NS={'c':'http://www.collada.org/2005/11/COLLADASchema'}


def move_added_lawn_to_route(tree):
    # Gazebo 11 retains the original world's SDF DOM when a factory model
    # reuses its name. New visual names then dereference a missing SemanticPose.
    # Keep both background inventories identical; new elements belong to the
    # separately spawned route overlay.
    link=tree.find('model/link')
    route_path=ROOT/'models/listvennichnaya_training_loop/model.sdf'
    route=ET.parse(str(route_path));route_link=route.find('model/link')
    for node in list(route_link):
        if node.get('name')=='training_west_lawn':route_link.remove(node)
    for node in list(link):
        if node.get('name')=='training_west_lawn':
            link.remove(node);route_link.append(copy.deepcopy(node))
    indent(route.getroot());route.write(str(route_path),encoding='utf-8',xml_declaration=True)
    canonical=ET.parse(str(BASE/'model.sdf'))
    for tag in ['visual','collision']:
        expected={e.get('name') for e in canonical.findall('.//link/'+tag) if e.get('name')!='training_west_lawn'}
        actual={e.get('name') for e in tree.findall('.//link/'+tag)}
        assert actual==expected,('Background frame inventory changed',tag,actual-expected)


def main():
    tree=ET.parse(str(BASE/'model.sdf'))
    assert tree.find(".//visual[@name='training_west_lawn']") is not None,'Run finish_training_surface.py before packaging'
    files=[]
    for name in ['tree_relocation.json','surface_completion.json']:
        files.extend(json.loads((OUT/name).read_text())['files'])
    assets={record['path']:record for record in files if record['path'].endswith('.dae')}
    (VARIANT/'meshes').mkdir(parents=True,exist_ok=True)
    private=[]
    for relative,record in assets.items():
        original=ROOT/relative;target=VARIANT/original.relative_to(BASE)
        assert hashlib.sha256(original.read_bytes()).hexdigest()==record['sha256'],('Staged asset changed',relative)
        target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(str(original),str(target))
        for texture in ET.parse(str(original)).findall('c:library_images/c:image/c:init_from',NS):
            path=Path(texture.text)
            if path.is_absolute():continue
            source=(original.parent/path).resolve();dest=(target.parent/path).resolve()
            assert VARIANT.resolve() in dest.parents,('Texture outside private variant',dest)
            dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(str(source),str(dest))
        private.append(dict(path=str(target.relative_to(ROOT)),sha256=record['sha256']))
    for uri in tree.findall('.//geometry/mesh/uri'):
        if not uri.text.startswith('model://listvennichnaya_preview_environment/'):continue
        relative='models/'+uri.text[len('model://'):]
        if relative in assets:uri.text=uri.text.replace('model://listvennichnaya_preview_environment/','model://listvennichnaya_training_environment/',1)
    move_added_lawn_to_route(tree)
    indent(tree.getroot());tree.write(str(VARIANT/'model.sdf'),encoding='utf-8',xml_declaration=True)
    (VARIANT/'model.config').write_text('<model><name>Route environment</name><version>1.0</version><sdf version="1.6">model.sdf</sdf></model>')
    # Restore byte-for-byte original surfaces, trunks, canopies and LOD assets.
    restored=[]
    for folder in ['original_surfaces','original_trees']:
        for source in (OUT/folder).glob('*.dae'):
            target=BASE/'meshes'/source.name;shutil.copy2(str(source),str(target))
            restored.append(dict(path=str(target.relative_to(ROOT)),sha256=hashlib.sha256(target.read_bytes()).hexdigest()))
    original=ET.parse(str(BASE/'model.sdf'));link=original.find('model/link')
    for node in list(link):
        if node.get('name')=='training_west_lawn':link.remove(node)
    indent(original.getroot());original.write(str(BASE/'model.sdf'),encoding='utf-8',xml_declaration=True)
    report=dict(private_model='listvennichnaya_training_environment',private_assets=private,original_assets=restored,
                original_scene_restored=True,project_edits_only_in_variant=True)
    (OUT/'environment_variant.json').write_text(json.dumps(report,indent=2))
    print('ORIGINAL_SCENE_RESTORED',len(restored),'assets; project variant',len(private),'assets')


if __name__=='__main__':main()
