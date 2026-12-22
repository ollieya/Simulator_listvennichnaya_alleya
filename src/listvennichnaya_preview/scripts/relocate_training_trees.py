#!/usr/bin/env python3
"""Translate complete trees, including LOD and physical trunks, off terminal paving."""
from pathlib import Path
import hashlib
import json
import math
import shutil
import xml.etree.ElementTree as ET
import numpy as np
import planar_geos as G
from generate_preview import Mesh
import avenue_trees
import vegetation_lod

ROOT=Path(__file__).resolve().parents[1]
TASK=ROOT.parents[1]
OUT=ROOT/'data/training_sources'
NS={'c':'http://www.collada.org/2005/11/COLLADASchema'}


def read(path):return json.loads(path.read_text())
def key(p):return tuple(round(v,5) for v in p)


def main():
    route=read(ROOT/'data/training_route.json')
    terminals=G.merge(G.load(dict(type='LineString',coordinates=t.get('divider_points',t['points']))).buffer(t.get('width_m',route['width_m'])/2,24) for t in route['terminals'])
    audit=read(ROOT/'docs/generation_audit.json')
    trees=[f for f in audit['furniture'] if f['kind']=='tree' and not f['status'].startswith('omitted')]
    avenue=read(ROOT/'docs/avenue_trees_audit.json')['trees']
    surfaces=read(ROOT/'data/generated_surface_polygons.enu.json')
    paved=G.merge(G.polygon(p) for name in ['main','side','curbs'] for p in surfaces[name])
    features=read(ROOT/'data/existing.enu.json')['features']
    blocked=G.merge(G.load(f['geometry']).buffer(1) for f in features if f['properties']['category']=='buildings'
                    or f['geometry']['type']=='Polygon' and f['properties'].get('tags',{}).get('natural')=='water')
    obstacles=[f['xy'] for f in audit['furniture'] if f['kind'] in ['bench','lamp'] and not f['status'].startswith('omitted')]
    candidates=[f for f in trees if G.point(f['xy']).distance(terminals)<1.2]
    moves=[];moved_keys={key(t['xy']) for t in candidates}
    occupied=[f['xy'] for f in trees if key(f['xy']) not in moved_keys]+obstacles
    for tree in candidates:
        old=tree['xy'];found=None
        for distance in np.arange(2,30,.5):
            for angle in np.linspace(0,math.tau,48,endpoint=False):
                new=[old[0]+distance*math.cos(angle),old[1]+distance*math.sin(angle)];p=G.point(new)
                if p.distance(terminals)<2 or p.distance(paved)<1.0 or p.distance(blocked)<1.0:continue
                if any(math.dist(new,q)<4 for q in occupied):continue
                found=new;break
            if found is not None:break
        assert found is not None,('No clear destination for tree',old)
        occupied.append(found);moves.append(dict(source=tree['source'],original_xy=old,xy=found,
                        delta=[found[i]-old[i] for i in [0,1]],new_path_clearance_m=G.point(found).distance(terminals)))
    move_map={key(m['original_xy']):m['delta'] for m in moves}
    assert all(any(key(t['xy'])==key(m['original_xy']) for t in avenue) for m in moves),'Non-avenue tree requires explicit mesh association'
    model=ROOT/'models/listvennichnaya_preview_environment/meshes'
    backup=OUT/'original_trees';backup.mkdir(parents=True,exist_ok=True)
    # A changed connector can release a previously moved tree. Always start
    # from the saved complete trees, including their former LOD batches.
    for original in backup.glob('*.dae'):shutil.copy2(str(original),str(model/original.name))
    records=[]

    def translate(name,owners):
        path=model/(name+'.dae')
        if not path.exists():return
        original=backup/path.name
        if not original.exists():shutil.copy2(str(path),str(original))
        tree=ET.parse(str(original));root=tree.getroot()
        mesh=root.find('.//c:mesh',NS);tri=mesh.find('c:triangles',NS)
        assert int(tri.get('count'))==len(owners),(name,int(tri.get('count')),len(owners))
        inputs=tri.findall('c:input',NS);stride=max(int(e.get('offset')) for e in inputs)+1
        offset=int(next(e for e in inputs if e.get('semantic')=='VERTEX').get('offset'))
        vertex_source=mesh.find('c:vertices/c:input',NS).get('source')
        array=next(e for e in mesh.findall('c:source',NS) if '#'+e.get('id')==vertex_source).find('c:float_array',NS)
        coords=np.array(list(map(float,array.text.split()))).reshape(-1,3)
        indices=np.array(list(map(int,tri.find('c:p',NS).text.split()))).reshape(-1,3,stride)[:,:,offset]
        assignments={}
        for ids,owner in zip(indices,owners):
            delta=move_map.get(owner)
            if delta is None:continue
            for index in ids:
                if int(index) in assignments:assert assignments[int(index)]==delta,'Tree vertices unexpectedly shared'
                assignments[int(index)]=delta
        if not assignments:return
        for index,delta in assignments.items():coords[index,:2]+=delta
        array.text=' '.join('%.7f'%v for v in coords.flat)
        # Preserve UVs, normals, texture bindings and geometry order.
        ET.register_namespace('',NS['c']);tree.write(str(path),encoding='utf-8',xml_declaration=True)
        records.append(dict(path=str(path.relative_to(ROOT)),moved_vertices=len(assignments),
                            original_sha256=hashlib.sha256(original.read_bytes()).hexdigest(),
                            sha256=hashlib.sha256(path.read_bytes()).hexdigest()))

    # Physical cylinders and the tiny root cores have an unambiguous nearest base.
    def cylinders(name):
        path=model/(name+'.dae');original=backup/path.name
        source=original if original.exists() else path
        mesh=ET.parse(str(source)).find('.//c:mesh',NS);tri=mesh.find('c:triangles',NS)
        inputs=tri.findall('c:input',NS);stride=max(int(e.get('offset')) for e in inputs)+1
        offset=int(next(e for e in inputs if e.get('semantic')=='VERTEX').get('offset'))
        pos_source=mesh.find('c:vertices/c:input',NS).get('source')
        array=next(e for e in mesh.findall('c:source',NS) if '#'+e.get('id')==pos_source).find('c:float_array',NS)
        coords=np.array(list(map(float,array.text.split()))).reshape(-1,3)
        indices=np.array(list(map(int,tri.find('c:p',NS).text.split()))).reshape(-1,3,stride)[:,:,offset]
        owners=[]
        for ids in indices:
            centroid=coords[ids,:2].mean(axis=0)
            nearest=min(trees,key=lambda t:math.dist(t['xy'],centroid))
            owners.append(key(nearest['xy']) if math.dist(nearest['xy'],centroid)<.8 else None)
        translate(name,owners)
    cylinders('wood_trunks_benches');cylinders('wood_trunks_benches_visual')
    packets={}
    for t in avenue:packets.setdefault((math.floor(t['xy'][0]/70),math.floor(t['xy'][1]/70)),[]).append(t)
    for (ix,iy),items in packets.items():
        if not any(key(t['xy']) in move_map for t in items):continue
        stems=[];leaves=[[],[],[]];lod_stems=[];lod_leaves=[]
        for t in items:
            owner=key(t['xy']);stem=Mesh();crowns=[Mesh(),Mesh(),Mesh()]
            seed=vegetation_lod.seed_for(t['source'],t['xy'])
            avenue_trees.larch(stem,crowns,*t['xy'],t['height_m'],t['crown_radius_m'],seed,t['quality'])
            stems.extend([owner]*(len(stem.v)//3))
            for i,crown in enumerate(crowns):leaves[i].extend([owner]*(len(crown.v)//3))
            stem=Mesh();leaf=Mesh();vegetation_lod.avenue_tree(stem,leaf,t)
            lod_stems.extend([owner]*(len(stem.v)//3));lod_leaves.extend([owner]*(len(leaf.v)//3))
        suffix='_%d_%d'%(ix,iy)
        translate('avenue_larch_stems'+suffix,stems)
        translate('avenue_larch_stems'+suffix+'_visual',stems)
        for i,owners in enumerate(leaves):translate('avenue_larch_needles_'+str(i)+suffix,owners)
        translate('lod_avenue_stems'+suffix,lod_stems);translate('lod_avenue_foliage'+suffix,lod_leaves)
    # Supplemental sprays were batched separately by the reference-photo revision.
    owners=[[],[],[]]
    class SkipMesh:
        v=()
        def tri(self,*args):pass
    for t in avenue:
        row=t.get('layout') or {};station=row.get('nominal_station_from_S1_m')
        if not (row.get('row','').endswith('_main') and station is not None and 15<=station<=370 and int(station)//10%3==int(row['side']==1)):continue
        extra=[Mesh(),Mesh(),Mesh()]
        avenue_trees.larch(Mesh(),[SkipMesh() for _ in range(3)],*t['xy'],t['height_m'],t['crown_radius_m'],vegetation_lod.seed_for(t['source'],t['xy']),t['quality'],extra)
        for i,leaf in enumerate(extra):owners[i].extend([key(t['xy'])]*(len(leaf.v)//3))
    for i,items in enumerate(owners):translate('alley_reference_row_sprays_'+str(i),items)
    (ROOT/'config/training_tree_moves.json').write_text(json.dumps(dict(moves=moves),ensure_ascii=False,indent=2))
    effective=[m['xy'] if (m:=next((m for m in moves if key(m['original_xy'])==key(t['xy'])),None)) else t['xy'] for t in trees]
    remaining=[p for p in effective if G.point(p).distance(terminals)<.45]
    assert not remaining,('Tree on terminal pavement',remaining)
    report=dict(moved_trees=len(moves),moves=moves,files=records,all_new_paths_clear_of_tree_bases=True)
    (OUT/'tree_relocation.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
    print(json.dumps(report,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
