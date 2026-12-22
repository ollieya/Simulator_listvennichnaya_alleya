#!/usr/bin/env python3
"""Remove the straight pavement through the west loop, preserving mesh UVs."""
from pathlib import Path
import json,math,shutil,hashlib,xml.etree.ElementTree as ET
import numpy as np
import planar_geos as G
from generate_preview import Mesh,indent
from training_sensors import element as sub

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'data/training_sources'
NS={'c':'http://www.collada.org/2005/11/COLLADASchema'}


def clip_polygon(poly,values,keep_inside):
    result=[]
    for a,b in zip(poly,poly[1:]+poly[:1]):
        av,bv=values(a),values(b)
        ai=av>=-1e-10 if keep_inside else av<=1e-10
        bi=bv>=-1e-10 if keep_inside else bv<=1e-10
        if ai:result.append(a)
        if ai!=bi and abs(av-bv)>1e-15:result.append(a+(b-a)*(av/(av-bv)))
    return result


def main():
    route=json.loads((ROOT/'data/training_route.json').read_text())
    west=next(t for t in route['terminals'] if t['name']=='west')
    origin=west['origin'];c,s=math.cos(west['yaw']),math.sin(west['yaw'])
    def local(p):
        dx,dy=p[0]-origin[0],p[1]-origin[1]
        return dx*c+dy*s,-dx*s+dy*c
    planes=[lambda p:local(p)[0],lambda p:200-local(p)[0],
            lambda p:local(p)[1]+4.25,lambda p:4.25-local(p)[1]]
    def xy(x,y):return [origin[0]+x*c-y*s,origin[1]+x*s+y*c]
    mask=G.polygon([[xy(0,-4.25),xy(200,-4.25),xy(200,4.25),xy(0,4.25),xy(0,-4.25)]])
    model=ROOT/'models/listvennichnaya_preview_environment';backup=OUT/'original_surfaces';backup.mkdir(parents=True,exist_ok=True)
    files=[]
    for name in ['road','speed_bumps','curbs','ramp','walkways']:
        for suffix in ['', '_visual']:
            path=model/'meshes'/(name+suffix+'.dae')
            if not path.exists():continue
            canonical=backup/path.name
            if not canonical.exists():shutil.copy2(str(path),str(canonical))
            root=ET.parse(str(canonical)).getroot();mesh=root.find('.//c:mesh',NS)
            tri=mesh.find('c:triangles',NS);inputs=tri.findall('c:input',NS)
            stride=max(int(e.get('offset')) for e in inputs)+1
            arrays={e.get('id'):np.array(list(map(float,e.find('c:float_array',NS).text.split()))) for e in mesh.findall('c:source',NS)}
            vertex_input=mesh.find('c:vertices/c:input',NS)
            pos=arrays[vertex_input.get('source')[1:]].reshape(-1,3)
            normal_input=next(e for e in inputs if e.get('semantic')=='NORMAL')
            normals=arrays[normal_input.get('source')[1:]].reshape(-1,3)
            vertex_offset=int(next(e for e in inputs if e.get('semantic')=='VERTEX').get('offset'))
            normal_offset=int(normal_input.get('offset'))
            texture_input=next((e for e in inputs if e.get('semantic')=='TEXCOORD'),None)
            coords=arrays[texture_input.get('source')[1:]].reshape(-1,2) if texture_input is not None else None
            indices=np.array(list(map(int,tri.find('c:p',NS).text.split()))).reshape(-1,3,stride)
            result=Mesh();uv=[];changed=0
            def emit(poly):
                for i in range(1,len(poly)-1):
                    vertices=[poly[0],poly[i],poly[i+1]];before=len(result.v)
                    result.tri(*[v[:3].tolist() for v in vertices])
                    if len(result.v)==before:continue
                    result.norm[-3:]=[(v[3:6]/max(1e-12,np.linalg.norm(v[3:6]))).tolist() for v in vertices]
                    if coords is not None:uv.extend(v[6:8].tolist() for v in vertices)
            for triangle in indices:
                poly=[]
                for vertex in triangle:
                    values=[*pos[vertex[vertex_offset]],*normals[vertex[normal_offset]]]
                    if coords is not None:values.extend(coords[vertex[int(texture_input.get('offset'))]])
                    poly.append(np.array(values,dtype=float))
                if any(all(plane(v)<-1e-8 for v in poly) for plane in planes):emit(poly);continue
                changed+=1;remaining=poly
                for plane in planes:
                    if not remaining:break
                    emit(clip_polygon(remaining,plane,False))
                    remaining=clip_polygon(remaining,plane,True)
            image=root.find('c:library_images/c:image/c:init_from',NS)
            result.save(path,image.text if image is not None else None,uv if image is not None else None,repeat_v=True)
            files.append(dict(path=str(path.relative_to(ROOT)),clipped_triangles=changed,
                              sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
    surfaces=json.loads((ROOT/'data/generated_surface_polygons.enu.json').read_text())
    removed=G.merge(G.polygon(p) for key in ['main','side','curbs'] for p in surfaces[key]).inter(mask)
    lawn=Mesh();lawn.surface(removed,0,tile=2)
    lawn_path=model/'meshes/training_west_lawn.dae'
    lawn.save(lawn_path,'../materials/textures/autumn_ground.png',[[p[0]/1.8,p[1]/1.8] for p in lawn.v],repeat_v=True)
    sdf_path=model/'model.sdf';tree=ET.parse(str(sdf_path));link=tree.find('model/link')
    for node in list(link):
        if node.get('name')=='training_west_lawn':link.remove(node)
    visual=sub(link,'visual',name='training_west_lawn')
    geometry=sub(visual,'geometry');sub(sub(geometry,'mesh'),'uri','model://'+model.name+'/meshes/training_west_lawn.dae')
    material=sub(visual,'material');script=sub(material,'script')
    sub(script,'uri','model://'+model.name+'/materials/scripts');sub(script,'uri','model://'+model.name+'/materials/textures')
    sub(script,'name','campus/autumn_lawn');sub(visual,'cast_shadows','false')
    collision=sub(link,'collision',name='training_west_lawn')
    geometry=sub(collision,'geometry');sub(sub(geometry,'mesh'),'uri','model://'+model.name+'/meshes/training_west_lawn.dae')
    indent(tree.getroot());tree.write(str(sdf_path),encoding='utf-8',xml_declaration=True)
    for path in [lawn_path,sdf_path]:files.append(dict(path=str(path.relative_to(ROOT)),sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
    report=dict(removed_straight_paving_m2=removed.area,cut_rectangle=[xy(0,-4.25),xy(200,4.25)],files=files)
    (OUT/'surface_completion.json').write_text(json.dumps(report,indent=2))
    print('STRAIGHT_ROAD_REMOVED',removed.area,'m2')


if __name__=='__main__':main()
