"""Restore source-backed arches after architecture and physics generation.

Cut derived copies only, interpolate UVs, preserve mapped barriers and footprints.
The dimensions are explicit assumptions, never an access/clearance certificate.
"""
import copy,json,math,xml.etree.ElementTree as ET
import numpy as np
NS={'c':'http://www.collada.org/2005/11/COLLADASchema'}

def clipped_mesh(source,target,Mesh,origin,u,n,length,config,remap_brick=False):
    tree=ET.parse(source);meshes=tree.findall('.//c:mesh',NS);assert len(meshes)==1
    mesh=meshes[0]
    sources={s.attrib['id']:np.fromstring(s.find('c:float_array',NS).text,sep=' ').reshape(-1,int(s.find('c:technique_common/c:accessor',NS).attrib['stride'])) for s in mesh.findall('c:source',NS)}
    vertices={v.attrib['id']:v.find("c:input[@semantic='POSITION']",NS).attrib['source'][1:] for v in mesh.findall('c:vertices',NS)}
    r=config['width_m']/2;z0=config['floor_z_m'];spring=z0+config['spring_height_above_floor_m']
    # Every plane is expressed as a*x+b*y+c*z <= d in local (s,v,z).
    planes=[(np.array([-1.,0,0]),.6),(np.array([1.,0,0]),length+.6),(np.array([0,1.,0]),r),(np.array([0,-1.,0]),r),(np.array([0,0,-1.]),1.)]
    profile=[(-r*math.cos(j*math.pi/config['arch_segments']),spring+r*math.sin(j*math.pi/config['arch_segments'])) for j in range(config['arch_segments']+1)]
    for (a,za),(b,zb) in zip(profile,profile[1:]):
        slope=(zb-za)/(b-a);planes.append((np.array([0,-slope,1.]),za-slope*a))
    result=Mesh();uv=[];removed=0;changed=0;textured=None
    def local(q):return np.array([(q[:2]-origin)@u,(q[:2]-origin)@n,q[2]])
    def split(poly,normal,bound):
        inside=[];outside=[]
        for a,b in zip(poly[-1:]+poly[:-1],poly):
            da=bound-local(a)@normal;db=bound-local(b)@normal;ia=da>=-1e-10;ib=db>=-1e-10
            if ia!=ib:
                q=a+(b-a)*da/(da-db);inside.append(q);outside.append(q)
            (inside if ib else outside).append(b)
        return inside,outside
    def emit(poly):
        for j in range(1,len(poly)-1):
            face=[poly[0],poly[j],poly[j+1]];before=len(result.v);result.tri(*[v[:3].tolist() for v in face])
            if textured and len(result.v)>before:uv.extend(v[3:5].tolist() for v in face)
    for node in mesh.findall('c:triangles',NS):
        inputs=node.findall('c:input',NS);stride=1+max(int(i.attrib['offset']) for i in inputs)
        position=next(i for i in inputs if i.attrib['semantic']=='VERTEX');texture=next((i for i in inputs if i.attrib['semantic']=='TEXCOORD'),None)
        if textured is None:textured=texture is not None
        assert textured==(texture is not None)
        indices=np.fromstring(node.find('c:p',NS).text,sep=' ',dtype=int).reshape(-1,3,stride)
        xyz=sources[vertices[position.attrib['source'][1:]]][indices[:,:,int(position.attrib['offset'])],:3]
        if textured:
            tex=sources[texture.attrib['source'][1:]][indices[:,:,int(texture.attrib['offset'])],:2].copy()
            if remap_brick:
                # The newly inspected 14-p01/04/07 photographs show exposed brick.
                # Change tile13 to tile1, retaining positions and within-tile UVs.
                mask=(tex[:,:,0]>.25)&(tex[:,:,0]<.5)&(tex[:,:,1]>.5)&(tex[:,:,1]<.625)
                tex[:,:,1][mask]+=.375
        local_xyz=np.stack(((xyz[:,:,:2]-origin)@u,(xyz[:,:,:2]-origin)@n,xyz[:,:,2]),axis=2)
        possible=(local_xyz[:,:,0].max(axis=1)>=-.6)&(local_xyz[:,:,0].min(axis=1)<=length+.6)&(local_xyz[:,:,1].max(axis=1)>=-r)&(local_xyz[:,:,1].min(axis=1)<=r)&(local_xyz[:,:,2].min(axis=1)<=spring+r)
        for k,tri in enumerate(xyz):
            poly=[np.concatenate((tri[j],tex[k,j])) if textured else tri[j] for j in range(3)]
            if not possible[k]:emit(poly);continue
            pending=poly
            for normal,bound in planes:
                if not pending:break
                pending,outside=split(pending,normal,bound);emit(outside)
            if pending:removed+=1
            changed+=1
    image=tree.find('c:library_images/c:image/c:init_from',NS)
    result.save(target,image.text if textured else None,uv if textured else None)
    return dict(source=source.name,target=target.name,source_triangles=sum(int(t.attrib['count']) for t in mesh.findall('c:triangles',NS)),output_triangles=len(result.v)//3,intersected_triangles=removed,candidates=changed,uv_interpolated=bool(textured))

def build(root,Mesh,G,bgeom,link,stats,write):
    from generate_preview import sub
    from architectural_completion import Textured,add_textured
    model=root/'models/listvennichnaya_preview_environment'
    cfg=json.loads((root/'config/building_passages.json').read_text('utf-8-sig'))
    features={f['id']:f for f in json.loads((root/'data/existing.enu.json').read_text('utf-8-sig'))['features']}
    for node in list(link):
        if node.attrib.get('name','').startswith('passage_'):link.remove(node)
    stats[:]=[s for s in stats if not s['name'].startswith('passage_')]
    audit=[];r=cfg['width_m']/2;floor=cfg['floor_z_m'];spring=floor+cfg['spring_height_above_floor_m']
    def collision(name,mesh):
        filename=name+'_collision.dae';mesh.save(model/'meshes'/filename)
        c=sub(link,'collision',name=name);sub(sub(sub(c,'geometry'),'mesh'),'uri','model://'+model.name+'/meshes/'+filename)
        c.append(copy.deepcopy(link.find('collision/surface')))
    for item in cfg['passages']:
        fid=item['building'];feature=features[item['way']];assert feature['properties']['tags'].get('tunnel')=='building_passage'
        geom=bgeom[fid];coords=feature['geometry']['coordinates'];a=np.array(coords[0]);b=np.array(coords[-1]);length=float(np.linalg.norm(b-a));u=(b-a)/length;n=np.array([-u[1],u[0]])
        assert max(abs((np.array(q)-a)@n) for q in coords)<.002,'Nonlinear passage needs a separate model'
        cuts=[]
        for kind,name in [('visual',item['visual']),('collision','building_'+fid.replace('/','_'))]:
            node=next(v for v in link.findall(kind) if v.attrib['name']==name);uri=node.find('geometry/mesh/uri')
            source=model/uri.text.split('/'+model.name+'/',1)[1].replace('_passage_cut.dae','.dae')
            target=source.with_name(source.stem+'_passage_cut.dae')
            record=clipped_mesh(source,target,Mesh,a,u,n,length,cfg,kind=='visual' and item.get('replace_red_plaster_with_brick',False));cuts.append(dict(record,kind=kind))
            uri.text='model://'+model.name+'/meshes/'+target.name
            for stat in stats:
                if stat['name']==name:stat['triangles']=record['output_triangles']
        # Facade finish is 15mm outside the immutable footprint. Join that
        # displayed plane, with 1mm overlap, instead of leaving a sky slit.
        lining_host=geom.buffer(.016)
        def ends(v,z):
            lo=(a-u*2+n*v).tolist();hi=(b+u*2+n*v).tolist();parts=G.load({'type':'LineString','coordinates':[lo,hi]}).inter(lining_host).lines()
            points=[q for part in parts for q in part];assert points
            points.sort(key=lambda q:(np.array(q)-a)@u)
            return [[*points[0],z],[*points[-1],z]]
        out=Textured(Mesh);material=item['lining_material']
        profile=[(-r,floor),(-r,spring)]+[(-r*math.cos(j*math.pi/cfg['arch_segments']),spring+r*math.sin(j*math.pi/cfg['arch_segments'])) for j in range(1,cfg['arch_segments']+1)]+[(r,floor)]
        # Match the facade atlas's roughly 2m repeat. A single UV square over
        # the 14m tunnel would stretch brick courses to implausible dimensions.
        walked=0.;long_tiles=math.ceil(length/2)
        for start,end in zip(profile,profile[1:]):
            start=np.array(start);end=np.array(end);distance=float(np.linalg.norm(end-start))
            stops=[0.]+[2*k-walked for k in range(math.floor(walked/2)+1,math.ceil((walked+distance)/2)) if 1e-8<2*k-walked<distance-1e-8]+[distance]
            for lo,hi in zip(stops,stops[1:]):
                v0,z0=start+(end-start)*(lo/distance);v1,z1=start+(end-start)*(hi/distance)
                p0,p1=map(np.array,ends(v0,z0));q0,q1=map(np.array,ends(v1,z1))
                uv0=(walked+lo)/2-math.floor((walked+(lo+hi)/2)/2);uv1=uv0+(hi-lo)/2
                for j in range(long_tiles):
                    a0=p0+(p1-p0)*j/long_tiles;a1=p0+(p1-p0)*(j+1)/long_tiles
                    b0=q0+(q1-q0)*j/long_tiles;b1=q0+(q1-q0)*(j+1)/long_tiles
                    # Normals face into the tunnel, including its underside.
                    out.quad(a0.tolist(),b0.tolist(),b1.tolist(),a1.tolist(),material,[(0,uv0),(0,uv1),(1,uv1),(1,uv0)])
            walked+=distance
        name='passage_'+fid.replace('/','_')+'_lining'
        add_textured(root,name,out,link,stats,sub);collision(name,out.mesh)
        shape=G.load(feature['geometry']).buffer(r).inter(geom)
        deck=Mesh();deck.slab(shape,floor,tile=4)
        name='passage_'+fid.replace('/','_')+'_floor';path=model/'meshes'/(name+'.dae')
        material_config=json.loads((root/'config/environment_details.json').read_text('utf-8-sig'))['surface_materials']['walkways']
        deck.save(path,'../materials/textures/'+material_config['texture'],[[p[0]/material_config['tile_m'],p[1]/material_config['tile_m']] for p in deck.v],repeat_v=True)
        v=sub(link,'visual',name=name);sub(sub(sub(v,'geometry'),'mesh'),'uri','model://'+model.name+'/meshes/'+path.name)
        script=sub(sub(v,'material'),'script');sub(script,'uri','model://'+model.name+'/materials/scripts');sub(script,'uri','model://'+model.name+'/materials/textures');sub(script,'name','campus/asphalt_baked')
        stats.append(dict(name=name,triangles=len(deck.v)//3,collision=True,same_visual_collision_mesh=False));collision(name,deck)
        audit.append(dict(**item,length_from_mapped_axis_m=length,floor_area_m2=shape.area,cuts=cuts,arch_width_assumed_m=cfg['width_m'],spring_z_assumed_m=spring,crown_z_assumed_m=spring+r,barriers_modified=False))
    result=dict(status=cfg['status'],passages=audit,deferred=cfg['deferred'],raw_geodata_changed=False,vehicle_changed=False,route_authorized=False,dimensions_measured=False)
    architecture_path=root/'docs/architectural_completion_audit.json'
    if architecture_path.exists():
        architecture=json.loads(architecture_path.read_text('utf-8-sig'))
        for record in architecture['buildings']:
            item=next((p for p in audit if p['building']==record['building']),None)
            if item:
                record['passage_postprocess']='docs/building_passages_audit.json'
                record['window_registry_basis']='Canonical facade before arch clipping; final visible triangles are in the passage_cut mesh'
                record['triangles_after_passage_cut']=item['cuts'][0]['output_triangles']
                if item.get('replace_red_plaster_with_brick'):
                    record['source']=item['source'];record['exposed_brick_photo_confirmed']=True
        write(architecture_path,architecture)
    write(root/'docs/building_passages_audit.json',result)
    return result
