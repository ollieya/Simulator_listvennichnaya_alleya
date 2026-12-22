"""Современный гранитный портик26 по официальной фотофиксации декабря2024."""
from pathlib import Path
import json,math,xml.etree.ElementTree as ET
import numpy as np
from PIL import Image,ImageDraw
NS={'c':'http://www.collada.org/2005/11/COLLADASchema'}

def textures(root):
    dest=root/'models/listvennichnaya_preview_environment/materials/textures';dest.mkdir(parents=True,exist_ok=True)
    rng=np.random.RandomState(261219);n=512
    noise=rng.normal(0,6,(n,n));fleck=(rng.random((n,n))>.94)*rng.uniform(-28,22,(n,n))
    grain=noise+fleck
    rgb=np.array([139,111,105])[None,None,:]+grain[:,:,None]
    Image.fromarray(np.uint8(np.clip(rgb,0,255)),'RGB').save(dest/'modern26_granite.png')
    # Metric herringbone repeat, brick200×100mm; no fake cracks or survey marks.
    tile=Image.new('RGB',(512,512),(166,157,144));draw=ImageDraw.Draw(tile)
    unit=32
    for i in range(-20,25):
        for j in range(-20,25):
            x=(2*i+j)*unit;y=(-2*i+j)*unit
            variation=int(rng.randint(-9,10));color=(142+variation,91+variation,75+variation)
            draw.rectangle((x+2,y+2,x+2*unit-2,y+unit-2),fill=color)
            draw.rectangle((x+2,y+unit+2,x+unit-2,y+3*unit-2),fill=(145+variation,99+variation,82+variation))
    rough=np.asarray(tile,dtype=float)+rng.normal(0,2,(512,512,1))
    Image.fromarray(np.uint8(np.clip(rough,0,255)),'RGB').save(dest/'modern26_pavers.png')

def textured(root,Mesh,name,mesh,texture,uv,link,stats,sub):
    if not mesh.v:return
    model=root/'models/listvennichnaya_preview_environment'
    mesh.save(model/'meshes'/(name+'.dae'),'../materials/textures/'+texture,uv,repeat_v=True)
    visual=sub(link,'visual',name=name);sub(sub(sub(visual,'geometry'),'mesh'),'uri','model://'+model.name+'/meshes/'+name+'.dae');sub(visual,'cast_shadows','true')
    stats.append(dict(name=name,triangles=len(mesh.v)//3,collision=False,same_visual_collision_mesh=False))

def cut_old(root,link,stats,origin,u,n,length,config,Mesh):
    """Clip triangles and interpolate UVs at the actual portico cut volume."""
    visual=next((v for v in link.findall('visual') if v.attrib['name']=='completed_architecture_corpus26'),None)
    if visual is None:return {'cut_triangles':0,'status':'no replaced architecture visual'}
    model=root/'models/listvennichnaya_preview_environment';uri=visual.find('geometry/mesh/uri')
    # Always derive from the uncut architecture, never re-clip rounded output.
    # Repeated refreshes would otherwise accumulate narrow boundary fragments.
    source=model/'meshes/completed_architecture_corpus26.dae'
    tree=ET.parse(source);mesh=tree.find('.//c:mesh',NS);vertices=mesh.find('c:vertices/c:input',NS).attrib['source'].lstrip('#')
    raw=[float(v) for v in mesh.find("c:source[@id='%s']/c:float_array"%vertices,NS).text.split()]
    xyz=np.array(raw).reshape(-1,3);removed=0;clipped=0;result=Mesh();uv=[]
    bounds=[(-.35,length+.35),(-config['glazing_recess_m']-.3,1.6),(-100,config['ceiling_z_m']+.12)]
    def coordinate(v,axis):
        return float((v[:2]-origin)@(u if axis==0 else n)) if axis<2 else float(v[2])
    def split(poly,axis,bound,less):
        inside=[];outside=[]
        for a,b in zip(poly[-1:]+poly[:-1],poly):
            da=(bound-coordinate(a,axis)) if less else (coordinate(a,axis)-bound)
            db=(bound-coordinate(b,axis)) if less else (coordinate(b,axis)-bound)
            ia,ib=da>=-1e-10,db>=-1e-10
            if ia!=ib:
                q=a+(b-a)*da/(da-db);inside.append(q);outside.append(q)
            (inside if ib else outside).append(b)
        return inside,outside
    def emit(poly):
        for j in range(1,len(poly)-1):
            face=[poly[0],poly[j],poly[j+1]];before=len(result.v)
            result.tri(*[v[:3].tolist() for v in face])
            if len(result.v)>before:uv.extend(v[3:5].tolist() for v in face)
    for tri in mesh.findall('c:triangles',NS):
        inputs=tri.findall('c:input',NS);stride=1+max(int(i.attrib['offset']) for i in inputs);vo=int(next(i for i in inputs if i.attrib['semantic']=='VERTEX').attrib['offset'])
        texture=next(i for i in inputs if i.attrib['semantic']=='TEXCOORD');to=int(texture.attrib['offset'])
        texcoords=np.fromstring(mesh.find("c:source[@id='%s']/c:float_array"%texture.attrib['source'][1:],NS).text,sep=' ').reshape(-1,2)
        indices=list(map(int,tri.find('c:p',NS).text.split()))
        for i in range(0,len(indices),3*stride):
            face=indices[i:i+3*stride]
            poly=[np.concatenate((xyz[face[j*stride+vo]],texcoords[face[j*stride+to]])) for j in range(3)]
            local=np.array([[coordinate(v,k) for k in range(3)] for v in poly])
            if any(local[:,k].max()<low-1e-9 or local[:,k].min()>high+1e-9 for k,(low,high) in enumerate(bounds)):
                emit(poly);continue
            before=len(result.v);pending=poly
            for k,(low,high) in enumerate(bounds):
                for bound,less in [(low,False),(high,True)]:
                    if not pending:break
                    pending,outside=split(pending,k,bound,less);emit(outside)
            if pending:removed+=1
            if len(result.v)>before:clipped+=1
    left=len(result.v)//3
    target=model/'meshes/completed_architecture_corpus26_modern_cut.dae'
    result.save(target,'../materials/textures/architecture_atlas.png',uv)
    uri.text='model://'+model.name+'/meshes/'+target.name
    for record in stats:
        if record['name']=='completed_architecture_corpus26':record['triangles']=left;record['modern_ground_portico_cut']=True
    return {'cut_triangles':removed,'clipped_boundary_triangles':clipped,'retained_triangles':left,'upper_facade_retained':True,'method':'Six-plane triangle clipping with interpolated original UV coordinates'}

def build(root,Mesh,add,G,bgeom,oriented,write,link,mesh_stats):
    from generate_preview import sub
    config=json.loads((root/'config/modern_entrances.json').read_text(encoding='utf-8-sig'));textures(root)
    for visual in list(link.findall('visual')):
        if visual.attrib['name'].startswith('modern26_'):link.remove(visual)
    mesh_stats[:]=[r for r in mesh_stats if not r['name'].startswith('modern26_')]
    ring=oriented(bgeom[config['building']].polygons()[0][0]);indices=config['front_edges'];a=np.array(ring[indices[0]],float);b=np.array(ring[indices[-1]+1],float)
    length=float(np.linalg.norm(b-a));u=(b-a)/length;n=np.array([u[1],-u[0]]);yaw=math.atan2(u[1],u[0]);floor=config['platform_z_m'];ceiling=config['ceiling_z_m'];recess=config['glazing_recess_m']
    def p(s,v,z):return [float(a[0]+u[0]*s+n[0]*v),float(a[1]+u[1]*s+n[1]*v),z]
    def box(mesh,s,v,z,w,d,h):
        q=p(s,v,z);mesh.box(q[0],q[1],z,w,d,h,yaw)
    cut=cut_old(root,link,mesh_stats,a,u,n,length,config,Mesh)
    stone=Mesh();roof=Mesh();glass=Mesh();metal=Mesh();walls=Mesh()
    width=config['column_width_m'];depth=config['column_depth_m'];centers=np.linspace(width/2,length-width/2,config['columns'])
    for s in centers:
        box(stone,float(s),.08,floor,width,depth,ceiling-floor)
        box(stone,float(s),.08,floor,width+.10,depth+.10,.12)
        box(stone,float(s),.08,ceiling-.12,width+.14,depth+.14,.12)
    box(stone,length/2,-recess/2+.18,floor-.13,length,recess+.75,.13)
    box(roof,length/2,-recess/2+.18,ceiling,length+.22,recess+.9,.18)
    # Mesh.box intentionally omits its bottom. The portico is viewed from below:
    # close the soffit explicitly rather than exposing sky behind the front beam.
    roof.quad(p(-.11,-recess-.27,ceiling),p(length+.11,-recess-.27,ceiling),p(length+.11,.63,ceiling),p(-.11,.63,ceiling))
    # Dark reveals give the recessed glazing a visible architectural depth.
    for s in [0,length]:walls.quad(p(s,-recess,floor),p(s,.48,floor),p(s,.48,ceiling),p(s,-recess,ceiling))
    glass.quad(p(0,-recess,floor),p(length,-recess,floor),p(length,-recess,ceiling),p(0,-recess,ceiling))
    for s in np.linspace(0,length,13):box(metal,float(s),-recess+.035,floor,.055,.075,ceiling-floor-.05)
    for z in [floor+.03,ceiling-.65,ceiling-.08]:box(metal,length/2,-recess+.035,z,length,.075,.055)
    count=config['steps'];base=.12;rise=(floor-base)/count
    for k in range(count):
        front=.5+(count-k)*.36
        box(stone,length/2,front/2,base,length,front,(k+1)*rise)
    textured(root,Mesh,'modern26_granite',stone,'modern26_granite.png',[[float((np.array(v[:2])-a)@u),v[2]] for v in stone.v],link,mesh_stats,sub)
    add('modern26_ceiling',roof,(.52,.51,.48,1),False)
    add('modern26_reveals',walls,(.46,.27,.22,1),False)
    add('modern26_glazing',glass,(.31,.39,.42,1),False,shadows=False)
    add('modern26_frames',metal,(.38,.42,.42,1),False,shadows=False)
    surfaces=json.loads((root/'data/generated_surface_polygons.enu.json').read_text());allowed=G.merge(G.polygon(poly) for key in ['terrain','main','side'] for poly in surfaces[key]);road=G.merge(G.polygon(poly) for poly in surfaces['main']);water=G.merge(G.polygon(poly) for poly in surfaces['ponds'])
    q=[p(-.6,1.8,0)[:2],p(length+.6,1.8,0)[:2],p(length+.6,config['paving_depth_m'],0)[:2],p(-.6,config['paving_depth_m'],0)[:2]]
    paving=G.polygon([q+[q[0]]]).inter(allowed).diff(road.buffer(.18)).diff(water).diff(G.merge(bgeom.values()))
    pavement=Mesh();pavement.surface(paving,config['paving_z_m'],tile=4)
    uv=[[float((np.array(v[:2])-a)@u)/1.6,float((np.array(v[:2])-a)@n)/1.6] for v in pavement.v]
    textured(root,Mesh,'modern26_paving',pavement,'modern26_pavers.png',uv,link,mesh_stats,sub)
    result={'config':config,'front_length_m':length,'column_centers_xyz':[p(float(s),.08,floor) for s in centers],
            'paving_area_m2':paving.area,'road_overlap_m2':paving.inter(road).area,'old_ground_facade':cut,
            'physics_changed':False,'existing_building_footprint_changed':False,'source_photo_used_as_texture':False}
    write(root/'docs/modern_entrances_audit.json',result)
    return result
