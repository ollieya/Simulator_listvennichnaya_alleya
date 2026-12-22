"""Индивидуальные фасады с проёмами, откосами и конструктивными деталями.

Контур OSM и физические меши не редактируются. Заменяются только старые visual,
включая художественные фотополосы. Размеры из конфигурации остаются оценками;
в аудите сохраняются реальные вершины каждой новой оконной рамы для камер.
"""
from pathlib import Path
import json, math, xml.etree.ElementTree as ET
import numpy as np
from PIL import Image, ImageDraw, ImageFont

NS={'c':'http://www.collada.org/2005/11/COLLADASchema'}
TILES={'cream_plaster':0,'red_brick':1,'pale_brick':2,'sand_brick':3,
       'white_frame':4,'concrete':5,'metal':6,'dark':7,'glass0':8,'glass1':9,
       'glass2':10,'aged_frame':11,'wood':12,'red_plaster':13,
       'warm_plaster':14,'roof':15,'rusticated':16,'panel':17,'black_metal':18}


def atlas(root):
    """Статистические материалы, а не сгенерированные фотографии фасадов."""
    rng=np.random.RandomState(261214);n=256
    y,x=np.mgrid[:n,:n]
    bases=[(221,214,195),(150,79,64),(211,204,180),(188,166,135),
           (221,222,210),(154,151,140),(137,146,143),(42,45,43),
           (115,133,141),(135,147,150),(146,155,157),(171,164,143),
           (105,75,53),(166,78,67),(216,201,175),(116,127,129),
           (219,211,193),(226,218,200),(65,70,65)]
    out=Image.new('RGB',(1024,2048),(190,185,173))
    for index,base in enumerate(bases):
        value=rng.normal(0,1.6,(n,n))+2*np.sin(x*.063)*np.cos(y*.037)
        pixels=np.array(base)[None,None,:]+value[:,:,None]
        if index in [1,2,3]:
            row=y//8;shift=(row%2)*16
            joints=(y%8==0)|((x+shift)%32==0)
            brick_noise=2.2*np.sin((x+shift)//32*2.71+row*1.73)
            pixels+=brick_noise[:,:,None]
            mortar=np.array((139,128,112) if index==1 else (164,158,142))
            pixels[joints]=mortar+rng.normal(0,1,(joints.sum(),1))
        elif index in [8,9,10]:
            # Restrained static sky/reflection field; it is not a real-time mirror.
            gradient=(1-y/n)*34-18
            pixels+=gradient[:,:,None]
            pixels+=((x>n*.54)&(x<n*.59))[:,:,None]*5
            pixels+=((y>n*.58)&(y<n*.62))[:,:,None]*3
        elif index==13:
            plaster=(np.sin(x*.09+y*.047)+np.sin(y*.116-x*.023))>1.82
            pixels[plaster]=np.array([191,163,137])+rng.normal(0,2,(plaster.sum(),1))
        elif index==16:
            joints=(y%80<2)|(((x+(y//80%2)*128)%256<2)&(y%80>2))
            pixels[joints]-=22
        elif index==15:
            pixels[x%32<2]+=17
        elif index in [4,11]:
            pixels-=((x%64)<2)[:,:,None]*7
        im=Image.fromarray(np.uint8(np.clip(pixels,0,255)),'RGB')
        out.paste(im,((index%4)*n,(index//4)*n))
    dest=root/'models/listvennichnaya_preview_environment/materials/textures/architecture_atlas.png'
    out.save(dest,optimize=True)
    return dest


class Textured:
    def __init__(self,Mesh):self.Mesh=Mesh;self.mesh=Mesh();self.uv=[]
    def uvmap(self,tile,p):
        tile=TILES.get(tile,tile)
        return [(tile%4+.006+.988*p[0])/4,
                1-(tile//4+1)/8+(.006+.988*p[1])/8]
    def tri(self,a,b,c,tile,uv=None):
        before=len(self.mesh.v);self.mesh.tri(a,b,c)
        if len(self.mesh.v)>before:self.uv.extend(self.uvmap(tile,p) for p in (uv or [(0,0),(1,0),(1,1)]))
    def quad(self,a,b,c,d,tile,uv=None):
        uv=uv or [(0,0),(1,0),(1,1),(0,1)]
        self.tri(a,b,c,tile,[uv[i] for i in [0,1,2]])
        self.tri(a,c,d,tile,[uv[i] for i in [0,2,3]])
    def append(self,mesh,tile):
        for i in range(0,len(mesh.v),3):self.tri(*mesh.v[i:i+3],tile)
    def box(self,x,y,z,l,w,h,yaw,tile):
        if min(l,w,h)<=0:return
        c,s=math.cos(yaw),math.sin(yaw)
        p=[[x+a*c-b*s,y+a*s+b*c] for a,b in [(-l/2,-w/2),(l/2,-w/2),(l/2,w/2),(-l/2,w/2)]]
        self.quad([*p[0],z+h],[*p[1],z+h],[*p[2],z+h],[*p[3],z+h],tile)
        for a,b in zip(p,p[1:]+p[:1]):self.quad([*a,z],[*b,z],[*b,z+h],[*a,z+h],tile)
    def tube(self,a,b,r,tile,sides=5):
        d=np.array(b)-np.array(a);length=np.linalg.norm(d)
        if length<1e-8:return
        d=d/length;ref=np.array([0,0,1]) if abs(d[2])<.9 else np.array([1,0,0])
        u=np.cross(d,ref);u=u/np.linalg.norm(u);v=np.cross(d,u)
        def point(c,i):return (np.array(c)+r*(math.cos(i*math.tau/sides)*u+math.sin(i*math.tau/sides)*v)).tolist()
        for i in range(sides):self.quad(point(a,i),point(a,i+1),point(b,i+1),point(b,i),tile)


class Edge:
    def __init__(self,a,b):
        self.a=a;self.b=b;self.length=math.dist(a,b)
        self.u=[(b[i]-a[i])/self.length for i in range(2)]
        self.n=[self.u[1],-self.u[0]];self.yaw=math.atan2(self.u[1],self.u[0])
    def p(self,s,z,d=0):return [self.a[0]+self.u[0]*s+self.n[0]*d,self.a[1]+self.u[1]*s+self.n[1]*d,z]
    def quad(self,out,s0,s1,z0,z1,d,tile,uv=None):
        if s1-s0<1e-6 or z1-z0<1e-6:return
        out.quad(self.p(s0,z0,d),self.p(s1,z0,d),self.p(s1,z1,d),self.p(s0,z1,d),tile,uv)
    def beam(self,out,s,z,width,height,depth,tile,d=0):
        p=self.p(s,z,d);out.box(p[0],p[1],z,width,depth,height,self.yaw,tile)


def clipped_intervals(length,openings,z):
    points=sorted(set([0,length]+[max(0,min(length,v)) for o in openings if o[2]<z<o[3] for v in o[:2]]))
    return [(a,b) for a,b in zip(points,points[1:]) if b-a>1e-5 and not any(o[0]<(a+b)/2<o[1] and o[2]<z<o[3] for o in openings)]


def wall(edge,out,height,openings,tile,plinth,lower_wall=None,lower_height=0,rusticated=False,bottom=0):
    # Split at actual opening boundaries and texture periods. No full wall remains
    # behind glazing; the opening depth is visible from oblique cameras.
    ss=sorted(set([0,edge.length]+[min(edge.length,max(0,s)) for o in openings for s in o[:2]]+[float(i)*2 for i in range(1,math.ceil(edge.length/2))]))
    zs=sorted(set([0,height,.65]+[min(height,max(0,z)) for o in openings for z in o[2:4]]+[float(i)*2 for i in range(1,math.ceil(height/2))]+([lower_height] if 0<lower_height<height else [])))
    zs=sorted(set([bottom,height]+[z for z in zs if bottom<=z<=height]))
    for s0,s1 in zip(ss,ss[1:]):
        for z0,z1 in zip(zs,zs[1:]):
            sm,zm=(s0+s1)/2,(z0+z1)/2
            if any(o[0]-1e-8<sm<o[1]+1e-8 and o[2]-1e-8<zm<o[3]+1e-8 for o in openings):continue
            material=plinth if zm<.65 else lower_wall if lower_wall and zm<lower_height else 'rusticated' if rusticated and zm<4.2 else tile
            u0=s0/2-math.floor(sm/2);u1=s1/2-math.floor(sm/2)
            v0=z0/2-math.floor(zm/2);v1=z1/2-math.floor(zm/2)
            edge.quad(out,s0,s1,z0,z1,.015,material,[(u0,v0),(u1,v0),(u1,v1),(u0,v1)])


def window(edge,out,s0,s1,z0,z1,frame,variant,close=True,cols=2,rows=2):
    depth=.18 if close else .09
    # Four inner returns darken the frame by geometry instead of a flat black border.
    a,b,c,d=edge.p(s0,z0,.015),edge.p(s1,z0,.015),edge.p(s1,z1,.015),edge.p(s0,z1,.015)
    aa,bb,cc,dd=edge.p(s0,z0,-depth),edge.p(s1,z0,-depth),edge.p(s1,z1,-depth),edge.p(s0,z1,-depth)
    for quad in [(a,aa,dd,d),(bb,b,c,cc),(d,dd,cc,c),(aa,a,b,bb)]:out.quad(*quad,'concrete')
    out.quad(aa,bb,cc,dd,'glass'+str(variant%3))
    fw=.055 if close else .045
    for ss in [s0,s1]+[s0+(s1-s0)*i/cols for i in range(1,cols)]:
        edge.quad(out,ss-fw/2,ss+fw/2,z0,z1,-depth+.025,frame)
    for zz in [z0,z1]+[z0+(z1-z0)*i/rows for i in range(1,rows)]:
        edge.quad(out,s0,s1,zz-fw/2,zz+fw/2,-depth+.026,frame)
    # Projecting sill and its underside produce a readable contact edge.
    edge.quad(out,s0-.1,s1+.1,z0-.065,z0-.025,.1,'concrete')
    out.quad(edge.p(s0-.1,z0-.025,-depth),edge.p(s1+.1,z0-.025,-depth),edge.p(s1+.1,z0-.025,.16),edge.p(s0-.1,z0-.025,.16),'concrete')


def read_mesh(path,Mesh):
    """Read an untextured generated batch while retaining only selected triangles."""
    tree=ET.parse(path);nodes=tree.findall('.//c:mesh',NS)
    mesh=Mesh()
    for node in nodes:
        sources={s.attrib['id']:[float(x) for x in s.find('c:float_array',NS).text.split()] for s in node.findall('c:source',NS)}
        vertices={v.attrib['id']:v.find('c:input',NS).attrib['source'].lstrip('#') for v in node.findall('c:vertices',NS)}
        for tri in node.findall('c:triangles',NS):
            inputs=tri.findall('c:input',NS);stride=1+max(int(n.attrib['offset']) for n in inputs)
            vi=next(n for n in inputs if n.attrib['semantic']=='VERTEX');source=vertices[vi.attrib['source'].lstrip('#')];raw=sources[source]
            ids=[int(n) for n in tri.find('c:p',NS).text.split()][int(vi.attrib['offset'])::stride]
            for i in range(0,len(ids),3):mesh.tri(*[raw[k*3:k*3+3] for k in ids[i:i+3]])
    return mesh


def remove_old(root,Mesh,add,G,bgeom,selected,link,stats):
    model=root/'models/listvennichnaya_preview_environment';removed=[];filtered=[]
    names={f['name'] for f in selected.values()}
    explicit={'corpus3_tower_windows','corpus3_tower_frames','corpus26_window_frames','corpus26_window_sills','corpus26_plinth','corpus26_cornice','corpus12_plain_panels','entrance_hoods','door_handles','observed_entry_steps','observed_corpus26_vestibule_glazing','observed_corpus26_vestibule_mullions','observed_corpus3_tower_roof_rims'}
    for fid,spec in selected.items():
        explicit.update(['building_'+fid.replace('/','_'),'observed_brick_'+spec['name'],'brick_body_roof_'+spec['name'],'upper_wing_'+spec['name']])
        explicit.update([spec['name']+'_entrance_door',spec['name']+'_entrance_frame'])
        for prefix in ['photo_facade_','observed_roof_','observed_eave_']:explicit.add(prefix+spec['name'])
    prefixes=('east_schematic_','window_glazing_variation_','window_inner_returns','schematic_windows')
    geometry=[bgeom[k] for k in selected]
    for visual in list(link.findall('visual')):
        name=visual.attrib['name']
        owned=name.startswith('completed_architecture_') and not name.startswith('completed_architecture_retained_')
        drop=owned or name in explicit or any(name.startswith('photo_plinth_'+k.replace('/','_')+'_') or name.startswith('photo_roof_lip_'+k.replace('/','_')+'_') or name.startswith('photo_eave_'+k.replace('/','_')+'_') for k in selected)
        drop=drop or name in ['photo_facade_corpus3_courtyard','observed_roof_corpus3_alley','observed_roof_corpus3_courtyard','observed_roof_corpus12_straight','observed_eave_corpus3_alley','observed_eave_corpus3_courtyard','observed_eave_corpus12_straight']
        if drop:
            link.remove(visual);removed.append(name);continue
        if not name.startswith(prefixes):continue
        uri=visual.findtext('geometry/mesh/uri')
        if not uri:continue
        path=model/uri.split('/'+model.name+'/',1)[-1]
        if not path.is_file():continue
        old=read_mesh(path,Mesh);retained=Mesh()
        for i in range(0,len(old.v),3):
            tri=old.v[i:i+3];center=[sum(p[k] for p in tri)/3 for k in [0,1]];point=G.point(center)
            if any(point.distance(g)<.75 or any(G.point(v[:2]).distance(g)<.75 for v in tri) for g in geometry):continue
            retained.tri(*tri)
        if len(retained.v)==len(old.v):continue
        link.remove(visual);removed.append(name)
        if retained.v:
            diffuse=tuple(map(float,visual.findtext('material/diffuse','0.3 0.32 0.31 1').split()))
            add('completed_architecture_retained_'+name,retained,diffuse,False,shadows=False)
        filtered.append({'visual':name,'before_triangles':len(old.v)//3,'retained_triangles':len(retained.v)//3})
    for record in stats:
        if record['name'] in removed:record.update(triangles=0,same_visual_collision_mesh=False,visual_replaced_by='completed_architecture')
    return removed,filtered


def entrance(edge,out,entry,openings,source,detail=True):
    s=edge.length*entry['edge_fraction'];w=entry['door_width_m'];h=entry['door_height_m'];z=entry['landing_height_m']
    openings.append([s-w/2,s+w/2,z,z+h,'door'])
    doorway_returns(edge,out,s-w/2,s+w/2,z,z+h)
    edge.quad(out,s-w/2,s+w/2,z,z+h,-.20,'glass0' if source=='corpus26' else 'wood')
    for ss in [s-w/2,s+w/2]+[s-w/2+w*i/(5 if source=='corpus26' else 2) for i in range(1,5 if source=='corpus26' else 2)]:edge.quad(out,ss-.035,ss+.035,z,z+h,-.12,'white_frame' if source=='corpus3' else 'metal')
    for zz in [z,z+h*.76,z+h]:edge.quad(out,s-w/2,s+w/2,zz-.025,zz+.025,-.115,'metal')
    if detail:
        for sign in [-1,1]:edge.beam(out,s+sign*w*.13,z+.9,.03,.30,.05,'metal',-.04)
        d=entry['canopy_depth_m'];p=edge.p(s,z+h+.2,d/2)
        out.box(p[0],p[1],p[2],entry['canopy_width_m'],d,.10,edge.yaw,'roof')
        # Deep canopy underside is separate geometry, not painted shadow.
        p=edge.p(s,z+h+.18,d/2);out.box(p[0],p[1],p[2],entry['canopy_width_m'],d,.025,edge.yaw,'dark')
        if source in ['corpus24','corpus26']:
            rise=z-.12
            steps=entry.get('step_count',3);tread=.30 if steps>4 else .38
            for k in range(steps):
                d=(steps-k)*tread;p=edge.p(s,.12,d/2+.1)
                out.box(p[0],p[1],p[2],entry['door_width_m']+.65,d,rise*(k+1)/steps,edge.yaw,'concrete')
            # Fill the old 10cm slit between the last tread and the doorway.
            p=edge.p(s,.12,.05)
            out.box(p[0],p[1],p[2],entry['door_width_m']+.65,.1,rise,edge.yaw,'concrete')
            for sign in [-1,1]:
                ss=s+sign*(w/2+.4)
                front=steps*tread+.1
                for d in [.22,front]:out.tube(edge.p(ss,.12,d),edge.p(ss,z+.90 if d<.5 else 1.02,d),.023,'black_metal')
                out.tube(edge.p(ss,z+.90,.22),edge.p(ss,1.02,front),.023,'black_metal')
            if source=='corpus24':
                # The video resolves two curved wrought brackets under the hood.
                for sign in [-1,1]:
                    ss=s+sign*entry['canopy_width_m']*.42
                    out.tube(edge.p(ss,z+h-.65,.04),edge.p(ss,z+h+.16,.85),.022,'black_metal')
                    points=[edge.p(ss,z+h-.08+.16*math.cos(i*math.tau/12),.23+.16*math.sin(i*math.tau/12)) for i in range(13)]
                    for a,b in zip(points,points[1:]):out.tube(a,b,.012,'black_metal',4)
    return {'s':s,'width_m':w,'xyz':edge.p(s,z,.015),'height_m':h,'source':entry['source']}


def doorway_returns(edge,out,s0,s1,z0,z1):
    # Close the opening thickness so oblique cameras cannot see sky between the
    # facade plane and the recessed door. Match the existing 20cm door recess.
    a,b,c,d=edge.p(s0,z0,.015),edge.p(s1,z0,.015),edge.p(s1,z1,.015),edge.p(s0,z1,.015)
    aa,bb,cc,dd=edge.p(s0,z0,-.20),edge.p(s1,z0,-.20),edge.p(s1,z1,-.20),edge.p(s0,z1,-.20)
    # The threshold ends at the footprint plane: extending it to the outer wall
    # finish would overlap the adjoining landing by 15mm and flicker in Gazebo.
    for face in [(a,aa,dd,d),(bb,b,c,cc),(d,dd,cc,c),(aa,edge.p(s0,z0,0),edge.p(s1,z0,0),bb)]:
        out.quad(*face,'concrete')


def stair_bay(edge,out,spec,Mesh,G):
    """Plan-supported semi-cylindrical stairwell, photo-supported vertical glass."""
    center=edge.length*spec['fraction'];radius=spec['radius_m'];height=spec['height_m']
    points=[edge.p(center-radius*math.cos(j*math.pi/20),0,radius*math.sin(j*math.pi/20))[:2] for j in range(21)]
    for j,(a,b) in enumerate(zip(points,points[1:])):
        face=Edge(a,b)
        face.quad(out,0,face.length,0,.72,.01,'warm_plaster')
        face.quad(out,0,face.length,.72,height-.30,-.025,'glass'+str(j%3))
        face.quad(out,0,face.length,height-.30,height,.015,'pale_brick')
        for z in np.arange(.72,height-.25,.57):face.quad(out,0,face.length,float(z)-.018,float(z)+.018,.012,'aged_frame')
        if j%2==0:out.tube(face.p(0,.72,.015),face.p(0,height-.30,.015),.025,'aged_frame',6)
    roof=Mesh();roof.surface(G.polygon([points+[points[0]]]),height+.02);out.append(roof,'roof')
    return {'detail':'Glazed semi-cylindrical staircase','wall_center_xyz':edge.p(center,0),'radius_m':radius,'height_m':height,'source_plan':spec['source_plan'],'source_photo':spec['source_photo'],'position_and_dimensions':'estimated from plan proportions; no surveyed scale; base OSM collision unchanged'}


def add_textured(root,name,out,link,stats,sub):
    if not out.mesh.v:return
    model=root/'models/listvennichnaya_preview_environment';path=model/'meshes'/(name+'.dae')
    out.mesh.save(path,'../materials/textures/architecture_atlas.png',out.uv)
    visual=sub(link,'visual',name=name);sub(sub(sub(visual,'geometry'),'mesh'),'uri','model://'+model.name+'/meshes/'+path.name);sub(visual,'cast_shadows','true')
    stats.append({'name':name,'triangles':len(out.mesh.v)//3,'collision':False,'same_visual_collision_mesh':False,'materials':1,'atlas':'architecture_atlas.png'})


def build(root,Mesh,add,G,bgeom,cfg,oriented,write,link,mesh_stats):
    from generate_preview import sub
    config=json.loads((root/'config/architectural_completion.json').read_text(encoding='utf-8-sig'))
    selected={k:v for k,v in config['buildings'].items() if k in bgeom}
    atlas(root);removed,filtered=remove_old(root,Mesh,add,G,bgeom,selected,link,mesh_stats)
    all_entries=json.loads((root/'config/environment_details.json').read_text(encoding='utf-8-sig'))['entrances']
    audits=[];signs=[]
    for fid,spec in selected.items():
        geom=bgeom[fid];ring=oriented(geom.polygons()[0][0]);edges=[Edge(a,b) for a,b in zip(ring,ring[1:])]
        # Courtyard holes require inward-facing walls, too. Outer edge indexes
        # stay stable for the source-backed entrance configurations.
        for hole in geom.polygons()[0][1:]:
            hr=oriented(hole,False);edges.extend(Edge(a,b) for a,b in zip(hr,hr[1:]))
        out=Textured(Mesh);windows=[];details=[];doors=[]
        base_h=spec['height_m'];floors=spec['floors'];far=spec.get('far',False)
        sills=spec.get('sill_z_m',[(i+.28)*base_h/floors for i in range(floors)])
        upper_plan=None
        if spec.get('upper_plan'):
            plan=spec['upper_plan'];a=ring[plan['outer_edge']];b=ring[plan['outer_edge']+1]
            length=math.dist(a,b);nx,ny=-(b[1]-a[1])/length,(b[0]-a[0])/length
            width=(ring[plan['width_vertex']][0]-a[0])*nx+(ring[plan['width_vertex']][1]-a[1])*ny
            assert width>0,(fid,'upper floor width',width)
            coords=[a,b,[b[0]+nx*width,b[1]+ny*width],[a[0]+nx*width,a[1]+ny*width],a]
            upper_plan=G.polygon([coords]).inter(geom)
            details.append({'detail':'Fourth storey confined to the western wing','source':plan['source'],'width_from_preserved_footprint_m':width,'height_is_estimated':True})
        curves={index:curve for curve in spec.get('curves',[]) for index in curve['edges']}
        offsets={}
        for curve in spec.get('curves',[]):
            total=sum(edges[index].length for index in curve['edges']);offset=0
            for index in curve['edges']:offsets[index]=(offset,total);offset+=edges[index].length
        for index,edge in enumerate(edges):
            height=spec.get('upper_height_m',base_h) if upper_plan is None and index in spec.get('upper_edges',[]) else base_h
            curve=curves.get(index);height=curve.get('height_m',height) if curve else height
            openings=[];local_windows=[]
            for entry in all_entries:
                if entry['building']==fid and entry['outer_edge']==index:
                    entry=dict(entry,**spec.get('entrance_override',{}))
                    record=entrance(edge,out,entry,openings,spec['name']);doors.append(dict(record,id=entry['id'],edge=index))
                    signs.append((fid,spec,edge,record['s'],record['xyz'][2]+record['height_m']+.48))
            if spec['name']=='corpus3' and index==3:
                # The Commons west view resolves a second entrance with pale
                # columns. Its map anchor is approximate, but the wall must have
                # a real opening rather than hiding the door behind brickwork.
                openings.append([1.2,2.8,.12,2.5,'door'])
                doorway_returns(edge,out,1.2,2.8,.12,2.5)
                doors.append({'id':'corpus3_west_entry','edge':index,'xyz':edge.p(2,.12),
                              'width_m':1.6,'height_m':2.38,'source':config['sources']['corpus3'],
                              'anchor_confidence':'approximate; doorway type resolved in photo'})
            for bay in spec.get('stair_bays',[]):
                if bay['edge']!=index:continue
                center=edge.length*bay['fraction'];radius=bay['radius_m']
                openings.append([center-radius,center+radius,.70,min(height,bay['height_m']),'stairwell'])
                details.append(stair_bay(edge,out,bay,Mesh,G))
            if curve:
                off,total=offsets[index];zs=curve['sill_z_m'];wh=curve['window_h_m']
                if curve['kind']=='stair_ribbon':
                    intervals=[(.12,edge.length-.12)]
                else:
                    intervals=[]
                    for k in range(curve['count']):
                        middle=(k+.5)*total/curve['count'];w=curve['window_w_m']
                        a=max(.03,middle-w/2-off);b=min(edge.length-.03,middle+w/2-off)
                        if b-a>.08:intervals.append((a,b))
                for floor,z in enumerate(zs):
                    for s0,s1 in intervals:local_windows.append((s0,s1,z,z+wh,floor))
            elif edge.length>2.6:
                count=spec.get('edge_counts',{}).get(str(index),max(1,int(round(edge.length/spec['bay_m']))))
                if spec['name']=='corpus3' and upper_plan is None and index in spec.get('upper_edges',[]):zs=[.75,3.9,7.05,10.2]
                else:zs=sills
                for k in range(count):
                    width=min(spec['window_w_m'],edge.length/count*.73);middle=(k+.5)*edge.length/count
                    for floor,z in enumerate(zs):
                        wh=spec['window_h_m']
                        if z+wh>height-.25:continue
                        if any(not (middle+width/2<o[0]-.15 or middle-width/2>o[1]+.15 or z>o[3]+.15) for o in openings):continue
                        local_windows.append((middle-width/2,middle+width/2,z,z+wh,floor))
            for k,(s0,s1,z0,z1,floor) in enumerate(local_windows):
                openings.append([s0,s1,z0,z1,'window'])
                frame=spec['frame']
                # Historic wooden and replacement white frames coexist in photographs.
                if not far and spec['name'] in ['corpus12','corpus24','corpus3'] and (k+index*3)%7==0:frame='white_frame'
                cols=1 if curve else 2 if far else 3 if spec['name'] in ['corpus12','corpus24','corpus3'] or spec['name'].startswith('dorm') else 2
                rows=2 if curve or far else 4 if spec['name']=='corpus12' and floor==0 else 3
                window(edge,out,s0,s1,z0,z1,frame,k+index*3+floor*2,not far,cols,rows)
                windows.append({'edge':index,'floor':floor,'center_xyz':edge.p((s0+s1)/2,(z0+z1)/2),
                                'corners_xyz':[edge.p(s0,z0),edge.p(s1,z0),edge.p(s1,z1),edge.p(s0,z1)],
                                'width_m':s1-s0,'height_m':z1-z0,'confidence':'photo-supported type; dimensions estimated'})
                if curve and curve['kind']=='stair_ribbon':
                    edge.quad(out,s0-.04,s1+.04,z1+.03,z1+.32,.035,'cream_plaster')
            wall(edge,out,height,openings,spec['wall'],spec['plinth'],spec.get('lower_wall'),spec.get('lower_height_m',0),index in spec.get('rustication_edges',[]))
            # Plinth, projecting cornice, gutter and occasional exterior downpipes.
            edge.beam(out,edge.length/2,height-.13,edge.length+.04,.13,.21,'roof',.045)
            if edge.length>6 and not far:
                edge.beam(out,edge.length/2,height+.02,edge.length,.07,.17,'metal',.12)
                for s in ([.3,edge.length-.3] if edge.length>18 else [.25]):
                    p=edge.p(s,.15,.13);out.tube(p,edge.p(s,height-.04,.13),.055,'metal',7)
                    out.tube(edge.p(s,.15,.13),edge.p(s,.1,.38),.055,'metal',7)
                    for zz in np.arange(1,height,2.8):edge.beam(out,s,float(zz),.16,.045,.18,'black_metal',.10)
            if index in spec.get('pilaster_edges',[]) and edge.length>8:
                count=spec.get('edge_counts',{}).get(str(index),max(1,int(round(edge.length/spec['bay_m']))))
                for k in range(count+1):
                    s=edge.length*k/count
                    edge.beam(out,s,4.0,.22,height-4.25,.12,'panel',.055)
                for s0,s1,z0,z1,floor in local_windows:
                    if floor==0:continue
                    # The plain rectangular spandrel frames visible in p11/p12.
                    bottom=z0-.95;top=z0-.28
                    for ss in [s0-.03,s1+.03]:edge.quad(out,ss-.025,ss+.025,bottom,top,.048,'panel')
                    for zz in [bottom,top]:edge.quad(out,s0-.06,s1+.06,zz-.025,zz+.025,.048,'panel')
                    if floor==1:
                        for ss in [s0+.12,s1-.12]:edge.beam(out,ss,z0-.22,.08,.20,.18,'concrete',.075)
            if far:
                for floor in range(1,floors):edge.quad(out,0,edge.length,floor*base_h/floors-.025,floor*base_h/floors+.025,.02,'concrete')
        # Roofs follow the three/four-storey composition. Elevated stair pods
        # also need caps; do not retain hidden flat roofs under the upper volume.
        upper_parts=[]
        if upper_plan is not None:
            upper_parts.append(upper_plan)
            top=spec['upper_height_m']
            for polygon in upper_plan.polygons():
                for ring_index,rr in enumerate(polygon):
                    rr=oriented(rr,ring_index==0)
                    for j,(a,b) in enumerate(zip(rr,rr[1:])):
                        edge=Edge(a,b);openings=[];count=max(1,int(round(edge.length/spec['bay_m'])))
                        for k in range(count):
                            middle=(k+.5)*edge.length/count;width=min(spec['window_w_m'],edge.length/count*.73)
                            s0,s1=middle-width/2,middle+width/2;z0,z1=base_h+.45,min(top-.35,base_h+2.45)
                            window(edge,out,s0,s1,z0,z1,spec['frame'],j+k,True,3,3)
                            openings.append([s0,s1,z0,z1,'window'])
                            windows.append({'edge':'fourth_storey_'+str(j),'floor':3,'center_xyz':edge.p(middle,(z0+z1)/2),'corners_xyz':[edge.p(s0,z0),edge.p(s1,z0),edge.p(s1,z1),edge.p(s0,z1)],'width_m':width,'height_m':z1-z0,'confidence':'upper volume confirmed by heritage plan; window dimensions estimated'})
                        wall(edge,out,top,openings,spec['wall'],spec['plinth'],bottom=base_h)
        elif spec.get('upper_edges'):
            strips=G.merge(G.load({'type':'LineString','coordinates':[ring[k],ring[k+1]]}).buffer(spec['upper_depth_m']) for k in spec['upper_edges'])
            upper_parts.append(geom.inter(strips))
        for curve in spec.get('curves',[]):
            if curve.get('height_m',base_h)<=base_h:continue
            coords=[ring[k] for k in curve['edges']]+[ring[curve['edges'][-1]+1]]
            # The rounded OSM outline closes against its chord at the stair bay.
            pod=G.polygon([coords+[coords[0]]]).inter(geom)
            if pod.area>.01:upper_parts.append(pod)
        upper=G.merge(upper_parts) if upper_parts else None
        roof=Mesh();roof.surface(geom.diff(upper) if upper is not None else geom,base_h+.01);out.append(roof,'roof')
        if upper is not None:
            top=spec.get('upper_height_m',max((c.get('height_m',base_h) for c in spec.get('curves',[])),default=base_h))
            roof=Mesh();roof.surface(upper,top+.01);out.append(roof,'roof')
            boundary_lines=G.load({'type':'LineString','coordinates':ring})
            # Only the internal step is missing: outer upper walls are already
            # generated by edge height above. Repeating them causes z-fighting.
            for poly in upper.polygons():
                for rr in poly:
                    for a,b in zip(rr,rr[1:]):
                        middle=G.point([(a[0]+b[0])/2,(a[1]+b[1])/2])
                        if boundary_lines.distance(middle)<.025:continue
                        if upper_plan is not None and upper_plan.distance(middle)<.025:continue
                        out.quad([*a,base_h],[*b,base_h],[*b,top],[*a,top],spec['wall'])
        if spec['name'] in ['corpus2','corpus12','corpus24'] or spec['name'].startswith('dorm') and not far or spec.get('roof_type') in ['gabled','hipped']:
            run=5;rise=1.0 if spec['name'].startswith('corpus') else 2.4
            roof=Mesh()
            # Use distance to the true boundary, not the bounding rectangle.
            boundary_lines=G.load({'type':'LineString','coordinates':ring})
            def zroof(p):return base_h+.04+rise*min(1,boundary_lines.distance(G.point(p))/run)
            remaining=geom
            for depth in [1.5,3.0,5.0]:
                inset=geom.buffer(-depth);roof.surface(remaining.diff(inset),zroof);remaining=remaining.inter(inset)
            if not remaining.empty:roof.surface(remaining,zroof)
            out.append(roof,'roof')
            details.append({'detail':'Shallow metal roof','rise_m':rise,'dimensions':'estimated; source-supported roof type'})
        if spec['name']=='corpus3':
            for curve in spec['curves']:
                for index in curve['edges']:
                    edge=edges[index];h=curve['height_m']
                    for z in [h+.12,h+.68]:out.tube(edge.p(0,z,.025),edge.p(edge.length,z,.025),.018,'black_metal')
                    out.tube(edge.p(0,h+.1,.025),edge.p(0,h+.7,.025),.018,'black_metal')
            # White-columned entrance under the western stair projection.
            edge=edges[3];s=2.0;w=1.6;h=2.5
            edge.quad(out,s-w/2,s+w/2,.12,h,-.18,'wood')
            for ss in [s-w/2-.24,s+w/2+.24]:out.tube(edge.p(ss,.12,1.05),edge.p(ss,h+.2,1.05),.11,'cream_plaster',10)
            edge.beam(out,s,h+.17,3.0,.14,1.5,'roof',.65)
            details.append({'detail':'Two rounded stair projections, white lintels and roof terrace rails','source':'Commons 20.04.2024; official heritage p20','height_m':13.3,'height_is_estimated':True})
        if spec['name']=='corpus2':
            edge=edges[1];s=edge.length*.72;p=edge.p(s,.1,.65)
            out.box(p[0],p[1],.1,1.3,1.15,.85,edge.yaw,'warm_plaster')
            # Sloping basement hood visible left of the round bay in two autumn views.
            out.quad(edge.p(s-.72,.95,.1),edge.p(s+.72,.95,.1),edge.p(s+.72,.45,1.30),edge.p(s-.72,.45,1.30),'roof')
            details.append({'detail':'Basement stair hood beside rounded bay','dimensions':'estimated','source':config['sources']['corpus2']})
        if 'balcony_edge' in spec:
            edge=edges[spec['balcony_edge']];s=edge.length*spec['balcony_t'];w=3.0
            for z in spec['balcony_floor_z_m']:
                edge.beam(out,s,z,w,.16,1.15,'concrete',.52)
                for d in [.03,1.02]:
                    out.tube(edge.p(s-w/2,z+.95,d),edge.p(s+w/2,z+.95,d),.023,'black_metal')
                    out.tube(edge.p(s-w/2,z+.42,d),edge.p(s+w/2,z+.42,d),.018,'black_metal')
                for ss in np.linspace(s-w/2,s+w/2,9):out.tube(edge.p(float(ss),z+.16,1.02),edge.p(float(ss),z+.98,1.02),.018,'black_metal',4)
                for ss in [s-w/2,s+w/2]:
                    out.tube(edge.p(ss,z+.95,.02),edge.p(ss,z+.95,1.03),.023,'black_metal')
                    out.tube(edge.p(ss,z+.16,.02),edge.p(ss,z+.98,.02),.02,'black_metal')
            details.append({'detail':'Open concrete balcony stack and metal guardrails','source':config['sources']['dorm3'],'plan_anchor_confidence':'low: facade type confirmed, exact OSM facade anchor provisional'})
        name='completed_architecture_'+spec['name'];add_textured(root,name,out,link,mesh_stats,sub)
        audits.append({'building':fid,'name':spec['name'],'source':config['sources'][spec['source']],
                       'height_m':base_h,'height_uncertainty_m':spec['height_uncertainty_m'],
                       'floors':floors,'windows':windows,'window_count':len(windows),'doors':doors,
                       'details':details,'counts_status':spec['counts_status'],'triangles':len(out.mesh.v)//3,
                       'footprint_data_changed':False,'physical_geometry_changed':False,'material_atlas':'architecture_atlas.png'})
    # Number plaques share one small atlas and one draw call.
    if signs:
        plaque=Image.new('RGB',(1024,512),(35,57,79));draw=ImageDraw.Draw(plaque)
        font_path='/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf';large=ImageFont.truetype(font_path,30);small=ImageFont.truetype(font_path,15)
        label_mesh=Mesh();uv=[]
        for i,(_,spec,edge,s,z) in enumerate(signs):
            x,y=(i%4)*256,(i//4)*128
            draw.rectangle((x+7,y+7,x+249,y+121),outline=(215,220,210),width=3)
            draw.text((x+15,y+17),'УЧЕБНЫЙ КОРПУС',font=small,fill=(229,231,221));draw.text((x+100,y+51),spec['number'],font=large,fill=(238,239,231))
            label_mesh.quad(edge.p(s-.36,z,.14),edge.p(s+.36,z,.14),edge.p(s+.36,z+.30,.14),edge.p(s-.36,z+.30,.14))
            u0,u1=x/1024,(x+256)/1024;v0,v1=1-(y+128)/512,1-y/512
            uv.extend([[u0,v0],[u1,v0],[u1,v1],[u0,v0],[u1,v1],[u0,v1]])
        model=root/'models/listvennichnaya_preview_environment';plaque.save(model/'materials/textures/architecture_signs.png')
        label_mesh.save(model/'meshes/completed_architecture_signs.dae','../materials/textures/architecture_signs.png',uv)
        visual=sub(link,'visual',name='completed_architecture_signs');sub(sub(sub(visual,'geometry'),'mesh'),'uri','model://'+model.name+'/meshes/completed_architecture_signs.dae');sub(visual,'cast_shadows','false')
        mesh_stats.append({'name':'completed_architecture_signs','triangles':len(label_mesh.v)//3,'collision':False,'same_visual_collision_mesh':False})
    write(root/'docs/architectural_completion_audit.json',{'status':config['status'],'method':'Individual geometric wall openings, jambs, sills, mullions and one shared material atlas; synthetic photographic facade strips replaced','sources':config['sources'],'removed_visuals':removed,'filtered_global_batches':filtered,'buildings':audits,'confirmed_facade_characteristics':['Corpus3 three/four-storey composition, two curved stair projections, white horizontal lintels and terraces','Corpus12 three window rows, plain panel frames, rusticated lower storey, seven courtyard axes in p12','Corpus2 separate windows on round bay, three storeys and basement hood','Corpus24 three storeys, entrance hood with wrought brackets','Corpus26 four rows, broad recessed glazed entrance','Dorm3 four storeys, open balcony stack, two-tone plaster and exterior downpipes'],'dimensions_are_estimates':True,'artificial_source_images_used_as_geometry_evidence':False,'physics_changed':False})
    return audits
