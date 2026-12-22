#!/usr/bin/env python3
"""Generate visual-only SDF from frozen ENU evidence; no inferred physical surfaces.

All z offsets, stroke widths, text/photo sizes are diagram styling, NEVER surveyed
dimensions. No collision elements, ground plane, vehicle, or guessed heights.
"""
import argparse, collections, hashlib, json, math
from pathlib import Path
import xml.etree.ElementTree as ET
from PIL import Image, ImageDraw, ImageFont

# Ubuntu 20.04 ships Python 3.8, before ElementTree.indent.
def indent(element,level=0):
    if len(element):
        element.text='\n'+'  '*(level+1)
        for c in element:indent(c,level+1)
        element[-1].tail='\n'+'  '*level
    if level:element.tail='\n'+'  '*level

HERE = Path(__file__).resolve().parents[1]
VIEWS = {
    'overview': {'eye':[600,-500,1200], 'target':[580,195,0]},
    'teaching': {'eye':[175,-190,410], 'target':[175,90,0]},
    'returns': {'eye':[525,-185,480], 'target':[525,170,0]},
    'dormitories': {'eye':[965,-70,620], 'target':[965,270,0]}}
COLORS = {'buildings':(.56,.43,.29,1),'building_fill':(.91,.86,.75,1),
          'landcover':(.68,.77,.62,1),'water':(.46,.70,.79,1),
          'water_edge':(.25,.50,.60,1),'network':(.52,.56,.55,1),
          'axis':(.05,.57,.68,1),'passenger':(.78,.19,.39,1),
          'barriers':(.77,.25,.16,1),'furniture':(.71,.33,.21,1),
          'boundary':(.55,.60,.54,1),'stops':(.78,.12,.32,1),
          'returns':(.92,.49,.07,1),'evidence':(.19,.48,.39,1)}

def read(path): return json.loads(path.read_text('utf-8'))
def write(path,obj): path.write_text(json.dumps(obj,ensure_ascii=False,indent=2),'utf-8')
def enu(p,crs):
    # Identical WGS84 ECEF -> ENU convention as the validated geographic base.
    a=crs['semi_major_axis_m']; e2=crs['eccentricity_squared']
    def xyz(ll):
        lo,la=map(math.radians,ll[:2]); n=a/math.sqrt(1-e2*math.sin(la)**2)
        return n*math.cos(la)*math.cos(lo),n*math.cos(la)*math.sin(lo),n*(1-e2)*math.sin(la)
    lo,la=map(math.radians,crs['origin_lon_lat_h'][:2]);o=xyz(crs['origin_lon_lat_h'])
    x,y,z=[v-u for v,u in zip(xyz(p),o)]
    return [-math.sin(lo)*x+math.cos(lo)*y,-math.sin(la)*math.cos(lo)*x-math.sin(la)*math.sin(lo)*y+math.cos(la)*z]

def outlines(g):
    if g['type']=='Polygon':return g['coordinates']
    if g['type']=='MultiPolygon':return [r for poly in g['coordinates'] for r in poly]
    if g['type']=='LineString':return [g['coordinates']]
    return []

class Mesh:
    def __init__(self):self.vertices=[];self.triangles=[]
    def triangle(self,a,b,c):
        i=len(self.vertices);self.vertices.extend([a,b,c]);self.triangles.append([i,i+1,i+2])
    def line(self,points,width,z,dashed=False):
        for a,b in zip(points,points[1:]):
            dx,dy=b[0]-a[0],b[1]-a[1];length=math.hypot(dx,dy)
            if length<1e-7:continue
            ux,uy=dx/length,dy/length;nx,ny=-uy*width/2,ux*width/2
            intervals=[(0,length)] if not dashed else [(s,min(s+2.2,length)) for s in frange(0,length,4)]
            for s,t in intervals:
                aa=[a[0]+ux*s,a[1]+uy*s];bb=[a[0]+ux*t,a[1]+uy*t]
                q=[[aa[0]+nx,aa[1]+ny,z],[aa[0]-nx,aa[1]-ny,z],
                   [bb[0]-nx,bb[1]-ny,z],[bb[0]+nx,bb[1]+ny,z]]
                self.triangle(q[0],q[1],q[2]);self.triangle(q[0],q[2],q[3])
    def circle(self,p,r,z,width=.4):
        self.line([[p[0]+r*math.cos(t*math.pi/24),p[1]+r*math.sin(t*math.pi/24)] for t in range(49)],width,z)
    def polygon(self,ring,z):
        # Ear clipping, never a triangle fan over a concave or holed polygon.
        p=[list(v[:2]) for v in ring]
        if p[0]==p[-1]:p.pop()
        if sum(a[0]*b[1]-b[0]*a[1] for a,b in zip(p,p[1:]+p[:1]))<0:p.reverse()
        def cross(a,b,c):return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
        ids=list(range(len(p)));tris=[]
        while len(ids)>3:
            found=False
            for j in range(len(ids)):
                a,b,c=[ids[k%len(ids)] for k in [j-1,j,j+1]]
                if cross(p[a],p[b],p[c])<=1e-8:continue
                if any(all(t>=-1e-8 for t in [cross(p[a],p[b],p[k]),cross(p[b],p[c],p[k]),cross(p[c],p[a],p[k])]) for k in ids if k not in [a,b,c]):continue
                tris.append((a,b,c));ids.pop(j);found=True;break
            if not found:return False
        if len(ids)==3:tris.append(tuple(ids))
        for tri in tris:self.triangle(*[[*p[i],z] for i in tri])
        return True
    def save(self,path):
        root=ET.Element('COLLADA',xmlns='http://www.collada.org/2005/11/COLLADASchema',version='1.4.1')
        asset=ET.SubElement(root,'asset');ET.SubElement(asset,'created').text='2026-11-02T00:00:00Z';ET.SubElement(asset,'modified').text='2026-11-02T00:00:00Z'
        ET.SubElement(asset,'unit',name='meter',meter='1');ET.SubElement(asset,'up_axis').text='Z_UP'
        lib=ET.SubElement(root,'library_geometries');geo=ET.SubElement(lib,'geometry',id='geo',name='diagram');m=ET.SubElement(geo,'mesh')
        src=ET.SubElement(m,'source',id='positions');ET.SubElement(src,'float_array',id='positions-array',count=str(len(self.vertices)*3)).text=' '.join('%.7f'%v for p in self.vertices for v in p)
        tc=ET.SubElement(src,'technique_common');acc=ET.SubElement(tc,'accessor',source='#positions-array',count=str(len(self.vertices)),stride='3')
        for n in 'XYZ':ET.SubElement(acc,'param',name=n,type='float')
        vs=ET.SubElement(m,'vertices',id='verts');ET.SubElement(vs,'input',semantic='POSITION',source='#positions')
        ts=ET.SubElement(m,'triangles',count=str(len(self.triangles)));ET.SubElement(ts,'input',semantic='VERTEX',source='#verts',offset='0');ET.SubElement(ts,'p').text=' '.join(str(i) for t in self.triangles for i in t)
        lv=ET.SubElement(root,'library_visual_scenes');vs=ET.SubElement(lv,'visual_scene',id='Scene');node=ET.SubElement(vs,'node',id='node');ET.SubElement(node,'instance_geometry',url='#geo')
        sc=ET.SubElement(root,'scene');ET.SubElement(sc,'instance_visual_scene',url='#Scene')
        ET.ElementTree(root).write(str(path),encoding='utf-8',xml_declaration=True)

def frange(start,stop,step):
    while start<stop:yield start;start+=step
def child(parent,tag,text=None,**attrs):
    e=ET.SubElement(parent,tag,attrs)
    if text is not None:e.text=str(text)
    return e
def material(visual,color):
    m=child(visual,'material');rgba=' '.join(map(str,color));child(m,'ambient',rgba);child(m,'diffuse',rgba)
    child(m,'emissive',' '.join(str(v*.30) for v in color[:3])+' 1')
    child(visual,'cast_shadows','false')
def visual_mesh(link,name,uri,color):
    v=child(link,'visual',name=name);m=child(child(v,'geometry'),'mesh');child(m,'uri',uri);material(v,color)
def model_root(name):
    sdf=ET.Element('sdf',version='1.6');m=child(sdf,'model',name=name);child(m,'static','true');link=child(m,'link',name='diagram')
    return sdf,link
def save_model(folder,sdf):
    indent(sdf);ET.ElementTree(sdf).write(str(folder/'model.sdf'),encoding='utf-8',xml_declaration=True)
    (folder/'model.config').write_text('<model><name>'+folder.name+'</name><version>0.1</version><sdf version="1.6">model.sdf</sdf><author><name>Simulator project</name></author><description>Visual diagnostic; no physical geometry</description></model>','utf-8')

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--package-root',type=Path,default=HERE);args=ap.parse_args();root=args.package_root.resolve()
    data=root/'data';crs=read(data/'crs.json');existing=read(data/'existing.enu.json')['features'];bound=read(data/'boundary.enu.json')['features'][0]
    checks=read(data/'source_manifest.json')['sha256']
    for p,h in checks.items():assert hashlib.sha256((data/p).read_bytes()).hexdigest()==h,p
    layers={k:Mesh() for k in COLORS}; records=[];issues=[]
    model=root/'models/listvennichnaya_base';(model/'meshes').mkdir(parents=True,exist_ok=True);(model/'materials/textures').mkdir(parents=True,exist_ok=True);(model/'materials/scripts').mkdir(parents=True,exist_ok=True)
    sdf,link=model_root(model.name)
    fonts='/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
    font=ImageFont.truetype(fonts,38)
    materials=[];labelnum=0
    def textured_plane(link,folder,filename,x,y,w,h,z,matname):
        v=child(link,'visual',name=matname);child(v,'pose',f'{x} {y} {z} 0 0 0');geo=child(v,'geometry');plane=child(geo,'plane');child(plane,'normal','0 0 1');child(plane,'size',f'{w} {h}')
        mat=child(v,'material');script=child(mat,'script');child(script,'uri','model://'+folder.name+'/materials/scripts');child(script,'uri','model://'+folder.name+'/materials/textures');child(script,'name',matname);child(v,'cast_shadows','false')
        return f'material {matname}\n{{\n technique {{ pass {{ lighting off\n cull_hardware none\n scene_blend alpha_blend\n depth_write off\n texture_unit {{ texture {filename} }}\n }} }}\n}}\n'
    def label(text,p,width=42,color='#34453d',z=1.1):
        nonlocal labelnum
        labelnum+=1;lines=text.split('\n');temp=Image.new('RGBA',(4,4));dd=ImageDraw.Draw(temp)
        iw=max(dd.textsize(s,font=font)[0] for s in lines)+30;ih=len(lines)*48+20
        im=Image.new('RGBA',(iw,ih),(249,249,241,235));draw=ImageDraw.Draw(im)
        for i,s in enumerate(lines):draw.text((15,6+i*48),s,font=font,fill=color)
        file=f'label_{labelnum:03}.png';im.save(model/'materials/textures'/file)
        materials.append(textured_plane(link,model,file,p[0],p[1],width,width*ih/iw,z,'CampusLabel'+str(labelnum)))
    for f in existing:
        cat=f['properties']['category'];g=f['geometry'];t=f['properties']['tags'];rings=outlines(g)
        rec={'id':f['id'],'category':cat,'geometry_sha256':hashlib.sha256(json.dumps(g,sort_keys=True).encode()).hexdigest(),'height_m':None,'collision':False}
        records.append(rec)
        if cat=='buildings':
            for ring in rings:layers['buildings'].line(ring,.55,.20)
            if len(rings)==1:
                if not layers['building_fill'].polygon(rings[0],.12):issues.append([f['id'],'fill skipped; outline retained'])
        elif cat=='landcover':
            # Only small simple parcels receive a planar tint. Complete contours remain.
            for ring in rings:layers['landcover'].line(ring,.4,.025)
            if len(rings)==1 and len(rings[0])<100:layers['landcover'].polygon(rings[0],.015)
        elif cat=='water':
            for ring in rings:layers['water_edge'].line(ring,.8,.10)
            if g['type']=='Polygon' and len(rings)==1:
                if not layers['water'].polygon(rings[0],.07):issues.append([f['id'],'water fill skipped'])
        elif cat=='network':
            if f['id'] not in ['way/1373385600','way/110775114','way/686456194','way/623580786']:
                for ring in rings:layers['network'].line(ring,.35,.26)
        elif cat in ['barriers','furniture']:
            for ring in rings:layers[cat].line(ring,.6,.32,dashed=True)
            if g['type']=='Point':
                p=g['coordinates'];layers[cat].line([[p[0]-1.4,p[1]-1.4],[p[0]+1.4,p[1]+1.4]],.55,.4);layers[cat].line([[p[0]-1.4,p[1]+1.4],[p[0]+1.4,p[1]-1.4]],.55,.4)
    for ring in outlines(bound['geometry']):layers['boundary'].line(ring,.8,.02,True)
    axis=[]
    stops=read(data/'stops_active.geojson')['features'];sp=[enu(f['geometry']['coordinates'],crs) for f in stops]
    for fid in ['way/1373385600','way/110775114','way/686456194','way/623580786']:
        g=next(f['geometry'] for f in existing if f['id']==fid)
        if fid=='way/110775114':
            axis=g['coordinates'];i1=min(range(len(axis)),key=lambda i:math.dist(axis[i],sp[0]));i4=min(range(len(axis)),key=lambda i:math.dist(axis[i],sp[-1]))
            layers['axis'].line(axis[:i1+1],1.25,.45);layers['axis'].line(axis[i4:],1.25,.45)
            layers['passenger'].line(axis[i1:i4+1],1.45,.45)
        else:layers['axis'].line(g['coordinates'],1.25,.45)
    # Labels identify objects, not facade height, camera position, or placement of steps.
    names={'way/32791721':'Библиотека','way/32791722':'Корпус 12 · V01',
           'way/32791874':'Корпус 3 · V05','way/32791585':'Корпус 2 · V06',
           'way/32791586':'Корпус 24 · V09','way/32791835':'Корпус 26 · V10',
           'way/32791837':'Корпус 23','way/27874465':'Общежитие 1',
           'way/27874464':'Общежитие 2','way/27874463':'Общежитие 3',
           'way/32791292':'Общежитие 4','way/32791293':'Общежитие 5',
           'way/32791294':'Корпус 25'}
    centers={}
    for f in existing:
        if f['id'] in names:
            ring=f['geometry']['coordinates'][0][:-1];p=[sum(v[i] for v in ring)/len(ring) for i in [0,1]];centers[f['id']]=p;label(names[f['id']],p,42)
    label('ЛИСТВЕННИЧНАЯ АЛЛЕЯ\nГеографический каркас · ENU · 1 м = 1 м\nВысоты и кромки дороги неизвестны',[390,470],310)
    label('Полный коридор ≈ 1263 м\nS1–S4 ≈ 338 м · Только 4 зоны',[850,70],180)
    label('© OpenStreetMap contributors · ODbL 1.0\nСнимок 01.11.2026 · Не испытательная трасса',[700,-115],220)
    label('Синий: ось без ширины · Малиновый: S1–S4\nКрасный: картографические препятствия\nВсе слои без коллизий · Z только для отрисовки',[215,-100],220)
    label('N ↑',[1170,450],23)
    layers['boundary'].line([[1040,-55],[1140,-55]],1.0,.5)
    for x in [1040,1090,1140]:layers['boundary'].line([[x,-58],[x,-52]],1,.5)
    label('0          50         100 м',[1090,-70],108)
    for name,mesh in layers.items():
        if not mesh.triangles:continue
        mesh.save(model/'meshes'/(name+'.dae'));visual_mesh(link,name,'model://'+model.name+'/meshes/'+name+'.dae',COLORS[name])
    (model/'materials/scripts/labels.material').write_text(''.join(materials),'utf-8');save_model(model,sdf)
    # Optional proposals: diagram glyph sizes deliberately do not imply zone extents.
    marks=root/'models/listvennichnaya_markers';(marks/'meshes').mkdir(parents=True,exist_ok=True)
    ms,ml=model_root(marks.name)
    for key,ff,radius,z in [('stops',stops,4,.65),('returns',read(data/'return_candidates.geojson')['features'],6,.65)]:
        mesh=Mesh()
        for f in ff:
            p=enu(f['geometry']['coordinates'],crs);mesh.circle(p,radius,z,.85)
            mesh.line([[p[0]-radius,p[1]],[p[0]+radius,p[1]]],.55,z)
            # Labels live in the markers model, and disappear with this layer.
            n=f['id'];im=Image.new('RGBA',(90,68),(249,249,241,245));ImageDraw.Draw(im).text((12,6),n,font=font,fill='#b81e50' if key=='stops' else '#ad5308')
            (marks/'materials/textures').mkdir(parents=True,exist_ok=True);(marks/'materials/scripts').mkdir(parents=True,exist_ok=True);im.save(marks/'materials/textures'/(n+'.png'))
            content=textured_plane(ml,marks,n+'.png',p[0],p[1]+radius+5,14,10.6,1.25,'CampusMarker'+n)
            with (marks/'materials/scripts/markers.material').open('a' if n!='S1' else 'w') as file:file.write(content)
        mesh.save(marks/'meshes'/(key+'.dae'));visual_mesh(ml,key,'model://'+marks.name+'/meshes/'+key+'.dae',COLORS[key])
    save_model(marks,ms)
    # Evidence cards, never projected onto a guessed building facade.
    cards=root/'models/listvennichnaya_evidence';(cards/'materials/textures').mkdir(parents=True,exist_ok=True);(cards/'materials/scripts').mkdir(parents=True,exist_ok=True)
    es,el=model_root(cards.name);cardm=[];cardrefs=[]
    evidence=[('V01','way/32791722','IMG_6012 · 00:04.000'),('V05','way/32791874','IMG_6013 · 01:05.000'),('V06','way/32791585','IMG_6013 · 01:34.967'),('V09','way/32791586','IMG_6013 · 02:50.000'),('V10','way/32791835','IMG_6013 · 03:00.000')]
    for code,fid,stamp in evidence:
        im=Image.open(data/'frames'/(code+'.jpg')).convert('RGB');im.thumbnail((960,540));card=Image.new('RGB',(960,650),'#f7f7ed');card.paste(im,(0,0));dr=ImageDraw.Draw(card)
        dr.text((12,545),code+' · '+stamp,font=ImageFont.truetype(fonts,28),fill='#234534');dr.text((12,590),'Фото объекта · не геометрия фасада',font=ImageFont.truetype(fonts,25),fill='#234534');card.save(cards/'materials/textures'/(code+'.png'))
        p=centers[fid];cardm.append(textured_plane(el,cards,code+'.png',p[0],p[1],38,38*650/960,2.5,'CampusEvidence'+code))
        cardrefs.append({'id':code,'object':fid,'file':stamp,'camera_coordinates':None,'size_and_z':'diagnostic card only; not facade geometry'})
    (cards/'materials/scripts/evidence.material').write_text(''.join(cardm),'utf-8');save_model(cards,es)
    for view,cam in VIEWS.items():
        x,y,z=cam['eye'];tx,ty,tz=cam['target'];yaw=math.atan2(ty-y,tx-x);pitch=-math.atan2(tz-z,math.hypot(tx-x,ty-y))
        cam['pose']=[x,y,z,0,pitch,yaw]
        for diag in [False,True]:
            for ev in [False,True]:
                s=ET.Element('sdf',version='1.6');w=child(s,'world',name='listvennichnaya');child(w,'gravity','0 0 -9.81');ph=child(w,'physics',name='default',type='ode');child(ph,'max_step_size','.001');child(ph,'real_time_update_rate','1000')
                scene=child(w,'scene');child(scene,'ambient','.9 .9 .9 1');child(scene,'background','.95 .95 .91 1');child(scene,'shadows','false');child(scene,'grid','false');child(scene,'origin_visual','false')
                light=child(w,'light',name='diagram_light',type='directional');child(light,'pose','0 0 100 0 0 0');child(light,'diffuse','.8 .8 .8 1');child(light,'direction','0 0 -1')
                for name in [model.name]+([marks.name] if diag else [])+([cards.name] if ev else []):child(child(w,'include'),'uri','model://'+name)
                gui=child(w,'gui',fullscreen='0');camera=child(gui,'camera',name='user_camera');child(camera,'pose',' '.join(map(str,cam['pose'])));child(camera,'view_controller','orbit');child(camera,'projection_type','perspective')
                indent(s);ET.ElementTree(s).write(str(root/'worlds'/f'listvennichnaya_{view}_d{int(diag)}_e{int(ev)}.world'),encoding='utf-8',xml_declaration=True)
    write(root/'data/views.json',VIEWS)
    write(root/'docs/generation_audit.json',{'source_feature_counts':dict(collections.Counter(f['properties']['category'] for f in existing)),
          'records':records,'issues':issues,'building_height_policy':'all unknown: footprint only; levels not converted to metres',
          'physical_coverings':0,'collision_elements':0,'ground_plane':False,'vehicle_spawn':False,
          'active_stops':[f['id'] for f in stops],'return_candidates':['R1','R2','R3'],'turn_destination':None,
          'evidence_cards':cardrefs,'visual_z_offsets_are_elevations':False,'line_widths_are_road_widths':False})
    print('Generated 16 world variants; 81 building footprints, two pond polygons; no collisions or vehicle.')

if __name__=='__main__':main()
