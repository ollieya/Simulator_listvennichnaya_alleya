#!/usr/bin/env python3
"""Preliminary physical campus: immutable ENU inputs + explicit assumption config."""
from pathlib import Path
import json,math,hashlib,collections,shutil,xml.etree.ElementTree as ET
import planar_geos as G
import route_scene
import facade_greenery
import campus_population
import building_refinement
import natural_tree
import avenue_trees
import generate_materials
import photo_relief
import terrain_repairs
import brick_facades
import ground_completion
import architectural_completion
import vegetation_assets
import site_context
import shuttle_appearance
import vegetation_lod
import modern_entrances
import physics_completion
import building_passages
import quality_profiles
import alley_reference

ROOT=Path(__file__).resolve().parents[1]
def read(p):return json.loads(p.read_text('utf-8'))
def write(p,o):p.write_text(json.dumps(o,ensure_ascii=False,indent=2),'utf-8')
def active_features(root):
    features=read(root/'data/existing.enu.json')['features']
    guard=read(root/'config/existing_buildings_only.json')
    excluded=set(guard.get('excluded_core',{}))
    assert excluded<=set(guard['core_ids'])
    return [f for f in features if f['id'] not in excluded]
NUM={k:v['value'] for k,v in read(ROOT/'config/numerics.json').items()}
def sub(p,tag,text=None,**kw):
    e=ET.SubElement(p,tag,kw)
    if text is not None:e.text=str(text)
    return e
def indent(e,level=0):
    if len(e):
        e.text='\n'+'  '*(level+1)
        for c in e:indent(c,level+1)
        e[-1].tail='\n'+'  '*level
    if level:e.tail='\n'+'  '*level
def save_xml(root,p):indent(root);ET.ElementTree(root).write(str(p),encoding='utf-8',xml_declaration=True)
def distance(a,b):return math.hypot(a[0]-b[0],a[1]-b[1])
def line(p):return G.load({'type':'LineString','coordinates':p})
def oriented(ring,positive=True):
    r=ring[:-1] if ring[0]==ring[-1] else ring[:]
    area=sum(a[0]*b[1]-b[0]*a[1] for a,b in zip(r,r[1:]+r[:1]))
    if (area>0)!=positive:r.reverse()
    return r+[r[0]]

class Mesh:
    def __init__(self):self.v=[];self.norm=[]
    def tri(self,a,b,c):
        u=[b[i]-a[i] for i in range(3)];v=[c[i]-a[i] for i in range(3)]
        n=[u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0]];l=math.sqrt(sum(t*t for t in n))
        if l<1e-9:return
        self.v.extend([a,b,c]);self.norm.extend([[t/l for t in n]]*3)
    def quad(self,a,b,c,d):self.tri(a,b,c);self.tri(a,c,d)
    def surface(self,geom,z,tile=None):
        pieces=[geom]
        if tile is not None and not geom.empty:
            pp=[p for poly in geom.polygons() for r in poly for p in r];xmin,xmax=min(p[0] for p in pp),max(p[0] for p in pp);ymin,ymax=min(p[1] for p in pp),max(p[1] for p in pp);pieces=[]
            for ix in range(math.floor(xmin/tile),math.floor(xmax/tile)+1):
                try:strip=geom.inter(G.box(ix*tile,ymin-1,(ix+1)*tile,ymax+1))
                except AssertionError:
                    # GEOS can reject overlays of valid, nearly coincident edges.
                    # Normalize only this derived clipping input to 0.1 micrometre;
                    # source contours and all successful overlays stay untouched.
                    clean=geom.precision(1e-7)
                    assert abs(clean.area-geom.area)<.001,'Precision repair changed area materially'
                    strip=clean.inter(G.box(ix*tile,ymin-1,(ix+1)*tile,ymax+1))
                if strip.empty or strip.area<1e-10:continue
                ys=[p[1] for poly in strip.polygons() for r in poly for p in r]
                for iy in range(math.floor(min(ys)/tile),math.floor(max(ys)/tile)+1):
                    part=strip.inter(G.box(ix*tile,iy*tile,(ix+1)*tile,(iy+1)*tile))
                    if part.area>1e-10:pieces.append(part)
        for piece in pieces:
            try:triangles=piece.triangles()
            except ValueError:
                # Nearly collinear derived tile vertices can block ear clipping.
                # Normalize only the failing tile, never the source geometry.
                clean=piece.precision(1e-8)
                assert abs(clean.area-piece.area)<1e-5,'Tile repair changed area'
                triangles=clean.triangles()
            for tri in triangles:self.tri(*[[p[0],p[1],z(p) if callable(z) else z] for p in tri])
    def walls(self,geom,bottom,top):
        for poly in geom.polygons():
            for i,ring in enumerate(poly):
                r=oriented(ring,i==0)
                for a,b in zip(r,r[1:]):self.quad([*a,bottom],[*b,bottom],[*b,top],[*a,top])
    def slab(self,geom,top=0,bottom=None,tile=None):
        if bottom is None:bottom=top-NUM['pavement_thickness']
        if tile is None:tile=NUM['pavement_mesh_tile']
        self.surface(geom,top,tile=tile);self.walls(geom,bottom,top)
        try:
            triangles=geom.triangles()
            for a,b,c in triangles:self.tri([*c,bottom],[*b,bottom],[*a,bottom])
        except AssertionError:
            underside=Mesh();underside.surface(geom,bottom,tile=tile)
            for i in range(0,len(underside.v),3):self.tri(*reversed(underside.v[i:i+3]))
    def box(self,x,y,z,l,w,h,yaw=0):
        c,s=math.cos(yaw),math.sin(yaw)
        ps=[[x+a*c-b*s,y+a*s+b*c] for a,b in [(-l/2,-w/2),(l/2,-w/2),(l/2,w/2),(-l/2,w/2)]]
        geom=G.polygon([ps+[ps[0]]]);self.surface(geom,z+h);self.walls(geom,z,z+h)
    def cylinder(self,x,y,z,r,h,n=10,r2=None):
        r2=r if r2 is None else r2
        pp=[[x+r*math.cos(i*math.tau/n),y+r*math.sin(i*math.tau/n)] for i in range(n)]
        qq=[[x+r2*math.cos(i*math.tau/n),y+r2*math.sin(i*math.tau/n)] for i in range(n)]
        for i in range(n):
            j=(i+1)%n;self.quad([*pp[i],z],[*pp[j],z],[*qq[j],z+h],[*qq[i],z+h]);self.tri([x,y,z+h],[*qq[i],z+h],[*qq[j],z+h])
    def save(self,p,texture=None,texcoords=None,repeat_v=False):
        # Shared coplanar vertices are required for reliable ODE edge handling.
        # Independent triangle soup makes internal pavement edges look exposed.
        vertex_map={};positions=[];normals=[];indices=[];uv=[]
        if texture is not None:assert texcoords is not None and len(texcoords)==len(self.v)
        for k,(position,normal) in enumerate(zip(self.v,self.norm)):
            key=tuple(round(x,7) for x in position+normal)
            if texture is not None:key+=tuple(round(x,7) for x in texcoords[k])
            if key not in vertex_map:
                vertex_map[key]=len(positions);positions.append(position);normals.append(normal)
                if texture is not None:uv.append(texcoords[k])
            indices.append(vertex_map[key])
        sdf=ET.Element('COLLADA',xmlns='http://www.collada.org/2005/11/COLLADASchema',version='1.4.1');asset=sub(sdf,'asset');sub(asset,'created','2026-11-02T00:00:00Z');sub(asset,'modified','2026-11-02T00:00:00Z');sub(asset,'unit',name='meter',meter='1');sub(asset,'up_axis','Z_UP')
        if texture is not None:
            sub(sub(sub(sdf,'library_images'),'image',id='facade-image'),'init_from',texture)
            effect=sub(sub(sdf,'library_effects'),'effect',id='facade-effect');profile=sub(effect,'profile_COMMON')
            surface=sub(sub(profile,'newparam',sid='facade-surface'),'surface',type='2D');sub(surface,'init_from','facade-image')
            sampler=sub(sub(profile,'newparam',sid='facade-sampler'),'sampler2D');sub(sampler,'source','facade-surface');sub(sampler,'wrap_s','WRAP');sub(sampler,'wrap_t','WRAP' if repeat_v else 'CLAMP')
            shader=sub(sub(profile,'technique',sid='common'),'lambert');sub(sub(shader,'ambient'),'color','0.65 0.65 0.65 1');sub(sub(shader,'diffuse'),'texture',texture='facade-sampler',texcoord='UVMap')
            sub(sub(sub(sdf,'library_materials'),'material',id='facade-material'),'instance_effect',url='#facade-effect')
        geo=sub(sub(sdf,'library_geometries'),'geometry',id='geo');m=sub(geo,'mesh')
        for key,vals in [('pos',positions),('norm',normals)]:
            source=sub(m,'source',id=key);sub(source,'float_array',' '.join('%.7f'%v for p in vals for v in p),id=key+'-arr',count=str(len(vals)*3));acc=sub(sub(source,'technique_common'),'accessor',source='#'+key+'-arr',count=str(len(vals)),stride='3')
            for axis in 'XYZ':sub(acc,'param',name=axis,type='float')
        if texture is not None:
            source=sub(m,'source',id='uv');sub(source,'float_array',' '.join('%.7f'%v for pair in uv for v in pair),id='uv-arr',count=str(len(uv)*2));acc=sub(sub(source,'technique_common'),'accessor',source='#uv-arr',count=str(len(uv)),stride='2')
            for axis in ['S','T']:sub(acc,'param',name=axis,type='float')
        verts=sub(m,'vertices',id='vertices');sub(verts,'input',semantic='POSITION',source='#pos')
        tri=sub(m,'triangles',count=str(len(self.v)//3));sub(tri,'input',semantic='VERTEX',source='#vertices',offset='0');sub(tri,'input',semantic='NORMAL',source='#norm',offset='1')
        if texture is not None:
            tri.set('material','facade');sub(tri,'input',semantic='TEXCOORD',source='#uv',offset='2',set='0')
        sub(tri,'p',' '.join(str(i) for i in indices for _ in range(3 if texture is not None else 2)))
        vs=sub(sub(sdf,'library_visual_scenes'),'visual_scene',id='Scene');instance=sub(sub(vs,'node',id='mesh'),'instance_geometry',url='#geo')
        if texture is not None:
            binding=sub(sub(sub(instance,'bind_material'),'technique_common'),'instance_material',symbol='facade',target='#facade-material');sub(binding,'bind_vertex_input',semantic='UVMap',input_semantic='TEXCOORD',input_set='0')
        sub(sub(sdf,'scene'),'instance_visual_scene',url='#Scene');save_xml(sdf,p)

def main():
    generate_materials.generate(ROOT)
    ground_completion.materials(ROOT)
    shuttle_appearance.prepare(ROOT)
    cfg=read(ROOT/'config/assumptions.json');details=read(ROOT/'config/environment_details.json');data=ROOT/'data';features=active_features(ROOT);axisdata=read(data/'axis_reference.json')['nodes'];axis=[v['xy'] for v in axisdata];ids=[v['node'] for v in axisdata];chain=[0]
    for a,b in zip(axis,axis[1:]):chain.append(chain[-1]+distance(a,b))
    val=lambda *keys:funct_value(cfg,keys)
    boundary=G.load(read(data/'boundary.enu.json')['features'][0]['geometry'])
    for n,h in read(data/'source_manifest.json')['sha256'].items():assert hashlib.sha256((data/n).read_bytes()).hexdigest()==h,n
    buildings=[f for f in features if f['properties']['category']=='buildings'];bgeom={f['id']:G.load(f['geometry']) for f in buildings};bunion=G.merge(bgeom.values())
    inventory_guard=read(ROOT/'config/existing_buildings_only.json')
    assert set(bgeom)==set(inventory_guard['core_ids'])-set(inventory_guard.get('excluded_core',{})),'New or missing building: existing-buildings-only instruction'
    # Existing background footprints also constrain roads in the 45m collar.
    # They are not promoted to new core buildings or added to the inventory.
    existing_background=[f['geom'] for f in site_context.raw_features(ROOT,G) if f['polygon'] and 'building' in f['tags'] and f['id'] in inventory_guard['context_ids']]
    bunion=G.merge([bunion]+existing_background)
    water=G.merge(G.load(f['geometry']) for f in features if f['properties']['category']=='water' and f['geometry']['type']=='Polygon')
    mapped_trees=[f for f in read(data/'additional_furniture.json') if f['tags'].get('natural')=='tree']
    tree_bases=G.merge(G.point(f['xy']).buffer(val('obstacles','tree_trunk_radius')+.08) for f in mapped_trees)
    def at(s):
        for i in range(len(chain)-1):
            if s<=chain[i+1]+1e-8:
                u=(s-chain[i])/(chain[i+1]-chain[i]);a,b=axis[i:i+2];return [a[0]+(b[0]-a[0])*u,a[1]+(b[1]-a[1])*u],math.atan2(b[1]-a[1],b[0]-a[0])
        return axis[-1],math.atan2(axis[-1][1]-axis[-2][1],axis[-1][0]-axis[-2][0])
    def segment(s0,s1):return [at(s0)[0]]+[axis[i] for i,s in enumerate(chain) if s0<s<s1]+[at(s1)[0]]
    sections=[];parts=[]
    for k,s in enumerate(cfg['main_sections']):
        start=0 if k==0 else chain[ids.index(s['from_node'])];end=chain[-1] if k==len(cfg['main_sections'])-1 else chain[ids.index(s['to_node'])]
        shape=line(segment(start,end)).buffer(s['width']['value']/2)
        parts.append(shape);sections.append({'id':s['id'],'start_m':start,'end_m':end,'width_m':s['width']['value']})
    context_road_records=[]
    for spec in cfg.get('mapped_context_roads',[]):
        feature=next(f for f in features if f['id']==spec['way'])
        shape=line(feature['geometry']['coordinates']).buffer(spec['width_m']/2).inter(boundary.buffer(45,2))
        parts.append(shape);context_road_records.append(dict(spec,area_m2=shape.area))
    mainroad=G.merge(parts);main_conflicts=[]
    for fid,g in bgeom.items():
        overlap=mainroad.inter(g).area
        if overlap>1e-5:main_conflicts.append({'building':fid,'area_m2':overlap})
    assert not main_conflicts,('Main road/building conflict: revise assumptions',main_conflicts)
    assert mainroad.inter(water).area<1e-6,'Road overlaps pond'
    side_shapes=[];selection=[];side_conflicts=[]
    for f in features:
        if f['properties']['category']!='network':continue
        if f['id'] in ['way/1373385600','way/110775114','way/686456194','way/623580786']:continue
        t=f['properties']['tags'];highway=t.get('highway');width=cfg['side_paths']['width_by_highway'].get(highway)
        if not width:selection.append({'id':f['id'],'included':False,'reason':'excluded category '+str(highway)});continue
        coords=f['geometry']['coordinates']
        limit=cfg['side_paths'].get('display_axis_vertex_limits',{}).get(f['id'])
        if limit:coords=coords[:limit]
        path_axis=line(coords);g=path_axis.buffer(width['value']/2)
        override=cfg['side_paths'].get('width_overrides',{}).get(f['id'])
        if override:
            widened=path_axis.buffer(override['value']/2)
            if 'station_range_from_S1_m' in override:
                reference=chain[ids.index(12716156195)];lo,hi=override['station_range_from_S1_m']
                mask=line(segment(reference+lo,reference+hi)).buffer(override['corridor_radius_m'])
                g=g.diff(mask).union(widened.inter(mask))
            else:g=widened;width=override
        # Preserve mapped west junctions cut by the previous study boundary.
        clip=boundary.buffer(45,2)
        g=g.inter(clip)
        overlap=g.inter(bunion).area
        if overlap>.01:side_conflicts.append({'id':f['id'],'overlap_m2':overlap,'resolution':'clip at actual building footprint; do not move building or infer entry'})
        g=g.diff(bunion).diff(water).diff(tree_bases)
        if g.area<.05:continue
        side_shapes.append(g);selection.append({'id':f['id'],'included':True,'highway':highway,'width_m':width['value'],'width_override':override,'tags':t})
    side=G.merge(side_shapes)
    sw=cfg['observed_sidewalks'];s0=chain[ids.index(sw['from_axis_node'])];s1=chain[ids.index(sw['to_axis_node'])];school=line(segment(s0,s1));half=cfg['main_sections'][1]['width']['value']/2
    profile=sw['separation_profile'];stations=profile['station_from_S1_m'];gaps=profile['grass_gap_m']
    assert len(stations)==len(gaps) and len(stations)>=2
    assert all(a<b for a,b in zip(stations,stations[1:])) and all(g>=0 for g in gaps)
    def profile_value(s,stations,values):
        local=s-s0
        if local<=stations[0]:return values[0]
        for i in range(len(stations)-1):
            if local<=stations[i+1]:
                u=(local-stations[i])/(stations[i+1]-stations[i]);return values[i]*(1-u)+values[i+1]*u
        return values[-1]
    def grass_gap(s,sign=1):return profile_value(s,stations,gaps if sign>0 else profile['south_grass_gap_m'])
    widths=sw['width_profile'];width_stations=widths['station_from_S1_m'];width_values=widths['width_m']
    assert len(width_stations)==len(width_values) and all(a<b for a,b in zip(width_stations,width_stations[1:])) and all(w>0 for w in width_values)
    def walk_width(s):return profile_value(s,width_stations,width_values)
    # Longitudinal bands, not buffers with semicircular caps that invent end links.
    cuts=sorted(set([s0,s1]+[s for s in chain if s0<s<s1]+[s0+s for s in stations+width_stations if s0<s0+s<s1]+[s0+10*k for k in range(1,math.ceil((s1-s0)/10))]))
    walk_shapes=[]
    def walk_edge(s,side,outer):
        p,yaw=at(s);offset=half+sw['curb_width']['value']+grass_gap(s,side)+(walk_width(s) if outer else 0)
        return [p[0]-side*math.sin(yaw)*offset,p[1]+side*math.cos(yaw)*offset]
    for a,b in zip(cuts,cuts[1:]):
        for sign in [-1,1]:
            ring=[walk_edge(a,sign,False),walk_edge(b,sign,False),walk_edge(b,sign,True),walk_edge(a,sign,True)]
            walk_shapes.append(G.polygon([ring+[ring[0]]]))
    walks=G.merge(walk_shapes).diff(bunion).diff(water).diff(tree_bases)
    side=side.union(walks).diff(mainroad)
    # Observed entrances have explicitly provisional facade anchors. Connect only
    # to the existing side-path surface, never invent a route across the road.
    entrance_records=[]
    side_rings=[ring for poly in side.polygons() for ring in poly]
    for entry in details['entrances']:
        ring=oriented(bgeom[entry['building']].polygons()[0][0]);a,b=ring[entry['outer_edge']:entry['outer_edge']+2]
        length=distance(a,b);ux,uy=(b[0]-a[0])/length,(b[1]-a[1])/length;nx,ny=uy,-ux;t=entry['edge_fraction']
        p=[a[0]+(b[0]-a[0])*t,a[1]+(b[1]-a[1])*t]
        depth=entry['landing_depth_m'];width=entry['landing_width_m']
        def xy(u,v):return [p[0]+u*ux+v*nx,p[1]+u*uy+v*ny]
        landing_ring=[xy(-width/2,0),xy(width/2,0),xy(width/2,depth),xy(-width/2,depth)]
        landing=G.polygon([landing_ring+[landing_ring[0]]]).diff(bunion)
        start=xy(0,depth)
        def nearest(a,b):
            dx,dy=b[0]-a[0],b[1]-a[1];den=dx*dx+dy*dy
            u=max(0,min(1,((start[0]-a[0])*dx+(start[1]-a[1])*dy)/den)) if den else 0
            return [a[0]+u*dx,a[1]+u*dy]
        target=min((nearest(a,b) for r in side_rings for a,b in zip(r,r[1:])),key=lambda q:distance(start,q))
        connector_length=distance(start,target);assert connector_length<=entry['max_connector_m'],(entry['id'],'approach not supported by nearby side path',connector_length)
        connector=line([start,target]).buffer(entry['approach_width_m']/2) if connector_length>1e-5 else landing
        approach=landing.union(connector).diff(bunion)
        assert approach.inter(mainroad).area<1e-6,(entry['id'],'approach crosses main road')
        assert approach.inter(water).area<1e-6,(entry['id'],'approach crosses pond')
        assert len(approach.polygons())==1,(entry['id'],'disconnected entrance approach')
        side=side.union(approach)
        entrance_records.append(dict(entry,xy=p,tangent=[ux,uy],outward=[nx,ny],connector_target=target,connector_length_m=connector_length,road_overlap_m2=approach.inter(mainroad).area,pond_overlap_m2=approach.inter(water).area))
    # Video V09 shows a separate paved frontage strip before corpus24.
    ring=oriented(bgeom['way/32791586'].polygons()[0][0]);a,b=ring[5:7];length=distance(a,b);nx,ny=(b[1]-a[1])/length,-(b[0]-a[0])/length
    frontage=line([[a[0]+nx*3,a[1]+ny*3],[b[0]+nx*3,b[1]+ny*3]]).buffer(1.2).diff(bunion).diff(water).diff(tree_bases)
    assert frontage.inter(mainroad).area<1e-6
    side=side.union(frontage)
    route=read(ROOT/'config/campus_route.json')
    route_barriers=G.merge(G.load(f['geometry']).buffer(.12) for f in features if f['properties']['category']=='barriers')
    side,route_stops=route_scene.prepare(route,at,s0,half,sw['curb_width']['value'],walk_width,grass_gap,side,bunion,water,route_barriers,G)
    # Union-first partition: exactly one top contact surface at each XY.
    pavement=mainroad.union(side);ramp=mainroad.buffer(sw['ramp_length']['value']).inter(side);raised=side.diff(ramp)
    curb=school.buffer(half+sw['curb_width']['value']).diff(school.buffer(half)).diff(mainroad).diff(side.buffer(.08)).diff(bunion).diff(water).diff(tree_bases)
    raised=raised.diff(curb);ramp=ramp.diff(curb)
    # Keep main physical surface single and smooth at every known axis bend/join.
    # The alley itself is continuous. A separately mapped carriageway at the
    # scene edge need not be connected across the real intervening ground.
    assert len(G.merge(parts[:len(cfg['main_sections'])]).polygons())==1
    for p in axis:assert G.point(p).distance(mainroad)<1e-8
    partitions={'road':mainroad,'ramp':ramp,'walkways':raised,'curbs':curb}
    for name,shape in partitions.items():
        if not G._valid(shape.p):
            write(ROOT/'docs/invalid_surface_debug.json',{'name':name,'polygons':shape.polygons()})
            raise ValueError('Invalid surface after partition: '+name)
    for a,g in partitions.items():
        for b,h in partitions.items():
            if a<b:assert g.inter(h).area<1e-5,(a,b,g.inter(h).area)
    model=ROOT/'models/listvennichnaya_preview_environment';(model/'meshes').mkdir(parents=True,exist_ok=True)
    sdf=ET.Element('sdf',version='1.6');sm=sub(sdf,'model',name=model.name);sub(sm,'static','true');link=sub(sm,'link',name='site')
    mesh_stats=[];objects=[]
    colors={'road':(.28,.30,.30,1),'ramp':(.52,.52,.48,1),'walkways':(.62,.61,.55,1),'curbs':(.41,.405,.38,1),'ground':(.31,.39,.24,1),'grass':(.30,.43,.25,1),'pond_bottom':(.30,.26,.17,1),'water':(.14,.39,.49,.68),'windows':(.20,.25,.26,1),'fence':(.29,.33,.29,1),'wood':(.35,.24,.16,1),'crown':(.37,.43,.22,1),'metal':(.15,.19,.17,1),'white':(.84,.83,.73,1)}
    def add(name,mesh,color,collision=True,mu=NUM['surface_mu'],texture_uv=None,visual_mesh=None,shadows=True):
        if not mesh.v:return
        mesh.save(model/'meshes'/(name+'.dae'));uri='model://'+model.name+'/meshes/'+name+'.dae'
        material=details['surface_materials'].get(name)
        if name.startswith('avenue_larch_stems'):
            material={'texture':'bark.png','tile_m':.9}
        visual_uri=uri
        if visual_mesh is not None:
            visual_mesh.save(model/'meshes'/(name+'_visual.dae'))
            visual_uri='model://'+model.name+'/meshes/'+name+'_visual.dae'
        if material:
            texture=model/'materials/textures'/material['texture'];assert texture.is_file(),texture
            # UVs are added to a separate visual mesh; collision bytes stay intact.
            shown=visual_mesh if visual_mesh is not None else mesh
            scale=material['tile_m'];uv=texture_uv if texture_uv is not None else [[p[0]/scale,p[1]/scale] for p in shown.v]
            shown.save(model/'meshes'/(name+'_visual.dae'),'../materials/textures/'+material['texture'],uv,repeat_v=True)
            visual_uri='model://'+model.name+'/meshes/'+name+'_visual.dae'
        v=sub(link,'visual',name=name);sub(sub(sub(v,'geometry'),'mesh'),'uri',visual_uri)
        if name in ['grass','ground','terrain_visual_repairs','context_ground']:
            script=sub(sub(v,'material'),'script');sub(script,'uri','model://'+model.name+'/materials/scripts');sub(script,'uri','model://'+model.name+'/materials/textures');sub(script,'name','campus/autumn_lawn')
        elif name in ['road','walkways','ramp','speed_bumps','context_mapped_paths','context_primary_roads']:
            script=sub(sub(v,'material'),'script');sub(script,'uri','model://'+model.name+'/materials/scripts');sub(script,'uri','model://'+model.name+'/materials/textures');sub(script,'name','campus/alley_asphalt' if name in ['road','speed_bumps'] else 'campus/asphalt_baked')
        elif name in ['pond_water','context_water']:
            script=sub(sub(v,'material'),'script');sub(script,'uri','model://'+model.name+'/materials/scripts');sub(script,'uri','model://'+model.name+'/materials/textures');sub(script,'name','campus/AutumnWater')
        if not material and v.find('material') is None:
            mat=sub(v,'material');sub(mat,'ambient',' '.join(str(x*.65) for x in color[:3])+' 1');sub(mat,'diffuse',' '.join(map(str,color)))
        sub(v,'cast_shadows',str(shadows).lower())
        if color[-1]<1 and name not in ['pond_water','context_water']:sub(v,'transparency',1-color[-1])
        if collision:
            c=sub(link,'collision',name=name);sub(sub(sub(c,'geometry'),'mesh'),'uri',uri);surf=sub(c,'surface');fr=sub(sub(surf,'friction'),'ode');sub(fr,'mu',mu);sub(fr,'mu2',mu);con=sub(sub(surf,'contact'),'ode');sub(con,'kp',NUM['road_contact_kp']);sub(con,'kd',NUM['road_contact_kd']);sub(con,'max_vel',NUM['contact_max_velocity']);sub(con,'min_depth',NUM['contact_min_depth'])
        mesh_stats.append({'name':name,'triangles':len(visual_mesh.v if visual_mesh is not None else mesh.v)//3,'collision':collision,'same_visual_collision_mesh':collision and not material and visual_mesh is None})
    import sys
    if '--route-only' in sys.argv:
        model=ROOT/'models/listvennichnaya_project_route'
        sdf=ET.Element('sdf',version='1.6');sm=sub(sdf,'model',name=model.name);sub(sm,'static','true');link=sub(sm,'link',name='proposal')
        route_scene.decorate(ROOT,route,route_stops,at,s0,half,sw['curb_width']['value'],Mesh,add,link,sub,model,write,mainroad,G)
        save_xml(sdf,model/'model.sdf')
        print('ROUTE_ONLY_GENERATED')
        return
    # Integrated speed bumps replace road faces, never overlay an underlying road.
    bumps=[f for f in features if f['properties']['tags'].get('traffic_calming')=='bump'];bumpshapes=[];bumpmesh=Mesh();bump_records=[]
    for f in bumps:
        p=f['geometry']['coordinates'];near=min(range(len(axis)),key=lambda i:distance(axis[i],p));s=chain[near];_,yaw=at(s-.01);c,sn=math.cos(yaw),math.sin(yaw);length=val('obstacles','bump_length');height=val('obstacles','bump_height')
        def xy(u,v):return [p[0]+u*c-v*sn,p[1]+u*sn+v*c]
        full=G.polygon([[xy(-length/2,-5),xy(length/2,-5),xy(length/2,5),xy(-length/2,5),xy(-length/2,-5)]]).inter(mainroad)
        bumpshapes.append(full)
        for j in range(8):
            lo=-length/2+j*length/8;hi=lo+length/8;tile=G.polygon([[xy(lo,-5),xy(hi,-5),xy(hi,5),xy(lo,5),xy(lo,-5)]]).inter(mainroad)
            bumpmesh.surface(tile,lambda q:height*max(0,1-abs((q[0]-p[0])*c+(q[1]-p[1])*sn)/(length/2)))
        bump_records.append({'id':f['id'],'xy':p,'height_m':height,'length_m':length,'status':'temporary_integrated_profile'})
    roadflat=mainroad.diff(G.merge(bumpshapes));mesh=Mesh();mesh.slab(roadflat,val('datum','road_z'));add('road',mesh,colors['road'])
    for shape in bumpshapes:
        # Visible solid underside; no separate hidden support plane.
        for a,b,c in shape.triangles():bumpmesh.tri([*c,-.15],[*b,-.15],[*a,-.15])
        bumpmesh.walls(shape,-.15,0)
    add('speed_bumps',bumpmesh,colors['road'])
    mesh=Mesh();mesh.surface(ramp,lambda p:val('datum','road_z')+(val('datum','walkway_z')-val('datum','road_z'))*min(1,mainroad.distance(G.point(p))/sw['ramp_length']['value']),tile=4);add('ramp',mesh,colors['ramp'])
    mesh=Mesh();mesh.surface(raised,val('datum','walkway_z'),tile=4);mesh.walls(raised,0,val('datum','walkway_z'));add('walkways',mesh,colors['walkways'])
    mesh=Mesh();mesh.surface(curb,sw['curb_height']['value']);mesh.walls(curb,0,sw['curb_height']['value'])
    add('curbs',mesh,colors['curbs'])
    # Terrain has holes beneath every paved surface, building and pond.
    coverage=boundary.buffer(45,2);terrain=coverage.diff(pavement.union(curb)).diff(bunion).diff(water)
    grass_regions=[]
    for f in features:
        if f['properties']['category']=='landcover':grass_regions.append(G.load(f['geometry']).inter(terrain))
    grass=G.merge(grass_regions);ground=terrain.diff(grass)
    flat_terrain,shore=site_context.prepare_shore(ROOT,G,terrain,water)
    mesh=Mesh();mesh.slab(ground,0,tile=NUM['terrain_mesh_tile']);shown=Mesh();shown.slab(ground.diff(shore),0,tile=NUM['terrain_mesh_tile']);add('ground',mesh,colors['ground'],visual_mesh=shown)
    mesh=Mesh();mesh.slab(grass,0,tile=NUM['terrain_mesh_tile']);shown=Mesh();shown.slab(grass.diff(shore),0,tile=NUM['terrain_mesh_tile']);add('grass',mesh,colors['grass'],visual_mesh=shown)
    mesh=Mesh();mesh.surface(water,val('datum','pond_bottom_z'));shown=Mesh();shown.surface(water,val('datum','pond_bottom_z'));mesh.walls(water,val('datum','pond_bottom_z'),0);add('pond_basin',mesh,colors['pond_bottom'],visual_mesh=shown)
    mesh=Mesh();mesh.surface(water,val('datum','water_z'));add('pond_water',mesh,colors['water'],False)
    # Each footprint is extruded exactly, including its inner rings/courtyard.
    windows=Mesh();roofs=Mesh();photo_cfg=read(ROOT/'config/photo_facades.json');photo_audit=[]
    tower_glass=Mesh();tower_frames=Mesh();window_frames=Mesh();window_sills=Mesh();plinths=Mesh();cornices=Mesh();depth_windows=[];depth_edges=[]
    for f in buildings:
        fid=f['id'];g=bgeom[fid];height=cfg['building_heights'][fid]['value'];tags=f['properties']['tags'];body=Mesh();body.walls(g,0,height);body.surface(g,height)
        color=(.70,.65,.54,1)
        if fid in ['way/32791874','way/32791585']:color=(.56,.30,.23,1)
        if fid=='way/32791835':color=(.72,.69,.59,1)
        if fid=='way/32791586':color=(.80,.79,.70,1)
        if tags.get('building:colour')=='red':color=(.63,.39,.30,1)
        add('building_'+fid.replace('/','_'),body,color)
        photo=photo_cfg['buildings'].get(fid)
        if photo and photo.get('visual_height_m',height)>height:
            # Extra visual storey belongs only to the filmed alley wing.
            # The original footprint/body collision and courtyard remain intact.
            r=oriented(g.polygons()[0][0]);edges=[line([r[i],r[i+1]]).buffer(photo['upper_wing_depth_m']) for i in photo['outer_edges']]
            upper=g.inter(G.merge(edges));extension=Mesh();extension.walls(upper,height,photo['visual_height_m']);extension.surface(upper,photo['visual_height_m'])
            add('upper_wing_'+photo['name'],extension,color,False)
        profiles=([photo]+photo.get('additional_facades',[])) if photo else []
        photo_states=[(profile,Mesh(),[],[]) for profile in profiles]
        selected_edges=[edge for profile in profiles for edge in profile['outer_edges']]
        assert len(selected_edges)==len(set(selected_edges)),(fid,'Overlapping facade profiles')
        # Restrained schematic glazing, explicitly not reconstructed facade openings.
        floors=max(1,min(22,int(float(tags.get('building:levels',max(1,round(height/3.2)))))))
        for poly in g.polygons():
            for ri,r in enumerate(poly):
                ring=oriented(r,ri==0)
                along=0
                for edge,(a,b) in enumerate(zip(ring,ring[1:])):
                    length=distance(a,b)
                    selected=next((state for state in photo_states if ri==0 and edge in state[0]['outer_edges']),None)
                    if selected:
                        photo,photo_mesh,photo_uv,photo_edges=selected
                        ux,uy=(b[0]-a[0])/length,(b[1]-a[1])/length;nx,ny=uy,-ux
                        aa=[a[0]+nx*.035,a[1]+ny*.035];bb=[b[0]+nx*.035,b[1]+ny*.035]
                        visual_height=photo.get('visual_height_m',height)
                        photo_mesh.quad([*aa,0],[*bb,0],[*bb,visual_height],[*aa,visual_height])
                        u0=along/photo['tile_width_m'];u1=(along+length)/photo['tile_width_m']
                        photo_uv.extend([[u0,0],[u1,0],[u1,1],[u0,0],[u1,1],[u0,1]])
                        photo_edges.append({'edge':edge,'length_m':length,'u0':u0,'u1':u1})
                        # Source-visible plinth and projecting roof edge give the
                        # photo wall real depth without inventing extra openings.
                        heading=math.atan2(uy,ux);mx,my=(a[0]+b[0])/2,(a[1]+b[1])/2
                        base_color=(.42,.43,.40,1) if fid!='way/32791874' else (.42,.24,.21,1)
                        trim=Mesh();trim.box(mx+nx*.07,my+ny*.07,0,length,.14,.48,heading)
                        add('photo_plinth_'+fid.replace('/','_')+'_'+str(edge),trim,base_color,False)
                        lip=Mesh();lip.box(mx+nx*.10,my+ny*.10,visual_height-.16,length+.06,.30,.16,heading)
                        add('photo_eave_'+fid.replace('/','_')+'_'+str(edge),lip,(.36,.37,.34,1),False)
                        along+=length
                        continue
                    along+=length
                    # The 2024 Commons photograph shows continuous curved glazing,
                    # not isolated narrow openings on alternate tower facets.
                    if fid=='way/32791874' and ri==0 and edge in list(range(4,13))+list(range(27,36)):
                        ux,uy=(b[0]-a[0])/length,(b[1]-a[1])/length;nx,ny=uy,-ux;heading=math.atan2(uy,ux)
                        x,y=(a[0]+b[0])/2+nx*.05,(a[1]+b[1])/2+ny*.05;w=length+.025;h=1.75
                        for floor in range(3):
                            z=.72+floor*3.2
                            tower_glass.quad([x-ux*w/2,y-uy*w/2,z],[x+ux*w/2,y+uy*w/2,z],[x+ux*w/2,y+uy*w/2,z+h],[x-ux*w/2,y-uy*w/2,z+h])
                            for sign in [-1,1]:tower_frames.box(x+ux*sign*(w/2+.025)+nx*.035,y+uy*sign*(w/2+.025)+ny*.035,z,.055,.085,h,heading)
                            for zz in [z,z+h]:tower_frames.box(x+nx*.035,y+ny*.035,zz,w+.10,.085,.055,heading)
                            tower_frames.box(x+nx*.035,y+ny*.035,z+h*.52,w,.08,.035,heading)
                    if length<4:continue
                    ux,uy=(b[0]-a[0])/length,(b[1]-a[1])/length;nx,ny=uy,-ux;count=min(12,int(length/3.4))
                    detailed=fid=='way/32791835' and ri==0 and edge in [0,2,3]
                    if detailed:
                        depth_edges.append(edge);heading=math.atan2(uy,ux);mx,my=(a[0]+b[0])/2,(a[1]+b[1])/2
                        plinths.box(mx+nx*.025,my+ny*.025,0,length,.055,.62,heading)
                        cornices.box(mx+nx*.06,my+ny*.06,height-.14,length+.04,.18,.14,heading)
                    for k in range(count):
                        mid=length*(k+.5)/count;x=a[0]+ux*mid+nx*.025;y=a[1]+uy*mid+ny*.025
                        for floor in range(floors):
                            if detailed and edge==2 and floor==0:continue
                            z=(floor+.28)*height/floors;h=min(1.6,height/floors*.5);w=min(1.3,length/count*.50)
                            if detailed:
                                z=(floor+.23)*height/floors;h=2.05;w=min(1.9,length/count*.68);fx,fy=x+nx*.05,y+ny*.05
                                for sign in [-1,1]:window_frames.box(fx+ux*sign*(w/2+.025),fy+uy*sign*(w/2+.025),z-.025,.055,.10,h+.05,heading)
                                for zz in [z-.025,z+h-.025]:window_frames.box(fx,fy,zz,w+.10,.10,.05,heading)
                                window_frames.box(fx,fy,z,.027,.07,h,heading)
                                window_frames.box(fx,fy,z+h*.55,w,.07,.027,heading)
                                window_sills.box(x+nx*.09,y+ny*.09,z-.065,w+.20,.27,.06,heading)
                                depth_windows.append({'edge':edge,'width_m':w,'height_m':h,'sill_z_m':z})
                            windows.quad([x-ux*w/2,y-uy*w/2,z],[x+ux*w/2,y+uy*w/2,z],[x+ux*w/2,y+uy*w/2,z+h],[x-ux*w/2,y-uy*w/2,z+h])
        for photo,photo_mesh,photo_uv,photo_edges in photo_states:
            assert len(photo_edges)==len(photo['outer_edges']),(fid,'facade edge selection no longer matches footprint')
            texture=model/'materials/textures'/photo['texture'];assert texture.is_file(),texture
            name='photo_facade_'+photo['name'];photo_mesh.save(model/'meshes'/(name+'.dae'),'../materials/textures/'+photo['texture'],photo_uv)
            visual=sub(link,'visual',name=name);sub(sub(sub(visual,'geometry'),'mesh'),'uri','model://'+model.name+'/meshes/'+name+'.dae');sub(visual,'cast_shadows','false')
            mesh_stats.append({'name':name,'triangles':len(photo_mesh.v)//3,'collision':False,'same_visual_collision_mesh':False})
            photo_audit.append({'id':fid,'profile':photo['name'],'texture_sha256':hashlib.sha256(texture.read_bytes()).hexdigest(),'edges':photo_edges,'status':photo_cfg['status']})
        objects.append({'id':fid,'height':cfg['building_heights'][fid],'rings':sum(len(p) for p in g.polygons()),'source_geometry_sha256':hashlib.sha256(json.dumps(f['geometry'],sort_keys=True).encode()).hexdigest()})
    add('schematic_windows',windows,colors['windows'],False)
    add('corpus3_tower_windows',tower_glass,colors['windows'],False)
    add('corpus3_tower_frames',tower_frames,(.72,.73,.69,1),False)
    add('corpus26_window_frames',window_frames,(.67,.68,.64,1),False)
    add('corpus26_window_sills',window_sills,(.55,.56,.52,1),False)
    add('corpus26_plinth',plinths,(.34,.27,.23,1),False)
    add('corpus26_cornice',cornices,(.58,.53,.43,1),False)
    write(ROOT/'docs/facade_depth_audit.json',{'source':'IMG_6013 03:00; proportions approximate, not measured','building':'way/32791835','edges':depth_edges,'window_count':len(depth_windows),'windows':depth_windows,'collision_changes':False})
    write(ROOT/'docs/photo_facades_audit.json',photo_audit)
    # Doors and small hoods are visual attachments; the existing building wall
    # remains solid. Thresholds/approaches are part of the single path mesh above.
    hoods=Mesh();handles=Mesh()
    for entry in entrance_records:
        p=entry['xy'];ux,uy=entry['tangent'];nx,ny=entry['outward'];yaw=math.atan2(uy,ux)
        w,h,z=entry['door_width_m'],entry['door_height_m'],entry['landing_height_m']
        local_door=Mesh()
        local_door.box(p[0]+nx*.075,p[1]+ny*.075,z,w,.06,h,yaw)
        add(entry['id']+'_door',local_door,entry['door_color'],False)
        local_frame=Mesh()
        for sign in [-1,1]:local_frame.box(p[0]+ux*sign*(w/2+.07)+nx*.08,p[1]+uy*sign*(w/2+.07)+ny*.08,z,.14,.12,h+.12,yaw)
        local_frame.box(p[0]+nx*.08,p[1]+ny*.08,z+h,w+.28,.12,.14,yaw)
        add(entry['id']+'_frame',local_frame,entry['frame_color'],False)
        d=entry['canopy_depth_m'];hoods.box(p[0]+nx*d/2,p[1]+ny*d/2,z+h+.18,entry['canopy_width_m'],d,.09,yaw)
        for sign in [-1,1]:handles.box(p[0]+ux*sign*.15+nx*.12,p[1]+uy*sign*.15+ny*.12,z+.85,.035,.04,.28,yaw)
    add('entrance_hoods',hoods,(.23,.25,.24,1),False);add('door_handles',handles,(.52,.53,.49,1),False)
    entry_steps=Mesh();entry_benches=Mesh();entry_legs=Mesh()
    for entry in entrance_records:
        if entry['id'] not in ['corpus24_entrance','corpus26_entrance']:continue
        p=entry['xy'];u=entry['tangent'];n=entry['outward'];yaw=math.atan2(u[1],u[0])
        for k in range(3):
            depth=(3-k)*.6;entry_steps.box(p[0]+n[0]*depth/2,p[1]+n[1]*depth/2,.12,entry['door_width_m']+.7,depth,(k+1)*.15,yaw)
        if entry['id']=='corpus24_entrance':
            for sign in [-1,1]:
                x=p[0]+u[0]*sign*3.4+n[0]*2.5;y=p[1]+u[1]*sign*3.4+n[1]*2.5
                for j in range(6):entry_benches.box(x+n[0]*(-.2+j*.08),y+n[1]*(-.2+j*.08),.535,1.8,.065,.035,yaw)
                for j in range(4):entry_benches.box(x+n[0]*.23,y+n[1]*.23,.72+j*.075,1.8,.04,.065,yaw)
                for side_sign in [-1,1]:entry_legs.box(x+u[0]*side_sign*.65,y+u[1]*side_sign*.65,.12,.07,.4,.415,yaw)
    add('observed_entry_steps',entry_steps,(.43,.43,.39,1),False)
    add('observed_corpus24_benches',entry_benches,(.29,.115,.075,1),False)
    add('observed_corpus24_bench_legs',entry_legs,(.19,.21,.19,1),False)

    fence=Mesh();metal=Mesh();wood=Mesh();crowns=Mesh();white=Mesh();obstacle_records=[]
    def tube(a,b,z,height,width,mesh):
        mesh.box((a[0]+b[0])/2,(a[1]+b[1])/2,z,distance(a,b),width,height,math.atan2(b[1]-a[1],b[0]-a[0]))
    for f in features:
        if f['properties']['category']!='barriers':continue
        t=f['properties']['tags'];kind=t.get('barrier');geom=f['geometry']
        if geom['type']=='LineString':
            clipped_segments=[(a,b) for pp in line(geom['coordinates']).inter(coverage).lines() for a,b in zip(pp,pp[1:])];height=val('obstacles','wall_height') if kind in ['wall','retaining_wall'] else val('obstacles','fence_height')
            for a,b in clipped_segments:
                if kind in ['wall','retaining_wall']:tube(a,b,0,height,.15,fence)
                else:
                    tube(a,b,.25,.07,.06,fence);tube(a,b,height-.1,.07,.06,fence)
                    count=max(1,math.ceil(distance(a,b)/3))
                    for j in range(count):
                        p=[a[i]+(b[i]-a[i])*j/count for i in [0,1]];fence.cylinder(*p,0,.045,height,6)
            # Conservative continuous collision fence, exact plan line and temporary width.
            obstacle_records.append({'id':f['id'],'kind':kind,'status':'mapped_plan_temporary_dimensions','closed':True})
        elif geom['type']=='Point':
            p=geom['coordinates'];near=min(range(len(axis)),key=lambda i:distance(axis[i],p));_,yaw=at(chain[near]-.01)
            if kind in ['gate','lift_gate','swing_gate']:
                incident=[]
                for nf in features:
                    if nf['properties']['category']!='network':continue
                    for aa,bb in zip(nf['geometry']['coordinates'],nf['geometry']['coordinates'][1:]):
                        if min(distance(p,aa),distance(p,bb))<1e-4:
                            rank=0 if nf['properties']['tags'].get('highway') in ['service','track'] else 1
                            incident.append((rank,math.atan2(bb[1]-aa[1],bb[0]-aa[0]),nf['id']))
                if incident:yaw=sorted(incident)[0][1]
                width=val('obstacles','gate_clear_width');height=val('obstacles','gate_height');nx,ny=-math.sin(yaw),math.cos(yaw)
                for sign in [-1,1]:metal.cylinder(p[0]+sign*nx*width/2,p[1]+sign*ny*width/2,0,.09,height+.1,8)
                metal.box(*p,.65,width,.09,.15,yaw+math.pi/2)
                obstacle_records.append({'id':f['id'],'kind':kind,'xy':p,'width':width,'closed':True,'status':'mapped center; estimated orientation and dimensions; NOT opened'})
            elif kind=='bollard':
                metal.cylinder(*p,0,val('obstacles','bollard_radius'),val('obstacles','bollard_height'),10)
                obstacle_records.append({'id':f['id'],'kind':kind,'xy':p,'closed':True})
            else:
                metal.box(*p,0,.25,.25,.8,yaw);obstacle_records.append({'id':f['id'],'kind':kind,'xy':p,'status':'unclassified physical placeholder'})
    # Real mapped trees plus a small, declared visual estimate in the filmed section.
    mapped_stems=Mesh();mapped_crowns=[Mesh(),Mesh(),Mesh()]
    furniture=[];photo_trees=Mesh();tree_uv=[];photo_tree_count=0;bench_slats=Mesh();bench_metal=Mesh();lamp_trim=Mesh();trunk_spans=[];tree_positions=[];trunk_visual=Mesh();trunk_visual_spans=[]
    avenue=avenue_trees.AvenueTrees(Mesh,details['volumetric_larches'])
    exclusion=G.merge(G.load(f['geometry']).buffer(2.0 if f['properties']['tags'].get('barrier') in ['gate','lift_gate','swing_gate'] else .5) for f in features if f['properties']['category']=='barriers')
    def tree(p,source,status,layout=None):
        if G.point(p).distance(coverage)>0:return
        if not source.startswith('node/') and (G.point(p).distance(pavement)<.4 or G.point(p).distance(bunion)<1 or G.point(p).distance(water)<.5):
            furniture.append({'kind':'tree','xy':p,'source':source,'status':'omitted_conflict_to_review','layout':layout});return
        if layout and (G.point(p).distance(exclusion)<1e-8 or any(distance(p,q)<4 for q in tree_positions) or any(f.get('kind') in ['lamp','bench'] and 'xy' in f and distance(p,f['xy'])<2 for f in furniture)):
            furniture.append({'kind':'tree','xy':p,'source':source,'status':'omitted_obstacle_or_spacing','layout':layout});return
        nonlocal photo_tree_count
        h=val('obstacles','tree_height');begin=len(wood.v);wood.cylinder(*p,0,val('obstacles','tree_trunk_radius'),h*.6,8);trunk_spans.append((begin,len(wood.v),p))
        spec=details['larch_billboards'];station=layout['station_from_S1_m'] if layout else 0
        height=spec['visual_height_m']*(1+.09*math.sin(station*.17))
        begin=len(trunk_visual.v);radius=spec.get('visual_trunk_radius_m',.18)*(1+.14*math.sin(station*.31))
        # A short root core remains hidden inside the new full spatial trunk.
        trunk_visual.cylinder(*p,0,.10,.5,8,r2=.08);trunk_visual_spans.append((begin,len(trunk_visual.v),p))
        if source.startswith('IMG_') or 25<p[0]<220 and -10<p[1]<120:
            avenue.add(p,source,status,layout)
        else:
            # Mapped poplars/chestnuts were incorrectly rendered as conifer cones.
            trunk_visual.v=trunk_visual.v[:begin];trunk_visual.norm=trunk_visual.norm[:begin];trunk_visual_spans.pop()
            poplar=source in ['node/10792260541','node/14222511307']
            visual=cfg.get('mapped_tree_visuals',{}).get(source,{})
            natural_tree.tree(mapped_stems,mapped_crowns,*p,visual.get('height_m',h),visual.get('radius_m',val('obstacles','tree_crown_radius')),int(source.split('/')[-1]))
        tree_positions.append(p);furniture.append({'kind':'tree','xy':p,'source':source,'status':status,'layout':layout})
    for f in read(data/'additional_furniture.json'):
        if f['tags'].get('natural')=='tree':tree(f['xy'],f['id'],'mapped XY; estimated dimensions')
    s_s1=chain[ids.index(12716156195)]
    placements=cfg['visual_estimated_furniture']['placements']+[dict(f,kind='bench') for f in details.get('additional_benches',[])]
    for f in placements:
        if f['kind']=='tree' and details.get('tree_rows'):continue
        station=s_s1+f['from_S1_m'];p,yaw=at(station);gap=grass_gap(station,f['side'])
        offset=half+sw['curb_width']['value']+(gap*.5 if gap>1 and f['kind'] in ['tree','lamp'] else gap+walk_width(station)+1.2)
        p=[p[0]-f['side']*math.sin(yaw)*offset,p[1]+f['side']*math.cos(yaw)*offset]
        if f['kind']=='tree':tree(p,'IMG_6012/6013','estimated placement from video; not measured');continue
        base_z=0;on_path=False
        conflict=G.point(p).distance(bunion)<1 or G.point(p).distance(water)<.5 or G.point(p).distance(pavement)<.2
        if conflict and f['kind']=='bench' and walk_width(station)>=2.4:
            # Video shows benches at pavement edges. Keep >=1.8m passage.
            center,heading=at(station);offset=half+sw['curb_width']['value']+gap+walk_width(station)-.30
            candidate=[center[0]-f['side']*math.sin(heading)*offset,center[1]+f['side']*math.cos(heading)*offset]
            cx,cy=candidate;c,s=math.cos(heading),math.sin(heading)
            corners=[[cx+u*c-v*s,cy+u*s+v*c] for u,v in [(-1,-.28),(1,-.28),(1,.28),(-1,.28)]]
            footprint=G.polygon([corners+[corners[0]]])
            if footprint.diff(raised).area<.001 and footprint.distance(bunion)>.15 and footprint.distance(water)>.5 and footprint.distance(exclusion)>.1:
                p=candidate;base_z=val('datum','walkway_z');on_path=True;conflict=False
        if conflict:
            furniture.append(dict(f,xy=p,status='omitted_conflict_to_review'));continue
        if f['kind']=='lamp':
            h=val('obstacles','lamp_height');metal.cylinder(*p,0,.07,h,8);white.cylinder(*p,h,.24,.35,8,r2=.15)
            # Small visual collars/cap, retaining the same simple physical pole.
            lamp_trim.cylinder(*p,0,.13,.13,10);lamp_trim.cylinder(*p,h+.35,.18,.045,10)
        else:
            spec=details['bench_visual'];length=spec['length_m'];seat=base_z+spec['seat_top_m'];thickness=spec['board_thickness_m'];bench_side=f['side'];nx,ny=-math.sin(yaw),math.cos(yaw)
            def bench_xy(u,v):return [p[0]+u*math.cos(yaw)+v*nx,p[1]+u*math.sin(yaw)+v*ny]
            if not f.get('visual_only'):
                # Correct the existing static furniture envelope, not vehicle physics.
                wood.box(*p,seat-thickness,length,spec['seat_depth_m'],thickness,yaw)
                wood.box(*bench_xy(0,bench_side*.23),seat+.08,length,.065,spec['back_top_m']-spec['seat_top_m']-.08,yaw)
                for sign in [-1,1]:metal.box(*bench_xy(sign*.65,0),base_z,.07,.40,spec['seat_top_m']-thickness,yaw)
            for j in range(6):
                bench_slats.box(*bench_xy(0,-.2+j*.08),seat-thickness,length,.068,thickness,yaw)
            for j in range(4):bench_slats.box(*bench_xy(0,bench_side*.23),base_z+.60+j*.075,length,.035,.065,yaw)
            for sign in [-1,1]:
                bench_metal.box(*bench_xy(sign*.65,0),base_z,.055,.40,spec['seat_top_m']-thickness,yaw)
                bench_metal.box(*bench_xy(sign*.65,bench_side*.23),base_z+.12,.045,.045,.76,yaw)
            f=dict(f,seat_top_m=spec['seat_top_m'],base_z_m=base_z,on_path=on_path,free_path_width_m=walk_width(station)-.58 if on_path else None,length_m=length,back_top_m=.89)
        furniture.append(dict(f,xy=p,status='estimated placement based on video, not measured'))
    for row in details.get('tree_rows',[]):
        assert row['step_m']>=4 and row['side'] in [-1,1] and row['planes'] in [2,3]
        station=row['from_S1_m']
        while station<=row['to_S1_m']+1e-8:
            visual_station=station+.65*math.sin(station*.71+row['side']*1.7)
            absolute=s_s1+visual_station;p,yaw=at(absolute);gap=grass_gap(absolute,row['side'])
            if row['position']=='behind_sidewalk':offset=half+sw['curb_width']['value']+gap+walk_width(absolute)+1.4
            else:offset=half+sw['curb_width']['value']+gap*.5 if gap>1 else max(10.5,half+sw['curb_width']['value']+walk_width(absolute)+1.2)
            p=[p[0]-row['side']*math.sin(yaw)*offset,p[1]+row['side']*math.cos(yaw)*offset]
            layout={'row':row['id'],'station_from_S1_m':visual_station,'nominal_station_from_S1_m':station,'side':row['side'],'offset_m':offset,'planes':row['planes']}
            tree(p,'IMG_6012/6013 rows','estimated_row_tree',layout);station+=row['step_m']
    add('fence_visual',fence,colors['fence'],False)
    # Full fence panels are simple collisions; retained in addition to the rail visuals.
    fence_collision=Mesh()
    for f in features:
        if f['properties']['category']=='barriers' and f['geometry']['type']=='LineString':
            h=val('obstacles','wall_height') if f['properties']['tags'].get('barrier') in ['wall','retaining_wall'] else val('obstacles','fence_height')
            for pp in line(f['geometry']['coordinates']).inter(coverage).lines():
                for a,b in zip(pp,pp[1:]):tube(a,b,0,h,val('obstacles','fence_thickness'),fence_collision)
    # Wire-style panel visualization is simplified, but physical panels remain visible.
    add('fence_panels',fence_collision,(.34,.39,.33,1),True)
    wood_uv=[[p[0]/.7,p[1]/.7] for p in trunk_visual.v]
    for begin,end,center in trunk_visual_spans:
        for i in range(begin,end,3):
            us=[(math.atan2(p[1]-center[1],p[0]-center[0])/math.tau)%1 for p in trunk_visual.v[i:i+3]]
            if max(us)-min(us)>.5:us=[u+1 if u<.5 else u for u in us]
            for j,u in enumerate(us):wood_uv[i+j]=[u,trunk_visual.v[i+j][2]/.7]
    add('metal_obstacles',metal,colors['metal']);add('wood_trunks_benches',wood,colors['wood'],texture_uv=wood_uv,visual_mesh=trunk_visual);add('tree_crowns',crowns,colors['crown'],False);add('lamp_globes',white,colors['white'],False)
    add('mapped_tree_branching',mapped_stems,(.27,.235,.18,1),False)
    avenue.save(add,ROOT,write)
    for i,color in enumerate([(.44,.35,.16,1),(.37,.29,.14,1),(.32,.34,.18,1)]):add('mapped_tree_autumn_leaves_'+str(i),mapped_crowns[i],color,False,shadows=False)
    add('bench_slats',bench_slats,(.29,.115,.075,1),False);add('bench_supports',bench_metal,(.12,.14,.13,1),False);add('lamp_trim',lamp_trim,(.24,.27,.25,1),False)
    # Low clipped hedges: retain the full pedestrian clear width and every entry.
    hedges=Mesh();hedge_leaves=[Mesh(),Mesh(),Mesh()];hedge_records=[];hedge_spec=details.get('hedge_size',{})
    obstacles=G.merge([bunion.buffer(.5),water,pavement.buffer(.2),exclusion]+[G.point(p).buffer(.55) for p in tree_positions]+[G.point(f['xy']).buffer(1.25) for f in furniture if f['kind']=='bench'])
    for item in details.get('hedges',[]):
        for station in range(item['from_S1_m'],item['to_S1_m'],2):
            absolute=s_s1+station;p,yaw=at(absolute);offset=half+sw['curb_width']['value']+grass_gap(absolute,item['side'])+walk_width(absolute)+hedge_spec['outside_sidewalk_m']
            p=[p[0]-item['side']*math.sin(yaw)*offset,p[1]+item['side']*math.cos(yaw)*offset]
            shape=line([[p[0]-math.cos(yaw)*.9,p[1]-math.sin(yaw)*.9],[p[0]+math.cos(yaw)*.9,p[1]+math.sin(yaw)*.9]]).buffer(hedge_spec['width_m']/2,2).inter(terrain).diff(obstacles)
            if shape.area<.25:continue
            h=hedge_spec['height_m']+.035*math.sin(station*.8)
            # Rounded lobes remain inside the formerly clipped planting strip.
            for along in [-.55,.55]:
                cx,cy=p[0]+math.cos(yaw)*along,p[1]+math.sin(yaw)*along
                footprint=[[cx+.62*math.cos(a)*math.cos(yaw)-.27*math.sin(a)*math.sin(yaw),cy+.62*math.cos(a)*math.sin(yaw)+.27*math.sin(a)*math.cos(yaw)] for a in [i*math.tau/16 for i in range(16)]]
                if G.polygon([footprint+[footprint[0]]]).diff(shape).area>.002:continue
                vegetation_assets.shrub(hedges,hedge_leaves,cx,cy,h,.62,int(station*10+along*100),width_y=.27,yaw=yaw,detail=.6)
            hedge_records.append({'station_from_S1_m':station,'side':item['side'],'area_m2':shape.area,'height_m':h})
    add('low_hedges',hedges,(.25,.31,.12,1),False)
    for i,color in enumerate([(.30,.32,.18,1),(.38,.34,.19,1),(.43,.36,.20,1)]):add('hedge_small_leaves_'+str(i),hedge_leaves[i],color,False,shadows=False)
    leaves=Mesh()
    for index,p in enumerate(tree_positions):
        for k in range(14):
            angle=k*2.399+index*.73;r=.35+.09*k
            x,y=p[0]+math.cos(angle)*r,p[1]+math.sin(angle)*r
            if G.point([x,y]).distance(terrain)>1e-8:continue
            dx,dy=.045*math.cos(angle),.045*math.sin(angle)
            leaves.quad([x-dx,y-dy,.003],[x-dy*.45,y+dx*.45,.003],[x+dx,y+dy,.003],[x+dy*.45,y-dx*.45,.003])
    add('fallen_leaves',leaves,(.40,.29,.11,1),False,shadows=False)
    # Visible joints use the existing curb polygon, never a second contact surface.
    joints=Mesh()
    for station in range(0,380,2):
        for sign in [-1,1]:
            p,yaw=at(s_s1+station);offset=half+sw['curb_width']['value']/2
            x,y=p[0]-sign*math.sin(yaw)*offset,p[1]+sign*math.cos(yaw)*offset
            a=[x-math.sin(yaw)*.09,y+math.cos(yaw)*.09];b=[x+math.sin(yaw)*.09,y-math.cos(yaw)*.09]
            shape=line([a,b]).buffer(.006).inter(curb)
            if shape.area>1e-5:joints.surface(shape,sw['curb_height']['value']+.0015)
    add('curb_joints',joints,(.26,.27,.25,1),False,shadows=False)
    if photo_trees.v:
        name='larch_photographic';photo_trees.save(model/'meshes'/(name+'.dae'),'../materials/textures/'+details['larch_billboards']['texture'],tree_uv)
        visual=sub(link,'visual',name=name);sub(sub(sub(visual,'geometry'),'mesh'),'uri','model://'+model.name+'/meshes/'+name+'.dae');sub(visual,'cast_shadows','false')
        script=sub(sub(visual,'material'),'script');sub(script,'uri','model://'+model.name+'/materials/scripts');sub(script,'uri','model://'+model.name+'/materials/textures');sub(script,'name','campus/autumn_larch')
        mesh_stats.append({'name':name,'triangles':len(photo_trees.v)//3,'collision':False,'same_visual_collision_mesh':False})
    write(ROOT/'docs/environment_details_audit.json',{'status':details['status'],'entrances':entrance_records,'photo_trees':photo_tree_count,'volume_trees':len(avenue.records),'tree_visual_method':'spatial larch trunks, curved boughs and needle tufts in 70m batches; original physical trunks retained','surface_materials':details['surface_materials'],'hedge_segments':hedge_records,'bench_visual':details.get('bench_visual')})
    sampled_paths=[]
    for station in [45,125,240,315]:
        absolute=s_s1+station;p,yaw=at(absolute);nx,ny=-math.sin(yaw),math.cos(yaw)
        for sign in [-1,1]:
            lo=half+.01;hi=20
            cross=line([[p[0]+sign*nx*lo,p[1]+sign*ny*lo],[p[0]+sign*nx*hi,p[1]+sign*ny*hi]]).inter(side)
            expected=half+sw['curb_width']['value']+grass_gap(absolute,sign)+walk_width(absolute)/2
            middle=G.point([p[0]+sign*nx*expected,p[1]+sign*ny*expected])
            candidates=[(middle.distance(line(points)),sum(distance(a,b) for a,b in zip(points,points[1:]))) for points in cross.lines()]
            assert candidates,(station,sign,'missing side path')
            near,actual=min(candidates);assert near<.01,(station,sign,'nominal path missing')
            sampled_paths.append({'station_from_S1_m':station,'side':sign,'nominal_width_m':walk_width(absolute),'actual_width_m':actual})
    write(ROOT/'docs/alley_layout_audit.json',{'accepted_row_trees':sum(f.get('status')=='estimated_row_tree' for f in furniture),'photo_trees':photo_tree_count,'tree_rows':details.get('tree_rows',[]),'tree_candidates':[f for f in furniture if f.get('layout')],'sampled_parallel_paths':sampled_paths,'width_overrides':cfg['side_paths'].get('width_overrides',{})})
    write(ROOT/'docs/building_refinement_audit.json',building_refinement.apply(ROOT,Mesh,add,G,buildings,bgeom,cfg,photo_cfg,oriented,entrance_records))
    photo_relief.build(ROOT,Mesh,add,G,bgeom,photo_cfg,oriented,write)
    brick_facades.build(ROOT,Mesh,add,G,bgeom,cfg,oriented,write,link,mesh_stats)
    # Small visual wear and fallen leaves, without changing collision surfaces.
    import random
    rng=random.Random(149)
    wear=Mesh();leaves=[Mesh(),Mesh(),Mesh()]
    for i in range(160):
        station=s_s1+rng.uniform(30,1110)
        p,yaw=at(station);v=rng.uniform(-1.9,1.9)
        x,y=p[0]-math.sin(yaw)*v,p[1]+math.cos(yaw)*v
        for j in range(3):
            angle=yaw+rng.uniform(-.8,.8);dx=math.cos(angle)*rng.uniform(.15,.55);dy=math.sin(angle)*rng.uniform(.15,.55)
            strip=G.polygon([[[x,y],[x+dx,y+dy],[x+dx+.012,y+dy+.012],[x+.012,y+.012],[x,y]]]).inter(mainroad)
            wear.surface(strip,.007)
            x+=dx;y+=dy
    add('asphalt_fine_wear',wear,(.18,.19,.18,1),False,shadows=False)
    for i in range(4500):
        station=s_s1+rng.uniform(15,390);p,yaw=at(station)
        side_sign=rng.choice([-1,1]);v=side_sign*rng.uniform(3.0,12.0)
        x,y=p[0]-math.sin(yaw)*v,p[1]+math.cos(yaw)*v
        point=G.point([x,y])
        if point.distance(bunion)<.5 or point.distance(water)<.1:continue
        z=.132 if point.distance(side)<1e-8 else .012
        if point.distance(mainroad)<1e-8:z=.009
        angle=rng.uniform(0,math.tau);a=rng.uniform(.035,.09);dx,dy=math.cos(angle)*a,math.sin(angle)*a
        leaves[i%3].quad([x-dx,y-dy,z],[x+dy*.45,y-dx*.45,z+.002],[x+dx,y+dy,z],[x-dy*.45,y+dx*.45,z+.002])
    for i,color in enumerate([(.43,.29,.12,1),(.52,.38,.16,1),(.34,.27,.15,1)]):add('fallen_leaves_'+str(i),leaves[i],color,False,shadows=False)
    facade_greenery.build(ROOT,Mesh,add,link,sub,model,write,G,bgeom,pavement,water,exclusion,tree_positions,mesh_stats)
    campus_population.build(ROOT,Mesh,add,link,sub,model,write,G,features,bunion,pavement,water,exclusion,coverage,tree_positions,mesh_stats)
    terrain_repairs.build(ROOT,Mesh,add,G,flat_terrain,write)
    architectural_completion.build(ROOT,Mesh,add,G,bgeom,cfg,oriented,write,link,mesh_stats)
    modern_entrances.build(ROOT,Mesh,add,G,bgeom,oriented,write,link,mesh_stats)
    details['surface_materials']['autumn_soil_patches']={'texture':'autumn_litter.png','tile_m':1.8}
    ground_completion.build(ROOT,Mesh,add,G,terrain,bgeom,tree_positions,read(ROOT/'data/spawn.json'),write)
    details['surface_materials']['context_ground']={'texture':'autumn_ground.png','tile_m':1.8}
    site_context.build(ROOT,Mesh,add,G,features,bgeom,terrain,water,write)
    vegetation_lod.build(ROOT,Mesh,add,write)
    physics_audit=physics_completion.build(ROOT,Mesh,G,bgeom,oriented,link,write)
    passage_audit=building_passages.build(ROOT,Mesh,G,bgeom,link,mesh_stats,write)
    for visual in list(link.findall('visual')):
        if visual.attrib['name'] in alley_reference.OLD_SEATS:link.remove(visual)
    mesh_stats[:]=[item for item in mesh_stats if item['name'] not in alley_reference.OLD_SEATS]
    reference_details=alley_reference.build(Mesh,add,G,link,mesh_stats,entrance_records,features,furniture,
        mainroad,side,raised,terrain,water,bunion,val('datum','walkway_z'),avenue.records,
        lambda name,mesh,uv:modern_entrances.textured(ROOT,Mesh,name,mesh,'modern26_pavers.png',uv,link,mesh_stats,sub))
    write(ROOT/'docs/alley_reference_audit.json',reference_details)
    # Save the permanent environment before constructing the removable proposal.
    save_xml(sdf,model/'model.sdf')
    (model/'model.config').write_text('<model><name>'+model.name+'</name><version>0.1</version><sdf version="1.6">model.sdf</sdf><author><name>Simulator project</name></author><description>Permanent environment with explicit evidence limitations</description></model>')
    permanent_model=model
    model=ROOT/'models/listvennichnaya_project_route';(model/'meshes').mkdir(parents=True,exist_ok=True)
    (model/'materials/textures').mkdir(parents=True,exist_ok=True)
    for texture in (permanent_model/'materials/textures').glob('route_sign_*.png'):
        shutil.copy2(texture,model/'materials/textures'/texture.name)
    sdf=ET.Element('sdf',version='1.6');sm=sub(sdf,'model',name=model.name);sub(sm,'static','true');link=sub(sm,'link',name='proposal')
    route_scene.decorate(ROOT,route,route_stops,at,s_s1,half,sw['curb_width']['value'],Mesh,add,link,sub,model,write,mainroad,G)
    save_xml(sdf,model/'model.sdf')
    (model/'model.config').write_text('<model><name>'+model.name+'</name><version>0.1</version><sdf version="1.6">model.sdf</sdf><author><name>Simulator project</name></author><description>Explanatory route only on existing avenue; return UNRESOLVED; no construction</description></model>')
    model=permanent_model
    # Spawn chosen on a clear straight segment, unrelated to a selected return location.
    start_station=route['stops'][0]['station_from_S1_m'];start,yaw=at(s_s1+start_station);L,W=5.5,2.1;c,s=math.cos(yaw),math.sin(yaw)
    start=[start[0]+s*route['lane_offset_m'],start[1]-c*route['lane_offset_m']]
    rect=[[start[0]+a*c-b*s,start[1]+a*s+b*c] for a,b in [(-L/2,-W/2),(L/2,-W/2),(L/2,W/2),(-L/2,W/2)]]
    assert G.polygon([rect+[rect[0]]]).diff(mainroad).area<1e-6,'Spawn footprint not on road'
    assert G.point(start).distance(bunion)>4
    spawn={'x':start[0],'y':start[1],'z':.34+val('datum','road_z'),'yaw':yaw,'basis':'static visual; road top + existing wheel radius 0.34; removed former 0.005m settling gap because physics stays paused','station_from_S1_m':start_station}
    write(ROOT/'data/spawn.json',spawn)
    launch=ET.Element('launch');sub(launch,'node',pkg='listvennichnaya_preview',type='spawn_visual_shuttle.py',name='spawn_visual_shuttle',output='screen')
    save_xml(launch,ROOT/'launch/spawn_shuttle.launch')
    cameras={'overview':{'eye':[650,-900,850],'target':[580,185,15]},'road':{'eye':[start[0]+8*math.cos(yaw)+12*math.sin(yaw),start[1]+8*math.sin(yaw)-12*math.cos(yaw),7],'target':[start[0],start[1],1.3]},'teaching':{'eye':[205,-190,210],'target':[200,85,8]},'ponds':{'eye':[605,-155,260],'target':[445,175,0]},'dormitories':{'eye':[1010,-60,300],'target':[980,275,17]}}
    end,heading=at(s_s1+route['stops'][-1]['station_from_S1_m']);ec,es=math.cos(heading),math.sin(heading)
    cameras['route']={'eye':[start[0]+10*c-5*s,start[1]+10*s+5*c,3.6],'target':[start[0],start[1],1.4]}
    cameras['finish']={'eye':[end[0]+12*ec+11*es,end[1]+12*es-11*ec,4.5],'target':[end[0],end[1],1.3]}
    cameras['route_overview']={'eye':[775,-330,880],'target':[555,200,0]}
    cameras['turnaround']={'eye':[end[0]+15,end[1]-25,23],'target':[end[0],end[1],0]}
    cameras.update(read(ROOT/'config/camera_presets.json'))
    cameras['passenger']={'eye':[spawn['x']+.5*c,spawn['y']+.5*s,1.55],'target':[spawn['x']+45*c,spawn['y']+45*s,1.8],'title':'Позиция пассажира'}
    for view,cam in cameras.items():
        x,y,z=cam['eye'];tx,ty,tz=cam['target'];cam['pose']=[x,y,z,0,-math.atan2(tz-z,math.hypot(tx-x,ty-y)),math.atan2(ty-y,tx-x)]
        for diag in [False,True]:
            root=ET.Element('sdf',version='1.6');world=sub(root,'world',name='listvennichnaya_preview');sub(world,'gravity','0 0 -9.81');phys=sub(world,'physics',name='default',type='ode');sub(phys,'max_step_size',.001);sub(phys,'real_time_update_rate',1000)
            solver=sub(sub(phys,'ode'),'solver');sub(solver,'type','quick');sub(solver,'iters',NUM['solver_iterations']);sub(solver,'sor',1.3)
            lighting=details['lighting']
            scene=sub(world,'scene');sub(scene,'ambient',lighting['ambient']);sub(scene,'background',lighting['background']);sub(scene,'shadows','true');sub(scene,'grid','false');sub(scene,'origin_visual','false')
            sun=sub(world,'light',name='sun',type='directional');sub(sun,'pose','0 0 200 0 0 0');sub(sun,'direction',lighting['direction']);sub(sun,'diffuse',lighting['diffuse']);sub(sun,'specular','.1 .1 .1 1');sub(sun,'cast_shadows','true')
            sub(sub(world,'include'),'uri','model://'+model.name)
            if diag:sub(sub(world,'include'),'uri','model://listvennichnaya_markers')
            gui=sub(world,'gui',fullscreen='0');camera=sub(gui,'camera',name='user_camera');sub(camera,'pose',' '.join(map(str,cam['pose'])));sub(camera,'view_controller','orbit')
            plugin=sub(gui,'plugin',name='campus_preview_metrics',filename='libcampus_preview_metrics.so')
            sub(plugin,'route_name',route['id']+' · '+route['name'])
            sub(plugin,'camera_presets',json.dumps([{'id':k,'title':v.get('title',{'overview':'Общий вид','teaching':'Учебный участок','ponds':'Пруды','dormitories':'Общежития','route_overview':'Весь маршрут','finish':'Восточный конец','road':'Шаттл','turnaround':'Конечный участок'}.get(k,k))} for k,v in cameras.items()],ensure_ascii=False))
            sub(plugin,'project_cycle_length_m',read(ROOT/'docs/campus_route_audit.json')['length_m'])
            route_audit=read(ROOT/'docs/campus_route_audit.json')
            sub(plugin,'route_data',json.dumps({'points':[[p['xy'][0],p['xy'][1],p['station_from_S1_m']] for p in route_audit['route_envelopes'] if p['direction']==1], 'stops':[{'s':p['station_from_S1_m'],'name':p['name']} for p in route_stops]},ensure_ascii=False))
            save_xml(root,ROOT/'worlds'/f'preview_{view}_d{int(diag)}.world')
    write(ROOT/'data/views.json',cameras)
    write(ROOT/'docs/generation_audit.json',{'status':'preliminary_with_explicit_assumptions','full_axis_length_m':chain[-1],'sections':sections,'side_path_selection':selection,'side_path_building_conflicts':side_conflicts,'main_road_building_conflicts':main_conflicts,'pavement_area_m2':pavement.area,'main_road_area_m2':mainroad.area,'ground_road_overlap_m2':terrain.inter(pavement).area,'pond_road_overlap_m2':water.inter(pavement).area,'surface_partition_overlap_m2':0,'building_count':len(objects),'buildings':objects,'obstacles':obstacle_records,'furniture':furniture,'speed_bumps':bump_records,'meshes':mesh_stats,'total_visual_triangles':sum(m['triangles'] for m in mesh_stats),'spawn':spawn,'active_stops':['S1','S2','S3','S4'],'return_candidates_unapproved':['R1','R2','R3'],'facades':cfg['facades']})
    write(ROOT/'data/generated_surface_polygons.enu.json',{'warning':'Derived preview geometry from assumptions, NOT surveyed road edges','main':mainroad.polygons(),'side':side.polygons(),'curbs':curb.polygons(),'terrain':terrain.polygons(),'ponds':water.polygons()})
    quality_profiles.build(ROOT,save_xml,sub)
    audit=read(ROOT/'docs/generation_audit.json')
    audit['excluded_core']=inventory_guard.get('excluded_core',{})
    audit['physics_completion']=physics_audit
    audit['building_passages']=passage_audit
    audit['mapped_context_roads']=context_road_records
    write(ROOT/'docs/generation_audit.json',audit)
    print('PREVIEW_GENERATED',chain[-1],'m,',len(objects),'buildings,',sum(m['triangles'] for m in mesh_stats),'triangles')

def funct_value(cfg,keys):
    for k in keys:cfg=cfg[k]
    return cfg['value']
if __name__=='__main__':main()
