"""Mapped context outside the former crop and source-supported soft pond banks.

No road collision, surveyed elevation or individual tree coordinate is invented.
Call prepare_shore() before exporting ground/grass visual meshes. Keep physical
ground separately when their original collision shape must remain unchanged.
"""
from pathlib import Path
import json, math, random, xml.etree.ElementTree as ET

def settings(root):return json.loads((root/'config/site_context.json').read_text())

def prepare_shore(root,G,terrain,water,excluded=None):
    cfg=settings(root)
    shore=water.buffer(cfg['shore_width_m'],8).diff(water).inter(terrain)
    if excluded is not None:shore=shore.diff(excluded)
    return terrain.diff(shore),shore

def shore_height(p,water,G,width=3.0,water_z=-.45):
    d=G.point(p).distance(water);u=max(0,min(1,d/width))
    return water_z+(0-water_z)*(u*u*(3-2*u))

def enu(lon,lat):
    a=6378137.;e2=6.6943799901413165e-3;lo,la=map(math.radians,[37.5520498,55.8334245])
    def xyz(lon,lat):
        n=a/math.sqrt(1-e2*math.sin(lat)**2)
        return [n*math.cos(lat)*math.cos(lon),n*math.cos(lat)*math.sin(lon),n*(1-e2)*math.sin(lat)]
    x,y,z=[v-o for v,o in zip(xyz(math.radians(lon),math.radians(lat)),xyz(lo,la))]
    return [-math.sin(lo)*x+math.cos(lo)*y,-math.sin(la)*math.cos(lo)*x-math.sin(la)*math.sin(lo)*y+math.cos(la)*z]

def raw_features(root,G):
    raw=root.parents[1]/'campus_geodata/raw/corridor_context.osm'
    xml=ET.parse(raw).getroot();nodes={n.get('id'):enu(float(n.get('lon')),float(n.get('lat'))) for n in xml.findall('node')}
    features=[]
    for way in xml.findall('way'):
        tags={t.get('k'):t.get('v') for t in way.findall('tag')};refs=[n.get('ref') for n in way.findall('nd')]
        if not all(n in nodes for n in refs):continue
        points=[nodes[n] for n in refs]
        polygon=len(points)>3 and points[0]==points[-1]
        if not any(k in tags for k in ['building','landuse','natural','leisure','highway']):continue
        try:g=G.polygon([points]) if polygon else G.load({'type':'LineString','coordinates':points})
        except (AssertionError,ValueError):continue
        features.append({'id':'way/'+way.get('id'),'tags':tags,'geom':g,'polygon':polygon})
    return features

def build(root,Mesh,add,G,features,bgeom,terrain,water,write):
    cfg=settings(root);raw=raw_features(root,G)
    old_coverage=G.load(json.loads((root/'data/boundary.enu.json').read_text())['features'][0]['geometry']).buffer(45,2)
    # Data bounds, rather than a new fabricated detailed campus perimeter.
    xml=ET.parse(root.parents[1]/'campus_geodata/raw/corridor_context.osm').getroot();b=xml.find('bounds')
    corners=[enu(float(b.get(x)),float(b.get(y))) for x,y in [('minlon','minlat'),('maxlon','minlat'),('maxlon','maxlat'),('minlon','maxlat')]]
    inventory_guard=json.loads((root/'config/existing_buildings_only.json').read_text('utf-8-sig'))
    domain=G.polygon([corners+[corners[0]]])
    # Whole existing footprints can cross the source response boundary. Keep
    # a small ground margin under them instead of cropping their support.
    support_envelope=G.merge(f['geom'] for f in raw if f['polygon'] and f['id'] in inventory_guard['context_ids']).buffer(cfg.get('context_support_margin_m',2.0))
    outer=domain.union(support_envelope).diff(old_coverage)
    all_buildings=G.merge(list(bgeom.values())+[f['geom'] for f in raw if f['polygon'] and 'building' in f['tags'] and f['id'] in inventory_guard['context_ids']])
    all_water=G.merge([water]+[f['geom'] for f in raw if f['polygon'] and f['tags'].get('natural')=='water'])
    # Keep whole external footprint only when it does not duplicate existing data.
    known=set(bgeom);buildings=[];paths=[];primary_paths=[];woods=[];building_batches={};context_glass=Mesh();context_frames=Mesh()
    for f in raw:
        tags=f['tags'];g=f['geom']
        if 'building' in tags and f['polygon'] and f['id'] in inventory_guard['context_ids']:
            try:levels=float(tags.get('building:levels','3'));height=float(tags.get('height',levels*3.1))
            except ValueError:height=9.3
            height=max(2,height);m=Mesh();m.walls(g,-.05,height);m.surface(g,height)
            center=g.representative();key=(int(center[0]//200),int(center[1]//200))
            if key not in building_batches:building_batches[key]=Mesh()
            building_batches[key].v.extend(m.v);building_batches[key].norm.extend(m.norm)
            buildings.append({'id':f['id'],'height_m':height,'height_basis':'OSM height/levels, otherwise 3 floors estimated; no arbitrary 65m cap','footprint':'original complete OSM way','facade_rhythm':'estimated low-detail grid, not photographically confirmed','physics':'closed simplified static walls and roof'})
            if tags.get('building') not in ['garage','garages','shed','roof','service']:
                # Lightweight finished background facades; locations are fixed
                # by OSM, window rhythm is explicitly an estimate.
                from generate_preview import oriented
                for polygon in g.polygons():
                    for ri,ring in enumerate(polygon):
                        rr=oriented(ring,ri==0)
                        for a,b in zip(rr,rr[1:]):
                            length=math.dist(a,b)
                            if length<3:continue
                            ux,uy=(b[0]-a[0])/length,(b[1]-a[1])/length;nx,ny=uy,-ux
                            def q(s,z,d=.025):return [a[0]+ux*s+nx*d,a[1]+uy*s+ny*d,z]
                            count=max(1,min(30,round(length/3.6)));floors=max(1,min(40,round(levels)))
                            for floor in range(floors):
                                z0=(floor+.25)*height/floors;z1=z0+min(1.7,height/floors*.5)
                                for j in range(count):
                                    center=(j+.5)*length/count;half=min(.75,length/count*.3);lo,hi=center-half,center+half
                                    context_glass.quad(q(lo,z0),q(hi,z0),q(hi,z1),q(lo,z1))
                                    for s in [lo,center,hi]:context_frames.quad(q(s-.025,z0,.035),q(s+.025,z0,.035),q(s+.025,z1,.035),q(s-.025,z1,.035))
                                    for z in [z0,z1]:context_frames.quad(q(lo,z-.025,.035),q(hi,z-.025,.035),q(hi,z+.025,.035),q(lo,z+.025,.035))
        if tags.get('highway') in cfg['road_default_widths_m'] and not f['polygon']:
            try:width=float(tags.get('width',cfg['road_default_widths_m'][tags['highway']]))
            except ValueError:width=cfg['road_default_widths_m'][tags['highway']]
            shape=g.buffer(width/2,2).inter(outer).diff(all_water).diff(all_buildings)
            if not shape.empty:(primary_paths if tags['highway']=='primary' else paths).append(shape)
        if f['polygon'] and (tags.get('natural')=='wood' or tags.get('landuse')=='forest'):woods.append((f['id'],g.inter(outer)))
    guard=json.loads((root/'config/existing_buildings_only.json').read_text('utf-8-sig'))
    assert {b['id'] for b in buildings}==set(guard['context_ids']),'New or missing contextual building: existing-buildings-only instruction'
    for key,m in sorted(building_batches.items()):add('context_buildings_%d_%d'%key,m,(.58,.55,.47,1),True,shadows=False)
    add('context_window_panes',context_glass,(.22,.29,.32,1),False,shadows=False)
    add('context_window_frames',context_frames,(.64,.65,.60,1),False,shadows=False)
    primary=G.merge(primary_paths);paving=G.merge(paths).diff(primary);ground=outer.diff(all_buildings).diff(all_water).diff(paving.union(primary))
    m=Mesh();m.slab(ground,-.008,tile=25);add('context_ground',m,(.36,.35,.25,1),True,shadows=False)
    m=Mesh();m.slab(paving,.12,tile=12);add('context_mapped_paths',m,(.31,.32,.30,1),True,shadows=False)
    m=Mesh();m.slab(primary,0,tile=12);add('context_primary_roads',m,(.31,.32,.30,1),True,shadows=False)
    m=Mesh();m.surface(all_water.inter(outer),cfg['shore_water_z_m'],tile=20);add('context_water',m,(.18,.21,.19,1),False,shadows=False)
    # Spatial tree batches; exact group boundary is mapped, individual stems estimated.
    from natural_tree import tree
    batches={};trees=[];obstacles=all_buildings.buffer(5).union(all_water.buffer(4)).union(paving.union(primary).buffer(4))
    for identity,wood in woods:
        shape=wood.diff(obstacles)
        if shape.empty:continue
        pts=[p for poly in shape.polygons() for p in poly[0]];seed=int(identity.split('/')[1]);rng=random.Random(seed)
        target=min(int(shape.area/cfg['distant_tree_area_m2']),cfg['maximum_distant_trees']-len(trees))
        count=0
        for attempt in range(max(0,target*12)):
            if count>=target:break
            x=rng.uniform(min(p[0] for p in pts),max(p[0] for p in pts));y=rng.uniform(min(p[1] for p in pts),max(p[1] for p in pts))
            if G.point([x,y]).distance(shape)>1e-8:continue
            key=(int(x//200),int(y//200))
            if key not in batches:batches[key]=(Mesh(),[Mesh(),Mesh(),Mesh()])
            stems,crowns=batches[key];tree(stems,crowns,x,y,rng.uniform(9,16),rng.uniform(2.1,3.0),seed+count,detail=0)
            trees.append({'xy':[x,y],'mapped_group':identity,'individual_position':'estimated'});count+=1
    for key,(stems,crowns) in batches.items():
        suffix='_%d_%d'%key;add('context_wood_stems'+suffix,stems,(.27,.23,.17,1),False,shadows=False)
        for i,col in enumerate([(.38,.32,.19,1),(.41,.36,.21,1),(.30,.32,.20,1)]):add('context_wood_crown_'+str(i)+suffix,crowns[i],col,False,shadows=False)
    _,shore=prepare_shore(root,G,terrain,water)
    m=Mesh();m.surface(shore,lambda p:shore_height(p,water,G,cfg['shore_width_m'],cfg['shore_water_z_m']),tile=.7)
    add('soft_pond_banks',m,(.37,.30,.20,1),False,shadows=False)
    audit={'source':cfg['source'],'bounds':'original OSM response bounds plus ground support around existing whole footprints; not a surveyed campus edge','support_margin_m':cfg.get('context_support_margin_m',2.0),'external_ground_area_m2':ground.area,'external_mapped_paving_m2':paving.area,'external_buildings':buildings,'external_trees':trees,'shore_area_m2':shore.area,'shore_profile':cfg,'DEM_used_for_road_heights':False,'physical_geometry_changed':True,'new_building_ids_added':False,'integration_requirement':'Use prepare_shore() to remove soft_pond_banks from flat ground/grass visuals; do not overlay unchanged zero-height ground.'}
    write(root/'docs/site_context_audit.json',audit)
    return audit
