"""Permanent, batched vegetation reconstructed within mapped wood boundaries."""
import json,math,random
from natural_tree import tree

def build(root,Mesh,add,link,sub,model,write,G,features,buildings,paving,water,barriers,coverage,existing,stats):
    cfg=json.loads((root/'config/woodland_bindings.json').read_text())
    bindings={g['source']:g for g in cfg['groups']}
    axis=G.load({'type':'LineString','coordinates':[n['xy'] for n in json.loads((root/'data/axis_reference.json').read_text())['nodes']]})
    # Only actual mapped covers obstruct planting. Former project routes are excluded.
    obstacles=G.merge([buildings.buffer(4.2),paving.buffer(3.7),water.buffer(4.0),barriers.buffer(.8)])
    batches={};accepted=[];groups=[]
    for f in features:
        tags=f['properties']['tags']
        if tags.get('natural')!='wood' and tags.get('landuse')!='forest':continue
        binding=bindings.get(f['id'],{})
        if not binding.get('enabled',True):continue
        shape=G.load(f['geometry']).inter(coverage).diff(obstacles)
        if shape.empty:continue
        seed=binding.get('seed',int(f['properties']['osm_id']));rng=random.Random(seed);count=0
        target=int(shape.area/binding.get('area_per_tree_m2',115))
        # Rejection sampling removes lattice rows; stable seeds keep edits reviewable.
        parts=shape.polygons();pts=[p for poly in parts for p in poly[0]]
        xs=[p[0] for p in pts];ys=[p[1] for p in pts]
        for attempt in range(max(100,target*70)):
            if count>=target:break
            x=rng.uniform(min(xs),max(xs));y=rng.uniform(min(ys),max(ys))
            identity=f["id"]+":"+str(count)
            override=cfg['individual_overrides'].get(identity,{})
            if not override.get('enabled',True):count+=1;continue
            x,y=override.get('xy',[x,y]);p=G.point([x,y])
            if p.distance(shape)>1e-8 or p.distance(obstacles)<.1:continue
            if any(math.dist([x,y],q)<5.5 for q in existing):continue
            if any(math.dist([x,y],q['xy'])<binding.get('minimum_spacing_m',6.8) for q in accepted):continue
            h=override.get('height_m',rng.uniform(10,17));r=override.get('radius_m',rng.uniform(2.4,3.5))
            # Maximum horizontal crown envelope includes branch reach and lobe width.
            envelope=r*1.58+1.0
            if any(p.distance(obstacle)<envelope for obstacle in [buildings,paving,water]):continue
            key=(int(x//120),int(y//120))
            if key not in batches:batches[key]=(Mesh(),[Mesh(),Mesh(),Mesh()])
            stems,crowns=batches[key]
            detail=1 if p.distance(axis)<45 else 0
            tree(stems,crowns,x,y,h,r,seed+count,detail=detail)
            accepted.append({'id':identity,'xy':[x,y],'height_m':h,'radius_m':r,'source':f['id'],'detail':'near' if detail else 'far','confidence':binding.get('confidence','low'),'binding':'estimated_inside_mapped_wood_group; editable config/woodland_bindings.json individual_overrides'})
            count+=1
        groups.append({'source':f['id'],'url':f['properties']['source_url'],'mapped_tags':tags,'usable_area_m2':shape.area,'trees':count,'binding':'mapped_group_boundary; irregular interior_positions_and_density_estimated'})
    # Spatial batches allow Ogre to cull off-screen campus sections.
    for (ix,iy),(stems,crowns) in sorted(batches.items()):
        suffix=f'_{ix}_{iy}'
        add('campus_woodland_stems'+suffix,stems,(.27,.235,.18,1),False,shadows=False)
        for i,color in enumerate([(.44,.35,.16,1),(.37,.29,.14,1),(.32,.34,.18,1)]):
            add('campus_woodland_crowns_'+str(i)+suffix,crowns[i],color,False,shadows=False)
    # Only one additional source-pinned permanent object exists in the snapshot.
    # Its opening direction is unknown; use an orientation-neutral cylindrical bin.
    bins=Mesh();rims=Mesh();objects=[]
    for f in json.loads((root/'data/additional_furniture.json').read_text()):
        if f['tags'].get('amenity')!='waste_basket':continue
        x,y=f['xy'];point=G.point([x,y])
        if point.distance(coverage)>0 or point.distance(buildings)<.4 or point.distance(water)<.4:continue
        bins.cylinder(x,y,.1,.20,.65,10);rims.cylinder(x,y,.75,.23,.05,10)
        objects.append({'source':f['id'],'xy':[x,y],'kind':'waste_basket','binding':'mapped_individual_coordinate; dimensions_estimated'})
    add('mapped_campus_bins',bins,(.18,.22,.19,1),False);add('mapped_campus_bin_rims',rims,(.10,.12,.11,1),False)
    write(root/'docs/campus_population_audit.json',{'groups':groups,'trees':accepted,'individual_objects':objects,'source':'existing.enu.json / original corridor_context.osm; no new map fetch','preserved_open_space':'Only natural=wood/landuse=forest; no grass, field, pitch or unclassified lawn filling','exclusions':'building4.2m,paving3.7m,water4m,barriers0.8m; no project sweep exclusion','unresolved':'Woodland interior positions/density and dimensions approximate; no additional lamp/bench/sign coordinates supported beyond existing video-observed placements','placement_config':'config/woodland_bindings.json','reviewed_visual_sources':cfg['sources_reviewed'],'source_limitations':cfg['limitations'],'crown_exclusion':'per-tree radius*1.58+1m envelope versus actual buildings/paving/water','physical_collisions_added':False})
