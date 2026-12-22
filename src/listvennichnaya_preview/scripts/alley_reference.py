import hashlib
import math

import avenue_trees
import vegetation_assets

PREFIX = 'alley_reference_'
OLD_SEATS = {'observed_corpus24_benches', 'observed_corpus24_bench_legs'}

def corpus24_seating(Mesh, G, e, raised, terrain, main, buildings, barriers, walk_z):
    def point(u,v):
        return [e['xy'][i]+u*e['tangent'][i]+v*e['outward'][i] for i in (0,1)]
    timber, metal, bin_body = Mesh(), Mesh(), Mesh()
    benches=[]
    # Both rows are perpendicular to the facade and face the approach.
    for j,(u,v) in enumerate(((-6.65,5.45),(-6.65,7.65),
                              (2.43,5.65),(2.43,7.86)),1):
        def place(a,b):
            return point(u+(b if u<0 else -b),v+a)
        axis=e['outward']
        yaw=math.atan2(axis[1],axis[0])
        corners=[place(a,b) for a,b in [(-.93,-.33),(.93,-.33),(.93,.26),(-.93,.26)]]
        footprint=G.polygon([corners+[corners[0]]])
        support=terrain
        z=0.
        assert footprint.diff(support).area < .001,(j,'seating surface support',footprint.diff(support).area)
        assert footprint.distance(main)>2 and footprint.distance(buildings)>1.5 and footprint.distance(barriers)>.25
        assert min(abs(sum((q[i]-e['xy'][i])*e['tangent'][i] for i in (0,1))) for q in corners) > 1.65
        for n in range(6):
            timber.box(*place(0,-.20+n*.08),z+.415,1.8,.065,.035,yaw)
        for n in range(4):
            timber.box(*place(0,-.24),z+.595+n*.075,1.8,.04,.063,yaw)
        for end in (-.65,.65):
            metal.box(*place(end,0),z,.065,.40,.415,yaw)
            metal.box(*place(end,-.24),z+.15,.05,.06,.73,yaw)
        benches.append(dict(id='corpus24_seat_'+str(j),kind='bench',xy=point(u,v),
                       source='IMG_6013 02:49-02:55 / placement and heading confirmed by owner',base_z=z,faces='approach',
                       yaw_rad=yaw,outside_door_approach=True))
    xy=point(6.65,2.25)
    assert G.point(xy).buffer(.24).diff(raised).area < .001
    bin_body.cylinder(*xy,walk_z,.19,.53,12,r2=.22)
    metal.cylinder(*xy,walk_z+.52,.23,.055,12)
    return timber,metal,bin_body,benches

def corpus24_planting(Mesh, add, G, e, terrain, paved, buildings, water, barriers, occupied):
    specs = [(-15.4,11.3,6.8,1.76,2481,'spruce','IMG_6013 02:48, 02:55'),
             (6.9,17.55,3.05,.70,2482,'larch','IMG_6013 02:46-02:47')]
    checks=[]
    for u,v,h,r,seed,species,source in specs:
        xy=[e['xy'][i]+u*e['tangent'][i]+v*e['outward'][i] for i in (0,1)]
        base=G.point(xy)
        assert base.buffer(.25).diff(terrain).area<.001
        assert min(base.distance(paved),base.distance(buildings),base.distance(water),base.distance(barriers))>max(r*1.25, .92)
        assert all(math.dist(xy,q)>2.6 for q in occupied),(species,'duplicate')
        occupied.append(xy)
        stems=Mesh();leaves=[Mesh(),Mesh(),Mesh()]
        if species=='spruce':
            vegetation_assets.spruce(stems,leaves,*xy,h,r,seed,detail=1)
            palette=[(.17,.25,.13,1),(.23,.32,.16,1),(.30,.39,.20,1)]
        else:
            avenue_trees.larch(stems,leaves,*xy,h,r,seed,'maximum',leaves)
            palette=[(.46,.35,.16,1),(.43,.39,.21,1),(.52,.43,.20,1)]
        key=PREFIX+'corpus24_photo_'+species
        add(key+'_trunk',stems,(.27,.205,.15,1),False)
        for i,leaf in enumerate(leaves):
            add(key+'_foliage_'+str(i),leaf,palette[i],False,shadows=False)
        checks.append(dict(id=key,kind=species,xy=xy,height_m=h,source=source,
                           note='Approximate size and species from video; local lawn only.'))
    return checks

def build(Mesh, add, G, link, stats, entrances, features, furniture, main, side,
          raised, terrain, water, buildings, walk_z, tree_visuals, add_pavers):
    from generate_preview import line
    entries = {item['id']: item for item in entrances}
    paved = main.union(side)
    checks = {'changes': [], 'walkways': [], 'replaced_visuals': sorted(OLD_SEATS),
              'coordinates': 'Local ENU estimates from the frames; not surveyed.',
              'route_geometry_changed': False, 'collisions_changed': False}
    present = [f for f in furniture if not f['status'].startswith('omitted')]
    barriers = G.merge(G.load(f['geometry']).buffer(.3)
                       for f in features if f['properties']['category'] == 'barriers')

    def transform(e, u, v):
        return [e['xy'][i]+u*e['tangent'][i]+v*e['outward'][i] for i in (0,1)]

    def record(label, kind, xy, source, **info):
        checks['changes'].append(dict(id=label, kind=kind, xy=xy, source=source, **info))

    def guard_ground(label, pt, radius):
        base = G.point(pt).buffer(radius)
        assert base.diff(terrain).area < .001, (label, 'no terrain support')
        assert base.distance(paved) > .12, (label, 'clear footway and road')
        assert min(base.distance(buildings),base.distance(water),base.distance(barriers)) > .5, (label, 'clear existing objects')
        return base

    e = entries['corpus24_entrance']
    yaw = math.atan2(e['tangent'][1],e['tangent'][0])
    timber,metal,bin_body,seats=corpus24_seating(
        Mesh,G,e,raised,terrain,main,buildings,barriers,walk_z)
    checks['changes'].extend(seats)
    xy=transform(e,6.65,2.25)
    record('corpus24_bin','waste_basket',xy,'IMG_6013 02:50 / album p.7',base_z=walk_z)

    # Retain the existing door plaque. The longer, higher blue fascia is visible
    # in the approach video; no readable lettering is assumed.
    fascia=Mesh()
    fascia.box(*transform(e,-.12,.105),6.68,3.8,.12,.19,yaw)
    add(PREFIX+'corpus24_blue_fascia',fascia,(.10,.19,.50,1),False)
    record('corpus24_blue_fascia','facade_detail',transform(e,-.12,.105),'IMG_6013 02:50 / album p.7',
           bottom_m=6.68,inscription='not reconstructed')

    xy = [333.23,127.19]
    guard_ground('corpus26_lamp',xy,.21)
    assert all(math.dist(xy,f['xy'])>3 for f in present if f['kind'] in {'lamp','tree'})
    pole, pole_caps = Mesh(), Mesh()
    pole.cylinder(*xy,0,.155,.20,12,r2=.135)
    pole.cylinder(*xy,.20,.09,.83,12,r2=.078)
    pole.cylinder(*xy,1.03,.057,4.35,12,r2=.040)
    pole_caps.cylinder(*xy,.14,.148,.065,12)
    pole_caps.cylinder(*xy,1.00,.104,.050,12)
    # The head is a restrained neutral placeholder; the photograph crops it out.
    pole_caps.box(xy[0]-.17,xy[1]-.06,5.32,.42,.17,.09,.35)
    record('corpus26_lamp','light_pole',xy,'IMG_6013 03:00 / album p.8',
           street_distance_m=round(G.point(xy).distance(main),3),
           head='not in source frame; plain approximation')

    for name,mesh,color in [
        ('bench_slat',timber,(.33,.16,.09,1)),('bench_frames',metal,(.19,.20,.18,1)),
        ('receptacle',bin_body,(.25,.25,.225,1)),('pole',pole,(.49,.51,.51,1)),
        ('pole_caps',pole_caps,(.39,.41,.42,1))]:
        add(PREFIX+name,mesh,color,False)

    # Natural spacing close to the camera in the two filmed forecourts only.
    specs = [
        ('corpus3_west',[105.95,60.40],16.2,3.55,3361,'larch','IMG_6013 01:30 / album p.6'),
        ('corpus3_east',[120.43,68.85],18.4,3.20,3363,'larch','IMG_6013 01:30 / album p.6'),
        ('corpus26_near',[331.19,132.84],17.9,3.7,2661,'larch','IMG_6013 03:00 / album p.8'),
        ('corpus26_far',[340.60,136.23],15.8,3.4,2663,'larch','IMG_6013 03:00 / album p.8'),
        ('corpus26_spruce',[342.95,138.50],6.9,2.4,2665,'spruce','IMG_6013 03:00 / album p.8'),
    ]
    occupied = [f['xy'] for f in present if f['kind'] in {'tree','lamp','bench'}]
    checks['changes'].extend(corpus24_planting(Mesh, add, G, entries['corpus24_entrance'],
        terrain, paved, buildings, water, barriers, occupied))
    # Other foreground meshes are generated independently from the row-tree list.
    for name,xy,h,r,seed,species,source in specs:
        guard_ground(name,xy,.28)
        assert all(math.dist(xy,q)>2.6 for q in occupied), (name,'duplicate furniture/tree')
        occupied.append(xy)
        stems=Mesh();leaves=[Mesh(),Mesh(),Mesh()]
        if species=='larch':
            shape=avenue_trees.larch(stems,leaves,*xy,h,r,seed,'maximum',leaves)
            colors=[(.47,.37,.17,1),(.41,.36,.19,1),(.55,.45,.22,1)]
        else:
            vegetation_assets.spruce(stems,leaves,*xy,h,r,seed,detail=1)
            shape={}
            colors=[(.17,.24,.14,1),(.23,.31,.16,1),(.30,.38,.21,1)]
        add(PREFIX+name+'_trunk',stems,(.26,.205,.15,1),False)
        for n,mesh in enumerate(leaves):
            add(PREFIX+name+'_needles_'+str(n),mesh,colors[n],False,shadows=False)
        record(name,species,xy,source,height_m=h,branches=shape.get('primary_branches'))

    # Add drooping needle sprays to a subset of the existing photographed rows,
    # using the original tree seed and branch geometry; no trunks are relocated.
    enriched=[]
    leaves=[Mesh(),Mesh(),Mesh()]
    class SkipMesh:
        v=()
        def tri(self,*args):pass
    original_foliage=[SkipMesh() for _ in range(3)]
    for tree in tree_visuals:
        row=tree.get('layout') or {}
        station=row.get('nominal_station_from_S1_m')
        if not (row.get('row','').endswith('_main') and station is not None
                and 15<=station<=370 and int(station)//10%3==int(row['side']==1)):
            continue
        xy=tree['xy']
        seed=int.from_bytes(hashlib.sha256((tree['source']+':'+','.join('%.3f'%v for v in xy)).encode()).digest()[:4],'big')
        # Branch paths need a real Mesh object for per-vertex normals. Discard
        # the individual stem once the supplemental sprays have been emitted.
        avenue_trees.larch(Mesh(),original_foliage,*xy,tree['height_m'],tree['crown_radius_m'],seed,tree['quality'],leaves)
        enriched.append(xy)
    for n,color in enumerate([(.53,.43,.20,1),(.41,.37,.20,1),(.62,.49,.24,1)]):
        add(PREFIX+'row_sprays_'+str(n),leaves[n],color,False,shadows=False)
    checks['existing_tree_canopies_detail_added'] = len(enriched)

    looked = {f['id']: f for f in features}
    # Extend the reddish paving seen in the video onto the same mapped approach
    # from the modern portico, not across the verge or the main carriageway.
    e=entries['corpus26_entrance']
    approach=line(looked['way/623583782']['geometry']['coordinates'][:3])
    frontage_corners=[transform(e,-35,-1),transform(e,35,-1),transform(e,35,8.85),transform(e,-35,8.85)]
    frontage=G.polygon([frontage_corners+[frontage_corners[0]]])
    extension=approach.buffer(1.32).inter(raised).diff(frontage).diff(main.buffer(.24)).diff(water).diff(buildings)
    assert 20<extension.area<60 and extension.inter(main).area<1e-8
    paving=Mesh()
    paving.surface(extension,walk_z+.007,tile=4)
    origin=e['xy'];u=e['tangent'];v=e['outward']
    uv=[[(sum((q[i]-origin[i])*x[i] for i in [0,1]))/1.6 for x in [u,v]] for q in paving.v]
    add_pavers(PREFIX+'corpus26_pavers',paving,uv)
    checks['corpus26_paving']={'additional_visual_area_m2':round(extension.area,2),
         'source':'IMG_6013 03:00 / album p.8; mapped way/623583782',
         'covered_only_existing_walkway':True,'road_overlap_m2':0.0}

    for ref,rect in [
        ('way/722290181',(102,32,119,63)),
        ('way/623583782',(327,122,341,152)),
        ('way/623581824',(305,118,367,144))]:
        path = line(looked[ref]['geometry']['coordinates']).inter(G.box(*rect))
        assert not path.empty,ref
        gaps = path.diff(paved.buffer(.02))
        gap = sum(math.dist(a,b) for ring in gaps.lines() for a,b in zip(ring,ring[1:]))
        checks['walkways'].append({'mapped_way':ref,'uncovered_centerline_m':round(gap,3),
                                  'status':'continuous' if gap<.06 else 'review uncovered span'})
    return checks
