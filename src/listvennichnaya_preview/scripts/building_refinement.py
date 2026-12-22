"""Source-limited architectural attachments; immutable footprints and physics."""
import json
import math


def edge_distance(p, a, b):
    dx, dy = b[0]-a[0], b[1]-a[1]
    t = max(0., min(1., ((p[0]-a[0])*dx+(p[1]-a[1])*dy)/(dx*dx+dy*dy)))
    return math.hypot(p[0]-a[0]-t*dx, p[1]-a[1]-t*dy)


def apply(root, Mesh, add, G, buildings, bgeom, cfg, photo_cfg, oriented, entrance_records):
    spec = json.loads((root / 'config/building_refinement.json').read_text('utf-8-sig'))
    records = []
    for item in spec['roofs']:
        fid = item['building']
        geom = bgeom[fid]
        height = item.get('height_m', cfg['building_heights'][fid]['value'])
        run, rise = item['run_m'], item['rise_m']
        ring = oriented(geom.polygons()[0][0])
        indices = range(len(ring)-1) if item['edges'] == 'all' else item['edges']
        roof, eaves = Mesh(), Mesh()
        edges, strips = [], []
        # Source-confirmed slopes only. No guessed dormers or complete hidden ridge layout.
        for edge in indices:
            a, b = ring[edge:edge+2]
            length = math.dist(a, b)
            ux, uy = (b[0]-a[0])/length, (b[1]-a[1])/length
            nx, ny = -uy, ux
            edges.append((a,b))
            strip = G.polygon([[a,b,[b[0]+nx*run,b[1]+ny*run],
                                [a[0]+nx*run,a[1]+ny*run],a]]).inter(geom)
            strips.append(strip)
            eaves.box((a[0]+b[0])/2, (a[1]+b[1])/2, height-.06,
                      length, .26, .12, math.atan2(uy,ux))
        roof_area = geom if item['edges'] == 'all' else G.merge(strips)
        def elevation(p):
            return height+.04+rise*min(1.,min(edge_distance(p,a,b) for a,b in edges)/run)
        # Inset bands supply interior vertices even on narrow wings whose union
        # would otherwise triangulate using only zero-rise exterior corners.
        remaining = roof_area
        for depth in (run/3,run*2/3,run):
            inset = geom.buffer(-depth)
            roof.surface(remaining.diff(inset), elevation)
            remaining = remaining.inter(inset)
        if not remaining.empty:
            roof.surface(remaining, elevation)
        add('observed_roof_'+item['name'], roof, item['color'], False)
        add('observed_eave_'+item['name'], eaves, item['color'], False)
        records.append(dict(item, triangles=len(roof.v)//3, collision=False))
    item = spec['tower_rims']
    fid = item['building']; ring = oriented(bgeom[fid].polygons()[0][0])
    rim = Mesh(); height = cfg['building_heights'][fid]['value']
    for edge in item['edges']:
        a,b = ring[edge:edge+2]; length=math.dist(a,b)
        rim.box((a[0]+b[0])/2,(a[1]+b[1])/2,height-.01,length+.03,
                item['projection_m'],item['thickness_m'],math.atan2(b[1]-a[1],b[0]-a[0]))
    add('observed_corpus3_tower_roof_rims',rim,(.25,.27,.25,1),False)
    item = spec['entrance_glazing']
    for entry in entrance_records:
        if entry['id'] != item['id']:continue
        x,y=entry['xy']; ux,uy=entry['tangent']; nx,ny=entry['outward']
        yaw=math.atan2(uy,ux); width=entry['door_width_m']; h=entry['door_height_m']; z=entry['landing_height_m']
        glass,frames=Mesh(),Mesh()
        # In front of existing opaque door: replace visual reading without physics changes.
        glass.box(x+nx*.17,y+ny*.17,z+.04,width-.12,.035,h-.08,yaw)
        for i in range(item['bays']+1):
            s=width*(i/item['bays']-.5)
            frames.box(x+ux*s+nx*.20,y+uy*s+ny*.20,z,.055,.055,h,yaw)
        frames.box(x+nx*.20,y+ny*.20,z+h*.75,width,.055,.055,yaw)
        add('observed_corpus26_vestibule_glazing',glass,item['glass_color'],False)
        add('observed_corpus26_vestibule_mullions',frames,item['frame_color'],False)
        records.append(dict(item, collision=False, width_m=width))
    # Eastern building detail is explicitly schematic pending facade photographs.
    frames, sills, bases, rims, reveals = Mesh(), Mesh(), Mesh(), Mesh(), Mesh()
    glazing=[Mesh(),Mesh(),Mesh(),Mesh()]
    eastern = []
    for building in buildings:
        fid=building['id']; geom=bgeom[fid]
        ring=oriented(geom.polygons()[0][0])
        if min(p[0] for p in ring)<650 and fid not in photo_cfg['buildings'] and fid!='way/32791585':continue
        h=cfg['building_heights'][fid]['value']
        floors=max(1,min(22,int(float(building['properties']['tags'].get('building:levels',max(1,round(h/3.2)))))))
        for edge,(a,b) in enumerate(zip(ring,ring[1:])):
            photo=photo_cfg['buildings'].get(fid,{})
            if edge in photo.get('outer_edges',[]) or any(edge in f.get('outer_edges',[]) for f in photo.get('additional_facades',[])):continue
            # The entrance wing already has individually sized physical frames.
            if fid=='way/32791835' and edge in [0,2,3]:continue
            length=math.dist(a,b)
            curved=fid=='way/32791585' and 1.3<length<4 and edge%2==1
            if length<4 and not curved:continue
            ux,uy=(b[0]-a[0])/length,(b[1]-a[1])/length
            nx,ny=uy,-ux;yaw=math.atan2(uy,ux)
            mx,my=(a[0]+b[0])/2,(a[1]+b[1])/2
            bases.box(mx+nx*.04,my+ny*.04,0,length,.08,.42,yaw)
            rims.box(mx+nx*.07,my+ny*.07,h-.12,length,.22,.12,yaw)
            count=1 if curved else min(12,int(length/3.4))
            def panel(mesh,x,y,z,w,h,depth):
                xx,yy=x+nx*depth,y+ny*depth
                mesh.quad([xx-ux*w/2,yy-uy*w/2,z],[xx+ux*w/2,yy+uy*w/2,z],
                          [xx+ux*w/2,yy+uy*w/2,z+h],[xx-ux*w/2,yy-uy*w/2,z+h])
            for k in range(count):
                x=a[0]+ux*length*(k+.5)/count+nx*.025
                y=a[1]+uy*length*(k+.5)/count+ny*.025
                for floor in range(floors):
                    z=(floor+.28)*h/floors
                    wh=min(1.6,h/floors*.5);w=min(1.3,length/count*.50)
                    if fid=='way/32791585':wh=min(2.05,h/floors*.62);w=min(1.4,length/count*.62)
                    panel(glazing[(k+floor*3+edge)%4],x,y,z,w,wh,.025)
                    # The old boxes spent most triangles on invisible back faces.
                    # Thin front strips retain actual relief; inner returns show depth.
                    for side in (-1,1):
                        xx,yy=x+ux*side*w/2,y+uy*side*w/2
                        panel(frames,xx,yy,z-.02,.055,wh+.04,.09)
                        reveals.quad([xx+nx*.025,yy+ny*.025,z],[xx+nx*.09,yy+ny*.09,z],
                                     [xx+nx*.09,yy+ny*.09,z+wh],[xx+nx*.025,yy+ny*.025,z+wh])
                    for zz in (z,z+wh):
                        panel(frames,x,y,zz-.025,w+.08,.055,.09)
                    panel(frames,x,y,z+wh*.55,w,.035,.092)
                    panel(frames,x,y,z,.035,wh,.092)
                    panel(sills,x,y,z-.06,w+.18,.05,.19)
                    sills.quad([x-ux*(w+.18)/2,y-uy*(w+.18)/2,z-.01],
                               [x+ux*(w+.18)/2,y+uy*(w+.18)/2,z-.01],
                               [x+ux*(w+.18)/2+nx*.19,y+uy*(w+.18)/2+ny*.19,z-.01],
                               [x-ux*(w+.18)/2+nx*.19,y-uy*(w+.18)/2+ny*.19,z-.01])
        eastern.append(fid)
    for name,mesh,color in [('frames',frames,(.67,.68,.65,1)),('sills',sills,(.54,.55,.51,1)),('plinths',bases,(.39,.38,.35,1)),('roof_edges',rims,(.35,.36,.34,1))]:
        add('east_schematic_'+name,mesh,color,False,shadows=False)
    add('window_inner_returns',reveals,(.32,.33,.31,1),False,shadows=False)
    for i,color in enumerate([(.19,.235,.24,1),(.26,.29,.28,1),(.31,.33,.31,1),(.22,.255,.25,1)]):
        add('window_glazing_variation_'+str(i),glazing[i],color,False,shadows=False)
    records.append({'eastern_buildings':eastern,'status':'schematic_details_estimated_no_facade_photos','collision':False})
    return {'status':spec['status'],'changes':records,'deferred':spec['deferred'],
            'source_geometry_changed':False,'collision_changed':False}
