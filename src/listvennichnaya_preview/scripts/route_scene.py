"""Proposed stop equipment and explanatory marks; no new roads or invented return."""
import math

def stop_frame(at,s0,stop,half,curb):
    center,yaw=at(s0+stop['station_from_S1_m']);c,s=math.cos(yaw),math.sin(yaw)
    def xy(u,v):
        offset=stop['side']*(half+curb+v+stop.get('placement_shift_m',0))
        return [center[0]+u*c-offset*s,center[1]+u*s+offset*c]
    return center,yaw,xy

def prepare(cfg,at,s0,half,curb,walk_width,grass_gap,side,buildings,water,barriers,G):
    records=[dict(stop,axis_xy=at(s0+stop['station_from_S1_m'])[0],yaw=at(s0+stop['station_from_S1_m'])[1],placement_shift_m=grass_gap(s0+stop['station_from_S1_m'],stop['side'])+walk_width(s0+stop['station_from_S1_m'])-2.55) for stop in cfg['stops']]
    for stop in records:
        if stop.get('marker_only'):continue
        candidate=dict(stop,side=1,shelter=False,placement_shift_m=grass_gap(s0+stop['station_from_S1_m'],1)+walk_width(s0+stop['station_from_S1_m'])-2.55)
        _,_,xy=stop_frame(at,s0,candidate,half,curb)
        pts=[xy(u,v) for u,v in [(-3.7,1.7),(2.3,1.7),(2.3,2.4),(-3.7,2.4)]]
        shape=G.polygon([pts+[pts[0]]])
        fit=shape.diff(side).area<1e-6 and shape.inter(buildings.buffer(.3)).area<1e-6 and shape.inter(water).area<1e-6 and shape.inter(barriers.buffer(.5)).area<1e-6
        stop['opposite_equipment_fits']=fit
        if fit:stop['opposite_shift_m']=candidate['placement_shift_m']
    return side,records

def decorate(root,cfg,records,at,s0,half,curb,Mesh,add,link,sub,model,write,road,G):
    frames=Mesh();roof=Mesh();wood=Mesh();paint=Mesh();white=Mesh();pads=Mesh();envelopes=[]
    equipment=list(records)
    for stop in records:
        if stop.get('opposite_equipment_fits'):
            equipment.append(dict(stop,side=1,shelter=False,placement_shift_m=stop['opposite_shift_m'],opposite=True))
    for stop in equipment:
        if stop.get("marker_only"):continue
        center,yaw,xy=stop_frame(at,s0,stop,half,curb);base=.12
        # Back-edge furniture leaves a continuous passage towards the connector.
        for u in [.15,1.45]:
            frames.box(*xy(u,2.05),base,.06,.42,.415,yaw)
            frames.box(*xy(u,2.25),base+.15,.05,.05,.75,yaw)
        for k in range(6):wood.box(*xy(.8,1.88+k*.08),base+.415,1.8,.065,.035,yaw)
        for k in range(4):wood.box(*xy(.8,2.25),base+.6+k*.075,1.8,.04,.065,yaw)
        if stop['shelter']:
            for u in [-.55,2.15]:frames.box(*xy(u,2.18),base,.08,.08,2.42,yaw)
            roof.box(*xy(.8,1.25),base+2.42,3.3,2.0,.12,yaw)
            frames.box(*xy(.8,2.18),base+1.2,2.8,.06,.06,yaw)
        frames.box(*xy(-3.05,1.92),base,.08,.08,2.3,yaw)
        roof.box(*xy(-3.05,1.92),base+.8,.96,.075,1.45,yaw)
        # Route signs are code-authored artwork, with no official logo implied.
        sign=Mesh();w=.9;bottom=base+.84;top=base+2.21
        aa,bb=xy(-3.05-w/2,1.875),xy(-3.05+w/2,1.875)
        if stop['side']<0:aa,bb=bb,aa
        sign.quad([*aa,bottom],[*bb,bottom],[*bb,top],[*aa,top])
        aa,bb=xy(-3.05-w/2,1.965),xy(-3.05+w/2,1.965)
        if stop['side']>0:aa,bb=bb,aa
        sign.quad([*aa,bottom],[*bb,bottom],[*bb,top],[*aa,top])
        name='route_sign_'+stop['id']+('_return' if stop.get('opposite') else '');sign.save(model/'meshes'/(name+'.dae'),'../materials/textures/route_sign_'+stop['id']+'.png',[[0,0],[1,0],[1,1],[0,0],[1,1],[0,1]]*2)
        visual=sub(link,'visual',name=name);sub(sub(sub(visual,'geometry'),'mesh'),'uri','model://'+model.name+'/meshes/'+name+'.dae');sub(visual,'cast_shadows','false')
        # Restrained colour only at boarding zones; the avenue stays recognisable.
        r=[xy(-3.6,.10),xy(3.6,.10),xy(3.6,.22),xy(-3.6,.22)]
        paint.quad(*[[*p,base+.002] for p in r])
        # White outline of the boarding position on the road, not a new lane.
        p,heading=at(s0+stop['station_from_S1_m']);c,s=math.cos(heading),math.sin(heading)
        def rxy(u,v):return [p[0]+u*c-v*s,p[1]+u*s+v*c]
        for u in [-4,4]:
            points=[rxy(u-.035,stop['side']*3.1),rxy(u+.035,stop['side']*3.1),rxy(u+.035,stop['side']*1.3),rxy(u-.035,stop['side']*1.3)]
            white.quad(*[[*q,.004] for q in points])
        points=[rxy(-4,-1.34),rxy(4,-1.34),rxy(4,-1.27),rxy(-4,-1.27)];white.quad(*[[*q,.004] for q in points])
    add('PROPOSED_stop_frames',frames,(.12,.17,.16,1),False)
    add('PROPOSED_stop_canopies',roof,(.07,.26,.23,1),False)
    add('PROPOSED_stop_benches',wood,(.29,.115,.075,1),False)
    trace,arrows,stops,unknown=Mesh(),Mesh(),Mesh(),Mesh(); inbound=Mesh()
    first,last=records[0]['station_from_S1_m'],records[-1]['station_from_S1_m']
    stations=sorted(set([float(first),float(last)]+[float(s) for s in range(first,last+1)]))
    points=[at(s0+s)[0] for s in stations];envelopes=[]
    lane_offset=cfg.get('lane_offset_m',1.55)
    def offset(station):
        a,b=cfg['taper_m']
        t=max(0,min(1,(station-a)/(b-a)))
        return lane_offset+(cfg['east_offset_m']-lane_offset)*t*t*(3-2*t)
    lane_points={direction:[] for direction in [-1,1]}
    for station in stations:
        p,yaw=at(s0+station)
        for direction in [-1,1]:
            # Right-hand circulation: outbound right, inbound left of axis.
            v=-direction*offset(station)
            lane_points[direction].append([p[0]-math.sin(yaw)*v,p[1]+math.cos(yaw)*v])
    for direction,lane in lane_points.items():
        for p,q in zip(lane,lane[1:]):
            length=math.dist(p,q);nx,ny=-(q[1]-p[1])/length*.055,(q[0]-p[0])/length*.055
            (trace if direction==1 else inbound).quad([p[0]+nx,p[1]+ny,.055],[p[0]-nx,p[1]-ny,.055],[q[0]-nx,q[1]-ny,.055],[q[0]+nx,q[1]+ny,.055])
    for station in range(first,last+1,2):
        p,yaw=at(s0+station);c,s=math.cos(yaw),math.sin(yaw)
        for direction in [-1,1]:
            v0=-direction*offset(station)
            ring=[[p[0]+u*c-(v+v0)*s,p[1]+u*s+(v+v0)*c] for u,v in [(-2.75,-1.05),(2.75,-1.05),(2.75,1.05),(-2.75,1.05)]]
            ring.append(ring[0]);outside=G.polygon([ring]).diff(road).area
            assert outside<1e-6,(station,direction,'footprint outside modeled existing avenue',outside)
            envelopes.append({'station_from_S1_m':station,'direction':direction,'xy':[p[0]-s*v0,p[1]+c*v0],'yaw':yaw if direction==1 else yaw+math.pi,'rings':[ring],'outside_existing_model_paving_m2':outside})
    for station in range(first+15,last-5,35):
        p,yaw=at(s0+station);c,s=math.cos(yaw),math.sin(yaw)
        def xy(u,v):return [p[0]+u*c-v*s,p[1]+u*s+v*c,.065]
        for direction in [-1,1]:
            v=-direction*offset(station)
            arrows.tri(xy(direction*1.35,v),xy(-direction*.85,v+direction*.48),xy(-direction*.85,v-direction*.48))
    for stop in records:
        x,y=stop['axis_xy']
        for i in range(32):
            a,b=2*math.pi*i/32,2*math.pi*(i+1)/32
            stops.quad([x+.70*math.cos(a),y+.70*math.sin(a),.07],[x+.70*math.cos(b),y+.70*math.sin(b),.07],[x+.57*math.cos(b),y+.57*math.sin(b),.07],[x+.57*math.cos(a),y+.57*math.sin(a),.07])
    x,y=records[-1]['axis_xy']
    for sign in [-1,1]:
        unknown.quad([x-1,y-sign*1-.07,.08],[x+1,y+sign*1-.07,.08],[x+1,y+sign*1+.07,.08],[x-1,y-sign*1+.07,.08])
    for name,mesh,color in [('explanation_route_line_visible',trace,(.10,.62,.77,.55)),('explanation_inbound_line',inbound,(.88,.46,.18,.55)),('explanation_direction_arrows',arrows,(.95,.79,.24,1)),('explanation_stop_rings',stops,(.92,.85,.54,1)),('UNRESOLVED_return_terminal',unknown,(.88,.32,.13,1))]:
        add(name,mesh,color,False,shadows=False)

    length=sum(math.dist(p,q) for p,q in zip(points,points[1:]))
    result={'status':'PROPOSED_TWO_WAY_ALIGNMENT_TERMINAL_TURNS_UNRESOLVED','route_id':cfg['id'],'direction':'proposed_two_way_right_hand','lane_offset_m':lane_offset,'east_offset_m':cfg['east_offset_m'],'taper_m':cfg['taper_m'],'length_m':length,'stops':records,'route_envelopes':envelopes,'return_trip':'UNRESOLVED_AT_BOTH_ENDS','vehicle_dimensions_m':[5.5,2.1],'limitations':'Two proposed directions fit the modeled paving at sampled poses. This is not a dynamic trajectory or boarding/access validation. Terminal turns unresolved.','additional_paving':False,'stop_equipment_proposed':True}
    write(root/'docs/campus_route_audit.json',result)
    write(root/'data/project_route.enu.json',{'status':result['status'],'route_enu':points,'proposed_outbound_enu':lane_points[1],'proposed_inbound_enu':list(reversed(lane_points[-1])),'lengths_m':{'one_way_existing_alignment':length,'repeatable_cycle_actual_polyline':None},'return_status':'UNRESOLVED_AT_BOTH_ENDS'})
    # Transit-style schematic: ordered stops, no distracting pseudo-map geometry.
    svg=['<svg xmlns="http://www.w3.org/2000/svg" width="816" height="342"><rect width="816" height="342" rx="16" fill="#f3f5ef"/><g font-family="DejaVu Sans" fill="#203b35">',
         f'<text x="26" y="46" font-size="29" font-weight="bold">{length:.0f} м в одну сторону · {len(records)} остановок</text>']
    for y,direction in [(115,-1),(147,1)]:
        color='#bd702f' if direction==-1 else '#247f90'
        svg.append(f'<path d="M84 {y} H732" stroke="{color}" stroke-width="6"/>')
        for x in (165,327,489,651):
            svg.append(f'<path d="M{x-10*direction} {y-11} l{18*direction} 11 l{-18*direction} 11" fill="none" stroke="{color}" stroke-width="6"/>')
    for index,stop in enumerate(records):
        x=84+648*index/(len(records)-1)
        svg.append(f'<rect x="{x-10}" y="104" width="20" height="54" rx="10" fill="#e2b344" stroke="#f3f5ef" stroke-width="4"/>')
        label=stop['name'].replace('Корпуса ','Корпуса|').replace('Западный ','Западный|').replace('Восточная ','Восточная|')
        for row,line in enumerate(label.split('|')):
            svg.append(f'<text x="{x}" y="{199+row*28}" text-anchor="middle" font-size="23">{line}</text>')
        svg.append(f'<text x="{x}" y="265" text-anchor="middle" fill="#247484" font-size="22">{stop["station_from_S1_m"]-first} м</text>')
    svg.append('<circle cx="84" cy="147" r="17" fill="#173e36" stroke="white" stroke-width="4"/><text x="84" y="88" text-anchor="middle" font-size="20">Шаттл</text>')
    svg.append('<text x="408" y="317" text-anchor="middle" font-size="22">Схема без масштаба · Развороты требуют проверки</text></g></svg>')
    (model/'materials/textures/route_plan.svg').write_text(''.join(svg),encoding='utf-8')
