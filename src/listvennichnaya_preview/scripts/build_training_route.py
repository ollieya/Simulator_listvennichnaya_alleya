#!/usr/bin/env python3
"""Build a removable, physically supported teaching loop; keep base survey intact."""
from pathlib import Path
import json
import math
import xml.etree.ElementTree as ET
import copy
import planar_geos as G
from generate_preview import Mesh, indent
from training_sensors import element as sub

ROOT = Path(__file__).resolve().parents[1]


def bulb(origin,yaw,offset,radius):
    """Tangent R-L-R terminal connection between the preserved lane endpoints."""
    a=math.acos((1+offset/radius)/2)
    x,y,heading=0.,-offset,0.;points=[[x,y]]
    for sign,angle in [(-1,a),(1,math.pi+2*a),(-1,a)]:
        cx=x-sign*radius*math.sin(heading);cy=y+sign*radius*math.cos(heading)
        n=math.ceil(radius*angle/.3)
        for i in range(1,n+1):
            h=heading+sign*angle*i/n
            points.append([cx+sign*radius*math.sin(h),cy-sign*radius*math.cos(h)])
        x,y=points[-1];heading+=sign*angle
    c,s=math.cos(yaw),math.sin(yaw)
    return [[origin[0]+x*c-y*s,origin[1]+x*s+y*c] for x,y in points]


def shifted(points,offset):
    result=[]
    for i,p in enumerate(points):
        a=points[max(0,i-1)];b=points[min(len(points)-1,i+1)]
        heading=math.atan2(b[1]-a[1],b[0]-a[0])
        result.append([p[0]-offset*math.sin(heading),p[1]+offset*math.cos(heading)])
    return result


def segment(points,start,end):
    result=[];station=0.
    for a,b in zip(points,points[1:]):
        length=math.dist(a,b)
        if length<1e-8:continue
        lo=max(0,start-station);hi=min(length,end-station)
        if hi>lo+1e-9:
            p=[a[j]+(b[j]-a[j])*lo/length for j in [0,1]]
            q=[a[j]+(b[j]-a[j])*hi/length for j in [0,1]]
            if not result or math.dist(result[-1],p)>1e-7:result.append(p)
            result.append(q)
        station+=length
        if station>=end:break
    return result


def dashed(points,phase=0.):
    # GOST R 51256-2018, 1.5, <=60 km/h: 1 m paint, 3 m gap, 0.10 m wide.
    shapes=[];length=sum(math.dist(a,b) for a,b in zip(points,points[1:]))
    start=phase
    while start+1<=length+1e-7:
        part=segment(points,start,start+1)
        if len(part)>1:
            ring=shifted(part,.05)+list(reversed(shifted(part,-.05)))
            shapes.append(G.polygon([ring+[ring[0]]]))
        start+=4
    return G.merge(shapes)


def build():
    original = json.loads((ROOT/'data/project_route.enu.json').read_text())
    route=original['route_enu'];outbound=original['proposed_outbound_enu'];inbound=original['proposed_inbound_enu']
    features = json.loads((ROOT/'data/existing.enu.json').read_text())['features']
    guard = json.loads((ROOT/'config/existing_buildings_only.json').read_text())
    buildings = G.merge(G.load(f['geometry']) for f in features
                        if f['properties'].get('tags',{}).get('building')
                        and f['geometry']['type']=='Polygon' and f['id'] not in guard.get('excluded_core',{}))
    water = G.merge(G.load(f['geometry']) for f in features if f['geometry']['type']=='Polygon'
                    and f['properties'].get('tags',{}).get('natural')=='water')
    blocked = buildings.buffer(2).union(water.buffer(2))
    radius=7.5;half_width=2.0;terminals=[]
    for name,p,q,offset in [('east',route[-1],route[-2],math.dist(outbound[-1],route[-1])),
                            ('west',route[0],route[1],math.dist(inbound[-1],route[0]))]:
        heading=math.atan2(p[1]-q[1],p[0]-q[0]);turn_radius=10.5 if name=='west' else radius
        lead=8.0 if name=='west' else 0.
        origin=[p[0]+lead*math.cos(heading),p[1]+lead*math.sin(heading)]
        turn=bulb(origin,heading,offset,turn_radius)
        start=[p[0]+offset*math.sin(heading),p[1]-offset*math.cos(heading)]
        end=[p[0]-offset*math.sin(heading),p[1]+offset*math.cos(heading)]
        path=[]
        n=max(1,math.ceil(lead/.3))
        for i in range(n):path.append([start[j]+(turn[0][j]-start[j])*i/n for j in [0,1]])
        path.extend(turn)
        for i in range(1,n+1):path.append([turn[-1][j]+(end[j]-turn[-1][j])*i/n for j in [0,1]])
        clean=[]
        for point in path:
            if not clean or math.dist(clean[-1],point)>1e-7:clean.append(point)
        path=clean
        width=6.5 if name=='west' else half_width*2
        divider=shifted(path,offset) if name=='west' else path
        shape=G.load(dict(type='LineString',coordinates=divider)).buffer(width/2,24)
        terminals.append(dict(name=name,origin=p,yaw=heading,radius_m=turn_radius,lead_m=lead,
                              width_m=width,lane_count=2 if name=='west' else 1,
                              points=path,divider_points=divider,shape=shape,
                              other_lane=shifted(path,offset*2) if name=='west' else []))
    points=outbound+terminals[0]['points'][1:]+inbound[1:]+terminals[1]['points'][1:]
    points[-1]=points[0]
    paving=G.merge(t['shape'] for t in terminals)
    assert paving.inter(blocked).area<1e-5
    model=ROOT/'models/listvennichnaya_training_loop'
    (model/'meshes').mkdir(parents=True,exist_ok=True)
    (model/'materials/textures').mkdir(parents=True,exist_ok=True)
    sdf=ET.Element('sdf',version='1.6'); entity=sub(sdf,'model',name=model.name)
    sub(entity,'static','true'); link=sub(entity,'link',name='route')
    def mesh(name,shape,z,color,collision=False,asphalt=False):
        asset=Mesh();asset.surface(shape,z,tile=1 if callable(z) else None)
        if asphalt:
            asset.save(model/'meshes'/(name+'.dae'),'../../listvennichnaya_preview_environment/materials/textures/alley_asphalt.png',[[p[0]/6,p[1]/6] for p in asset.v],repeat_v=True)
        else:asset.save(model/'meshes'/(name+'.dae'))
        visual=sub(link,'visual',name=name)
        sub(sub(sub(visual,'geometry'),'mesh'),'uri','model://'+model.name+'/meshes/'+name+'.dae')
        sub(visual,'cast_shadows','false')
        material=sub(visual,'material')
        if asphalt:
            script=sub(material,'script')
            sub(script,'uri','model://listvennichnaya_preview_environment/materials/scripts')
            sub(script,'uri','model://listvennichnaya_preview_environment/materials/textures')
            sub(script,'name','campus/alley_asphalt')
        else:sub(material,'ambient',color);sub(material,'diffuse',color)
        if collision:
            col=sub(link,'collision',name=name+'_collision')
            sub(sub(sub(col,'geometry'),'mesh'),'uri','model://'+model.name+'/meshes/'+name+'.dae')
    # New paving is restricted to the two terminal connectors. Existing avenue
    # meshes/materials are never replaced or covered along its long straight.
    def terminal_height(p,t):
        axial=(p[0]-t['origin'][0])*math.cos(t['yaw'])+(p[1]-t['origin'][1])*math.sin(t['yaw'])
        return .001+.14*max(0,min(1,axial/3))
    for terminal in terminals:
        mesh('terminal_'+terminal['name'],terminal['shape'],lambda p,t=terminal:terminal_height(p,t),'',True,True)
        if terminal['lane_count']==2:
            # The common approach is painted once; both lane paths meet the
            # preserved avenue offsets without a second stripe on the neck.
            lead_samples=math.ceil(terminal['lead_m']/.3)
            curve=terminal['divider_points'][lead_samples:-lead_samples] if lead_samples else terminal['divider_points']
            length=sum(math.dist(a,b) for a,b in zip(curve,curve[1:]))
            paint=segment(curve,2,length-2)
            mesh('terminal_divider_'+terminal['name'],dashed(paint),lambda p,t=terminal:terminal_height(p,t)+.007,'.96 .96 .90 1')
            if lead_samples:
                approach=terminal['divider_points'][:lead_samples+1]
                length=sum(math.dist(a,b) for a,b in zip(approach,approach[1:]))
                mesh('terminal_approach_divider_'+terminal['name'],dashed(segment(approach,0,length-2),phase=3),
                     lambda p,t=terminal:terminal_height(p,t)+.007,'.96 .96 .90 1')
    mesh('center_dashes',dashed(route),.006,'.96 .96 .90 1')
    # Restore the former stop furniture and boards, without its colored route
    # lines, arrows or unresolved-terminal graphics.
    old_stops=ET.parse(str(ROOT/'models/listvennichnaya_project_route/model.sdf'))
    stop_visuals=[]
    for visual in old_stops.findall('.//visual'):
        name=visual.get('name')
        if not (name.startswith('route_sign_') or name in ['PROPOSED_stop_frames','PROPOSED_stop_canopies','PROPOSED_stop_benches']):continue
        link.append(copy.deepcopy(visual));stop_visuals.append(name)
        collision=sub(link,'collision',name='stop_'+name)
        collision.append(copy.deepcopy(visual.find('geometry')))
    stop_records=json.loads((ROOT/'docs/campus_route_audit.json').read_text())['stops']
    signs=[]
    indent(sdf)
    ET.ElementTree(sdf).write(str(model/'model.sdf'),encoding='utf-8',xml_declaration=True)
    (model/'model.config').write_text('<model><name>Teaching loop</name><version>1.0</version><sdf version="1.6">model.sdf</sdf></model>')
    distance=sum(math.dist(a,b) for a,b in zip(points,points[1:]))
    yaw=math.atan2(outbound[1][1]-outbound[0][1],outbound[1][0]-outbound[0][0])
    result=dict(status='EXISTING_LONG_ROUTE_WITH_TERMINAL_CONNECTIONS',points=points,length_m=distance,radius_m=radius,
                width_m=half_width*2,road_top_m=0,one_way_length_m=original['lengths_m']['one_way_existing_alignment'],signs=signs,
                stops=stop_records,stop_visuals=stop_visuals,
                marking=dict(type='1.5',dash_m=1.,gap_m=3.,width_m=.10,junction_gap_m=2.,
                             speed_band_kmh='<=60',separate_straight_and_loop=True,
                             standard='GOST R 51256-2018, table A.1'),
                terminals=[{k:v for k,v in t.items() if k!='shape'} for t in terminals],
                preserved_outbound=outbound,preserved_inbound=inbound,
                building_water_overlap_m2=paving.inter(blocked).area,
                spawn=dict(x=points[0][0],y=points[0][1],z=.35,yaw=yaw),
                limitations='Original 1080 m alignment preserved in both directions. Only terminal connectors add paving. Autopilot is implemented separately from route geometry.')
    (ROOT/'data/training_route.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
    print(json.dumps({k:v for k,v in result.items() if k not in ['points','signs','terminals','preserved_outbound','preserved_inbound','stops','stop_visuals']},indent=2))


if __name__=='__main__':build()
