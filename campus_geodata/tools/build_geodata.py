"""Reproducible OSM evidence conversion. Only stdlib; no inferred road widths."""
from pathlib import Path
import xml.etree.ElementTree as ET
import math, json, csv, collections, heapq

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'derived'; OUT.mkdir(exist_ok=True)
ORIGIN=[37.5520498,55.8334245,0.0]
A=6378137.0; E2=6.6943799901413165e-3
def ecef(p):
    lon,lat=map(math.radians,p[:2]); h=p[2] if len(p)>2 else 0
    n=A/math.sqrt(1-E2*math.sin(lat)**2)
    return ((n+h)*math.cos(lat)*math.cos(lon),(n+h)*math.cos(lat)*math.sin(lon),(n*(1-E2)+h)*math.sin(lat))
O=ecef(ORIGIN); lo,la=map(math.radians,ORIGIN[:2])
def enu(p):
    x,y,z=[a-b for a,b in zip(ecef(p),O)]
    return [-math.sin(lo)*x+math.cos(lo)*y,-math.sin(la)*math.cos(lo)*x-math.sin(la)*math.sin(lo)*y+math.cos(la)*z]
def lonlat(p):
    e,n=p;u=0.0
    x=O[0]-math.sin(lo)*e-math.sin(la)*math.cos(lo)*n+math.cos(la)*math.cos(lo)*u
    y=O[1]+math.cos(lo)*e-math.sin(la)*math.sin(lo)*n+math.cos(la)*math.sin(lo)*u
    z=O[2]+math.cos(la)*n+math.sin(la)*u
    longitude=math.atan2(y,x);latitude=math.atan2(z,math.hypot(x,y)*(1-E2))
    for _ in range(8):
        N=A/math.sqrt(1-E2*math.sin(latitude)**2)
        latitude=math.atan2(z+E2*N*math.sin(latitude),math.hypot(x,y))
    return [math.degrees(longitude),math.degrees(latitude)]
def hull(points):
    ps=sorted(set(tuple(p) for p in points))
    def cross(a,b,c):return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
    lower=[];upper=[]
    for p in ps:
        while len(lower)>=2 and cross(lower[-2],lower[-1],p)<=0:lower.pop()
        lower.append(p)
    for p in reversed(ps):
        while len(upper)>=2 and cross(upper[-2],upper[-1],p)<=0:upper.pop()
        upper.append(p)
    return [list(p) for p in lower[:-1]+upper[:-1]]
def inside(p,poly):
    x,y=p; yes=False
    for a,b in zip(poly,poly[1:]+poly[:1]):
        if (a[1]>y)!=(b[1]>y) and x<(b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0]:yes=not yes
    return yes
def intersects(a,b,c,d):
    def cr(p,q,r):return (q[0]-p[0])*(r[1]-p[1])-(q[1]-p[1])*(r[0]-p[0])
    return cr(a,b,c)*cr(a,b,d)<0 and cr(c,d,a)*cr(c,d,b)<0
def touches(points,poly):
    return any(inside(p,poly) for p in points) or any(intersects(a,b,c,d) for a,b in zip(points,points[1:]) for c,d in zip(poly,poly[1:]+poly[:1])) or (len(points)>3 and points[0]==points[-1] and any(inside(p,points) for p in poly))
def walkcoords(g):
    c=g['coordinates']
    if g['type']=='Point':return [c]
    if g['type']=='LineString':return c
    if g['type']=='Polygon':return [p for r in c for p in r]
    return [p for poly in c for r in poly for p in r]
def mapped(g,fn):
    typ=g['type']; c=g['coordinates']
    if typ=='Point': c=fn(c)
    elif typ=='LineString': c=list(map(fn,c))
    elif typ=='Polygon': c=[list(map(fn,r)) for r in c]
    else:c=[[list(map(fn,r)) for r in p] for p in c]
    return {'type':typ,'coordinates':c}
def save(name,features,local=False):
    obj={'type':'FeatureCollection','name':name,'attribution':'© OpenStreetMap contributors; ODbL 1.0; https://www.openstreetmap.org/copyright',
         'coordinate_system': 'local ENU metres; see crs.json; NOT RFC7946' if local else 'WGS84 longitude,latitude; RFC7946', 'features':features}
    # Projected coordinates use .json, never pretend to be RFC7946 GeoJSON.
    (OUT/(name+('.enu.json' if local else '.geojson'))).write_text(json.dumps(obj,ensure_ascii=False,indent=2),'utf-8')

def main():
    r=ET.parse(ROOT/'raw/corridor_context.osm').getroot()
    ns={n.get('id'):n for n in r.findall('node')}; ws={w.get('id'):w for w in r.findall('way')}
    def tags(e):return {t.get('k'):t.get('v') for t in e.findall('tag')}
    def coord(n):return [float(n.get('lon')),float(n.get('lat'))]
    def coords(w):return [coord(ns[n.get('ref')]) for n in w.findall('nd')]
    def category(t):
        if 'building' in t or 'building:part' in t:return 'buildings'
        if t.get('natural')=='water' or t.get('waterway'):return 'water'
        if 'barrier' in t:return 'barriers'
        if 'traffic_sign' in t or 'traffic_calming' in t or t.get('highway') in ['crossing','traffic_signals','street_lamp']:return 'furniture'
        if 'area:highway' in t or t.get('highway')=='pedestrian' and t.get('area')=='yes':return 'pavement_areas'
        if 'highway' in t:return 'network'
        if t.get('landuse') in ['grass','meadow','farmland','forest'] or t.get('natural') in ['wood','scrub'] or t.get('leisure') in ['garden','park','pitch']:return 'landcover'
        return None
    features=[]; issues=[]; relation_members=set()
    def props(e,t,cat):
        return {'osm_type':e.tag,'osm_id':int(e.get('id')),'osm_version':int(e.get('version','0')),'osm_timestamp':e.get('timestamp'),
                'osm_changeset':e.get('changeset'),'source_url':'https://www.openstreetmap.org/'+e.tag+'/'+e.get('id'),
                'source_file':'raw/corridor_context.osm','evidence':'mapped_in_osm_not_field_verified','category':cat,'tags':t,
                'width_m':None,'width_status':'not_inferred','field_accuracy_m':None}
    def feature(e,t,cat,g):
        return {'type':'Feature','id':e.tag+'/'+e.get('id'),'properties':props(e,t,cat),'geometry':g}
    def rings(parts):
        parts=[list(p) for p in parts]; done=[]
        while parts:
            chain=parts.pop(0)
            while chain[0]!=chain[-1]:
                for i,p in enumerate(parts):
                    if chain[-1]==p[0]:chain+=p[1:];break
                    if chain[-1]==p[-1]:chain+=p[-2::-1];break
                    if chain[0]==p[-1]:chain=p[:-1]+chain;break
                    if chain[0]==p[0]:chain=p[:0:-1]+chain;break
                else: raise ValueError('open multipolygon ring')
                parts.pop(i)
            done.append([coord(ns[n]) for n in chain])
        return done
    for rel in r.findall('relation'):
        t=tags(rel);cat=category(t)
        if t.get('type')!='multipolygon' or not cat:continue
        try:
            mem=[m for m in rel.findall('member') if m.get('type')=='way']
            outer=rings([[n.get('ref') for n in ws[m.get('ref')].findall('nd')] for m in mem if m.get('role') in ['outer','']])
            inner=rings([[n.get('ref') for n in ws[m.get('ref')].findall('nd')] for m in mem if m.get('role')=='inner'])
            pp=[[o]+[i for i in inner if inside(i[0],o)] for o in outer]
            g={'type':'Polygon','coordinates':pp[0]} if len(pp)==1 else {'type':'MultiPolygon','coordinates':pp}
            f=feature(rel,t,cat,g);f['properties']['member_way_ids']=[int(m.get('ref')) for m in mem]
            features.append(f); relation_members.update(m.get('ref') for m in mem)
        except (KeyError,ValueError) as exc:issues.append({'relation':rel.get('id'),'issue':str(exc)})
    for w in ws.values():
        t=tags(w);cat=category(t)
        if not cat or w.get('id') in relation_members:continue
        cc=coords(w)
        polygon=cc[0]==cc[-1] and (cat in ['buildings','landcover','pavement_areas'] or t.get('natural')=='water')
        features.append(feature(w,t,cat,{'type':'Polygon' if polygon else 'LineString','coordinates':[cc] if polygon else cc}))
    for n in ns.values():
        t=tags(n);cat=category(t)
        if cat:features.append(feature(n,t,cat,{'type':'Point','coordinates':coord(n)}))

    # Planning coverage only: an object-based corridor with complete adjacent ponds,
    # teaching fronts and dormitory approaches. Union crossed buildings, never clip.
    anchors=['32791721','32791874','32791585','32791586','32791835','32791837',
             '27874465','27874464','27874463','27874394','32791292','32791293','32791294','27632034','27632040']
    points=[p for f in features if str(f['properties']['osm_id']) in anchors for p in walkcoords(f['geometry'])]
    for wid in ['1373385600','110775114','686456194','623580786']:points+=coords(ws[wid])
    boundary=[[37.55160,55.83330],[37.55160,55.83380],[37.55110,55.83400],
              [37.55110,55.83485],[37.55410,55.83485],[37.55440,55.83520],
              [37.55540,55.83520],[37.55560,55.83595],[37.55620,55.83595],
              [37.55620,55.83750],[37.55840,55.83750],[37.55950,55.83555],
              [37.57090,55.83765],[37.57140,55.83710],[37.57140,55.83570],
              [37.57035,55.83565],[37.57010,55.83450],[37.56800,55.83455],
              [37.56600,55.83365],[37.56340,55.83330],[37.56200,55.83300],
              [37.56080,55.83255],[37.55850,55.83255],[37.55840,55.83360],
              [37.55750,55.83315],[37.55550,55.83300],[37.55550,55.83260],
              [37.55310,55.83260],[37.55215,55.83260],[37.55215,55.83310]]
    from geos_existing import retain_whole_buildings
    building_rings=[]
    for f in features:
        if f['properties']['category']!='buildings' or f['geometry']['type']=='Point':continue
        g=f['geometry']; polygons=[g['coordinates']] if g['type']=='Polygon' else g['coordinates']
        building_rings += [[enu(p) for p in poly[0]] for poly in polygons]
    boundary=[lonlat(p) for p in retain_whole_buildings([enu(p) for p in boundary],building_rings)]
    selected=[f for f in features if touches(walkcoords(f['geometry']),boundary)]
    # Whole intersecting ways retained for topology, but distinguish context outside coverage.
    for f in selected:
        f['properties']['geometry_retained_complete']=True
        f['properties']['coverage_role']='whole_intersecting_object; portions_outside_boundary_are_context'
        t=f['properties']['tags']
        if 'width' in t:f['properties']['source_width_tag']=t['width']
    save('existing',selected)
    save('existing',[dict(f,geometry=mapped(f['geometry'],enu)) for f in selected],True)
    bf={'type':'Feature','id':'study-boundary','properties':{'name':'Предлагаемая граница географической основы','evidence':'planning_coverage_not_a_fence_or_cadastral_boundary','method':'object-based coverage around alley, teaching buildings, two adjacent ponds and dormitory approaches; GEOS union with complete boundary-crossing buildings plus 2m planning margin','padding_status':'2m is coverage margin ONLY, never a physical road width','anchor_osm_way_ids':anchors},'geometry':{'type':'Polygon','coordinates':[boundary]}}
    save('boundary',[bf]);save('boundary',[dict(bf,geometry=mapped(bf['geometry'],enu))],True)

    # Candidate zone references lie ON mapped axis, not curbside boarding positions.
    stops=[('S1','Западный вход', '12716156195','Северная/южная стороны и проход через столбики требуют обмера'),
           ('S2','Корпус 3','6775178247','Подход к корпусу 3 с северной стороны; обратное направление требует отдельной точки'),
           ('S3','Корпуса 2 и 24','663604816','Южные подходы к корпусам 2/24; посадочные точки ещё не определены'),
           ('S4','Подходы к корпусам 23/26','5888917076','Северные подходы; разворот не подтверждён'),
           ('S5','Студгородок — следующий этап','8006259868','Подход к общежитию 3 и далее к 4/5; точка на оси лишь ориентир зоны')]
    plans=[]
    for sid,name,nid,note in stops:
        plans.append({'type':'Feature','id':sid,'properties':{'name':name,'evidence':'proposal_requires_survey','phase':1 if sid!='S5' else 2,'reference_osm_node':int(nid),'reference_role':'zone_locator_on_axis_NOT_boarding_point','extent_m':None,'boarding_lonlat':None,'pedestrian_clearance_m':None,'turn_feasibility':'unknown','note':note},'geometry':{'type':'Point','coordinates':coord(ns[nid])}})
    mainnodes=[n.get('ref') for n in ws['110775114'].findall('nd')]; split=mainnodes.index('5888917076')
    line1=coords(ws['1373385600'])+coords(ws['110775114'])[:split+1]
    line2=coords(ws['110775114'])[split:]+coords(ws['686456194'])[1:]+coords(ws['623580786'])[1:]
    for name,cc,phase in [('Четыре зоны: концепция туда/обратно',line1,1),('Продолжение территории и будущей трассы',line2,2)]:
        plans.append({'type':'Feature','id':'route-phase-'+str(phase),'properties':{'name':name,'phase':phase,'evidence':'proposal_following_mapped_axis','vehicle_access':'unconfirmed','physical_width_m':None,'not_a_drivable_surface':True},'geometry':{'type':'LineString','coordinates':cc}})
    for tid,nid,note in [('T1','12716156195','Западная зона: столбики; выезд на Тимирязевский проезд не принят как разворот'),('T4','5888917076','Узел у подходов 23/26: только место обследования, площадка не подтверждена')]:
        plans.append({'type':'Feature','id':tid,'properties':{'name':'Кандидат обследования разворота '+tid,'evidence':'unverified_no_turn_surface','note':note,'clear_space_m':None,'swept_path_fits':None},'geometry':{'type':'Point','coordinates':coord(ns[nid])}})
    save('proposals',plans);save('proposals',[dict(f,geometry=mapped(f['geometry'],enu)) for f in plans],True)

    # Enumerate real mapped road-network detours between alley nodes around S4.
    allowed={'service','unclassified','residential','living_street','pedestrian'}
    graph=collections.defaultdict(list)
    for w in ws.values():
        t=tags(w)
        if t.get('highway') not in allowed or w.get('id')=='110775114' or t.get('area')=='yes':continue
        nn=[n.get('ref') for n in w.findall('nd')]
        for a,b in zip(nn,nn[1:]):
            d=math.dist(enu(coord(ns[a])),enu(coord(ns[b])))
            if t.get('oneway')!='-1':graph[a].append((b,d,w.get('id')))
            if t.get('oneway') not in ['yes','1','true']:graph[b].append((a,d,w.get('id')))
    def path(start,end):
        heap=[(0,start,[],[start])];seen=set()
        while heap:
            d,a,ww,nn=heapq.heappop(heap)
            if a in seen:continue
            seen.add(a)
            if a==end:return d,ww,nn
            if d>2000:continue
            for b,dd,wid in graph[a]:heapq.heappush(heap,(d+dd,b,ww+[wid],nn+[b]))
    detours=[]
    for a in mainnodes[:13]:
        for b in mainnodes[:18]:
            if a==b:continue
            pp=path(a,b)
            if pp:
                d,ww,nn=pp; wayids=list(dict.fromkeys(ww))
                barriers=[{'node':n,'tags':tags(ns[n])} for n in nn if tags(ns[n]).get('barrier')]
                detours.append({'from_node':a,'to_node':b,'length_m':d,'way_ids':wayids,'node_ids':nn,'barriers':barriers,'way_tags':{w:tags(ws[w]) for w in wayids},'status':'topology_only_not_vehicle_approved'})
    (OUT/'detour_audit.json').write_text(json.dumps(detours,ensure_ascii=False,indent=2),'utf-8')
    loop_features=[]
    for candidate in detours:
        if candidate['from_node']=='7837513116' and candidate['to_node']=='8361963706':
            nn=candidate['node_ids']+['7837513116']
            restrictions=[{'id':int(rel.get('id')),'tags':tags(rel),'members':[m.attrib for m in rel.findall('member')]} for rel in r.findall('relation') if tags(rel).get('type')=='restriction' and any(m.get('type')=='way' and m.get('ref') in candidate['way_ids']+['110775114'] for m in rel.findall('member'))]
            loop_features.append({'type':'Feature','id':'K1','properties':{'name':'К1: служебная петля — доступ не подтверждён','evidence':'mapped_network_candidate_BLOCKED_BY_PRIVATE_ACCESS','way_ids':candidate['way_ids']+['110775114'],'length_m_including_alley':candidate['length_m']+math.dist(enu(coord(ns['7837513116'])),enu(coord(ns['8361963706']))),'barriers':candidate['barriers'],'restrictions_in_raw':restrictions,'access_status':'private on ways 839891722 and 900013388; gates/lift_gate; NOT approved','swept_path_fits':None},'geometry':{'type':'LineString','coordinates':[coord(ns[n]) for n in nn]}})
    save('candidate_loops',loop_features)
    save('candidate_loops',[dict(f,geometry=mapped(f['geometry'],enu)) for f in loop_features],True)
    connections=[]
    for n in mainnodes[:13]:
        connecting=[{'way_id':int(w.get('id')),'tags':tags(w)} for w in ws.values() if w.get('id')!='110775114' and tags(w).get('highway') and any(nd.get('ref')==n for nd in w.findall('nd'))]
        if connecting:connections.append({'alley_node':int(n),'lonlat':coord(ns[n]),'connected_ways':connecting})
    (OUT/'alley_connections.json').write_text(json.dumps(connections,ensure_ascii=False,indent=2),'utf-8')
    (OUT/'conversion_issues.json').write_text(json.dumps(issues,ensure_ascii=False,indent=2),'utf-8')
    area=abs(sum(a[0]*b[1]-b[0]*a[1] for a,b in zip(list(map(enu,boundary)),list(map(enu,boundary[1:])))))/2
    summary={'features_by_category':dict(collections.Counter(f['properties']['category'] for f in selected)), 'boundary_area_m2':area,'boundary_vertices_lonlat':boundary,
             'boundary_crossing_buildings':[{'id':f['id'],'tags':f['properties']['tags'],'bbox':[min(p[k] for p in walkcoords(f['geometry'])) for k in [0,1]]+[max(p[k] for p in walkcoords(f['geometry'])) for k in [0,1]]} for f in selected if f['properties']['category']=='buildings' and not all(inside(p,boundary) for p in walkcoords(f['geometry']))],
             'axis_segments':[{'way_id':int(w),'version':ws[w].get('version'),'timestamp':ws[w].get('timestamp'),'tags':tags(ws[w]),'length_m':sum(math.dist(enu(a),enu(b)) for a,b in zip(coords(ws[w]),coords(ws[w])[1:])),'ends_lonlat':[coords(ws[w])[0],coords(ws[w])[-1]]} for w in ['1373385600','110775114','686456194','623580786']],
             'stops':[{'id':f['id'],'lonlat':f['geometry']['coordinates'],'enu_m':enu(f['geometry']['coordinates']),'name':f['properties']['name']} for f in plans[:5]],
             'mapped_detours_count':len(detours),'anchors':anchors}
    (OUT/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),'utf-8')
    (OUT/'crs.json').write_text(json.dumps({'source':'EPSG:4326 lon,lat; h=0 for 2D calculation only','metric':'WGS84 ellipsoid ECEF -> local tangent ENU','origin_lon_lat_h':ORIGIN,'semi_major_axis_m':A,'eccentricity_squared':E2,'X':'East','Y':'North','Z':'Up','height_data':'ABSENT; h=0 is computational, not site elevation','scale':'1 unit = 1 metre; no Web Mercator scale','projected_file_extension':'.enu.json; GeoJSON files remain WGS84'},indent=2),'utf-8')
    print(json.dumps({k:v for k,v in summary.items() if k!='boundary_vertices_lonlat'},ensure_ascii=False,indent=2))

if __name__ == '__main__':
    main()
