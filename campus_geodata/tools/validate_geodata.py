from pathlib import Path
import json,math,csv,hashlib,tarfile,xml.etree.ElementTree as ET
from build_geodata import enu,lonlat,inside,walkcoords
from geos_existing import polygon,valid,destroy

ROOT=Path(__file__).resolve().parents[1];D=ROOT/'derived'; checks={}
existing=json.loads((D/'existing.geojson').read_text())['features']
boundary=json.loads((D/'boundary.geojson').read_text())['features'][0]['geometry']['coordinates'][0]
plans=json.loads((D/'proposals.geojson').read_text())['features']
loops=json.loads((D/'candidate_loops.geojson').read_text())['features']
raw=ET.parse(ROOT/'raw/corridor_context.osm').getroot()
nodes={n.get('id'):n for n in raw.findall('node')}
ways={w.get('id'):w for w in raw.findall('way')}
node_xy=lambda n:[float(nodes[n].get('lon')),float(nodes[n].get('lat'))]
assert len({f['id'] for f in existing})==len(existing)
for f in existing:
    if f['properties']['osm_type']=='way':
        cc=[node_xy(n.get('ref')) for n in ways[str(f['properties']['osm_id'])].findall('nd')]
        assert f['geometry']['coordinates']==( [cc] if f['geometry']['type']=='Polygon' else cc)
checks['osm_way_coordinates_unmodified']=True
checks['feature_ids_unique']=True
for f in existing:
    if f['geometry']['type'] in ['Polygon','MultiPolygon']:
        polys=[f['geometry']['coordinates']] if f['geometry']['type']=='Polygon' else f['geometry']['coordinates']
        for rings in polys:
            assert all(r[0]==r[-1] and len(r)>=4 for r in rings)
            # Check exterior validity independently; originals never silently repaired.
            g=polygon([enu(p) for p in rings[0]]);assert valid(g);destroy(g)
    if f['properties']['category']=='buildings' and f['geometry']['type']!='Point':
        assert all(inside(p,boundary) for p in walkcoords(f['geometry'])),f['id']
    assert f['properties']['width_m'] is None
checks['polygon_rings_closed_and_exteriors_valid']=True
checks['all_selected_buildings_whole_inside_boundary']=True
checks['no_inferred_widths']=True
for f in plans:
    if f['id'].startswith('S'):
        assert f['geometry']['coordinates']==node_xy(str(f['properties']['reference_osm_node']))
        assert f['properties']['boarding_lonlat'] is None and f['properties']['extent_m'] is None
checks['candidate_stops_are_axis_references_not_boarding_points']=True
axis=[ways[w] for w in ['1373385600','110775114','686456194','623580786']]
assert all(a.findall('nd')[-1].get('ref')==b.findall('nd')[0].get('ref') for a,b in zip(axis,axis[1:]))
checks['four_axis_segments_connected_by_osm_node_ids']=True
for f in loops:
    assert f['geometry']['coordinates'][0]==f['geometry']['coordinates'][-1]
    assert f['properties']['swept_path_fits'] is None
    assert len(f['properties']['barriers'])==3
checks['K1_closed_topology_but_not_approved']=True
checks['K1_turn_restrictions_in_raw']=loops[0]['properties']['restrictions_in_raw'] if loops else None
res=max(math.dist(enu(p),enu(lonlat(enu(p)))) for f in existing for p in walkcoords(f['geometry']))
checks['maximum_enu_roundtrip_residual_m']=res
assert res<.001
v=json.loads((D/'vehicle_envelope.json').read_text())
assert abs(v['front_joint_angles_rad']['left']-.55)<1e-10
assert v['front_joint_angles_rad']['right']<.55
checks['ackermann_inner_joint_limit_respected']=True
checks['continuous_sweep_site_fit_not_claimed']=v['site_feasibility'] is None
manifest=json.loads((ROOT/'raw/manifest.json').read_text())
for row in manifest:
    if 'sha256' in row:
        assert hashlib.sha256((ROOT/'raw'/row['file']).read_bytes()).hexdigest()==row['sha256']
checks['downloaded_source_sha256_valid']=True
expected={line.split('  ',1)[1].strip():line.split('  ',1)[0] for line in (ROOT/'preservation/source_before.sha256').read_text().splitlines()}
with tarfile.open(ROOT/'preservation/vdnkh_sim_before_campus.tar.gz') as t:
    archived={m.name:hashlib.sha256(t.extractfile(m).read()).hexdigest() for m in t.getmembers() if m.isfile()}
assert archived==expected
checks['backup_contains_all_original_files_with_matching_hashes']=len(archived)
with (D/'boundary_vertices.csv').open('w',encoding='utf-8-sig',newline='') as o:
    writer=csv.writer(o);writer.writerow(['vertex','latitude_deg','longitude_deg','east_m','north_m','role'])
    for i,p in enumerate(boundary):writer.writerow([i+1,p[1],p[0],*enu(p),'planning_coverage_not_physical_edge'])
ident=[('Корпус 2','way/32791585','Лиственничная аллея, 4','official_addresses.html'),
       ('Корпус 3','way/32791874','Лиственничная аллея, 3','official_addresses.html'),
       ('Корпус 24','way/32791586','Лиственничная аллея, 6','campus_identification.png'),
       ('Корпус 23','way/32791837','Лиственничная аллея, 7 с2','official_addresses.html;campus_identification.png'),
       ('Корпус 26','way/32791835','Лиственничная аллея, 7','official_addresses.html;campus_identification.png'),
       ('Корпус 25','way/32791294','Лиственничная аллея, 16А к2','official_addresses.html;campus_identification.png'),
       ('Общежитие 3','way/27874463','Лиственничная аллея, 16','dormitories.html;campus_identification.png'),
       ('Общежитие 4','way/32791292','Лиственничная аллея, 16А к4','dormitories.html;campus_identification.png'),
       ('Общежитие 5','way/32791293','Лиственничная аллея, 16А к3','dormitories.html;campus_identification.png')]
with (D/'object_identification.csv').open('w',encoding='utf-8-sig',newline='') as o:
    writer=csv.writer(o);writer.writerow(['name','osm_feature','address','official_source_in_raw','confidence'])
    for row in ident:writer.writerow([*row,'address_and_scheme_match_not_field_verified'])
with (D/'stops.csv').open('w',encoding='utf-8-sig',newline='') as o:
    writer=csv.writer(o);writer.writerow(['id','name','latitude_deg','longitude_deg','east_m','north_m','status'])
    for f in plans[:5]:
        p=f['geometry']['coordinates'];writer.writerow([f['id'],f['properties']['name'],p[1],p[0],*enu(p),'zone_reference_NOT_boarding_coordinate'])
with (D/'source_objects.csv').open('w',encoding='utf-8-sig',newline='') as o:
    writer=csv.writer(o);writer.writerow(['feature','category','version','timestamp','source_url','tags_json'])
    for f in existing:
        p=f['properties'];writer.writerow([f['id'],p['category'],p['osm_version'],p['osm_timestamp'],p['source_url'],json.dumps(p['tags'],ensure_ascii=False)])
(ROOT/'evidence/validation.json').write_text(json.dumps(checks,ensure_ascii=False,indent=2),'utf-8')
print(json.dumps(checks,ensure_ascii=False,indent=2))
