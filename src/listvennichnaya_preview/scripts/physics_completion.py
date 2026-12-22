"""Lightweight static collision envelopes matching the completed architecture.

Source footprints and vehicle packages are never edited. Glass remains closed;
window recesses/frames are deliberately simplified. Roof triangles and small
modern entrance assemblies come from the actual displayed meshes, avoiding a
second guessed roof or portico. All dimensions retain their source uncertainty.
"""
import copy
import json
import math
import xml.etree.ElementTree as ET
import numpy as np

NS = {'c': 'http://www.collada.org/2005/11/COLLADASchema'}


def build(root, Mesh, G, bgeom, oriented, link, write):
    from generate_preview import sub
    from architectural_completion import Edge, read_mesh
    model = root/'models/listvennichnaya_preview_environment'
    config = json.loads((root/'config/architectural_completion.json').read_text('utf-8-sig'))
    entries = json.loads((root/'config/environment_details.json').read_text('utf-8-sig'))['entrances']
    modern = json.loads((root/'config/modern_entrances.json').read_text('utf-8-sig'))
    records = []
    for node in list(link.findall('collision')):
        if node.attrib['name'].startswith('physics_detail_'):
            link.remove(node)

    def install(name, mesh, original=None, source=None):
        if not mesh.v:
            return
        filename = 'physics_' + name + '.dae'
        mesh.save(model/'meshes'/filename)
        node = next((c for c in link.findall('collision') if c.attrib['name'] == original), None) if original else None
        if node is None:
            node = sub(link, 'collision', name='physics_detail_' + name)
            sub(sub(sub(node, 'geometry'), 'mesh'), 'uri', '')
            # Use the established environment's static contact settings.
            node.append(copy.deepcopy(link.find('collision/surface')))
        old_uri = node.findtext('geometry/mesh/uri')
        node.find('geometry/mesh/uri').text = 'model://' + model.name + '/meshes/' + filename
        records.append(dict(name=node.attrib['name'], triangles=len(mesh.v)//3, uri=node.findtext('geometry/mesh/uri'), previous_uri=old_uri, source=source))

    for fid, spec in config['buildings'].items():
        if fid not in bgeom:
            continue
        geom = bgeom[fid]; ring = oriented(geom.polygons()[0][0])
        edges = [Edge(a, b) for a, b in zip(ring, ring[1:])]
        for hole in geom.polygons()[0][1:]:
            hr=oriented(hole,False);edges.extend(Edge(a,b) for a,b in zip(hr,hr[1:]))
        mesh = Mesh(); base = spec['height_m']
        # All windows are sealed static surfaces. The modern portico is an open
        # recess only below its ceiling; no obsolete facade plane may remain.
        for index, edge in enumerate(edges):
            bottom = modern['ceiling_z_m'] if fid == modern['building'] and index in modern['front_edges'] else 0
            mesh.quad(edge.p(0, bottom), edge.p(edge.length, bottom), edge.p(edge.length, base), edge.p(0, base))
        upper_parts = []
        if spec.get('upper_plan'):
            plan = spec['upper_plan']; a, b = ring[plan['outer_edge']:plan['outer_edge']+2]
            length = math.dist(a, b); nx, ny = -(b[1]-a[1])/length, (b[0]-a[0])/length
            width = (ring[plan['width_vertex']][0]-a[0])*nx + (ring[plan['width_vertex']][1]-a[1])*ny
            upper_parts.append(G.polygon([[a,b,[b[0]+nx*width,b[1]+ny*width],[a[0]+nx*width,a[1]+ny*width],a]]).inter(geom))
        elif spec.get('upper_edges'):
            strips = G.merge(G.load({'type':'LineString','coordinates':[ring[k],ring[k+1]]}).buffer(spec['upper_depth_m']) for k in spec['upper_edges'])
            upper_parts.append(geom.inter(strips))
        for curve in spec.get('curves', []):
            if curve.get('height_m', base) > base:
                coords = [ring[k] for k in curve['edges']] + [ring[curve['edges'][-1]+1]]
                upper_parts.append(G.polygon([coords+[coords[0]]]).inter(geom))
        if upper_parts:
            upper = G.merge(upper_parts)
            top = spec.get('upper_height_m', max(c.get('height_m',base) for c in spec.get('curves',[])))
            mesh.walls(upper, base, top)
        visual = next(v for v in link.findall('visual') if v.attrib['name'] == 'completed_architecture_' + spec['name'])
        visual_path = model / visual.findtext('geometry/mesh/uri').split('/'+model.name+'/',1)[1]
        displayed = read_mesh(visual_path, Mesh)
        # Keep actual upward-facing roof and cornice triangles only. Tiny window
        # surfaces and the 300k-triangle facade atlas never enter collision meshes.
        roof_triangles = 0
        for i in range(0, len(displayed.v), 3):
            tri = displayed.v[i:i+3]
            cross = np.cross(np.subtract(tri[1],tri[0]), np.subtract(tri[2],tri[0]))
            if min(p[2] for p in tri) >= base-.15 and cross[2] > 1e-8:
                mesh.tri(*tri); roof_triangles += 1
        install('building_'+fid.replace('/','_'), mesh, 'building_'+fid.replace('/','_'), dict(building=fid, architectural_source=config['sources'][spec['source']], roof_triangles_from_visual=roof_triangles, base_footprint_unchanged=True, estimated_dimensions=True))
        details = Mesh()
        for bay in spec.get('stair_bays', []):
            edge = edges[bay['edge']]; center = edge.length*bay['fraction']; r = bay['radius_m']
            # Same 20 segments as the visible stairwell, including its roof.
            pts = [edge.p(center-r*math.cos(j*math.pi/20),0,r*math.sin(j*math.pi/20))[:2] for j in range(21)]
            for a,b in zip(pts,pts[1:]):
                details.quad([*a,0],[*b,0],[*b,bay['height_m']],[*a,bay['height_m']])
            details.surface(G.polygon([pts+[pts[0]]]),bay['height_m']+.02)
        for entry in entries:
            if entry['building'] != fid or fid == modern['building']:
                continue
            entry = dict(entry, **spec.get('entrance_override', {}))
            edge = edges[entry['outer_edge']]; s = edge.length*entry['edge_fraction']
            z = entry['landing_height_m']; h = entry['door_height_m']; d = entry['canopy_depth_m']
            p = edge.p(s,z+h+.2,d/2)
            details.box(*p,entry['canopy_width_m'],d,.10,edge.yaw)
            if spec['name'] in ['corpus24','corpus26']:
                count = entry.get('step_count',3); tread = .30 if count>4 else .38
                for k in range(count):
                    d = (count-k)*tread; p = edge.p(s,.12,d/2+.1)
                    details.box(*p,entry['door_width_m']+.65,d,(z-.12)*(k+1)/count,edge.yaw)
                # Connect the flight to the door; the old visual left a 10cm slit.
                p = edge.p(s,.12,.05)
                details.box(*p,entry['door_width_m']+.65,.1,z-.12,edge.yaw)
        if spec['name']=='corpus3':
            edge=edges[3]
            for s in [2-.8-.24,2+.8+.24]:
                p=edge.p(s,.12,1.05);details.cylinder(p[0],p[1],.12,.11,2.58,10)
            p=edge.p(2,2.67,.65);details.box(*p,3,1.5,.14,edge.yaw)
        if spec['name']=='corpus2':
            edge=edges[1];s=edge.length*.72;p=edge.p(s,.1,.65)
            details.box(*p,1.3,1.15,.85,edge.yaw)
            details.quad(edge.p(s-.72,.95,.1),edge.p(s+.72,.95,.1),edge.p(s+.72,.45,1.30),edge.p(s-.72,.45,1.30))
        if 'balcony_edge' in spec:
            edge=edges[spec['balcony_edge']];s=edge.length*spec['balcony_t']
            for z in spec['balcony_floor_z_m']:
                p=edge.p(s,z,.52);details.box(*p,3,1.15,.16,edge.yaw)
        install(spec['name']+'_attachments', details, source=dict(building=fid, source='existing visible architectural configuration', estimated_dimensions=True, railings_simplified=True))

    # These assemblies are already small, so use the exact displayed triangles.
    for name in ['modern26_granite','modern26_ceiling','modern26_reveals','modern26_glazing','modern26_paving','terrain_visual_repairs']:
        visual = next((v for v in link.findall('visual') if v.attrib['name']==name),None)
        if visual is None:
            continue
        path = model/visual.findtext('geometry/mesh/uri').split('/'+model.name+'/',1)[1]
        install(name,read_mesh(path,Mesh),source=dict(visual=name,dimensions='identical to displayed mesh; original estimate status unchanged'))
    result = dict(status='static collision alignment, not a new geographical survey', replaced_buildings=len(config['buildings']), collision_records=records, triangles=sum(r['triangles'] for r in records), source_footprints_changed=False, vehicle_changed=False, window_recess_simplification_m=.20, limitations=['Windows/glass sealed; frames, fine railings and downpipes simplified','Unsurveyed heights, tree positions and flat datum retain previous uncertainty','Distant context remains visual-only and outside the validated operating area'])
    write(root/'docs/physics_completion_audit.json',result)
    return result
