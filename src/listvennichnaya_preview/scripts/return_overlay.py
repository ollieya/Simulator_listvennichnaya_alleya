import json,math
def build(root,Mesh,add,G,furniture):
    route=json.loads((root/'data/project_route.enu.json').read_text());cfg=json.loads((root/'data/proposed_meshes.json').read_text());pads=Mesh();trace=Mesh();arrows=Mesh()
    for item in cfg['meshes']:
        shape=G.merge(G.polygon([ring if ring[0]==ring[-1] else ring+[ring[0]]]) for ring in item['rings_enu'])
        islands=G.merge(G.point(p['xy']).buffer(.45,6) for p in furniture if p.get('kind')=='tree' and not p.get('status','').startswith('omitted'))
        shape=shape.diff(islands)
        pads.surface(shape,.028)
    extra=json.loads((root/'data/clearance_extra.json').read_text())
    for rings in extra['polygons']:pads.surface(G.polygon(rings),.029)
    corridor=Mesh()
    for rings in json.loads((root/'data/static_swept_corridor.json').read_text())['polygons']:corridor.surface(G.polygon(rings),.042,tile=4)
    add('STATIC_swept_vehicle_corridor',corridor,(.12,.56,.72,.38),False,shadows=False)
    points=route['route_enu']
    for p,q in zip(points,points[1:]):
        length=math.dist(p,q)
        if length<1e-8:continue
        nx,ny=-(q[1]-p[1])/length*.1,(q[0]-p[0])/length*.1
        trace.quad([p[0]+nx,p[1]+ny,.15],[q[0]+nx,q[1]+ny,.15],[q[0]-nx,q[1]-ny,.15],[p[0]-nx,p[1]-ny,.15])
    for i in range(30,len(points)-1,150):
        p,q=points[i],points[i+1];yaw=math.atan2(q[1]-p[1],q[0]-p[0]);c,s=math.cos(yaw),math.sin(yaw)
        def xy(u,v):return [p[0]+u*c-v*s,p[1]+u*s+v*c,.16]
        arrows.tri(xy(1.1,0),xy(-.7,.5),xy(-.7,-.5))
    add('PROPOSED_turnaround_works',pads,(.58,.40,.19,1),False,shadows=False)
    add('proposed_return_path',trace,(.18,.61,.66,1),False,shadows=False);add('return_direction_arrows',arrows,(.85,.73,.3,1),False,shadows=False)
