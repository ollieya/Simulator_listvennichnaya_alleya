"""Метрическая фактура кирпича на подтверждённых красных корпусах 2 и 3."""
import math

def build(root,Mesh,add,G,bgeom,cfg,oriented,write,link=None,stats=None):
    records=[]
    for fid,name,source in [('way/32791874','corpus3','Commons Moscow - Listvenichnaya 3 - 2024-04-20.jpg; IMG_6013 01:05'),('way/32791585','corpus2','reference_sasin_corpus2.jpg; IMG_6013 01:34.967')]:
        mesh=Mesh();uv=[];height=cfg['building_heights'][fid]['value']
        original='building_'+fid.replace('/','_');roof_color=(.56,.30,.23,1)
        if link is not None:
            visual=link.find("visual[@name='"+original+"']")
            if visual is not None:
                diffuse=visual.findtext('material/diffuse')
                if diffuse:roof_color=tuple(map(float,diffuse.split()))
                link.remove(visual)
            if stats is not None:
                for record in stats:
                    if record['name']==original:record.update(triangles=0,same_visual_collision_mesh=False,visual_replaced_by='observed_brick_'+name)
        for poly in bgeom[fid].polygons():
            for ri,raw in enumerate(poly):
                ring=oriented(raw,ri==0);along=0
                for a,b in zip(ring,ring[1:]):
                    length=math.dist(a,b);nx,ny=(b[1]-a[1])/length,-(b[0]-a[0])/length
                    aa=a;bb=b
                    mesh.quad([*aa,0],[*bb,0],[*bb,height],[*aa,height])
                    u0,u1=along/2,(along+length)/2;v=height/2
                    uv.extend([[u0,0],[u1,0],[u1,v],[u0,0],[u1,v],[u0,v]]);along+=length
        add('observed_brick_'+name,mesh,(.56,.30,.23,1),False,texture_uv=uv,shadows=False)
        roof=Mesh();roof.surface(bgeom[fid],height);add('brick_body_roof_'+name,roof,roof_color,False)
        records.append({'building':fid,'source':source,'material':'Красный кирпич подтверждён фотографиями; размер кирпича, тон и старение текстуры оценочные','texture_tile_m':2,'collision_changed':False,'facade_openings_changed':False})
    write(root/'docs/brick_facades_audit.json',records)
