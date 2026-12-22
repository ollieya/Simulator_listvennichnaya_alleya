"""Дальние объёмные варианты существующих spatial-пакетов растительности.

Положение/высоты берутся из принятых аудитов. Это ручной visual LOD для
переключения GUI-плагином по расстоянию камеры, не изменение физики и не
плоская крона. Каждый пакет имеет два материала: древесина и хвоя/листва.
"""
import hashlib
import json
import math
import random
import xml.etree.ElementTree as ET
from vegetation_assets import path,limb

SCOPE='listvennichnaya_preview_environment::site::'


def seed_for(source,p):
    return int.from_bytes(hashlib.sha256((source+':'+','.join('%.3f'%v for v in p)).encode()).digest()[:4],'big')


def spray(mesh,center,length,width,height,yaw,seed,ceiling):
    """Небольшой асимметричный ветвевой кластер: 16 граней, не шар кроны."""
    rng=random.Random(seed);c,s=math.cos(yaw),math.sin(yaw)
    def at(u,v,z):return [center[0]+u*c-v*s,center[1]+u*s+v*c,max(.03,min(ceiling,center[2]+z))]
    ring=[]
    for j in range(8):
        angle=j*math.tau/8+rng.uniform(-.12,.12);r=rng.uniform(.65,1.15)
        ring.append(at(math.cos(angle)*length*r,math.sin(angle)*width*r,height*rng.uniform(-.32,.27)))
    top=at(length*rng.uniform(-.26,.26),width*rng.uniform(-.2,.2),height*rng.uniform(.64,1))
    bottom=at(length*rng.uniform(-.25,.25),width*rng.uniform(-.2,.2),-height*rng.uniform(.58,.93))
    for j in range(8):
        mesh.tri(ring[j],ring[(j+1)%8],top)
        mesh.tri(ring[(j+1)%8],ring[j],bottom)


def avenue_tree(stems,leaves,t):
    x,y=t['xy'];h=t['height_m'];radius=t['crown_radius_m'];seed=seed_for(t['source'],t['xy'])
    rng=random.Random(seed);phase=rng.uniform(0,math.tau)
    lean=rng.uniform(.18,.72);az=rng.uniform(0,math.tau)
    bend=rng.uniform(.04,.20);bend_az=az+rng.uniform(.8,2.1)
    trunk_radius=t.get('trunk_radius_m',.26)
    def trunk(level):
        return [x+math.cos(az)*lean*level**1.45+math.cos(bend_az)*bend*math.sin(math.pi*level),
                y+math.sin(az)*lean*level**1.45+math.sin(bend_az)*bend*math.sin(math.pi*level),h*level]
    ts=[0,.03,.20,.48,.74,1]
    path(stems,[trunk(z) for z in ts],[trunk_radius*(1-z*.965)*(1+.23*math.exp(-z*48)) for z in ts],6,phase=phase)
    bottom=t.get('branching_start_m',h*.3)/h
    count=13+seed%4;levels=sorted(rng.uniform(bottom,.95) for _ in range(count))
    for j,z in enumerate(levels):
        angle=phase+j*2.399963+rng.uniform(-.42,.42)
        reach=radius*max(.06,1-(z-.2)/.82)**.65*rng.uniform(.72,1.14)
        start=trunk(z);mid=[start[0]+math.cos(angle)*reach*.48,start[1]+math.sin(angle)*reach*.48,start[2]-.16]
        end=[start[0]+math.cos(angle+.05)*reach,start[1]+math.sin(angle+.05)*reach,start[2]-rng.uniform(.1,.45)]
        path(stems,[start,mid,end],[.027*(1-z*.4),.011,.002],3,phase=angle)
        if (j+seed)%7==0:continue
        for side in [-1,1]:
            u=.45 if side<0 else .85
            center=[start[k]+(end[k]-start[k])*u for k in range(3)]
            heading=angle+side*.5
            center[0]+=math.cos(heading)*reach*.12;center[1]+=math.sin(heading)*reach*.12
            spray(leaves,center,max(.25,reach*.32),rng.uniform(.12,.25),rng.uniform(.14,.28),heading,seed+j*7+side,h-.015)
    for j in range(2):
        z=bottom*rng.uniform(.5,.85);a=trunk(z);angle=phase+j*2.3
        b=[a[0]+math.cos(angle)*radius*.25,a[1]+math.sin(angle)*radius*.25,a[2]-.15]
        limb(stems,a,b,.012,.002,3)


def woodland_tree(stems,leaves,t):
    x,y=t['xy'];h=t['height_m'];r=t['radius_m']
    seed=int.from_bytes(hashlib.sha256(t['id'].encode()).digest()[:4],'big');rng=random.Random(seed)
    phase=rng.uniform(0,math.tau);lean=[rng.uniform(-.4,.4),rng.uniform(-.4,.4)]
    def trunk(z):return [x+lean[0]*z,y+lean[1]*z,h*z]
    path(stems,[trunk(z) for z in [0,.38,.72,1]],[(.16+h*.006)*(1-.94*z) for z in [0,.38,.72,1]],4,phase=phase)
    for j in range(5):
        angle=phase+j*2.399963+rng.uniform(-.3,.3);level=rng.uniform(.35,.68)
        a=trunk(level);reach=r*rng.uniform(.60,1.0)
        end=[x+math.cos(angle)*reach,y+math.sin(angle)*reach,h*min(.92,level+rng.uniform(.16,.27))]
        limb(stems,a,end,.034,.003,3)
        spray(leaves,end,r*rng.uniform(.34,.52),r*rng.uniform(.25,.42),h*rng.uniform(.065,.105),angle,seed+j,h)


def build(root,Mesh,add,write):
    avenue=json.loads((root/'docs/avenue_trees_audit.json').read_text())['trees']
    woods=json.loads((root/'docs/campus_population_audit.json').read_text())['trees']
    packets={}
    for kind,trees,size in [('avenue',avenue,70),('woodland',woods,120)]:
        for t in trees:
            x,y=t['xy'];key=(kind,math.floor(x/size),math.floor(y/size))
            packets.setdefault(key,[]).append(t)
    groups=[];costs=[]
    sdf=root/'models/listvennichnaya_preview_environment/model.sdf'
    available={v.attrib['name'] for v in ET.parse(sdf).findall('.//visual')} if sdf.exists() else set()
    missing=[]
    for (kind,ix,iy),trees in sorted(packets.items()):
        stems=Mesh();leaves=Mesh();per_tree=[]
        for t in trees:
            before=len(stems.v)+len(leaves.v)
            (avenue_tree if kind=='avenue' else woodland_tree)(stems,leaves,t)
            per_tree.append((len(stems.v)+len(leaves.v)-before)//3)
        suffix=f'_{ix}_{iy}'
        if kind=='avenue':
            high=['avenue_larch_stems'+suffix]+['avenue_larch_needles_'+str(i)+suffix for i in range(3)]
            wood_color=(.28,.255,.21,1);leaf_color=(.52,.43,.22,1)
        else:
            high=['campus_woodland_stems'+suffix]+['campus_woodland_crowns_'+str(i)+suffix for i in range(3)]
            wood_color=(.27,.235,.18,1);leaf_color=(.38,.33,.16,1)
        low=['lod_'+kind+'_stems'+suffix,'lod_'+kind+'_foliage'+suffix]
        add(low[0],stems,wood_color,False,shadows=False)
        add(low[1],leaves,leaf_color,False,shadows=False)
        center=[sum(t['xy'][0] for t in trees)/len(trees),sum(t['xy'][1] for t in trees)/len(trees),sum(t['height_m'] for t in trees)/len(trees)*.5]
        groups.append({'id':kind+suffix,'center':center,'switch_distance':200,
                       'high':[SCOPE+n for n in high],'low':[SCOPE+n for n in low]})
        if available:missing.extend(n for n in high if n not in available)
        costs.append({'group':kind+suffix,'kind':kind,'trees':len(trees),'stem_triangles':len(stems.v)//3,
                      'foliage_triangles':len(leaves.v)//3,'per_tree_min':min(per_tree),'per_tree_max':max(per_tree),
                      'xy':[t['xy'] for t in trees],'height_m':[t['height_m'] for t in trees]})
    write(root/'docs/vegetation_lod.json',{
        'method':'Distance-switched paired spatial visual batches; high geometry unchanged; low tapered stems and irregular volumetric compound leaf/needle sprays; no crown billboards or alpha',
        'groups':groups,'costs':costs,'physical_geometry_changed':False,'accepted_base_positions_and_heights_preserved':True,
        'high_visuals_missing_from_previous_sdf':missing,'default_low_visible':False,
        'low_total_triangles':sum(c['stem_triangles']+c['foliage_triangles'] for c in costs)})
    return groups
