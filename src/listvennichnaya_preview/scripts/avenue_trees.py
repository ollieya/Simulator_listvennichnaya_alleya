"""Объёмные индивидуальные лиственницы в сохранённых координатах ENU.

Морфология оценочная по пользовательскому видео, а не обмер каждого растения.
Нерегулярность касается формы, а не сохранённой точки основания и коллизии.
"""
import hashlib
import math
import random
from vegetation_assets import limb, path, mix, needle_shoot, needle_tuft


def tuft(mesh,p,yaw,length,width,drop):
    needle_tuft(mesh,p,yaw,length,max(.025,width),drop,int(abs(p[0]*193+p[1]*71+p[2]*37)))


def larch(stems,foliage,x,y,height,radius,seed,quality='standard',extra_leaves=None):
    stem_begin=len(stems.v);foliage_begin=sum(len(mesh.v) for mesh in foliage)
    rng=random.Random(seed);phase=rng.uniform(0,math.tau);variant=seed%16;habit=variant%4
    lean=rng.uniform(.18,.72);lean_yaw=rng.uniform(0,math.tau)
    bend=rng.uniform(.04,.20);bend_yaw=lean_yaw+rng.uniform(.8,2.1)
    trunk_radius=rng.uniform(.22,.31)*min(1,height/18)
    def trunk(t):
        return [x+math.cos(lean_yaw)*lean*t**1.45+math.cos(bend_yaw)*bend*math.sin(math.pi*t),
                y+math.sin(lean_yaw)*lean*t**1.45+math.sin(bend_yaw)*bend*math.sin(math.pi*t),height*t]
    levels=[0,.018,.065,.16,.29,.45,.61,.77,.9,1]
    radii=[trunk_radius*(1-t*.965)*(1+.23*math.exp(-t*48)) for t in levels]
    path(stems,[trunk(t) for t in levels],radii,9,phase=phase,roughness=.045)
    bottom=rng.uniform(.10,.24) if height<13 else rng.uniform(.24,.43)
    count=(33 if quality=='maximum' else 26)+seed%9
    # Independent attachment heights break the former identical radial tiers.
    heights=sorted(bottom+(.96-bottom)*rng.random()**.88 for _ in range(count))
    wind=phase+rng.uniform(-1,1);dry_count=0;secondary_count=0;tertiary_count=0
    for j,level in enumerate(heights):
        angle=phase+j*2.399963+rng.uniform(-.65,.65)
        silhouette=max(.055,1-(level-.20)/.82)**(.56 if habit in [1,3] else .80)
        asym=1+rng.uniform(.10,.30)*math.cos(angle-wind)+.12*math.sin(angle*3+phase)
        reach=radius*silhouette*asym*rng.uniform(.67,1.14)
        if habit==0:reach*=.85
        if habit==2:reach*=1+.16*math.cos(angle-wind)
        dry=rng.random()<(0.15 if level<.55 else .065)
        if dry:reach*=rng.uniform(.3,.72);dry_count+=1
        a=trunk(level)
        b=[a[0]+math.cos(angle+.08)*reach*.42,a[1]+math.sin(angle+.08)*reach*.42,a[2]-rng.uniform(.08,.27)]
        c=[a[0]+math.cos(angle)*reach*.81,a[1]+math.sin(angle)*reach*.81,a[2]-rng.uniform(.09,.40)]
        d=[a[0]+math.cos(angle-.04)*reach,a[1]+math.sin(angle-.04)*reach,a[2]+rng.uniform(-.32,.19)]
        r=.034*(1-level*.45)*rng.uniform(.8,1.3)
        path(stems,[a,b,c,d],[r,r*.61,r*.29,.0035],4,phase=angle)
        if dry:
            if rng.random()<.5:
                q=mix(b,c,.55)
                end=[q[0]+math.cos(angle+.6)*reach*.25,q[1]+math.sin(angle+.6)*reach*.25,q[2]-.18]
                limb(stems,q,end,.005,.0015,3)
            continue
        branches=3+(1 if quality=='maximum' or (j+seed)%3==0 else 0)
        for k in range(branches):
            t=(k+rng.uniform(.32,.68))/branches;anchor=mix(b,d,t)
            side=-1 if k%2 else 1;heading=angle+side*rng.uniform(.45,.95)
            length=reach*rng.uniform(.27,.47)*(1-t*.25)
            mid=[anchor[0]+math.cos(heading)*length*.55,anchor[1]+math.sin(heading)*length*.55,anchor[2]-rng.uniform(.05,.20)]
            end=[anchor[0]+math.cos(heading)*length,anchor[1]+math.sin(heading)*length,anchor[2]-rng.uniform(.22,.63)]
            path(stems,[anchor,mid,end],[.010,.005,.0018],3,phase=heading);secondary_count+=1
            bare=rng.random()<rng.uniform(.12,.28)
            for twig in range(2 if quality=='maximum' or k%2==0 else 1):
                q=mix(mid,end,rng.uniform(.18,.82))
                az=heading+side*rng.uniform(.55,1.15)*(1 if twig==0 else -1);extent=rng.uniform(.18,.38)
                tail=[q[0]+math.cos(az)*extent,q[1]+math.sin(az)*extent,q[2]-rng.uniform(.14,.37)]
                limb(stems,q,tail,.0037,.0011,3);tertiary_count+=1
                if bare:continue
                # Short needle-bearing shoots have a real folded silhouette.
                p=mix(q,tail,.17);leafmesh=foliage[(j+k+twig)%len(foliage)]
                needle_shoot(leafmesh,p,tail,rng.uniform(.095,.165),seed*101+j*19+k*3+twig,full=False)
            if bare:continue
            for n in range(2 if quality=='maximum' else 1):
                p=mix(anchor,end,rng.uniform(.32,.78));drop=rng.uniform(.14,.29)
                tail=[p[0]+math.cos(heading)*rng.uniform(.22,.43),p[1]+math.sin(heading)*rng.uniform(.22,.43),p[2]-drop*1.35]
                needle_shoot(foliage[(j+k+n+1)%len(foliage)],p,tail,rng.uniform(.105,.18),seed*137+j*7+k+n,full=False)
        if extra_leaves is not None and (level<.84 or j%3!=0):
            for m,(q,a_offset,length,drop) in enumerate([(b,.40,.48,.30),(c,-.43,.57,.37),(d,.17,.46,.39)]):
                if (m+seed+j)%5==0:continue
                needle_tuft(extra_leaves[(j+m)%len(extra_leaves)],q,angle+a_offset,
                            length,.125,drop,seed+j*13+m)
        if (j+seed)%3==0:
            needle_tuft(foliage[j%len(foliage)],d,angle,.23,.085,.12,seed+j)
    # Broken lower branches are individually irregular, below the live crown.
    for j in range(2+seed%4):
        t=rng.uniform(max(.03,bottom*.4),bottom*.96);a=trunk(t);az=phase+j*2.1+rng.uniform(-.6,.6)
        b=[a[0]+math.cos(az)*radius*rng.uniform(.17,.37),a[1]+math.sin(az)*radius*rng.uniform(.17,.37),a[2]-rng.uniform(.06,.32)]
        limb(stems,a,b,.018,.003,4);dry_count+=1
    return {'height_m':height,'crown_radius_m':radius,'trunk_radius_m':trunk_radius,'lean_m':lean,
            'curvature_m':bend,'branching_start_m':bottom*height,'variant':variant,'quality':quality,
            'primary_branches':count,'secondary_branches':secondary_count,
            'tertiary_branches':tertiary_count,'dry_branches':dry_count,
            'stem_triangles':(len(stems.v)-stem_begin)//3,
            'needle_triangles':(sum(len(mesh.v) for mesh in foliage)-foliage_begin)//3}


class AvenueTrees:
    def __init__(self,Mesh,spec):self.Mesh=Mesh;self.spec=spec;self.batches={};self.records=[];self.bark_uv={}
    def add(self,p,source,status,layout=None):
        seed=int.from_bytes(hashlib.sha256((source+':'+','.join('%.3f'%v for v in p)).encode()).digest()[:4],'big')
        rng=random.Random(seed)
        # Keep the former accepted height/radius distribution, change morphology.
        h=self.spec.get('height_m',18.0)*rng.uniform(.88,1.13)
        r=self.spec.get('crown_radius_m',3.3)*rng.uniform(.78,1.13)
        key=(math.floor(p[0]/70),math.floor(p[1]/70))
        if key not in self.batches:self.batches[key]=(self.Mesh(),[self.Mesh() for _ in range(3)])
        stems,foliage=self.batches[key]
        begin=len(stems.v)
        visual=larch(stems,foliage,*p,h,r,seed,self.spec.get('quality','standard'))
        # Preserve the actual parent-tree association before batching. Searching
        # every triangle against all nearby trunks was slower and could choose
        # a neighbour for a long crossing bough.
        uv=self.bark_uv.setdefault(key,[])
        for i in range(begin,len(stems.v),3):
            tri=stems.v[i:i+3]
            us=[(math.atan2(q[1]-p[1],q[0]-p[0])/math.tau)%1 for q in tri]
            if max(us)-min(us)>.5:us=[u+1 if u<.5 else u for u in us]
            uv.extend([[u,q[2]/.9] for u,q in zip(us,tri)])
        self.records.append(dict(xy=p,source=source,position_status=status,layout=layout,**visual,
                                 morphology='Оценка по IMG_6012/6013; форма отдельного дерева не измерена'))
    def save(self,add,root,write):
        for (ix,iy),(stems,leaves) in sorted(self.batches.items()):
            suffix=f'_{ix}_{iy}'
            uv=self.bark_uv[(ix,iy)]
            add('avenue_larch_stems'+suffix,stems,(.28,.255,.21,1),False,texture_uv=uv)
            for i,color in enumerate([(.53,.43,.20,1),(.41,.37,.20,1),(.62,.49,.24,1)]):
                add('avenue_larch_needles_'+str(i)+suffix,leaves[i],color,False,shadows=False)
        write(root/'docs/avenue_trees_audit.json',{
            'method':'Криволинейные сужающиеся стволы; независимые высоты ветвления, 16 морфологических вариантов, спадающие ветви второго/третьего порядка, сухие побеги и пространственные складчатые пучки хвои; без billboard и alpha',
            'batches':len(self.batches),'trees':self.records,'collisions':'Прежние физические стволы сохранены',
            'source':self.spec['source'],'confidence':'Положения ряда и размеры оценочные; картографические стволы не сдвигаются'})
