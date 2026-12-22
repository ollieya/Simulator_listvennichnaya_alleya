"""Небольшие объёмные побеги для статической растительности.

Это процедурная реконструкция характера по пользовательскому осеннему видео,
а не ботанический обмер отдельных растений. Геометрия не требует прозрачности,
плоскости целой кроны, Blender или отдельного объекта на каждый лист.
"""
import math
import random


def unit(v):
    n=math.sqrt(sum(q*q for q in v))
    return [q/n for q in v] if n>1e-10 else [0,0,1]


def cross(a,b):
    return [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]


def mix(a,b,t):return [a[k]+(b[k]-a[k])*t for k in range(3)]


def path(mesh,points,radii,sides=5,phase=0,roughness=.025):
    """Сужающийся ломаный побег со сглаженными радиальными нормалями.

    Общие кольца в изломах не оставляют просветов между фрагментами ветви.
    Малая детерминированная неровность радиуса сохраняет шероховатый силуэт.
    """
    rings=[];normals=[]
    for i,(p,r) in enumerate(zip(points,radii)):
        before=points[max(0,i-1)];after=points[min(len(points)-1,i+1)]
        tangent=unit([after[k]-before[k] for k in range(3)])
        reference=[0,0,1] if abs(tangent[2])<.9 else [1,0,0]
        u=unit(cross(tangent,reference));v=cross(tangent,u)
        ring=[];normal=[]
        for j in range(sides):
            angle=phase+j*math.tau/sides
            n=[u[k]*math.cos(angle)+v[k]*math.sin(angle) for k in range(3)]
            radius=r*(1+roughness*math.sin(3*angle+i*.7))
            ring.append([p[k]+radius*n[k] for k in range(3)]);normal.append(n)
        rings.append(ring);normals.append(normal)
    for i in range(len(points)-1):
        for j in range(sides):
            k=(j+1)%sides
            for vertices,ns in [([rings[i][j],rings[i][k],rings[i+1][k]],[normals[i][j],normals[i][k],normals[i+1][k]]),
                                ([rings[i][j],rings[i+1][k],rings[i+1][j]],[normals[i][j],normals[i+1][k],normals[i+1][j]])]:
                previous=len(mesh.v);mesh.tri(*vertices)
                if len(mesh.v)>previous:mesh.norm[-3:]=[n[:] for n in ns]


def limb(mesh,a,b,radius,tip_radius=None,sides=5):
    if sum((a[k]-b[k])**2 for k in range(3))<1e-12:return
    path(mesh,[a,b],[radius,tip_radius if tip_radius is not None else radius*.38],sides)


def leaf(mesh,p,yaw,length,width,tilt=0,roll=0):
    """Маленький складчатый лист; четыре видимых треугольника, без alpha."""
    along=[math.cos(yaw)*math.cos(tilt),math.sin(yaw)*math.cos(tilt),math.sin(tilt)]
    side=unit([-math.sin(yaw),math.cos(yaw),roll])
    def at(a,b,z=0):return [p[k]+along[k]*a+side[k]*b+(z if k==2 else 0) for k in range(3)]
    top=at(length*.55,0,length*.09);bottom=at(-length*.45,0)
    left=at(0,width,-length*.11);right=at(0,-width,-length*.11)
    for a,b,c in [(top,left,bottom),(top,bottom,right)]:
        mesh.tri(a,b,c);mesh.tri(a,c,b)


def needle_shoot(mesh,a,b,width,seed,full=True):
    """Объёмный зубчатый короткий побег, представляющий пучки мелкой хвои.

    Складка и зубчатый контур работают на близком силуэте; это не крупная
    прозрачная карточка. Длина побега задаётся ветвью, ширина варьируется.
    Геометрия нарочно не пытается экспортировать каждую иглу толщиной 1 мм.
    """
    rng=random.Random(seed)
    axis=unit([b[k]-a[k] for k in range(3)])
    reference=[0,0,1] if abs(axis[2])<.94 else [1,0,0]
    side=unit(cross(axis,reference));up=unit(cross(side,axis))
    if rng.random()<.5:up=[-q for q in up]
    # Openings between small shoots remain real gaps, not opaque crown lobes.
    steps=3 if full else 2
    for j in range(steps):
        t0=j/steps;t1=(j+1)/steps
        mid=(t0+t1)*.5
        center=mix(a,b,mid)
        w=width*(.72+.28*math.sin(math.pi*mid))*rng.uniform(.78,1.15)
        left=[center[k]+side[k]*w+up[k]*w*.18 for k in range(3)]
        right=[center[k]-side[k]*w-up[k]*w*.14 for k in range(3)]
        start=mix(a,b,t0);end=mix(a,b,t1)
        ridge=[center[k]+up[k]*w*.32 for k in range(3)]
        # A closed triangular section has the same folded silhouette from both
        # sides. Two underside faces replace four duplicated reverse faces:
        # six real shell faces instead of eight coincident two-sided faces.
        inside=[sum(q[k] for q in [start,end,left,right,ridge])/5 for k in range(3)]
        for a,b,c in [(start,left,ridge),(left,end,ridge),
                      (start,ridge,right),(right,ridge,end),
                      (start,right,left),(left,right,end)]:
            normal=cross([b[k]-a[k] for k in range(3)],[c[k]-a[k] for k in range(3)])
            outside=sum(normal[k]*((a[k]+b[k]+c[k])/3-inside[k]) for k in range(3))
            mesh.tri(a,b,c) if outside>=0 else mesh.tri(a,c,b)


def needle_tuft(mesh,p,yaw,length=.11,width=.035,drop=.04,seed=0):
    """Небольшая неоднородная группа коротких побегов на конце ветви."""
    rng=random.Random(seed)
    for k in range(2):
        angle=yaw+(k-.5)*rng.uniform(.7,1.45)
        end=[p[0]+math.cos(angle)*length,p[1]+math.sin(angle)*length,p[2]-drop+rng.uniform(-.02,.04)]
        needle_shoot(mesh,p,end,width,seed*17+k,full=False)


def shrub(stems,foliage_meshes,x,y,height,radius,seed,pruned=False,width_y=None,yaw=0,detail=1):
    """Ветвистый куст или участок изгороди без сферических объёмов.

    Базовая точка сохраняется, нерегулярна только морфология. У осеннего
    стриженного кустика видны ветви и обрезанные концы, как на IMG_6013 01:30.
    width_y — поперечный радиус для узкой изгороди, yaw — её направление.
    """
    seed=int(seed*1009);rng=random.Random(seed);ry=radius if width_y is None else width_y
    c,s=math.cos(yaw),math.sin(yaw)
    def local(u,v,z):return [x+u*c-v*s,y+u*s+v*c,z]
    n=rng.randrange(5,8) if detail else 4
    for i in range(n):
        angle=rng.uniform(0,math.tau);reach=rng.uniform(.25,.85)
        tip=local(math.cos(angle)*radius*reach,math.sin(angle)*ry*reach,height*rng.uniform(.65,1.1))
        base=local(rng.uniform(-.08,.08)*radius,rng.uniform(-.08,.08)*ry,0)
        elbow=mix(base,tip,.45);elbow[2]*=.88
        path(stems,[base,elbow,tip],[.012+height*.007,.009,.0035],4,phase=angle)
        for j in range(3 if detail else 2):
            a=mix(elbow,tip,rng.uniform(.05,.87))
            heading=angle+rng.uniform(-1.3,1.3)
            end=local((tip[0]-x)*c+(tip[1]-y)*s+math.cos(heading)*radius*rng.uniform(.12,.38),
                      -(tip[0]-x)*s+(tip[1]-y)*c+math.sin(heading)*ry*rng.uniform(.12,.38),
                      a[2]+height*rng.uniform(.04,.18))
            # Keep the accepted plant envelope; no random drift of its base.
            end[2]=min(end[2],height*rng.uniform(.88,1.12))
            limb(stems,a,end,.0048,.0018,3)
            if pruned and rng.random()<.63:continue
            leaves=3 if detail else 2
            for k in range(leaves):
                p=mix(a,end,(k+.45)/leaves)
                leaf(foliage_meshes[(seed+i+j+k)%len(foliage_meshes)],p,heading+rng.uniform(-1.5,1.5),
                     rng.uniform(.045,.085)*(1.12 if pruned else 1),rng.uniform(.022,.038),rng.uniform(-.7,.7),rng.uniform(-.4,.4))
            if not pruned:
                for sign in (-1,1):
                    p=mix(a,end,rng.uniform(.4,.8))
                    leaf(foliage_meshes[(seed+i+j)%len(foliage_meshes)],p,heading+sign*1.1,
                         rng.uniform(.055,.085),rng.uniform(.025,.042),rng.uniform(-.7,.7),rng.uniform(-.4,.4))


def spruce(stems,foliage_meshes,x,y,height,radius,seed,detail=1):
    """Нерегулярная ель: древесный каркас и свисающие хвойные побеги."""
    rng=random.Random(seed);phase=rng.uniform(0,math.tau)
    lean=[rng.uniform(-.13,.13),rng.uniform(-.13,.13)]
    def trunk(t):return [x+lean[0]*t*t,y+lean[1]*t*t,height*t]
    path(stems,[trunk(t) for t in [0,.16,.37,.61,.82,1]],
         [.14,.12,.085,.055,.028,.005],7,phase=phase)
    count=(43+seed%10) if detail else 29+seed%5
    # Independent attachment heights break the former identical horizontal rings.
    levels=sorted(rng.uniform(.09,.96) for _ in range(count))
    for j,level in enumerate(levels):
        heading=phase+j*2.399963+rng.uniform(-.48,.48)
        reach=radius*(1-level**1.25)*rng.uniform(.75,1.15)
        asym=1+.13*math.cos(heading-phase*1.7)+.09*math.sin(heading*3+phase)
        reach*=asym
        start=trunk(level)
        middle=[start[0]+math.cos(heading)*reach*.53,start[1]+math.sin(heading)*reach*.53,start[2]-height*.025]
        end=[start[0]+math.cos(heading+.06)*reach,start[1]+math.sin(heading+.06)*reach,start[2]-height*rng.uniform(.018,.075)]
        end[2]=max(height*.06,end[2])
        path(stems,[start,middle,end],[.029*(1-level*.66),.012,.003],4,phase=heading)
        n=4 if detail else 3
        for k in range(n):
            t=(k+.5)/n;anchor=mix(start,end,t)
            side=-1 if k%2 else 1;turn=heading+side*rng.uniform(.45,.95)
            extent=reach*rng.uniform(.25,.43)*(1-.32*t)
            tip=[anchor[0]+math.cos(turn)*extent,anchor[1]+math.sin(turn)*extent,
                 max(height*.04,anchor[2]-height*rng.uniform(.03,.085))]
            limb(stems,anchor,tip,.007,.0018,3)
            # Three folded, irregular needle-covered branchlets hang separately.
            for b in range(3 if detail else 2):
                q=mix(anchor,tip,(b+.4)/3)
                az=turn+side*rng.uniform(-.55,.55)
                # This shell represents a compound needle-bearing spray, not
                # one individual thin twig. Preserve its angular gaps while
                # covering the woody skeleton visible in iteration1.
                length=rng.uniform(.40,.69)*(1-level*.35)
                tail=[q[0]+math.cos(az)*length,q[1]+math.sin(az)*length,q[2]-rng.uniform(.19,.42)]
                needle_shoot(foliage_meshes[(j+k+b)%len(foliage_meshes)],q,tail,
                             min(.49,radius*.205)*rng.uniform(.75,1.2),seed*211+j*19+k*3+b,full=bool(detail and b==1))
    # Irregular leader shoots prevent a blunt stack-shaped top.
    for j in range(4):
        a=trunk(.88+j*.025);angle=phase+j*2.1
        b=[a[0]+math.cos(angle)*radius*.12,a[1]+math.sin(angle)*radius*.12,a[2]-height*.035]
        needle_shoot(foliage_meshes[j%len(foliage_meshes)],a,b,.13,seed*7+j,full=False)
