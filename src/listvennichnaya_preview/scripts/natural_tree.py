"""Deterministic solid autumn tree geometry; no billboards or alpha edges."""
import math, random
from vegetation_assets import path, limb, mix, leaf


def crown(mesh, center, radii, phase, rings=8, sectors=14):
    # Continuous low-frequency surface perturbations and analytic smooth normals.
    # No per-face random spikes: the silhouette stays rounded at close range.
    x,y,z=center; rx,ry,rz=radii
    def point(i,j):
        lat=-math.pi/2+i*math.pi/rings; phi=j*math.tau/sectors
        rough=1+.19*math.sin(3*phi+phase)*math.cos(lat)**2+.10*math.sin(5*lat+phase)
        return [x+rx*math.cos(lat)*math.cos(phi)*rough,y+ry*math.cos(lat)*math.sin(phi)*rough,z+rz*math.sin(lat)*rough]
    start=len(mesh.v)
    for i in range(rings):
        for j in range(sectors):mesh.quad(point(i,j),point(i,j+1),point(i+1,j+1),point(i+1,j))
    for k in range(start,len(mesh.v)):
        p=mesh.v[k];n=[(p[0]-x)/(rx*rx),(p[1]-y)/(ry*ry),(p[2]-z)/(rz*rz)];length=math.sqrt(sum(a*a for a in n))
        mesh.norm[k]=[a/length for a in n]


def foliage(crowns,center,radii,seed,density=4):
    """Irregular compound leaf spray, plus close-range individual leaves.

    A distant three-leaf group disappeared below one pixel in iteration1.
    Sixteen asymmetric shell facets now retain its aggregate silhouette;
    they represent a branchlet carrying many leaves, not a spherical crown.
    """
    rng=random.Random(seed)
    scale=1.65 if density>3 else 2.0
    rx,ry,rz=[r*scale for r in radii];phase=rng.uniform(0,math.tau)
    ring=[]
    for j in range(8):
        angle=phase+j*math.tau/8+rng.uniform(-.13,.13)
        r=rng.uniform(.65,1.22)
        ring.append([center[0]+math.cos(angle)*rx*r,
                     center[1]+math.sin(angle)*ry*r,
                     center[2]+rz*rng.uniform(-.40,.35)])
    top=[center[0]+rx*rng.uniform(-.3,.3),center[1]+ry*rng.uniform(-.3,.3),center[2]+rz*rng.uniform(.65,1.13)]
    bottom=[center[0]+rx*rng.uniform(-.3,.3),center[1]+ry*rng.uniform(-.3,.3),center[2]-rz*rng.uniform(.6,.95)]
    mass=crowns[seed%len(crowns)]
    for j in range(8):
        mass.tri(ring[j],ring[(j+1)%8],top)
        mass.tri(ring[(j+1)%8],ring[j],bottom)
    for i in range(max(0,density-4)):
        a=rng.uniform(0,math.tau);u=rng.uniform(.15,1)**.5
        location=[center[0]+math.cos(a)*radii[0]*u,center[1]+math.sin(a)*radii[1]*u,center[2]+rng.uniform(-1,1)*radii[2]]
        yaw=rng.uniform(0,math.tau);length=rng.uniform(.085,.15)
        leaf(crowns[(seed+i)%len(crowns)],location,yaw,length,length*rng.uniform(.35,.52),rng.uniform(-.9,.9),rng.uniform(-.3,.3))

def tree(stems,crowns,x,y,h,r,seed,detail=1):
    rng=random.Random(seed);phase=rng.uniform(0,math.tau);variant=seed%8
    lean=[rng.uniform(-.45,.45),rng.uniform(-.45,.45)]
    def trunk(t):return [x+lean[0]*t**1.4+.12*math.sin(phase+t*4)*t,
                        y+lean[1]*t**1.4+.12*math.cos(phase+t*3)*t,h*t]
    ts=[0,.035,.23,.47,.71,.97] if detail else [0,.28,.58,.97]
    path(stems,[trunk(t) for t in ts],[(.16+h*.006)*(1-.94*t) for t in ts],6 if detail else 5,phase=phase)
    if variant in [1,4,6]:
        # A true fork changes the silhouette, rather than scaling a shared tree.
        a=trunk(.38);end=[x+math.cos(phase)*r*.35,y+math.sin(phase)*r*.35,h*.9]
        mid=mix(a,end,.55);mid[2]+=.2
        path(stems,[a,mid,end],[.10,.055,.012],5 if detail else 4,phase=phase)
    count=(11+seed%5) if detail else (6+seed%3)
    for j in range(count):
        angle=phase+j*2.399963+rng.uniform(-.55,.55)
        level=rng.uniform(.3,.76);a=trunk(level)
        bias=1+.13*math.cos(angle-phase*1.3)
        reach=r*rng.uniform(.55,1.03)*bias*(.83 if variant==2 else 1)
        b=[a[0]+math.cos(angle)*reach*.55,a[1]+math.sin(angle)*reach*.55,h*min(.92,level+rng.uniform(.08,.18))]
        end=[x+math.cos(angle+.08)*reach,y+math.sin(angle+.08)*reach,h*min(.98,level+rng.uniform(.18,.29))]
        path(stems,[a,b,end],[.05*(1-level*.45),.026,.007],4 if detail else 3,phase=angle)
        if (j+seed)%9==0:continue
        for k in range(3 if detail else 2):
            q=mix(b,end,rng.uniform(.15,.83));az=angle+(k-1)*rng.uniform(.5,1.0)
            tip=[q[0]+math.cos(az)*r*rng.uniform(.13,.25),q[1]+math.sin(az)*r*rng.uniform(.13,.25),q[2]+h*rng.uniform(.015,.075)]
            limb(stems,q,tip,.008 if detail else .006,.002,3)
            size=r*rng.uniform(.09,.17)
            foliage(crowns,tip,[size,size*rng.uniform(.65,1.1),h*rng.uniform(.015,.035)],seed*131+j*7+k,6 if detail else 3)
            if detail and k%2==0:
                # Thin terminal twigs remain visible after autumn leaf loss.
                tail=[tip[0]+math.cos(az+.6)*r*.12,tip[1]+math.sin(az+.6)*r*.12,tip[2]+h*.035]
                limb(stems,tip,tail,.0035,.0011,3)
