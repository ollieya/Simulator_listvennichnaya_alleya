#!/usr/bin/env python3
"""Deterministic lightweight shuttle surfaces, SI units, Python 3.8 + stdlib.

No physics editing. Meshes have smooth welded normals and embedded COLLADA
Phong materials; all equipment here is decorative geometry only.
"""
import argparse,math,json
from pathlib import Path
import xml.etree.ElementTree as E

PI=math.pi
COLORS={'white':(.89,.91,.92,1),'trim':(.035,.043,.049,1),
        'glass':(.09,.145,.18,1),'rubber':(.022,.026,.030,1),
        'metal':(.48,.52,.56,1),'lamp':(.94,.94,.83,1),'red':(.72,.018,.023,1)}
class Mesh:
    def __init__(self):self.triangles=[]
    def tri(self,a,b,c):
        u=[b[i]-a[i] for i in range(3)];v=[c[i]-a[i] for i in range(3)]
        n=(u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0])
        if sum(t*t for t in n)>1e-16:self.triangles.append((a,b,c))
    def quad(self,a,b,c,d):self.tri(a,b,c);self.tri(a,c,d)
    def strip(self,a,b,closed=True):
        for i in range(len(a) if closed else len(a)-1):
            j=(i+1)%len(a);self.quad(a[i],a[j],b[j],b[i])
    def fan(self,p,reverse=False):
        center=tuple(sum(v[i] for v in p)/len(p) for i in range(3))
        for i in range(len(p)):
            a,b=p[i],p[(i+1)%len(p)];self.tri(center,*( (b,a) if reverse else (a,b)))

def rr(a,b,r,n=10,straight_step=None):
    """CCW rounded rectangle in XY, with enough straight samples for wheel cutouts."""
    corners=[(a-r,b-r,0),(-a+r,b-r,90),(-a+r,-b+r,180),(a-r,-b+r,270)]
    points=[]
    for k,(cx,cy,deg) in enumerate(corners):
        arc=[(cx+r*math.cos(math.radians(deg)+i*PI/2/n),cy+r*math.sin(math.radians(deg)+i*PI/2/n)) for i in range(n+1)]
        if points and straight_step:
            start=points[-1];end=arc[0];count=max(1,int(math.hypot(end[0]-start[0],end[1]-start[1])/straight_step))
            points.extend((start[0]+(end[0]-start[0])*j/count,start[1]+(end[1]-start[1])*j/count) for j in range(1,count))
        points.extend(arc)
    if straight_step:
        start,end=points[-1],points[0];count=max(1,int(math.hypot(end[0]-start[0],end[1]-start[1])/straight_step))
        points.extend((start[0]+(end[0]-start[0])*j/count,start[1]+(end[1]-start[1])*j/count) for j in range(1,count))
    return points

def rounded_patch(mesh,cx,cz,w,h,r,map_point):
    flat=rr(w/2,h/2,r,12)
    points=[map_point(cx+x,cz+z) for x,z in flat]
    # Curved noses need a conforming surface: a single planar fan would sink
    # into the opaque body and expose a white bow-tie through the windshield.
    exact=map_point(cx,cz);mean=tuple(sum(p[i] for p in points)/len(points) for i in range(3))
    curved=sum((exact[i]-mean[i])**2 for i in range(3))>1e-7
    inward=patch_inward(points)
    if not curved:
        mesh.fan(points[::-1] if inward else points);return
    previous=None
    for j in range(1,17):
        current=[map_point(cx+x*j/16,cz+z*j/16) for x,z in flat]
        if inward:current.reverse()
        if previous is None:
            for i in range(len(current)):mesh.tri(exact,current[i],current[(i+1)%len(current)])
        else:mesh.strip(current,previous)
        previous=current

def patch_inward(points):
    a,b,c=points[0],points[1],points[len(points)//3]
    u=[b[i]-a[i] for i in range(3)];v=[c[i]-a[i] for i in range(3)]
    n=(u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0])
    center=[sum(p[i] for p in points)/len(points) for i in range(3)]
    return n[0]*center[0]+n[1]*center[1]<0

def ring_patch(mesh,cx,cz,w,h,r,border,map_point):
    outer=rr(w/2,h/2,r,12);inner=rr(w/2-border,h/2-border,max(.01,r-border),12)
    inward=patch_inward([map_point(cx+x,cz+z) for x,z in outer])
    for i in range(len(outer)):
        nxt=(i+1)%len(outer);count=max(1,int(max(math.dist(outer[i],outer[nxt]),math.dist(inner[i],inner[nxt]))/.045))
        for j in range(count):
            def lerp(points,t):return map_point(cx+points[i][0]*(1-t)+points[nxt][0]*t,cz+points[i][1]*(1-t)+points[nxt][1]*t)
            a,b=lerp(outer,j/count),lerp(outer,(j+1)/count)
            c,d=lerp(inner,(j+1)/count),lerp(inner,j/count)
            mesh.quad(*( (d,c,b,a) if inward else (a,b,c,d)))

def solid_rr(mesh,x,y,z,w,d,h,r):
    # Rounded platform, three bands with a small top shoulder.
    p=rr(w/2,d/2,r,12)
    lower=[(x+a,y+b,z) for a,b in p]
    mid=[(x+a,y+b,z+h*.55) for a,b in p]
    top=[(x+a*.96,y+b*.96,z+h) for a,b in p]
    mesh.strip(lower,mid);mesh.strip(mid,top);mesh.fan(top)

def cylinder(mesh,x,y,z,r,h,n=40):
    a=[(x+r*math.cos(i*2*PI/n),y+r*math.sin(i*2*PI/n),z) for i in range(n)]
    b=[(p[0],p[1],z+h) for p in a];mesh.strip(a,b);mesh.fan(b);mesh.fan(a,True)

def wheel_surface(mesh,profile,n=64,flip=False):
    rings=[[(r*math.cos(i*2*PI/n),y,r*math.sin(i*2*PI/n)) for i in range(n)] for y,r in profile]
    for a,b in zip(rings,rings[1:]):mesh.strip(b,a) if flip else mesh.strip(a,b)

def write_dae(path,mesh,color,gloss=False):
    ns='http://www.collada.org/2005/11/COLLADASchema'
    root=E.Element('COLLADA',xmlns=ns,version='1.4.1')
    asset=E.SubElement(root,'asset');E.SubElement(asset,'created').text='2026-10-21T00:00:00Z';E.SubElement(asset,'modified').text='2026-10-21T00:00:00Z'
    E.SubElement(asset,'unit',name='meter',meter='1');E.SubElement(asset,'up_axis').text='Z_UP'
    effects=E.SubElement(root,'library_effects');effect=E.SubElement(effects,'effect',id='surface_effect')
    phong=E.SubElement(E.SubElement(E.SubElement(effect,'profile_COMMON'),'technique',sid='common'),'phong')
    for tag,c in [('ambient',tuple(v*.55 for v in color[:3])+(1,)),('diffuse',color),('specular',((.4,.45,.5,1) if gloss else (.12,.13,.14,1)))]:
        E.SubElement(E.SubElement(phong,tag),'color').text=' '.join(map(str,c))
    E.SubElement(E.SubElement(phong,'shininess'),'float').text='70' if gloss else '24'
    mat=E.SubElement(E.SubElement(root,'library_materials'),'material',id='surface_material');E.SubElement(mat,'instance_effect',url='#surface_effect')
    normals={}
    for tri in mesh.triangles:
        a,b,c=tri;u=[b[i]-a[i] for i in range(3)];v=[c[i]-a[i] for i in range(3)]
        n=(u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0])
        for p in tri:
            key=tuple(round(t,7) for t in p);old=normals.setdefault(key,[0,0,0])
            for i in range(3):old[i]+=n[i]
    vertices=[]
    for tri in mesh.triangles:
        for p in tri:
            n=normals[tuple(round(t,7) for t in p)];length=math.sqrt(sum(t*t for t in n)) or 1
            vertices.append((*p,*(t/length for t in n)))
    geom=E.SubElement(E.SubElement(root,'library_geometries'),'geometry',id='geometry');m=E.SubElement(geom,'mesh')
    for name,offset in [('positions',0),('normals',3)]:
        src=E.SubElement(m,'source',id=name);E.SubElement(src,'float_array',id=name+'-array',count=str(len(vertices)*3)).text=' '.join(f'{v:.7f}' for p in vertices for v in p[offset:offset+3])
        acc=E.SubElement(E.SubElement(src,'technique_common'),'accessor',source='#'+name+'-array',count=str(len(vertices)),stride='3')
        for a in 'XYZ':E.SubElement(acc,'param',name=a,type='float')
    vert=E.SubElement(m,'vertices',id='vertices');E.SubElement(vert,'input',semantic='POSITION',source='#positions')
    t=E.SubElement(m,'triangles',count=str(len(vertices)//3),material='surface_symbol')
    E.SubElement(t,'input',semantic='VERTEX',source='#vertices',offset='0');E.SubElement(t,'input',semantic='NORMAL',source='#normals',offset='1')
    E.SubElement(t,'p').text=' '.join(f'{i} {i}' for i in range(len(vertices)))
    scene=E.SubElement(E.SubElement(root,'library_visual_scenes'),'visual_scene',id='Scene');node=E.SubElement(scene,'node',id='body');inst=E.SubElement(node,'instance_geometry',url='#geometry')
    E.SubElement(E.SubElement(E.SubElement(inst,'bind_material'),'technique_common'),'instance_material',symbol='surface_symbol',target='#surface_material')
    E.SubElement(E.SubElement(root,'scene'),'instance_visual_scene',url='#Scene')
    path.parent.mkdir(parents=True,exist_ok=True);E.ElementTree(root).write(path,encoding='utf-8',xml_declaration=True)
    return {'triangles':len(mesh.triangles),'bytes':path.stat().st_size,'min':[min(p[i] for t in mesh.triangles for p in t) for i in range(3)],'max':[max(p[i] for t in mesh.triangles for p in t) for i in range(3)]}

def build(package):
    parts={name:Mesh() for name in COLORS};white,trim,glass=parts['white'],parts['trim'],parts['glass']
    a,b,r=2.73,.97,.32;arch=.455;roof=2.06;fillet=.17
    outline=rr(a,b,r,12,.035)
    def skin(x,y,z,out=0):
        # Gentle convex nose and tail, plus a genuinely curved roof shoulder.
        inset=.035*((z-1.0)/1.05)**2
        return (x-(inset if x>0 else -inset)*(abs(x)/a)**8+out*x/a,y+out*y/b,z)
    def bottom(x,y):
        if abs(y)<.68:return -.10
        opening=max((math.sqrt(max(0,arch*arch-(x-c)**2)) if abs(x-c)<arch else -.10) for c in (-1.6,1.6))
        return max(-.10,opening)
    rings=[]
    for level in (None,.46,.62,1.85,roof-fillet):
        rings.append([skin(x,y,bottom(x,y) if level is None else level) for x,y in outline])
    for lower,upper in zip(rings,rings[1:]):white.strip(lower,upper)
    last=rings[-1]
    for i in range(1,10):
        theta=i*PI/2/9;inset=fillet*(1-math.cos(theta));z=roof-fillet+fillet*math.sin(theta)
        nxt=[skin(x*(a-inset)/a,y*(b-inset)/b,z) for x,y in outline]
        white.strip(last,nxt);last=nxt
    white.fan(last)
    # Close the cabin above the wheel crowns, leaving actual open wheel wells below it.
    floor=[(x,y,.46) for x,y in rr(a-.08,b-.04,r,12)];white.fan(floor,True)
    lower=[skin(x,y,bottom(x,y),.004) for x,y in outline]
    upper=[skin(x,y,max(bottom(x,y),.22),.004) for x,y in outline];trim.strip(lower,upper)
    # Real U-shaped arch lips, not discs painted on top of an intact side panel.
    for side in (-1,1):
        for center in (-1.6,1.6):
            inner=[];outer=[]
            for i in range(49):
                theta=i*PI/48
                inner.append((center+.433*math.cos(theta),side*.981,.433*math.sin(theta)))
                outer.append((center+.477*math.cos(theta),side*.981,.477*math.sin(theta)))
            trim.strip(outer,inner,False) if side<0 else trim.strip(inner,outer,False)
            for sign in (-1,1):trim.quad((center+sign*.433,side*.981,-.10),(center+sign*.477,side*.981,-.10),(center+sign*.477,side*.981,0),(center+sign*.433,side*.981,0))
            # Recessed wheel-well liner: a real half-cylinder plus a back wall
            # 0.48 m behind the arch lip. Prevents seeing the opposite white
            # body through the opening without filling the opening at the skin.
            ceiling_out=[(center+.433*math.cos(i*PI/48),side*.980,.433*math.sin(i*PI/48)) for i in range(49)]
            ceiling_in=[(x,side*.50,z) for x,y,z in ceiling_out]
            trim.strip(ceiling_in,ceiling_out,False) if side>0 else trim.strip(ceiling_out,ceiling_in,False)
            back=ceiling_in+[(center-.433,side*.50,-.10),(center+.433,side*.50,-.10)]
            trim.fan(back,side>0)
        mapping=lambda x,z,side=side:(x,side*.978,z)
        rounded_patch(glass,0,1.255,4.86,1.22,.14,mapping)
        ring_patch(trim,0,1.255,4.91,1.27,.165,.035,lambda x,z,side=side:(x,side*.983,z))
        for xx in (-1.55,.0,1.55):
            if side<0 and abs(xx)<.72:continue
            rounded_patch(trim,xx,1.255,.035,1.18,.012,lambda x,z,side=side:(x,side*.987,z))
    # The front/rear glazing follows the rounded horizontal front corner surface.
    def end_point(y,z,end=1,offset=.004):
        yy=abs(y);xx=a if yy<=b-r else a-r+math.sqrt(max(0,r*r-(yy-(b-r))**2))
        p=skin(end*xx,y,z);return (p[0]+end*offset,p[1],p[2])
    for end in (-1,1):
        mapper=lambda y,z,end=end:end_point(y,z,end,.012)
        rounded_patch(glass,0,1.255,1.53,1.22,.16,mapper)
        ring_patch(trim,0,1.255,1.59,1.28,.19,.035,lambda y,z,end=end:end_point(y,z,end,.016))
        rounded_patch(trim,0,.345,1.62,.41,.105,lambda y,z,end=end:end_point(y,z,end,.010))
        # Black sculpted bumper: a separate rounded surface within the 5.5 m envelope.
        rounded_patch(trim,0,.025,1.71,.19,.065,lambda y,z,end=end:end_point(y,z,end,.012))
    # Two tall glazed doors on -Y. Double frame and center seam remain stationary.
    door=lambda x,z:(x,-.994,z)
    rounded_patch(trim,0,.987,1.43,1.79,.085,door)
    for sign in (-1,1):
        rounded_patch(glass,sign*.345,1.015,.61,1.64,.045,lambda x,z:(x,-.999,z))
        rounded_patch(parts['metal'],sign*.071,.93,.025,.125,.009,lambda x,z:(x,-1.007,z))
    rounded_patch(trim,0,.075,1.46,.075,.02,lambda x,z:(x,-1.009,z))
    # Front lamps, rear red vertical lamps, and small graphite protective surrounds.
    for sign in (-1,1):
        for end,color in ((1,'lamp'),(-1,'red')):
            z=.36 if end==1 else .47;w,h=(.29,.087) if end==1 else (.085,.29)
            rounded_patch(parts[color],sign*.57,z,w,h,min(w,h)*.38,lambda y,z,end=end:end_point(y,z,end,.016))
    # Very low roof fairing and a non-functional lidar housing, all below z=2.16.
    solid_rr(white,.15,0,2.045,1.40,.88,.049,.20)
    solid_rr(trim,.15,0,2.047,1.46,.92,.015,.21)
    cylinder(trim,.12,0,2.094,.116,.058)
    cylinder(parts['metal'],.12,0,2.152,.112,.008)
    for y in (-.28,.28):cylinder(trim,.58,y,2.088,.038,.022,24)
    # Rounded tire shoulders, recessed rim, eight real spokes, hub and wheel bolts.
    wheel_surface(parts['rubber'],[(-.13,.205),(-.13,.277),(-.12,.308),(-.10,.332),(-.075,.34),(.075,.34),(.10,.332),(.12,.308),(.13,.277),(.13,.205)],flip=True)
    for side in (-1,1):
        wheel_surface(parts['metal'],[(side*.112,.172),(side*.128,.184),(side*.128,.201),(side*.118,.207)],64,side<0)
        wheel_surface(parts['rubber'],[(side*.108,0),(side*.108,.199)],64,side<0)
        for i in range(8):
            ang=i*2*PI/8
            p=[]
            for radius,delta in ((.060,-.12),(.177,-.10),(.177,.10),(.060,.12)):
                p.append((radius*math.cos(ang+delta),side*.125,radius*math.sin(ang+delta)))
            parts['metal'].quad(*(p[::-1] if side>0 else p))
        wheel_surface(parts['metal'],[(side*.112,0),(side*.127,.056),(side*.128,.067)],48,side<0)
        for i in range(6):
            ang=i*2*PI/6;cx,cz=.043*math.cos(ang),.043*math.sin(ang)
            cap=[(cx+.008*math.cos(j*PI/3),side*.130,cz+.008*math.sin(j*PI/3)) for j in range(6)]
            parts['metal'].fan(cap,side>0)
    # Body and wheel metal use separate coordinate systems, so export individually.
    # The few body metal details were accumulated before wheel geometry.
    summary={}
    for name,mesh in parts.items():
        if name in ('rubber','metal'):continue
        summary[name]=write_dae(package/'meshes'/('shuttle_'+name+'.dae'),mesh,COLORS[name],name=='glass')
    # Split body metal (handles, lidar cap) from wheel metal by known height.
    body_metal=Mesh();rim=Mesh()
    for tri in parts['metal'].triangles:
        (body_metal if min(p[2] for p in tri)>.5 else rim).triangles.append(tri)
    summary['metal_body']=write_dae(package/'meshes/shuttle_metal_body.dae',body_metal,COLORS['metal'],True)
    summary['wheel_tire']=write_dae(package/'meshes/shuttle_wheel_tire.dae',parts['rubber'],COLORS['rubber'])
    summary['wheel_rim']=write_dae(package/'meshes/shuttle_wheel_rim.dae',rim,COLORS['metal'],True)
    return summary

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--package-root',type=Path,default=Path(__file__).resolve().parents[1]);args=parser.parse_args()
    result=build(args.package_root);print(json.dumps(result,indent=2))
