"""Small binding to the GEOS already installed with Ubuntu; no pip dependencies."""
import ctypes as C,ctypes.util,json
lib=C.CDLL(ctypes.util.find_library('geos_c'));P=C.c_void_p;D=C.c_double;I=C.c_int
def fn(n,r,args):
    f=getattr(lib,n);f.restype=r;f.argtypes=args;return f
fn('initGEOS',None,[P,P])(None,None)
reader=fn('GEOSGeoJSONReader_create',P,[])() if hasattr(lib,'GEOSGeoJSONReader_create') else None
wktreader=fn('GEOSWKTReader_create',P,[])()
readwkt=fn('GEOSWKTReader_read',P,[P,C.c_char_p])
_union=fn('GEOSUnion',P,[P,P]);_diff=fn('GEOSDifference',P,[P,P]);_inter=fn('GEOSIntersection',P,[P,P]);_buf=fn('GEOSBuffer',P,[P,D,I]);_tri=fn('GEOSDelaunayTriangulation',P,[P,D,I])
_precision=fn('GEOSGeom_setPrecision',P,[P,D,I])
_valid=fn('GEOSisValid',C.c_byte,[P]);_empty=fn('GEOSisEmpty',C.c_byte,[P]);_area=fn('GEOSArea',I,[P,C.POINTER(D)]);_dist=fn('GEOSDistance',I,[P,P,C.POINTER(D)])
_type=fn('GEOSGeomTypeId',I,[P]);_num=fn('GEOSGetNumGeometries',I,[P]);_nth=fn('GEOSGetGeometryN',P,[P,I]);_ext=fn('GEOSGetExteriorRing',P,[P]);_nh=fn('GEOSGetNumInteriorRings',I,[P]);_hole=fn('GEOSGetInteriorRingN',P,[P,I])
_seq=fn('GEOSGeom_getCoordSeq',P,[P]);_sz=fn('GEOSCoordSeq_getSize',I,[P,C.POINTER(C.c_uint)]);_x=fn('GEOSCoordSeq_getX',I,[P,C.c_uint,C.POINTER(D)]);_y=fn('GEOSCoordSeq_getY',I,[P,C.c_uint,C.POINTER(D)])
_cent=fn('GEOSPointOnSurface',P,[P]);_destroy=fn('GEOSGeom_destroy',None,[P])
def coordstr(p):return '%.17g %.17g'%(p[0],p[1])
def load(g):
    typ=g['type'];c=g['coordinates']
    if typ=='Point':s='POINT ('+coordstr(c)+')'
    elif typ=='LineString':s='LINESTRING ('+','.join(map(coordstr,c))+')'
    elif typ=='Polygon':s='POLYGON ('+','.join('('+','.join(map(coordstr,r))+')' for r in c)+')'
    else:raise ValueError(typ)
    ptr=readwkt(wktreader,s.encode());assert ptr and _valid(ptr),'Invalid '+typ
    return G(ptr)
def polygon(rings):return load({'type':'Polygon','coordinates':rings})
def box(x0,y0,x1,y1):return polygon([[[x0,y0],[x1,y0],[x1,y1],[x0,y1],[x0,y0]]])
def point(p):return load({'type':'Point','coordinates':p})
def coords(ptr):
    seq=_seq(ptr);n=C.c_uint();_sz(seq,C.byref(n));out=[]
    for i in range(n.value):
        x=D();y=D();_x(seq,i,C.byref(x));_y(seq,i,C.byref(y));out.append([x.value,y.value])
    return out
class G:
    def __init__(self,p):assert p;self.p=p
    def __del__(self):
        if getattr(self,'p',None):_destroy(self.p);self.p=None
    def union(self,g):return G(_union(self.p,g.p))
    def diff(self,g):return G(_diff(self.p,g.p))
    def inter(self,g):return G(_inter(self.p,g.p))
    def buffer(self,d,res=3):return G(_buf(self.p,d,res))
    def precision(self,grid):return G(_precision(self.p,grid,0))
    @property
    def area(self):a=D();_area(self.p,C.byref(a));return a.value
    @property
    def empty(self):return bool(_empty(self.p))
    def distance(self,g):a=D();_dist(self.p,g.p,C.byref(a));return a.value
    def polygons(self):
        def walk(p):
            typ=_type(p)
            if typ==3:
                if not _empty(p):yield [coords(_ext(p))]+[coords(_hole(p,i)) for i in range(_nh(p))]
            elif typ in [6,7]:
                for i in range(_num(p)):yield from walk(_nth(p,i))
        return list(walk(self.p))
    def lines(self):
        def walk(p):
            typ=_type(p)
            if typ==1 and not _empty(p):yield coords(p)
            elif typ in [5,7]:
                for i in range(_num(p)):yield from walk(_nth(p,i))
        return list(walk(self.p))
    def representative(self):
        p=_cent(self.p);c=coords(p)[0];_destroy(p);return c
    def triangles(self,_repair_depth=0):
        """Intersect a Delaunay partition with the original polygon before ear clipping.
        Every courtyard and concavity is retained, and total triangle area is checked.
        """
        if self.empty:return []
        polys=self.polygons()
        if all(len(p)==1 for p in polys):
            tris=[t for p in polys for t in earclip(p[0])]
            total=sum(abs(cross(*t))/2 for t in tris)
            assert abs(total-self.area)<max(1e-5,self.area*1e-8),(total,self.area)
            return tris
        delaunay=G(_tri(self.p,0,0));tris=[]
        for rings in delaunay.polygons():
            clip=polygon(rings).inter(self)
            for poly in clip.polygons():
                assert len(poly)==1,'Unexpected hole within Delaunay cell'
                tris.extend(earclip(poly[0]))
        total=sum(abs(cross(*t))/2 for t in tris)
        if abs(total-self.area)>=max(1e-5,self.area*1e-8):
            from pathlib import Path
            Path('/tmp/preview_triangulation_failure.json').write_text(json.dumps({'rings':self.polygons(),'triangles':tris,'area':self.area,'triangle_area':total}))
            # A GEOS Delaunay overlay can leave a narrow uncovered component
            # along a tile edge. Recover the exact geometric remainder rather
            # than moving source vertices or silently accepting a terrain hole.
            tolerance=max(1e-5,self.area*1e-8)
            assert _repair_depth<3 and total<self.area,(total,self.area)
            covered=merge(polygon([t+[t[0]]]) for t in tris)
            assert abs(covered.area-total)<tolerance,'Overlapping triangles'
            assert covered.diff(self).area<tolerance,'Triangles outside source'
            remainder=self.diff(covered)
            assert abs(remainder.area-(self.area-total))<tolerance
            for poly in remainder.polygons():
                tris.extend(earclip(poly[0]) if len(poly)==1 else polygon(poly).triangles(_repair_depth+1))
            total=sum(abs(cross(*t))/2 for t in tris)
            assert abs(total-self.area)<tolerance,(total,self.area)
        return tris
def merge(items):
    items=list(items)
    if not items:return box(0,0,.001,.001).diff(box(-1,-1,1,1))
    while len(items)>1:items=[items[i].union(items[i+1]) if i+1<len(items) else items[i] for i in range(0,len(items),2)]
    return items[0]
def cross(a,b,c):return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
def earclip(ring):
    p=ring[:-1] if ring[0]==ring[-1] else ring[:]
    # Remove near-duplicate vertices sequentially. Removing collinear points in
    # parallel can erase both copies of a corner from an intersection sliver.
    changed=True
    while changed and len(p)>3:
        changed=False
        for j in range(len(p)):
            a,b,c=p[j-1],p[j],p[(j+1)%len(p)]
            if (a[0]-b[0])**2+(a[1]-b[1])**2<1e-16 or abs(cross(a,b,c))<1e-10:
                p.pop(j);changed=True;break
    if len(p)<3:return []
    if sum(a[0]*b[1]-b[0]*a[1] for a,b in zip(p,p[1:]+p[:1]))<0:p.reverse()
    out=[];ids=list(range(len(p)))
    while len(ids)>3:
        for j in range(len(ids)):
            a,b,c=[ids[k%len(ids)] for k in [j-1,j,j+1]]
            if cross(p[a],p[b],p[c])<=1e-10:continue
            if any(all(q>=-1e-10 for q in [cross(p[a],p[b],p[k]),cross(p[b],p[c],p[k]),cross(p[c],p[a],p[k])]) for k in ids if k not in [a,b,c]):continue
            out.append([p[a],p[b],p[c]]);ids.pop(j);break
        else:raise ValueError('Failed ear clipping')
    out.append([p[i] for i in ids]);return out
