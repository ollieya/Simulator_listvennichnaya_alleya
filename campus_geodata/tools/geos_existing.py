"""Minimal binding to Ubuntu's already installed GEOS C API; installs nothing."""
import ctypes as C
import ctypes.util

lib=C.CDLL(ctypes.util.find_library('geos_c'))
def fn(name,restype,args):
    f=getattr(lib,name);f.restype=restype;f.argtypes=args;return f
ptr=C.c_void_p; i=C.c_int; d=C.c_double
fn('initGEOS',None,[ptr,ptr])(None,None)
reader=fn('GEOSWKTReader_create',ptr,[])()
read=fn('GEOSWKTReader_read',ptr,[ptr,C.c_char_p])
union=fn('GEOSUnion',ptr,[ptr,ptr]); buffer=fn('GEOSBuffer',ptr,[ptr,d,i])
destroy=fn('GEOSGeom_destroy',None,[ptr])
intersects=fn('GEOSIntersects',C.c_byte,[ptr,ptr])
covers=fn('GEOSCovers',C.c_byte,[ptr,ptr])
exterior=fn('GEOSGetExteriorRing',ptr,[ptr])
seq=fn('GEOSGeom_getCoordSeq',ptr,[ptr])
size=fn('GEOSCoordSeq_getSize',i,[ptr,C.POINTER(C.c_uint)])
getx=fn('GEOSCoordSeq_getX',i,[ptr,C.c_uint,C.POINTER(d)])
gety=fn('GEOSCoordSeq_getY',i,[ptr,C.c_uint,C.POINTER(d)])
valid=fn('GEOSisValid',C.c_byte,[ptr])
def polygon(points):
    pp=points if points[0]==points[-1] else points+[points[0]]
    text='POLYGON (('+','.join('%.10f %.10f'%tuple(p) for p in pp)+'))'
    g=read(reader,text.encode())
    if not g or not valid(g):raise ValueError('Invalid coverage polygon')
    return g
def outer_points(g):
    ring=exterior(g)
    if not ring:raise ValueError('Expected one connected Polygon')
    s=seq(ring);n=C.c_uint();size(s,C.byref(n));pp=[]
    for k in range(n.value):
        x=d();y=d();getx(s,k,C.byref(x));gety(s,k,C.byref(y));pp.append([x.value,y.value])
    return pp
def retain_whole_buildings(initial,buildings,padding_m=2.0):
    boundary=polygon(initial)
    candidates=[polygon(points) for points in buildings]
    for iteration in range(20):
        changed=False
        for g in candidates:
            if intersects(boundary,g) and not covers(boundary,g):
                padded=buffer(g,padding_m,4);new=union(boundary,padded)
                destroy(padded);destroy(boundary);boundary=new;changed=True
        if not changed:break
    else:raise RuntimeError('Boundary expansion did not converge')
    pp=outer_points(boundary)
    for g in candidates:destroy(g)
    destroy(boundary)
    return pp
