"""Проверка покрытия газона и восстановление пропущенных верхних visual-граней.

План, физические меши и дорожные поверхности не меняются. Треугольники
проверяются по их реальным XY, а не только по сумме площадей полигонов.
"""
import xml.etree.ElementTree as ET
import math
import numpy as np
NS={'c':'http://www.collada.org/2005/11/COLLADASchema'}

def top_triangles(path):
    tree=ET.parse(path);positions=[float(v) for v in tree.find('.//c:source[@id="pos"]/c:float_array',NS).text.split()]
    xyz=[positions[i:i+3] for i in range(0,len(positions),3)]
    node=tree.find('.//c:triangles',NS);stride=1+max(int(n.attrib['offset']) for n in node.findall('c:input',NS));indices=[int(v) for v in node.find('c:p',NS).text.split()][::stride]
    triangles=[]
    for i in range(0,len(indices),3):
        a,b,c=[xyz[k] for k in indices[i:i+3]]
        area=(b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
        if max(abs(p[2]) for p in [a,b,c])<1e-6 and area>1e-8:
            triangles.append([a[:2],b[:2],c[:2]])
    return np.array(triangles).reshape(-1,3,2)

def cover(triangles,G):
    return G.merge(G.polygon([[a,b,c,a]]) for a,b,c in triangles.tolist())

def build(root,Mesh,add,G,terrain,write):
    model=root/'models/listvennichnaya_preview_environment'
    # Rebuild the polygon collection exactly as the exported ENU registry.
    target=G.merge(G.polygon(p) for p in terrain.polygons())
    rendered=np.concatenate([top_triangles(model/'meshes'/(name+'_visual.dae')) for name in ['ground','grass']])
    parts=[];fallbacks=[]
    def subtract_tile(triangles,box,depth=0):
        x0,y0,x1,y1=box;mask=G.box(*box);part=target.inter(mask)
        if part.area<.00001:return []
        selected=triangles[(np.max(triangles[:,:,0],axis=1)>=x0)&(np.min(triangles[:,:,0],axis=1)<=x1)&(np.max(triangles[:,:,1],axis=1)>=y0)&(np.min(triangles[:,:,1],axis=1)<=y1)]
        shown=cover(selected,G)
        try:raw=part.diff(shown.buffer(.00001))
        except AssertionError:
            # Keep overlays local: the legacy GEOS engine can reject a single
            # kilometre-wide overlay even though its input rings are valid.
            if depth<4:
                xm,ym=(x0+x1)/2,(y0+y1)/2
                return [p for child in [(x0,y0,xm,ym),(xm,y0,x1,ym),(x0,ym,xm,y1),(xm,ym,x1,y1)] for p in subtract_tile(selected,child,depth+1)]
            fallbacks.append(box)
            raw=part.precision(.0001).buffer(0).diff(shown.precision(.0001).buffer(.0002))
        return [G.polygon(p) for p in raw.polygons() if G.polygon(p).area>.02]
    points=[p for poly in target.polygons() for ring in poly for p in ring]
    boxes=[(x,y,x+64,y+64) for x in range(math.floor(min(p[0] for p in points)/64)*64,math.ceil(max(p[0] for p in points)/64)*64,64) for y in range(math.floor(min(p[1] for p in points)/64)*64,math.ceil(max(p[1] for p in points)/64)*64,64)]
    for box in boxes:parts.extend(subtract_tile(rendered,box))
    missing=G.merge(parts);mesh=Mesh();mesh.surface(missing,0,tile=4)
    if not missing.empty:
        add('terrain_visual_repairs',mesh,(.31,.39,.24,1),False,shadows=False)
    actual=top_triangles(model/'meshes/terrain_visual_repairs_visual.dae') if mesh.v else np.empty((0,3,2))
    combined=np.concatenate([rendered,actual])
    large=[p.area for box in boxes for p in subtract_tile(combined,box)]
    assert not large,('Остались пропуски поверхности',large)
    write(root/'docs/terrain_repairs_audit.json',{'method':'Локальное сравнение сохранённых полигонов terrain и реальных верхних треугольников ground/grass, клетки 64 м с дроблением проблемных наложений','derived_overlay_grid_m':.0001 if fallbacks else None,'overlay_fallback_tiles':fallbacks,'visual_repair_area_m2':missing.area,'patches':len(parts),'triangles':len(mesh.v)//3,'remaining_holes_over_0_02m2':large,'physical_meshes_changed':False,'road_geometry_changed':False,'source':'Существующее разбиение ENU-покрытий; не новое картографирование и не расширение границы'})
