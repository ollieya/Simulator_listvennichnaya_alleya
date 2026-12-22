"""Убирает неподтверждённый декор старой художественной текстуры корпуса 12.

UV здесь определяет место исправления артефакта рендера, а не число реальных окон.
Фотографии 2024 года подтверждают простые филёнки без венков.
"""
import math,json

def build(root,Mesh,add,G,bgeom,photo_cfg,oriented,write):
    cfg=photo_cfg['buildings']['way/32791722'];geom=bgeom['way/32791722']
    ring=oriented(geom.polygons()[0][0]);mesh=Mesh();uv=[];along=0;count=0
    height=cfg.get('visual_height_m',json.loads((root/'config/assumptions.json').read_text())['building_heights']['way/32791722']['value']);tile=cfg['tile_width_m']
    for edge,(a,b) in enumerate(zip(ring,ring[1:])):
        length=math.dist(a,b)
        if edge in cfg['outer_edges']:
            ux,uy=(b[0]-a[0])/length,(b[1]-a[1])/length;nx,ny=uy,-ux
            lo,hi=along/tile,(along+length)/tile
            for repeat in range(math.floor(lo)-1,math.ceil(hi)+1):
                for center in [.096,.255,.420,.585,.750,.914]:
                    left,right=max(lo,repeat+center-.053),min(hi,repeat+center+.053)
                    if right-left<.01:continue
                    def p(u,v):return [a[0]+ux*(u*tile-along)+nx*.065,a[1]+uy*(u*tile-along)+ny*.065,v*height]
                    mesh.quad(p(left,.602),p(right,.602),p(right,.653),p(left,.653))
                    uv.extend([[0,0],[1,0],[1,1],[0,0],[1,1],[0,1]]);count+=1
        along+=length
    add('corpus12_plain_panels',mesh,(.78,.74,.64,1),False,texture_uv=uv,shadows=False)
    write(root/'docs/photo_corrections_audit.json',{'source':'Commons Moscow - Listvenichnaya 2 - 2024-04-20 - p12.jpg; IMG_6012 00:04','change':'Неподтверждённые венки синтетического фасада закрыты простыми филёнками','panels_in_render':count,'window_count_is_not_measurement':True,'remaining':'Прежняя повторяемость и скрытые оконные оси приблизительны; исходный PNG сохранён для восстановления'})
