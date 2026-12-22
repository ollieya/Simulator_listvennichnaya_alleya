from pathlib import Path
import json,math
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.path import Path as MPath
from matplotlib.patches import PathPatch,Polygon,Circle,Wedge
from matplotlib.lines import Line2D
from build_geodata import enu

ROOT=Path(__file__).resolve().parents[1]; OUT=ROOT/'maps';OUT.mkdir(exist_ok=True)
facts=json.loads((ROOT/'derived/existing.enu.json').read_text())['features']
plans=json.loads((ROOT/'derived/proposals.enu.json').read_text())['features']
loops=json.loads((ROOT/'derived/candidate_loops.enu.json').read_text())['features']
boundary=json.loads((ROOT/'derived/boundary.enu.json').read_text())['features'][0]['geometry']['coordinates'][0]
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'svg.fonttype':'none'})
def patch_polygon(ax,rings,**kwargs):
    vertices=[];codes=[]
    for ring in rings:
        # GEOS/OSM winding varies: force outer CCW and holes CW for nonzero fill.
        area=sum(a[0]*b[1]-a[1]*b[0] for a,b in zip(ring,ring[1:]))
        if (area>0)!=(len(vertices)==0):ring=list(reversed(ring))
        vertices+=ring;codes += [MPath.MOVETO]+[MPath.LINETO]*(len(ring)-2)+[MPath.CLOSEPOLY]
    p=PathPatch(MPath(vertices,codes),**kwargs);ax.add_patch(p);return p
def render(name,title,extent,detail=False):
    fig,ax=plt.subplots(figsize=(16,9.8));fig.patch.set_facecolor('#fafaf7');ax.set_facecolor('#f6f5ef')
    fig.subplots_adjust(left=.055,right=.98,bottom=.17,top=.88)
    for cat in ['landcover','water','buildings','network','barriers','furniture']:
        for f in facts:
            if f['properties']['category']!=cat:continue
            g=f['geometry'];c=g['coordinates'];t=f['properties']['tags']
            if g['type'] in ['Polygon','MultiPolygon']:
                color={'landcover':'#e1e8d7','water':'#a9d4e1','buildings':'#d2c9b8','network':'#e6ded0','barriers':'#a5a5a5'}[cat]
                polys=[c] if g['type']=='Polygon' else c
                for rings in polys:
                    patch_polygon(ax,rings,facecolor=color,edgecolor='#8e928d' if cat=='buildings' else 'none',lw=.55,zorder=2 if cat=='buildings' else 1)
            elif g['type']=='LineString':
                x,y=zip(*c)
                if cat=='network':ax.plot(x,y,c='#727d81' if t.get('highway') not in ['footway','path'] else '#a7b0b0',lw=.8 if detail else .55,zorder=3)
                elif cat=='barriers':ax.plot(x,y,c='#303c42',lw=.7,ls=(0,(2,2)),zorder=3)
                elif cat=='water':ax.plot(x,y,c='#7bb4c6',lw=.9,zorder=2)
            elif cat in ['barriers','furniture']:
                ax.scatter(*c,marker='x' if cat=='barriers' else '+',s=25 if detail else 14,c='#b07826' if cat=='barriers' else '#5e6b71',lw=.9,zorder=4)
    bx,by=zip(*boundary);ax.plot(bx,by,c='#24797c',lw=1.8,ls=(0,(6,3)),zorder=6)
    for f in plans:
        if f['geometry']['type']!='LineString':continue
        x,y=zip(*f['geometry']['coordinates']);phase=f['properties']['phase']
        ax.plot(x,y,lw=2.7,c='#ae285e' if phase==1 else '#7152b3',ls='-' if phase==1 else (0,(5,3)),zorder=7)
    for f in loops:
        x,y=zip(*f['geometry']['coordinates']);ax.plot(x,y,c='#c58a27',lw=1.5,ls=(0,(3,3)),zorder=6)
        if name=='overview':ax.text(510,-50,'К1: частный доступ,\nворота и шлагбаум — не принят',fontsize=8,color='#986619')
    for f in plans:
        if f['id'] not in ['T1','T4']:continue
        x,y=f['geometry']['coordinates'];ax.scatter(x,y,s=420 if detail else 290,marker='s',facecolors='none',edgecolors='#c58a27',lw=1.5,zorder=8)
        ax.annotate(f['id']+' ?',xy=(x,y),xytext=(15,-31 if f['id']=='T1' else 29),textcoords='offset points',color='#9b6b18',weight='bold',fontsize=10,arrowprops={'arrowstyle':'-','color':'#c58a27'},zorder=12)
    for f in plans[:5]:
        x,y=f['geometry']['coordinates'];sid=f['id'];phase=f['properties']['phase']
        ax.scatter(x,y,s=155 if detail else 115,c='#ae285e' if phase==1 else '#7152b3',edgecolors='white',lw=1.5,zorder=10)
        ax.text(x,y,sid[1:],ha='center',va='center',c='white',weight='bold',fontsize=10 if detail else 8,zorder=11)
    labels={'way/32791874':'Корпус 3','way/32791585':'Корпус 2','way/32791586':'Корпус 24¹','way/32791835':'Корпус 26¹','way/32791837':'Корпус 23¹',
            'way/32791721':'Библиотека','way/32791722':'Корпус 12','way/27874465':'Общ. 1','way/27874464':'Общ. 2','way/27874463':'Общ. 3','way/27874394':'Общ. 13',
            'way/32791292':'Общ. 4','way/32791293':'Общ. 5','way/32791294':'Корпус 25¹',
            'way/27632034':'Средний\nФермский пруд','way/27632040':'Нижний\nФермский пруд','relation/1822358':'Бассейн'}
    for f in facts:
        if f['id'] not in labels or f['geometry']['type'] not in ['Polygon','MultiPolygon']:continue
        g=f['geometry'];ring=g['coordinates'][0] if g['type']=='Polygon' else g['coordinates'][0][0]
        x=sum(p[0] for p in ring[:-1])/len(ring[:-1]);y=sum(p[1] for p in ring[:-1])/len(ring[:-1])
        if not(extent[0]<x<extent[1] and extent[2]<y<extent[3]):continue
        ax.text(x,y,labels[f['id']],ha='center',va='center',fontsize=8 if detail else 6.7,color='#273d42',zorder=9,
                bbox={'facecolor':'#fafaf7','alpha':.8,'edgecolor':'none','pad':1.2})
    # Named physical axes/areas, placed away from building labels.
    if name=='overview':
        ax.text(640,300,'ЛИСТВЕННИЧНАЯ АЛЛЕЯ',rotation=20,fontsize=11,c='#5e4c6e')
        ax.text(690,415,'Опытные поля: только ближайший край',rotation=15,fontsize=9,c='#70805e')
        ax.text(-43,-90,'Вход со стороны\nПетровской площади',fontsize=8,ha='right',c='#4c5c62')
        ax.text(890,120,'Подходы к общежитиям 4 и 5',fontsize=8,c='#5c526a')
    if name=='west_detail':
        ax.text(190,55,'Лиственничная аллея',rotation=20,c='#ae285e',fontsize=11)
        ax.annotate('Фиксированный столбик OSM\nПроезд и зазоры не проверены',xy=(0,0),xytext=(-45,-70),textcoords='data',ha='left',fontsize=9,c='#986619',arrowprops={'arrowstyle':'->','color':'#b07826'})
        ax.text(375,70,'Продолжение\nк студгородку →',c='#7152b3',fontsize=10)
    ax.set_xlim(extent[:2]);ax.set_ylim(extent[2:]);ax.set_aspect('equal',adjustable='box')
    ax.set_xlabel('X — восток, м (локальная ENU)');ax.set_ylabel('Y — север, м')
    ax.grid(lw=.4,alpha=.2)
    x0=extent[0]+(extent[1]-extent[0])*.055;y0=extent[2]+(extent[3]-extent[2])*.075
    scale=100 if not detail else 50
    ax.plot([x0,x0+scale],[y0,y0],c='#33464d',lw=3,zorder=20);ax.text(x0+scale/2,y0-12,str(scale)+' м',ha='center',fontsize=9)
    ax.annotate('С',xy=(.965,.94),xytext=(.965,.82),xycoords='axes fraction',ha='center',fontsize=12,arrowprops={'arrowstyle':'->','lw':1.5})
    fig.text(.055,.96,title,fontsize=21,weight='bold',c='#223f43')
    fig.text(.055,.918,'Географическая основа • 01.11.2026 • OSM ≠ геодезическая съёмка • зоны остановок — кандидаты',fontsize=11,c='#5d6a6b')
    handles=[Line2D([0],[0],c='#727d81',lw=1,label='Оси и контуры по OSM'),Line2D([0],[0],c='#24797c',lw=2,ls='--',label='Предлагаемый охват'),
             Line2D([0],[0],c='#ae285e',lw=3,label='Предложение: зоны 1–4'),Line2D([0],[0],c='#7152b3',lw=2,ls='--',label='Будущий этап / зона 5'),
             Line2D([0],[0],c='#c58a27',marker='s',markerfacecolor='none',ls='--',label='T? / К1 — требуют проверки')]
    fig.legend(handles=handles,loc='lower left',bbox_to_anchor=(.05,.075),ncol=3,frameon=False,fontsize=10)
    fig.text(.055,.052,'Толщина линий и размеры маркеров условные. Кромки, ширины, высоты и свободные проходы не подтверждены.',fontsize=10,c='#986619')
    fig.text(.055,.029,'© OpenStreetMap contributors · ODbL 1.0 · https://www.openstreetmap.org/copyright    |    ¹ Номер сопоставлен с официальной схемой/адресом.',fontsize=8.5,c='#5d6a6b')
    fig.savefig(OUT/(name+'.png'),dpi=180,facecolor=fig.get_facecolor());fig.savefig(OUT/(name+'_preview.png'),dpi=100,facecolor=fig.get_facecolor());fig.savefig(OUT/(name+'.svg'),facecolor=fig.get_facecolor());plt.close(fig)

render('overview','Лиственничная аллея · весь выбранный коридор',[-150,1290,-130,510])
render('west_detail','Четыре зоны остановок · учебная часть',[-55,465,-105,310],True)
render('east_detail','Студгородок · продолжение включено в основу',[620,1250,100,490],True)

v=json.loads((ROOT/'derived/vehicle_envelope.json').read_text())
fig,ax=plt.subplots(figsize=(10,8));ax.set_aspect('equal');ax.set_facecolor('#fafaf7')
icr=v['left_turn_icr_xy_m'];outer=v['continuous_full_turn_outer_radius_m'];inner=v['continuous_full_turn_inner_radius_m']
ax.add_patch(Wedge(icr,outer,0,360,width=outer-inner,fc='#ddd1e4',ec='#7152b3',alpha=.6))
for poly in v['component_polygons_at_max_left_steer_xy']:
    ax.add_patch(Polygon(poly,fc='#23898a',ec='#234b4f',alpha=.7))
ax.add_patch(Circle(icr,v['R_rear_axle_center_m'],fill=False,ls='--',ec='#ae285e',lw=1.4))
ax.scatter(*icr,c='black',s=25);ax.text(icr[0]+.3,icr[1],'Мгновенный центр поворота',fontsize=9)
ax.set_xlim(-11,9);ax.set_ylim(-4,16);ax.grid(alpha=.2);ax.set_xlabel('X относительно base_link, м');ax.set_ylabel('Y, м')
ax.set_title('Непрерывный след полного оборота на предельном рулении\nГеометрия шаттла из проекта; без привязки к площадке',fontsize=13)
fig.text(.1,.025,'R задней оси %.2f м · внешний диаметр %.2f м · без эксплуатационного запаса\nЭто не подтверждение разворота у S4. Подход и набор руления требуют отдельной траектории.'%(v['R_rear_axle_center_m'],2*outer),fontsize=10)
fig.subplots_adjust(bottom=.14);fig.savefig(OUT/'vehicle_sweep.png',dpi=160);plt.close(fig)

# Offline viewer; no tile servers or external dependencies.
html='''<!doctype html><html lang="ru"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Лиственничная аллея — географическая основа</title>
<style>body{font:16px system-ui;margin:0;background:#fafaf7;color:#223f43}header{padding:18px 24px;border-bottom:1px solid #ddd}button,a{font:inherit;margin:4px;padding:8px 12px;color:#245f64;cursor:pointer}#viewport{overflow:hidden;height:80vh;touch-action:none;cursor:grab}#drawing{transform-origin:0 0}#drawing svg{width:100%;height:auto}small{display:block;margin-top:8px;color:#647575}</style>
<header><b>Лиственничная аллея · географическая основа</b><br><button onclick="show('overview')">Весь коридор</button><button onclick="show('west_detail')">Зоны 1–4</button><button onclick="show('east_detail')">Студгородок</button><button onclick="reset()">Сброс масштаба</button><a href="../../README.md">О проекте</a><small>Колесо — масштаб; перетаскивание — перемещение. Линии не задают ширину дороги. © OpenStreetMap contributors · <a href="https://www.openstreetmap.org/copyright">ODbL 1.0</a></small></header><div id="viewport"><div id="drawing"></div></div><script>
const maps=MAPDATA;let scale=1,x=0,y=0,last=null;const draw=document.getElementById('drawing'),vp=document.getElementById('viewport');
function update(){draw.style.transform=`translate(${x}px,${y}px) scale(${scale})`}function reset(){scale=1;x=y=0;update()}function show(name){draw.innerHTML=maps[name];reset()}vp.addEventListener('wheel',e=>{e.preventDefault();let r=vp.getBoundingClientRect(),px=e.clientX-r.left,py=e.clientY-r.top,n=Math.max(.6,Math.min(12,scale*Math.exp(-e.deltaY*.0015)));x=px-(px-x)*n/scale;y=py-(py-y)*n/scale;scale=n;update()},{passive:false});vp.onpointerdown=e=>{last=[e.clientX,e.clientY];vp.setPointerCapture(e.pointerId)};vp.onpointermove=e=>{if(last){x+=e.clientX-last[0];y+=e.clientY-last[1];last=[e.clientX,e.clientY];update()}};vp.onpointerup=()=>last=null;show('overview');</script></html>'''
data={name:(OUT/(name+'.svg')).read_text().split('<svg',1)[1] for name in ['overview','west_detail','east_detail']}
data={k:'<svg'+v for k,v in data.items()}
(OUT/'atlas.html').write_text(html.replace('MAPDATA',json.dumps(data,ensure_ascii=False)),'utf-8')
print('Rendered overview, west/east details, vehicle sweep and offline atlas.')
