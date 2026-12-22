from pathlib import Path
import json,csv,hashlib,xml.etree.ElementTree as ET,html
from build_geodata import enu
ROOT=Path(__file__).resolve().parents[1]
DEST=ROOT/'evidence/media';D=ROOT/'derived'
source=json.loads((ROOT/'raw/media/manifest.json').read_text('utf-8'))
extraction=json.loads((DEST/'extraction_manifest.json').read_text('utf-8'))
rows=[
 {'id':'V01','file':'IMG_6012.MOV','time':'00:00–00:04','frame':'IMG_6012/frame_004.000s.jpg','object':'Светлый фасад с декоративными простенками; параллельная дорожка и деревья','location':'Корпус 12, южная сторона учебного отрезка','osm':'way/32791722','basis':'Фасад сопоставлен с авторским фото корпуса 12; красный корпус 3 на противоположной стороне и общая планировка аллеи согласуются с картой','status':'Объект сопоставлен; точка камеры и участок кромки требуют проверки'},
 {'id':'V02','file':'IMG_6012.MOV','time':'00:06–00:12','frame':'IMG_6012/frame_006.000s.jpg','object':'Красный учебный корпус, низкая светлая пристройка и ряд деревьев','location':'Вероятно корпус 3 напротив корпуса 12','osm':'way/32791874','basis':'Расположение напротив узнаваемого корпуса 12; цвет/композиция западного объёма согласуются с фото, адрес в кадре не прочитан','status':'Требует проверки: вероятная идентификация корпуса 3'},
 {'id':'V03','file':'IMG_6012.MOV','time':'00:14–00:18','frame':'IMG_6012/frame_018.000s.jpg','object':'Асфальтовое боковое примыкание к светлому корпусу; бордюр, урна, боковая дорожка','location':'Подход к корпусу 12; конкретный OSM-путь не выбран','osm':'way/32791722','basis':'Один непрерывный ролик с узнаваемым фасадом; положение относительно главной аллеи видно, но узел подхода не локализован','status':'Примыкание видно; точная привязка и габариты требуют проверки'},
 {'id':'V04','file':'IMG_6013.MOV','time':'00:00–00:05','frame':'IMG_6013/frame_005.000s.jpg','object':'Обратная перспектива аллеи, светлый корпус слева, высотное здание вдали, лужи у края','location':'Учебный отрезок у корпуса 12; вероятный взгляд на запад','osm':'way/32791722','basis':'Светлый фасад согласуется с V01; противоположная перспектива и высотка дают гипотезу направления. Саму высотку однозначно не идентифицировали','status':'Требует проверки направления и места; координаты камеры не назначены'},
 {'id':'V05','file':'IMG_6013.MOV','time':'00:40–01:05','frame':'IMG_6013/frame_065.000s.jpg','object':'Красный корпус с круглым глухим башенным объёмом и нависающим завершением','location':'Корпус 3, северная сторона аллеи','osm':'way/32791874','basis':'Характерное завершение башни совпадает с авторской фотофиксацией корпуса 3; фасад/двор и соседство корпуса 12 согласуются с картой','status':'Объект сопоставлен; точная камера не определена'},
 {'id':'V06','file':'IMG_6013.MOV','time':'01:30–01:34.967','frame':'IMG_6013/frame_094.967s.jpg','object':'Красный корпус с округлым остеклённым выступом, кондиционером и входом в глубине двора','location':'Корпус 2, Лиственничная аллея, 4','osm':'way/32791585','basis':'Совпадают круглый выступ, рисунок окон, кондиционер, низкая пристройка и взаимное положение дворового входа с первичной фотофиксацией корпуса 2; далее в ролике идентифицирована пара 26/24','status':'Объект сопоставлен; координата камеры и положение примыкания не измерены'},
 {'id':'V07','file':'IMG_6013.MOV','time':'01:45–01:55','frame':'IMG_6013/frame_105.000s.jpg','object':'Металлическая ограда, газон/площадка и боковая дорожка','location':'Северная сторона учебного коридора между корпусами 3 и 26, предположительно район 23','osm':'','basis':'Контекст соседних кадров; нет читаемого указателя и однозначного контура площадки','status':'Требует проверки; ограда не оцифрована по кадру'},
 {'id':'V08','file':'IMG_6013.MOV','time':'02:25–02:35','frame':'IMG_6013/frame_150.000s.jpg','object':'Трактор на постаменте перед длинным кирпичным фасадом; напротив светлый корпус','location':'Корпус 26 и памятник «Слава труженикам села»','osm':'node/5743698774;way/32791835','basis':'OSM содержит памятник-трактор у корпуса 26; одновременно видны соответствующий фасад, входы/дорожки и противоположный корпус 24. Официальный адрес 26 — Лиственничная, 7','status':'Привязка к паре объект/место подтверждена сопоставлением; точка камеры не определена'},
 {'id':'V09','file':'IMG_6013.MOV','time':'02:45–02:55','frame':'IMG_6013/frame_170.000s.jpg','object':'Светлый трёхэтажный корпус с входом по ступеням, козырьком, скамьями и крупной сеткой окон','location':'Корпус 24, северный фасад, Лиственничная аллея, 6','osm':'way/32791586','basis':'Расположение напротив идентифицированного корпуса 26/трактора и у прудов; фасад согласуется с фото корпуса 24. Синяя табличка различима, её текст не считался надёжно прочитанным','status':'Объект сопоставлен по совокупности ориентиров; ширины и ступени не измерены'},
 {'id':'V10','file':'IMG_6013.MOV','time':'03:00','frame':'IMG_6013/frame_180.000s.jpg','object':'Кирпичный фасад, вход со ступенями, боковая площадка, дерево у подхода','location':'Главный подход к корпусу 26','osm':'way/32791835','basis':'Непрерывность ролика от трактора и та же протяжённая стена напротив корпуса 24; совпадает с официальной адресной привязкой','status':'Объект сопоставлен; контур посадочной/разворотной площадки не установлен'},
 {'id':'V11','file':'IMG_6013.MOV','time':'03:20–03:35','frame':'IMG_6013/frame_210.000s.jpg','object':'Боковой проход, ограда и деревья у торца светлого здания','location':'Предположительно восточный торец корпуса 24 и подход к Среднему Фермскому пруду','osm':'way/32791586;way/27632034','basis':'Положение относительно уже сопоставленных корпусов 24/26 соответствует прудам на карте; поверхность воды и весь берег не различимы достаточно уверенно','status':'Требует проверки: привязка ограды/берега и возможность проезда'},
 {'id':'P01','file':'photo_2_2026-11-01_14-46-07.jpg (второй JPG — точный дубликат)','time':'Время съёмки неизвестно','frame':'../../../media/references/fieldwork/photo_2_2026-11-01_14-46-07.jpg','object':'Кирпично-стеклянный фасад, широкий ступенчатый вход, мощёный двор, фонари на тумбах, скамьи, газоны и деревья','location':'Центральная научная библиотека имени Н. И. Железнова, Лиственничная аллея, 2 к1','osm':'way/32791721;node/1205463816','basis':'Фасад с вертикальными выступами, членение остекления, цоколь и ступени совпадают с опубликованным фото объекта; официальный адрес и подпись кампусной схемы совпадают с OSM-контуром','status':'Идентификация здания подтверждена совокупностью источников; камера, дата и размеры неизвестны'}
]
with (ROOT/'evidence/video_alignment.csv').open('w',encoding='utf-8-sig',newline='') as out:
    wr=csv.DictWriter(out,fieldnames=['id','file','time','object','location','osm','basis','status','frame']);wr.writeheader();wr.writerows(rows)
    for n in ['IMG_6014.mp4','IMG_6015.mp4','IMG_6016.mp4']:
        wr.writerow({'file':n,'status':'Не предоставлен; разбор не выполнен'})
(DEST/'alignment.json').write_text(json.dumps(rows,ensure_ascii=False,indent=2),'utf-8')

raw=ET.parse(ROOT/'raw/corridor_context.osm').getroot();nodes={n.get('id'):n for n in raw.findall('node')}
existing={f['id']:f for f in json.loads((D/'existing.geojson').read_text('utf-8'))['features']}
landmarks=[]
for nid in ['1205463816','1264096918','5743698774']:
    n=nodes[nid];t={x.get('k'):x.get('v') for x in n.findall('tag')}
    landmarks.append({'type':'Feature','id':'node/'+nid,'properties':{'name':t.get('name'),'osm_id':int(nid),'osm_type':'node','osm_version':int(n.get('version')),'osm_timestamp':n.get('timestamp'),'tags':t,'source_file':'raw/corridor_context.osm','source_url':'https://www.openstreetmap.org/node/'+nid,'evidence':'mapped_OSM_landmark; media corroboration only where listed','footprint_m':None,'height_m':None,'camera_position':None},'geometry':{'type':'Point','coordinates':[float(n.get('lon')),float(n.get('lat'))]}})
observed=[]
for fid in sorted({a for row in rows for a in row['osm'].split(';') if a.startswith('way/')}):
    original=existing[fid]
    rr=[r for r in rows if fid in r['osm'].split(';')]
    observed.append({'type':'Feature','id':fid,'geometry':original['geometry'],'properties':{'name':original['properties']['tags'].get('name',fid),'role':'referenced_OBJECT_geometry_NOT_camera_or_track','evidence_rows':[r['id'] for r in rr],'alignment_status':[r['status'] for r in rr],'camera_lonlat':None,'surveyed_dimensions':None,'osm_source':original['properties']['source_url']}})
for name,features in [('landmarks',landmarks),('media_object_references',observed)]:
    (D/(name+'.geojson')).write_text(json.dumps({'type':'FeatureCollection','name':name,'attribution':'© OpenStreetMap contributors; ODbL 1.0; https://www.openstreetmap.org/copyright','features':features},ensure_ascii=False,indent=2),'utf-8')

def esc(s):return html.escape(str(s),quote=True)
cards=[]
for row in rows:
    path=row['frame']
    assert (DEST/path).resolve().is_file(),path
    cards.append('<article id="'+row['id']+'"><h2>'+esc(row['id']+' · '+row['file']+' · '+row['time'])+'</h2><a href="'+esc(path)+'"><img loading="lazy" src="'+esc(path)+'"></a><p><b>Видно:</b> '+esc(row['object'])+'</p><p><b>Место:</b> '+esc(row['location'])+'</p><p><b>Основание:</b> '+esc(row['basis'])+'</p><p class="status">'+esc(row['status'])+'</p></article>')
page='''<!doctype html><html lang="ru"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Привязка видео и фото — Лиственничная аллея</title><style>body{font:16px/1.5 system-ui;background:#f5f4ef;color:#203a3d;margin:0}header{padding:24px;max-width:1100px;margin:auto}main{display:grid;grid-template-columns:repeat(auto-fit,minmax(380px,1fr));gap:20px;max-width:1500px;margin:0 auto;padding:20px}article{background:white;padding:20px;border:1px solid #ddd;border-radius:8px}h1{font-size:26px}h2{font-size:18px}img{width:100%;height:260px;object-fit:contain;background:#f7f7f5}.status{border-left:4px solid #bd8a33;padding-left:12px}a{color:#1b7176}p{margin:8px 0}</style><header><h1>Лиственничная аллея · разбор двух MOV и одного уникального фото</h1><p>Подписи времени — внутри соответствующего видео по декодеру. Координаты камеры и физические размеры не назначены. Сходство одного фасада не использовалось как достаточная геопривязка.</p><a href="../../../README.md">О проекте</a> · <a href="../../maps/media_anchors.png">Схема объектов</a> · <a href="IMG_6012/contact_01.jpg">Все кадры 6012</a> · <a href="IMG_6013/contact_01.jpg">6013: 0–95 с</a> · <a href="IMG_6013/contact_02.jpg">6013: 100–195 с</a> · <a href="IMG_6013/contact_03.jpg">6013: 200–216 с</a></header><main>CARDS</main></html>'''
(DEST/'gallery.html').write_text(page.replace('CARDS',''.join(cards)),'utf-8')
# Compact overview contact sheet uses only user-derived frames, not reference photos.
from PIL import Image,ImageDraw,ImageFont
font=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',19)
sheet=Image.new('RGB',(1600,((len(rows)+3)//4)*290),'#eef0ec')
for i,row in enumerate(rows):
    im=Image.open((DEST/row['frame']).resolve());im.thumbnail((384,230))
    x=(i%4)*400;y=(i//4)*290
    sheet.paste(im,(x+(400-im.width)//2,y+5));draw=ImageDraw.Draw(sheet)
    draw.text((x+10,y+240),row['id']+'  '+('6012' if '6012' in row['file'] else '6013' if '6013' in row['file'] else 'Фото'),font=font,fill='#234044')
    draw.text((x+10,y+263),row['time'],font=font,fill='#234044')
sheet.save(DEST/'keyframes.jpg',quality=92)

# Dedicated object map; never marks estimated camera positions.
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
plt.rcParams['font.family']='DejaVu Sans'
fig,ax=plt.subplots(figsize=(13,8));fig.patch.set_facecolor('#fafaf7');ax.set_facecolor('#f5f4ef')
for f in existing.values():
    g=f['geometry'];cat=f['properties']['category']
    if g['type']=='Polygon' and cat in ['buildings','water']:
        color='#accfdb' if cat=='water' else '#d8d1c4'
        ax.add_patch(Polygon([enu(p) for p in g['coordinates'][0]],fc=color,ec='#929b9b',lw=.5))
    elif g['type']=='LineString' and cat=='network':
        pp=[enu(p) for p in g['coordinates']];ax.plot(*zip(*pp),c='#a2adaa',lw=.6)
labels={'way/32791721':('Библиотека · P01',-50,-30),'way/32791722':('Корпус 12 · V01',-15,-25),'way/32791874':('Корпус 3 · V05',-45,45),'way/32791585':('Корпус 2 · V06',-100,-10),'way/32791586':('Корпус 24 · V09',25,-18),'way/32791835':('Корпус 26 · V08/10',-50,50)}
for f in observed:
    if f['id'] not in labels:continue
    cc=f['geometry']['coordinates'][0];pp=[enu(p) for p in cc]
    ax.add_patch(Polygon(pp,fc='#d0a44b',alpha=.6,ec='#a3731e',lw=1))
    x=sum(p[0] for p in pp[:-1])/len(pp[:-1]);y=sum(p[1] for p in pp[:-1])/len(pp[:-1]);text,dx,dy=labels[f['id']]
    ax.annotate(text,(x,y),(x+dx,y+dy),fontsize=9,bbox={'fc':'#fafaf7','ec':'none','alpha':.9},arrowprops={'arrowstyle':'-','lw':.8})
tractor=landmarks[2];x,y=enu(tractor['geometry']['coordinates']);ax.scatter(x,y,c='#b04c30',s=45,zorder=8)
ax.annotate('Трактор · OSM 5743698774',(x,y),(x+35,y+25),fontsize=9,arrowprops={'arrowstyle':'-','color':'#b04c30'})
ax.set_xlim(-45,460);ax.set_ylim(-105,265);ax.set_aspect('equal');ax.set_xlabel('X — восток, м (ENU)');ax.set_ylabel('Y — север, м');ax.grid(alpha=.15)
fig.suptitle('Объекты, сопоставленные с видео и фото',fontsize=18,c='#234044')
fig.text(.08,.91,'Подсвечены OSM-контуры объектов. Точки камеры и траектория прогулки не восстановлены.',fontsize=10)
fig.text(.08,.035,'© OpenStreetMap contributors · ODbL 1.0 · https://www.openstreetmap.org/copyright',fontsize=9)
fig.subplots_adjust(top=.86,bottom=.12);fig.savefig(ROOT/'maps/media_anchors.png',dpi=150);plt.close(fig)
print('Alignment rows:',len(rows),'landmarks:',len(landmarks),'object references:',len(observed))
