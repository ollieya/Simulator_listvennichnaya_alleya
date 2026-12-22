import xml.etree.ElementTree as ET
import json, pathlib, sys
sys.stdout.reconfigure(encoding='utf-8')
r=ET.parse(pathlib.Path(__file__).resolve().parents[1]/'raw/corridor_context.osm').getroot()
nodes={n.get('id'): n for n in r.findall('node')}
ways={n.get('id'): n for n in r.findall('way')}
def tags(n): return {t.get('k'): t.get('v') for t in n.findall('tag')}
def center(n):
    ns=[nodes[a.get('ref')] for a in n.findall('nd') if a.get('ref') in nodes]
    return [round(sum(float(p.get(k)) for p in ns)/len(ns),7) for k in ['lat','lon']] if ns else []
for w in ways.values():
    t=tags(w)
    if ('Лиственнич' in t.get('name','') or ('building' in t and ('addr:housenumber' in t or 'name' in t)) or ('highway' in t and t.get('name'))):
        print(w.get('id'),center(w),json.dumps(t,ensure_ascii=False))
print('ENDPOINT CONNECTIONS')
for w in ways.values():
    if any(n.get('ref') in ['1250318677','5923131250'] for n in w.findall('nd')):
        print(w.get('id'),[n.get('ref') for n in w.findall('nd')],tags(w))
print('BARRIERS near middle')
for n in nodes.values():
    t=tags(n)
    if ('barrier' in t or 'traffic_sign' in t) and 55.833<float(n.get('lat'))<55.838 and 37.551<float(n.get('lon'))<37.572:
        print(n.get('id'),n.get('lat'),n.get('lon'),t)
print('RELATIONS',len(r.findall('relation')))
for n in r.findall('relation'):
    t=tags(n)
    if t.get('type')=='multipolygon' and ('building' in t or t.get('natural')=='water' or t.get('landuse') in ['grass','meadow'] or 'area:highway' in t):
        print(n.get('id'),t,len(n.findall('member')), 'missing',[(m.get('type'),m.get('ref')) for m in n.findall('member') if m.get('type')=='way' and m.get('ref') not in ways])
