from pathlib import Path
import json,csv,hashlib,zipfile,re
from PIL import Image
ROOT=Path(__file__).resolve().parents[1]
manifest=json.loads((ROOT/'raw/media/manifest.json').read_text('utf-8'))
checks={}
for row in manifest:
    stored=ROOT/row['stored_file']
    assert stored.stat().st_size==row['bytes']
    assert hashlib.sha256(stored.read_bytes()).hexdigest()==row['sha256']
    original=Path(row['provided_path'])
    # Windows paths are not native Linux paths; recheck only when accessible.
    if original.is_file():assert hashlib.sha256(original.read_bytes()).hexdigest()==row['sha256']
assert manifest[2]['sha256']==manifest[3]['sha256'] and manifest[3]['duplicate_of']==manifest[2]['provided_name']
checks['source_copies_sha256_valid']=True
checks['two_jpg_names_are_one_exact_image']=True
meta=json.loads((ROOT/'evidence/media/extraction_manifest.json').read_text('utf-8'))
count=0
for v in meta['videos']:
    labels=[]
    for f in v['frames']:
        p=ROOT/f['path'];im=Image.open(p);im.verify()
        assert f['label_elapsed_s']==max(0,f['decoder_pos_msec_s'])
        assert 0<=f['label_elapsed_s']<=v['duration_from_count_s']
        labels.append(f['label_elapsed_s']);count+=1
    assert labels==sorted(labels)
    assert len(set(labels))==len(labels)
checks['decoded_frames_valid']=count
assert count==55
checks['frame_labels_use_decoder_time_not_average_fps']=True
rows=json.loads((ROOT/'evidence/media/alignment.json').read_text('utf-8'))
assert len(rows)==12
for row in rows:assert (ROOT/'evidence/media'/row['frame']).resolve().is_file()
checks['alignment_rows_and_links_valid']=len(rows)
gallery=(ROOT/'evidence/media/gallery.html').read_text('utf-8')
for link in re.findall(r'(?:href|src)="([^"]+)"',gallery):
    assert (ROOT/'evidence/media'/link).resolve().is_file(),link
checks['gallery_links_valid']=True
for name in ['landmarks','media_object_references']:
    data=json.loads((ROOT/'derived'/(name+'.geojson')).read_text('utf-8'))
    for f in data['features']:
        p=f['properties']
        for key in ['camera_lonlat','camera_position','surveyed_dimensions','footprint_m','height_m']:
            if key in p:assert p[key] is None
checks['no_camera_coordinates_or_dimensions_inferred']=True
old=ROOT.parent/'outputs/listvennichnaya_geographic_basis_2026-11-01.zip'
with zipfile.ZipFile(old) as z:
    for name in ['existing.geojson','existing.enu.json','boundary.geojson','proposals.geojson','candidate_loops.geojson','crs.json']:
        assert z.read('campus_geodata/derived/'+name)==(ROOT/'derived'/name).read_bytes(),name
checks['baseline_geodata_identical_to_delivered_v1']=True
assert (ROOT.parent/'README.md').is_file()
checks['main_readme_exists']=True
(ROOT/'evidence/media_validation.json').write_text(json.dumps(checks,ensure_ascii=False,indent=2),'utf-8')
print(json.dumps(checks,ensure_ascii=False,indent=2))
