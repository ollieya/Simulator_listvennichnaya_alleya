"""Download original evidence; never reinterpret road centrelines as pavement edges."""
import urllib.request
import pathlib
import json
import datetime
import hashlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
RAW = ROOT / 'raw'
RAW.mkdir(parents=True, exist_ok=True)
MANIFEST = RAW / 'manifest.json'
records = json.loads(MANIFEST.read_text('utf-8')) if MANIFEST.exists() else []

def fetch(url, name, data=None):
    req = urllib.request.Request(url, data=data, headers={'User-Agent': 'TimiryazevCampusResearch/1.0 (educational geographic evidence)', 'Accept': '*/*'})
    at = datetime.datetime.now(datetime.timezone.utc).isoformat()
    try:
        with urllib.request.urlopen(req, timeout=150) as res:
            body = res.read()
            info = {'requested_url': url, 'resolved_url': res.url, 'retrieved_at_utc': at,
                    'http_status': res.status, 'content_type': res.headers.get('Content-Type'),
                    'last_modified': res.headers.get('Last-Modified'), 'file': name,
                    'sha256': hashlib.sha256(body).hexdigest(), 'bytes': len(body)}
        (RAW / name).write_bytes(body)
        records.append(info)
        print(json.dumps(info, ensure_ascii=False), flush=True)
    except Exception as e:
        records.append({'requested_url':url, 'retrieved_at_utc':at, 'file':name, 'error':str(e)})
        print(url, str(e), flush=True)
    MANIFEST.write_text(json.dumps(records, ensure_ascii=False, indent=2), 'utf-8')

if __name__ == '__main__':
    if len(sys.argv) == 3:
        fetch(sys.argv[1], sys.argv[2])
    else:
        fetch('https://api.openstreetmap.org/api/0.6/way/110775114/full.json', 'way_110775114_full.json')
        for path,name in [('student-life/skhema-territorii','campus_scheme.html'),('sveden/common/','official_addresses.html'),('student-life/studencheskii-gorodok','dormitories.html')]:
            fetch('https://www.timacad.ru/'+path,name)
