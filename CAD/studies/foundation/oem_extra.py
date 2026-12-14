"""Acquire goBILDA STEP by exact SKU from official server. Only new files. Hash for reproducible build."""
import io,zipfile,json,hashlib,urllib.request as u,sys,concurrent.futures,re
from pathlib import Path as P
def sha(data):return hashlib.sha256(data).hexdigest()
def fetch(k):
 assert re.fullmatch(r'[0-9]{4}-[0-9]{4}-[0-9]{4}',k)
 dst=P('cache')/(k+'.step');ref=P('cache')/(k+'.json')
 if dst.exists():print('cached',k,flush=True);return
 try:
  url='https://www.gobilda.com/content/step_files/'+k+'.zip'
  with u.urlopen(url,timeout=90) as r:b=r.read(55000000)
  with zipfile.ZipFile(io.BytesIO(b)) as z:
   choices=[n for n in z.namelist() if n.lower().endswith(('.step','.stp')) and k in n and '__MACOSX' not in n]
   choices.sort(key=lambda n:('assembly' not in n.lower(),n.count('/'),len(n)))
   if not choices:print(k,z.namelist()[:5]);return
   n=choices[0]
   assert z.getinfo(n).file_size<130000000
   raw=z.read(n)
  assert b'ISO-10303-21' in raw[:200]
  pins={'2106-4008-1040':'c98c16bd11776849b06adcdd4de6bdff3d8feb446de232cd6c5d5500c4cf9d47','2800-0004-0035':'99ca274ccd0d6202360900e378c1e5f6ce19595e1bfd118ed4ddd5b79018d9e7','1502-0006-0240':'8bcfeff820b7d4b4f406a125b9bd25e968ca5e924ae959120585bf8f756fc5a0'}
  if k in pins:assert sha(raw)==pins[k]
  with dst.open('xb') as f:f.write(raw)
  ref.write_text(json.dumps([url,sha(b),n,sha(raw),len(raw)],indent=1))
  print(k,n,len(raw),flush=True)
 except Exception as e: print(k,repr(e),flush=True)
if __name__=='__main__':
 with concurrent.futures.ThreadPoolExecutor(3) as tp:list(tp.map(fetch,sys.argv[1:]))
