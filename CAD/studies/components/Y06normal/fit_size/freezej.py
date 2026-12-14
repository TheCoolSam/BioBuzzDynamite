from pathlib import Path
import hashlib,json,tarfile,tempfile,shutil
b=Path(__file__).resolve().parent;top=b.parents[2]
def digest(x):
 with open(x,'rb')as f:return hashlib.file_digest(f,'sha256').hexdigest()
def make():
 member='mini.py transfer.py test3.py verify3.py at4.py fitmarks3.py mount_v3.py support_v3.npz shaftparts.py shaftparts.npz plot.py proof.py dims.py sweep.py load.py load.json exact.py coax.py coax_sweep.py coupler.py bridge_stock.py bridge_stock.npz stock.py stock.npz split.py split_access.py clock.py at4.log fitmarks3.log ver3.log Pollen_206.json Nectar_206.json packetdims.log true.log coax.log coax_sweep.log swept.log swept.json bridge_stock.log split_access.log clock.log split.log stock.log coupler.log Ragnar-9225-intake-service.png Ragnar-9225-bridge.png REPLAY.md freezej.py'.split()
 extra=[top/'ragnar_inboard_drive/assets'/k for k in ['1120-0001-0048.step','1516-4008-0400.step','2812-0004-0007.step']]+[top/'ragnar_chassis_dec13/K03/dims.json']+[top/'ragnar_path_dec13/P10'/k for k in ['layout.py','cad.py','raster.py']]
 ex={str(x.relative_to(top)):digest(x)for x in extra}
 for d in ('k03','h09','p12','y06'):
  for n in ('display.npz','parts.json'):
   p=Path('/tmp/rgn_'+d)/n;ex[str(p)]=digest(p)
 (b/'EXCHANGES.json').write_text(json.dumps(ex,indent=2))
 paths=[b/x for x in member+['EXCHANGES.json']]+[b.parent/'outside06.py']
 sha={str(x.relative_to(top)):digest(x)for x in paths}
 (b/'HASHES.json').write_text(json.dumps(sha,indent=2))
 a=b/'RAGNAR-9225-J211-P17-service.tar.gz'
 with tarfile.open(a,'w:gz',compresslevel=3) as f:
  for p in paths+[b/'HASHES.json']:f.add(p,arcname=str(p.relative_to(top)))
 with tempfile.TemporaryDirectory()as td:
  with tarfile.open(a) as f:f.extractall(td,filter='data')
  assert all(digest(Path(td)/k)==v for k,v in sha.items())
  import subprocess,sys
  for n in ['load.py','dims.py','split.py']:
   out=subprocess.run([sys.executable,str(Path(td)/b.relative_to(top)/n)],cwd=Path(td)/b.parent.relative_to(top),capture_output=True,check=True)
   if n=='split.py':assert out.stdout==(b/'split.log').read_bytes()
 print(len(sha),'hashes + new temp extraction and split output reproduced',digest(a),a.stat().st_size)
if __name__=='__main__':make()
