"""Replace only altered H09 geometry in a cached display; fixed shell and pitch common shaft untouched."""
from guide12 import *
from raster import Draw,COLORS
from pathlib import Path
import mass_cad,load_estimate,contextlib,io,tempfile
import hashlib
def sha(p):return hashlib.file_digest(p.open('rb'),'sha256').hexdigest()
def changed(n):return n.startswith(('Shoe_','Bridge','GuideFix_','Guide_rod_','Bronze_','Front_shoe_','Rear_shoe_','CapBolt_','Gray_','Orange_','Embed'))
def publish(m):
 prev=Path(os.environ.get('OUT_H09','/tmp/rgn_h09'));root=Path(os.environ.get('OUT_H12','/tmp/rgn_h12'));root.mkdir(exist_ok=True)
 P=json.loads((prev/'parts.json').read_text());L=np.load(prev/'display.npz');rd=Draw(m);arrays={};M={k:v for k,v in P.items()if not changed(k)}
 for z in set(q['id']for q in M.values()):
  for a in ('v','f'):arrays[a+z]=L[a+z]
 m.ps['Bridge12'].tint='bridge';COLORS['bridge']='#61d6d1';ids={}
 for name,s,p in [('M',0.,-20.),('Pollen',0.,0.),('Nectar',getslide(91.948),0.)]:
  for q,t in m.positioned(s,p,0.):
   k=q.name
   u=T(0,0,16)*t;tr=u.wrapped.Transformation();mat=np.array([[tr.Value(j,a) for a in range(1,5)] for j in range(1,4)])
   if not changed(k):
    assert abs(mat-np.array(P[k][name])).max()<1.e-5,k
    continue
   if k not in M:
    if id(q.part) not in ids:
     ident='12a'+str(len(ids));ids[id(q.part)]=ident
     v,f=rd.mesh(q.part,k);arrays['v'+ident]=v;arrays['f'+ident]=f
    z=ids[id(q.part)]
    M[k]=dict(id=z,tint=q.tint,hex=COLORS.get(q.tint,'#8595aa'),unit=q.unit,sku=q.sku,kind=q.kind)
   rec=M[k];rec[name]=mat.tolist()
   v=arrays['v'+rec['id']]@mat[:,:3].T+mat[:,3]
   rec['bounds' if name=='M' else name+'_bounds']=[v.min(0).round(6).tolist(),v.max(0).round(6).tolist()]
   if name=='M':rec['Stowed']=rec[name]
  print('pose',name,flush=True)
 np.savez(root/'display.npz',**arrays);(root/'parts.json').write_text(json.dumps(M,indent=1,default=str));print('complete',len(M),len(ids))
 Path('pins.json').write_text(json.dumps({path.name:{k:sha(path/k)for k in ('display.npz','parts.json')}for path in (root,prev)},indent=1))
def est(m0):
 here=Path.cwd()
 try:
  mass_cad.Sample=lambda:m0
  with tempfile.TemporaryDirectory()as tmp:
   os.chdir(tmp)
   with contextlib.redirect_stdout(io.StringIO()):mass_cad.collect()
   load_estimate.data=json.loads(Path('mass_ingredients.json').read_text())
 finally:os.chdir(here)
 q=load_estimate.evaluate();del q['all_samples'];return q
def run():
 m=local();publish(m)
 orig=load_estimate.mass_g
 def weights(k,d,bulk):
  if k.startswith('Bridge'):return d['vol_mm3']*.0027,'Aluminum assumed'
  return orig(k,d,bulk)
 load_estimate.mass_g=weights
 out={}
 for h,n in [('H12',m),('H09',adjust(study()))]:
  print('mass',h)
  out[h]=est(n)
  Path('mass12.json').write_text(json.dumps(out,indent=1))
if __name__=='__main__':run()
