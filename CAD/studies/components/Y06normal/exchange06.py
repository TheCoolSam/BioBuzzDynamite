"""Alternative K02 upright display overlay. No duplicate webs, drive, or rail. Default conservative yaw tip envelopes; RAGNAR_TRUE_YAW_TEETH=1 for full profiles."""
from deck06 import *
from raster import Draw,COLORS
def matrix(t):
 q=t.wrapped.Transformation()
 return np.array([[q.Value(j,i)for i in (1,2,3,4)]for j in (1,2,3)])
def create():
 a,m,t,d=model(full_teeth=os.environ.get('RAGNAR_TRUE_YAW_TEETH')=='1')
 root=Path(os.environ.get('OUT_Y06','display_y06'));root.mkdir(exist_ok=True)
 pts={};pars={};r=Draw(m);idx={}
 for k,v in m.ps.items():
  if k.startswith('Web'):continue
  if k in a.ps:
   q=a.ps[k];pose=a.motion(q.unit,0,0,0)*q.tr
  else:
   q=v;pose=q.tr
  sku=q.sku
  nf=(sku,id(q.part))
  if nf not in idx:
   p,f=r.mesh(q.part,k if k not in a.ps else None)
   i=str(len(idx));pts['v'+i]=p;pts['f'+i]=f;idx[nf]=i
  i=idx[nf];p=pts['v'+i];M=matrix(pose);xyz=p@M[:,:3].T+M[:,3]
  clr='amber' if q.unit in ('sidebolt','deckbolt') else q.tint
  pars[k]=dict(id=i,sku=sku,tint=clr,hex=COLORS[clr],M=M.tolist(),unit=q.unit,bounds=np.array([xyz.min(axis=0),xyz.max(axis=0)]).round(6).tolist())
  if k in ('YawGear','YawBase','YawPin','Web1','GLF','GLR','GLF_Top2','YAxon'):print(k,pars[k]['bounds'],flush=True)
 np.savez(root/'display.npz',**pts)
 (root/'parts.json').write_text(json.dumps(pars,indent=1))
 print(len(pars),len(idx),flush=True)
if __name__=='__main__':create()
