"""Recover J211-C history without changing path globals on the host. Keep every placement traceable."""
import json,hashlib,sys,os,math
import numpy as np
from pathlib import Path as P
D=P('base/ragnar_yaw_dec12/Y06normal/fit_size').resolve()
sys.path[:0]=[str(D/'access17'),str(D)]
import mini
# The historical helper hard-coded /tmp/rgn_* names that referred to the 821 display.
# Pass the verified parent instead. No deletion or modification of the fixture.
def load(st):
 out={}
 for m in ('k03','h09','p12','y06'):
  root=P('base/exchange')/m[0].upper()
  for n,h in json.loads((D/'EXCHANGES.json').read_text()).items():
   if n.startswith('/tmp/rgn_'+m+'/'):assert hashlib.sha256((root/P(n).name).read_bytes()).hexdigest()==h
  mini.files[m]=np.load(root/'display.npz')
  for name,q in json.load(open(root/'parts.json')).items():
   q.update(name=name,model=m,X=np.array(q.get(st,q.get('M'))),B=np.array(q.get(st+'_bounds',q.get('bounds'))),ref=(m,q['id']))
   out[name]=q
 return out
mini.load=load
import release as r
def convert(C):
 return {n:dict(B=v['B'].tolist(),T=v['X'].tolist(),ref=v['ref'],unit=v.get('unit'),sku=v.get('sku'),type=v.get('kind')) for n,v in C.items()}
def main():
 C,F,M,T=r.windowed();out={}
 print(len(C),len(F),len(M),len(T))
 for name,a in [('Pollen',r.lo),('Nectar',r.N),('Service',-4.),('Stop',0.)]:
  p={**r.pose(C,a),**M}
  out[name]=convert(p)
  print(name,a,len(p),np.min([j['B'][0] for j in p.values()],0),np.max([j['B'][1] for j in p.values()],0))
 out['guard']=convert(dict(Guard_R=F['Guard_R']))
 out['tools']=convert(T)
 P('j211.json').write_text(json.dumps(out,indent=1))
 for n,v in out['Pollen'].items():
  print(n,*v['ref'],v.get('sku'),np.round(np.array(v['B']).ravel(),2))
if __name__=='__main__':main()
