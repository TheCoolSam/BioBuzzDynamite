"""Necessary horizontal slit packing for mirrored top/bottom powered Gecko sets.
Includes full nominal 32x16 tread envelope and stock Ø12 hard core; assumes completely populated rim.
"""
import itertools,numpy as np,json
from pathlib import Path
out=Path(__file__).resolve().parent
# Under Y06 base Z104.57. Keep >=2 mm to floor and roof. shafts are split and must not intrude past wheel inner face.
L=18.; U=86.57
R=16.;C=6.;hw=8.
def projection(r, y):
 return np.sqrt(np.maximum(0,r*r-y*y))
def zwin(r,y,yl,yu,lp,up,off=5):
 # Matching worst left/right across all offered transverse cargo offsets. True tire-face activation
 # requires finite positive overlap; admit <=7mm radial intrusion and >=2mm tire contact.
 agg=[]
 for a,zc,typ in [(yl,lp,1),(yu,up,-1)]:
  nearest=max(0.,a-hw-off); farthest=max(0.,a-hw+off)
  r_near=projection(r,nearest); r_far=projection(r,farthest)
  if farthest>=r-0.2:return None
  j1=r_near+R-7.
  j2=r_far+R-2.
  lo,hi=sorted((zc+typ*j1,zc+typ*j2))
  if j1>j2:return None
  agg.append([lo,hi])
 a=max(r+2.,*map(lambda t:t[0],agg)); b=min(102.57-r,*map(lambda t:t[1],agg))
 return (a,b) if a<=b else None
def nozzle(off):
 results={}
 for name,r in [('Pollen',35.56),('Nectar',45.974)]:
  ans=[]
  for yl in np.arange(10.,73.,.5):
   for yu in np.arange(10.,73.,.5):
    w=zwin(r,0.,yl,yu,L,U,off)
    if w:ans.append((yl,yu,w))
  ans.sort(key=lambda t:-(t[2][1]-t[2][0]))
  results[name]=ans
 p={(a,b):w for a,b,w in results['Pollen']};n={(a,b):w for a,b,w in results['Nectar']}
 q=list(p.keys()&n.keys())
 print('off',off,'Pollen sites',len(p),'Nectar sites',len(n),'common sites',len(q))
 report={key:{'count':len(r),'best':r[:8]}for key,r in results.items()}
 report['common']=[(a,b,p[a,b],n[a,b])for a,b in sorted(q)[:20]]
 return report
if __name__=='__main__':
 r={k:nozzle(k)for k in (0.,1.,1.5,2.,2.5,3.,5.)}
 (out/'paired_slit.json').write_text(json.dumps(r,indent=1))
