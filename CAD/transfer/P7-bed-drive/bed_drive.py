"""P7: fixed intake pivot to P6 bed. Independent of the reversing paddle.
Fast conservative bounding-box check plus scoped exact OCC checks. All witnesses HOLD.
"""
from rig import *
from updateframe import updated
from diagonal_feed import atlas
from math import sqrt,radians,degrees,atan2,hypot
from collections import Counter
D=Path(__file__).parent
A=(211.,136.)
R=(42.5,32.)
F=(42.5+sqrt(192.5**2-10**2),22.)
YPLANES=[-118,-110,-98,-87,-80,-72,-66,-61,-55,55,61,66,72,80,87,98,110,118]
BTH=2.95; RW=14.415; BW=9.
def local(x,y,z,r=RW,w=BW):
 return bd.Pos(x,y,z)*bd.Rot(90,0,0)*bd.Cylinder(r,w)
def capsule(a,c,y,r,w):
 x,z=a;u,v=c;L=hypot(u-x,v-z);phi=degrees(atan2(v-z,u-x))
 q=bd.Pos((x+u)*.5,y,(z+v)*.5)*bd.Rot(0,-phi,0)*bd.Box(L,w,2*r)
 return q.fuse(local(x,y,z,r,w),local(u,y,v,r,w))
def drive(a,c,y):return capsule(a,c,y,RW,BW)-capsule(a,c,y,RW-BTH,BW+2)
def volume(q):return sum(s.volume for s in q.solids()) if q is not None else 0.
def main():
 v=updated(base())
 # Old P belt and route are retained for now; no skipping an interfering part as a false clear.
 cases=[]
 for size in ('Pollen','Nectar'):
  state=scene(v,size,pitch=0.)
  cases.append((size,atlas({k:g for k,g in state.items() if k.startswith(('P/','K/','Y/'))},
                [20,-130,-5],[253,130,155])))
 from functools import lru_cache
 @lru_cache(maxsize=22)
 def exact(key):return restore(key)
 out=[];geo={}
 for center in (F,R):
  nu='front' if center==F else 'rear'
  # Lower rear path may run through the intake ball corridor; it is compared, not approved.
  for py in YPLANES:
   path=drive(A,center,py); B=box(path); hits=[];near=[];pairs=0
   for size,s in cases:
    for n,Q,g in s:
     if sep(B,Q)>2.0:continue
     actual=mv(exact(g['key']),g['T']);pairs+=1
     d=path.distance_to(actual)
     if d>2.:continue
     if d<.02:
      vol=volume(path.intersect(actual))
      if vol>0.1:hits.append([size,n,round(vol,4)])
     near.append([size,n,round(d,4)])
   out.append(dict(shaft=nu,y=py,exact_pairs=pairs,penetrations=hits,hardware_under_2mm=near))
   if abs(py) in (55,80,110):
    path.label=nu+' belt y='+str(py)+' HOLD';geo[(nu,py)]=path
  print(nu,len(out),min(len(x['penetrations']) for x in out if x['shaft']==nu),flush=True)
 hints={}
 for name,p in [('front',F),('rear',R)]:
  L=hypot(p[0]-A[0],p[1]-A[1])
  hints[name]={'center_distance':L,'nominal_equal16T_pitch_length_mm':2*L+80,
               'nearest_multiple_of_5mm_only':round((L*2+80)/5)*5}
 for name in ('front','rear'):
  rows=[r for r in out if r['shaft']==name];w=min(rows,key=lambda r:(len(r['penetrations']),len(r['hardware_under_2mm']),abs(r['y']-60)))
  bits=[drive(A,F if name=='front' else R,w['y']),local(A[0],w['y'],A[1],RW,12),local(*(F[0],w['y'],F[1]) if name=='front' else (R[0],w['y'],R[1]),RW,12)]
  ft=D/('P7-'+name+'-HOLD.step')
  bd.export_step(bd.Compound(children=bits),str(ft))
  assert len(bd.import_step(str(ft)).solids())==3
 report(D/'bed_drive.json',dict(trials=len(out),pollen_and_nectar_nominal_only=True,center_distance_hints=hints,
             table=out,summary={x:Counter(p[1] for r in out if r['shaft']==x for p in r['penetrations']).most_common() for x in ('front','rear')},
             exclusions=['does not reflect modified deck or let route go through central ball','unmodeled pulley and shaft extensions, fasteners, final P6 rail and belt clearance, and load','selected neutral positions only; no whole mechanism claim','stock belt purchase and effective tension not established']))
 print(hints,flush=True)
if __name__=='__main__': main()
