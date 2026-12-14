from guide12 import *
def joints(m):
 res={}
 for g in (-1,1):
  n=lambda k:m.ps[k+str(g)].show()
  rod=n('Guide_rod_');front=n('Front_shoe_');rear=n('Rear_shoe_');bush=n('Bronze_');plate=m.ps['Bridge12'].show();side=n('Gray_');saddle=n('Orange_')
  r={}
  for k,o in (('front',front),('rear',rear)):
   end=1 if k=='front' else -1
   tt=[.125*end if end==1 else -.875,.225 if end==1 else -.975]
   r[k]={'socket_to_gray':[dist(o,side),common(o,side),common(mv(o,T(0,-.05*g,0)),side)/.05],'rod_motion_test':{str(i):[dist(mv(rod,T(i,0,0)),o),common(mv(rod,T(i,0,0)),o)]for i in tt+[0.]}}
   r[k]['stroke']={}
   for s in ([-2.25,-2.,0.,float(getslide(91.948)),37.5,40.,40.25]):
    r[k]['stroke'][str(s)]=[[dist(o,mv(v,T(-s,0,0))),common(o,mv(v,T(-s,0,0)))]for v in (saddle,plate,bush)]
  r['bearing']={tag:[dist(bush,p),common(bush,p),common(mv(bush,T(.2,0,0)),p),common(mv(bush,T(-.2,0,0)),p)]for tag,p in [('carrier',saddle),('cap',plate),('rod',rod)]}
  r['clamp']=[dist(plate,saddle),common(plate,saddle),common(mv(plate,T(.05,0,0)),saddle)/.05]
  res[g]=r;print('joints',g,r['bearing'],r['clamp'],r['front']['stroke']['-2.0'],r['rear']['stroke']['40.0'])
 return res
def mount(m):
 rows={}
 for k,q in m.ps.items():
  if not k.startswith(('Gray_','Orange_','Bridge12','Front_shoe','Rear_shoe','GuideFix_','CapBolt_')):continue
  row=q.show();x,y=bounds(row);vals={}
  for n,h in m.ps.items():
   if k==n or q.unit!=h.unit or k in rows.get(n,{}):continue
   z=h.show();j,l=bounds(z)
   if np.max(np.maximum(j-y,x-l))>.03:continue
   if n.startswith('Embed') and m.tools.get(k,[0,0,''])[2]==n:continue
   v=common(z,row)
   if v>.0001:
    vals[n]=round(v,4);print('REAL',k,n,v,flush=True)
  rows[k]=vals
 return rows
def tools(m,d):
 res={};slide=24.;place_if(m,d,slide,0.)
 for k,(M,u,l) in m.tools.items():
  if not k.startswith(('GuideFix_','CapBolt_','Support_screw_','Yoke_bolt_','Anchor_','Tie_end_','Brace_')):continue
  q=m.ps[k];tr=m.motion(u,slide,0.)*q.placement(slide)*q.tr.inverse()*M
  d0=2.25 if q.sku.startswith('2802') else 4.1
  tool=fcl.CollisionObject(fcl.Cylinder(3.85,110.),ftr(tr*T(0,0,55.+d0)))
  hits=[n for n,(h,_) in d.items() if k!=n and fc(tool,h)]
  res[k]=hits
  if hits:print('tool',k,hits,flush=True)
 return res
def run():
 m=local();print('Draw',len(m.ps));d=spec(m)
 r={}
 for f in (dynamic,tools,joints,mount):
  print('stage',f.__name__)
  r[f.__name__]=f(m,d)if f in(dynamic,tools) else f(m)
  Path('details.json').write_text(json.dumps(r,indent=1))
if __name__=='__main__':run()
