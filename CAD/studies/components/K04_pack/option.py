"""Independent hardware-only option. Gauge replacement screw in each of eight tie caps, no K04A or base changes."""
from pull import *
def run(source="K04A.json"):
 overlay.combine(e);results=[]
 drills=json.load(open(source))["board"]["Guard"]
 for side,s in [('L',1),('R',-1)]:
  donor='K_Rail'+side+'0_O0'
  assert e.unit(donor)['sku']=='2800-0004-0012'
  pins=guard_screws(side);assert len(pins)==12
  for k in pins:
   c=e.bounds(k).mean(0)
   origin=e.bounds(donor).mean(0);v=T(x=c[0]-origin[0],z=c[2]-origin[2])
   frame=np.eye(4);frame[:3]=e.trans(donor);M=v@frame
   replacement=rotated(donor,v)
   new=e.pts(donor)+v[:3,3]; xb=[c[0],c[2]]
   assert min([math.hypot(x-c[0],z-c[2])for x,z,d in drills if d==4.4])<.0001
   b=np.array([new.min(0),new.max(0)])
   assert np.max(abs(np.sort(b[:,1]*s)-[198.86,214.86]))<.00001
   grip=e.bounds(k)
   assert abs(min(grip[:,1]*s)-198.86)<.00001
   trial,bb=pre.driver([c[0],s*214.86,c[2]],[0,s,0],3.85,105)
   close=[]
   for pose in POSES:
    for p in e.keys('KYPH' if pose=='Stowed' else 'P'):
     if p in [k,'K_Guard_'+side,k.split('_O')[0]]:continue
     a=e.bounds(p,pose)
     if np.min(np.minimum(a[1],b[1])-np.maximum(a[0],b[0]))>=-2:close.append([p,pose,'head',e.dist(replacement,e.item(p,pose))])
     if np.min(np.minimum(a[1],bb[1])-np.maximum(a[0],bb[0]))>=-2:close.append([p,pose,'tool',e.dist(trial,e.item(p,pose))])
   assert all(t[3]>.01 for t in close)
   results.append(dict(fastener=k,part=e.unit(donor)['sku'],delta_head_height=round(214.86-max(grip[:,1]*s),4),center_xz=xb,M=M.tolist(),screen=close))
 assert len(results)==24
 print('caps',len(results),'changed',sum(r['delta_head_height']>.01 for r in results),'near',sum(len(r['screen'])for r in results))
 assert sum(r['delta_head_height']>.01 for r in results)==8
 Path('option.json').write_text(json.dumps(results,indent=1))
if __name__=='__main__':run()
