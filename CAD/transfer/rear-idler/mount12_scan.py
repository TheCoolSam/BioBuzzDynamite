"""I12: shift two stock beams away from the nearby wheel bearing posts. HOLD."""
import mount11 as i
from mount11 import *
def run():
 p=prep();orig=p.pop('K/RL_bridge')
 bridge=mv(restore(orig['key']),np.array(orig['T']))
 pm=build((170.,i.FACE,i.X0,0.),70.,True);pm['Drive/5M_Belt']['key']='I11Belt0.0';drive=packed(pm,'I11')
 # Reuse FCL BVHs of the retained group rather than reimporting it for every layout.
 F=Set(p);M=Set(select(drive,['motor']));D=Set(select(drive,['loop','pulleys']))
 r=[]
 for x,span in product((-91.135,-92.5,-94.,-95.5,-97.),(16.,14.,12.)):
  i.HX=x;i.LB=(48.-span,48.+span)
  w=i.assembly()
  for n,v in w.items():
   if v['key']!='v'+i.STOCK:v['key']+=f'_X{x}_S{span}'
  a=packed(w,'I12')
  rail=Set(select(a,['posts']));bolts=Set(select(a,['bracebolts']))
  fit=rail.cross(F,.01);d=rail.cross(D,.01);m=rail.cross(M,.01);bv=bolts.cross(F,.01)
  row=dict(x=x,z=i.LB,span=span,fixed=fit,drive=d,motor=m,bolts=bv)
  row['margin']=min(v['nearest_mm'] for v in (fit,d,m,bv))
  r.append(row)
  print('TRIAL',x,span,row['margin'],[(k,round(row[k]['nearest_mm'],3),row[k]['nearest_pair'])for k in ('fixed','drive','motor','bolts')],flush=True)
 r.sort(key=lambda a:-a['margin'])
 for a in r[:3]:
  x=a['x'];rows=[]
  for z in a['z']:
   a0=bridge.distance_to(b.Vertex(x,88.57,z))
   edge=min(e.distance_to(b.Vertex(x,88.57,z))for e in bridge.edges())
   volume=common(bridge,hole(x,z,87.))
   rows.append(dict(z=z,point_to_solid=a0,axis_to_edge=edge,removed_mm3=volume))
  a['native_hole']=rows
  probes={}
  for z in a['z']:
   add(probes,'Tool/Inboard'+str(z),hole(x,z,i.FACE-93.,3.8,89.),'tools')
  probe=packed(probes,'I12_'+str(x)+'_'+str(a['span']))
  a['tools_inboard']=detail(probe,{**p,**drive},.01)
  print('SELECT',x,a['z'],a['native_hole'],a['tools_inboard'],flush=True)
 report(HERE/'evidence/mount12_scan.json',dict(ranked=r,scope='Fixed K/P/Y pose, stock fastener heads ideal envelopes, no disassembly or slot offsets; do not select without actual service and mounting proof. HOLD.'))
if __name__=='__main__':run()
