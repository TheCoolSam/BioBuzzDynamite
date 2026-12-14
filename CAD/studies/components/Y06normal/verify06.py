'''Check intended interfaces on actual parts. No FEA and no screw-thread fit claims.'''
from deck06 import *

def envelope(g):
 B={k:bounds(v)for k,v in g.items()}
 return B
def gap(a,b):return float(np.linalg.norm(np.maximum(np.maximum(a[0]-b[1],b[0]-a[1]),0.)))
def check():
 y,m,t,d=model(); g=world_solid(m); bb=envelope(g)
 out={};p=g['YawBase'];assert p.is_valid and len(p.solids())==1
 out['plate_bounds']=bounds(p,True).round(6).tolist()
 out['plate_volume']=round(p.volume,3);out['mass_at_2p7_g_per_cc']=round(p.volume*.0027,3);out['bounds_plus_border_12_each_mm']=(np.diff(bounds(p,True),axis=0)[0,:2]+24).round(3).tolist()
 out['side']=d; out['carrier_top']=[(x,y) for a in (-1,1) for s in (-1,1) for x,y in assign(a,s)[1]]
 print('plate',out,flush=True)
 hard={};danger=[]; B=bb
 for key in ['GLR','GLF','GRR','GRF','Web1','Web-1']:
  for other,q in y.ps.items():
   k=gap(B[key],B[other])
   if k<=1e-4 and not key.startswith('Web') and other=='YawBase':continue
   if k>3:continue
   if k==0.0 or k<.05:
    c=common(g[key],g[other]);hard[key+'-'+other]=round(c,5)
    print('OCCT mating check',key,other,round(c,6),flush=True)
   else:danger.append([round(k,3),key,other])
 out['new_part_close_boxes']=sorted(danger);out['new_part_overlap_mm3']=hard
 print('warn',sorted(danger),flush=True)
 witness={};toolhits={};holes={};tip={}
 for name,(M,tgt,pos) in t.items():
  side='_Side' in name
  face=g['Web'+str(int(np.sign(pos[1])))] if side else p
  tag=name.split('_')[1]
  # Ø4.38 gauge through plate, screw head swept to underside. Unthreaded engagement of nominal stack is NOT asserted.
  pointer=mv(vc(0,0,-5.63,2.19,3.43),M)
  ring=mv(vc(0,0,-5.63,3.80,3.43),M).cut(mv(vc(0,0,-6,2.20,4.),M))
  fraction=round(common(face,ring)/ring.volume,5)
  holes[name]=[round(common(face,pointer),6),fraction]
  if pos[1]<0 and not side:
   for sh in [-TRIM,TRIM]:
    p1=mv(pointer,T(0,sh,0));v1=mv(ring,T(0,sh,0))
    holes[name+f":{sh:+.2f}"]=[round(common(face,p1),6),round(common(face,v1)/v1.volume,5)]
  
  w=mv(vc(0,0,-10.20,1.40,4.57),M)
  witness[name]=round(common(w,g[tgt]),6)
  tool=mv(vc(0,0,0.,3.85,105.),M);a=bounds(tool)
  parts={}
  for k,o in g.items():
   if k==name or gap(a,bb[k])>.001:continue
   if k in t:continue
   v=common(tool,o)
   if v>1e-5:parts[k]=round(v,5)
  if parts:toolhits[name]=parts
  # broad-phase bound for outer screw body vs neighboring screw
  def pair(A):return [bounds(mv(vc(0,0,-10.2,2.,8.),A),True),bounds(mv(vc(0,0,-2.2,3.8,2.2),A),True)]
  tip[name]=min(round(gap(a1,a2),4)for n in t if n.startswith(tgt+"_") and n!=name for a1 in pair(M) for a2 in pair(t[n][0]))
  print('screen',name,witness.get(name,'mirror'),holes[name],parts,tip[name],flush=True)
 out.update(through_seat=holes,tapped_axis_D2p8=witness,tool_conflicts=toolhits,conservative_tip_separation=tip)
 out['status']='Review only'
 Path('mount.json').write_text(json.dumps(out,indent=2))
if __name__=='__main__':check()
