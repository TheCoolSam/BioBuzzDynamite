"""Native R102 solid transform and measured P4 clearance at the revised stop. HOLD."""
from rig import *
from updateframe import updated
from diagonal_feed import atlas,ob
from pathlib import Path
D=Path(__file__).parent
def shape(s):
 v,f,_=mesh(s,.22,.43);m=fcl.BVHModel();m.beginModel(len(f),len(v));m.addSubModel(v.astype(float),f);m.endModel();return m,v
def make_paddle():
 segment=(D.parent/'ragnar_gridlift/grid_paddle.py').read_text()
 q={'b':bd};exec(segment[segment.index('def bx('):segment.index('parts=[solid]')],q)
 return shape(q['solid'])
def main():
 v=updated(base());P,Q=make_paddle()
 q=json.loads((D/'tilt_variants.json').read_text())['best_witnesses'][2];cx,cz,a,gd=q['receiver_XZ_tilt_shared_gap_delta']
 out={}
 for rec,y0 in zip(q['modes'],(47.5,55.)):
  mode=rec['size'];master=bd.import_brep(str(D.parent/f'ragnar_shooter_fix/R102-{mode}-SHORTCAP-HOLD.brep'))
  upstream=[]
  for i,s in enumerate(master.solids()):
   E=box(s); sign=1 if E[:,1].mean()>0 else -1
   C=[10.,sign*y0,217.];D_=T(cx-10,sign*gd,cz-217)@about(C,Yrot(55-a))
   M,V=shape(mv(s,D_));upstream.append((i,M,V))
  p_X=-39.5+8/(2*np.tan(np.pi/10));p_Z=rec['support']['paddle_ref_stop_Z'];pframe=T(p_X,0,p_Z)@Yrot(90)
  PO=fcl.CollisionObject(P,Ftr(pframe)); PB=bb(points(Q,pframe))
  tally=[0,0];mins=[(1e9,None,None),(1e9,None,None)];hit=[]
  # 291 yaw positions against the true paddle. 21 pitch/yaw hardware states.
  for yaw in (-145,-100,-50,0,50,100,145):
   t=Z(yaw)
   recv=[(i,fcl.CollisionObject(M,Ftr(t)),bb(points(V,t)))for i,M,V in upstream]
   for i,o,B in recv:
    if sep(B,PB)>30:continue
    g=gap(PO,o);tally[0]+=1
    if g<mins[0][0]:mins[0]=(g,yaw,i)
   if yaw not in (-145,-100,-50,0,50,100,145):continue
   for pitch in (-20,0,20):
    s=scene(v,mode,pitch=pitch,yaw=yaw)
    world=atlas({n:g for n,g in s.items() if n[0] in 'YH'},[-96,-96,170],[96,96,267])
    for i,o,B in recv:
     for name,E,f in world:
      if sep(B,E)>2.5:continue
      g=gap(o,ob(name,f));tally[1]+=1
      if g<mins[1][0]:mins[1]=(g,[yaw,pitch],name)
      if g<0:hit.append((i,yaw,pitch,name))
  out[mode]={'stop_Z':p_Z,'pair_comparisons':tally,'nearest_sampled_paddle':mins[0],'nearest_hardware':mins[1],'hit_count':len(hit),'named_hit_examples':hit[:35]}
  print(mode,out[mode],flush=True)
  report(D/'geometry55.json',dict(results=out,scope='Original Y/H fixture (before P9 complete integration). Includes eight transformed local R102 solids per mode; no drive or revised supports. -1 is an FCL intersection flag, not depth.'))
if __name__=='__main__':main()
