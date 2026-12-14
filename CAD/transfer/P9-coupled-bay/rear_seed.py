"""Place a real 5203 and stock 1201 TOGETHER in chassis bays before routing P4.
Input: actual branded geometry; output: conservative fixture-box proof and STEP witnesses, HOLD.
CAD fixture bank required (not a clean public checkout).
"""
from rig import *
from updateframe import updated
from diagonal_feed import atlas
from itertools import product
from pathlib import Path
D=Path(__file__).parent
# Actual short 5203 stock model; assembly datum from gearbox face and coaxial output.
DATUM=(-37.170727694274,92.855379824566,-11.078429147238)
def world(v):
 result={}
 for label,s,p,y in [('P0','Pollen',-20,0),('P+','Pollen',-20,145),('P-','Pollen',-20,-145),
                      ('N0','Nectar',20,0),('N+','Nectar',20,145),('N-','Nectar',20,-145)]:
  rows=atlas(scene(v,s,pitch=p,yaw=y),[-172,-216,1],[178,216,248])
  rows=[r for r in rows if not r[0].startswith(('K/Pack','K/Strap','K/Shoe','K/Cable'))]
  result[label]=([x[0] for x in rows],np.stack([x[1] for x in rows]))
 return result
def vertices(B):return np.array(list(product(*B.T)))
def report_min(A,N,B):
 d=np.linalg.norm(np.maximum(0.,np.maximum(A[0]-B[:,1],B[:,0]-A[1])),axis=1)
 k=np.argmin(d);return float(d[k]),N[k]
def main():
 v=updated(base());d=world(v)
 M=vertices(np.array([[-18.751,-107.671,-18.751],[18.751,23.501,18.751]]))
 B=vertices(np.array([[-21.501,-.001,-21.501],[21.501,12.001,21.501]]))
 orientations={'parallelY+':X(0),'parallelY-':X(180),'vertical-down':X(-90),'vertical-up':X(90)}
 # Candidate seed centers at named structural bays, then translate to available channel bores.
 tested=[]
 for orient,R in orientations.items():
  for bx,by,bz in product((-124.,-116.,-108.,-100.,-92.,-84.,-76.),(-48.,-40.,-32.,-24.,-20.,-16.,16.,20.,24.,32.,40.,48.),(48.,56.,64.,72.,80.,88.,96.)):
   transform=T(bx,by,bz)@R
   F=[bb(points(b,transform))for b in (M,B)]
   if min(q[0,2]for q in F)<3 or max(q[1,2]for q in F)>245 or max(abs(q[:,1]).max()for q in F)>216:continue
   distances={}
   # Oversize Nectar traveling on the proposed P6 bed; and rising on centered P4 lift.
   # Conservative sweep along nominal center paths, padding each sampled radius by 1.5 mm.
   ramp=np.array([(x,0.,91.0-(x-42.5)*10./192.5)for x in np.arange(0,241.,2.5)])
   rise=np.array([(0.,0.,z)for z in np.arange(90.,231.,2.5)])
   C=np.concatenate([ramp,rise])
   signed=[float(np.linalg.norm(np.maximum(0.,np.maximum(q[0]-C,C-q[1])),axis=1).min()-47.474)for q in F]
   distances['protected_paths_box_to_swept_spheres']={k:[t,'P6-bed plus P4-lift, modeled']for k,t in zip(('motor','mount'),signed)}

   for label,(N,S) in d.items():
    distances[label]={n:report_min(q,N,S)for n,q in zip(('motor','mount'),F)}
   row={'face_XYZ':[bx,by,bz],'orientation':orient,'bounds':ext(F),'nearest_bound_by_state':distances,
        'minBound':min([r[0]for state in distances.values()for r in state.values()])}
   tested.append(row)
 scores=sorted(tested,key=lambda r:(-r['minBound'],abs(r['face_XYZ'][0]+39.5),abs(r['face_XYZ'][1])))
 options={}
 for orient,R in orientations.items():
  rows=[r for r in scores if r['orientation']==orient]
  options[orient]={'candidates':len(rows),'clearance_at_least_2':sum(r['minBound']>=2 for r in rows),'top':[r for r in rows if r['minBound']>=2.]}
 report(D/'all_rear.json',dict(samples=list(d),fixture_counts_by_state={k:len(z[0])for k,z in d.items()},orientations=options,count=len(tested),
                  limitations=['Geometry only, not a validated stock bracket bolt pattern in chassis','P4 cassette, P7, R102, test bay wiring and extraction motion omitted','Any zero AABB bound is unresolved, not an actual hard clash','Not a check of transmission or motor output speed']))
 print([(k,o['candidates'],o['clearance_at_least_2'],[a['face_XYZ']+[a['minBound']]for a in o['top']]) for k,o in options.items()],flush=True)
if __name__=='__main__':main()
