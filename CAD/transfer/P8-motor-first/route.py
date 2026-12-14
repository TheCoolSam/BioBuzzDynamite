"""Check direct parallel belt corridor to each P4 axle, after motor/mount placement. HOLD."""
from ball_aware_forward import *
def run():
 v=updated(base());pool=world(v);leads=json.loads((D/'ball_aware_forward.json').read_text())['orientations']
 rows=[]
 for name,sign in [('parallelY+',1),('parallelY-',-1)]:
  for c in leads[name]['top']:
   if c['minBound']<2:continue
   x,y,z=c['face_XYZ']
   for az in (37,181):
    plane=y+sign*18
    A=np.array([-39.5,plane,float(az)]);B=np.array([x,plane,z]);rad=14.415
    borders=[]
    for l,r in zip(np.linspace(A,B,97)[:-1],np.linspace(A,B,97)[1:]):
     pad=np.array([rad,4.5,rad]);borders.append(np.stack([np.minimum(l,r)-pad,np.maximum(l,r)+pad]))
    Q=np.stack(borders);hits={};mins={}
    # full route includes x −54 to +243, larger than the forward-only motor criteria.
    for label,sz,pt,yw in [('P0','Pollen',-20,0),('P+','Pollen',-20,145),('P-','Pollen',-20,-145),
                            ('N0','Nectar',20,0),('N+','Nectar',20,145),('N-','Nectar',20,-145)]:
     seq=atlas(scene(v,sz,pitch=pt,yaw=yw),[-57,plane-8,21],[248,plane+8,210])
     ns=[u[0]for u in seq];S=np.stack([u[1]for u in seq])
     Q_=Q[:,None,:,:]
     sep_=np.linalg.norm(np.maximum(0.,np.maximum(Q_[:,:,0,:]-S[None,:,1,:],S[None,:,0,:]-Q_[:,:,1,:])),axis=-1).min(axis=0)
     hits[label]=[n for n,m in zip(ns,sep_) if m<2.]
     mins[label]=float(sep_.min())
    rows.append(dict(motor_face=c['face_XYZ'],axis=name,outboard_plane=plane,driving_P4_Z=az,
       equal16T_pitch_length=80+2*float(np.linalg.norm(A-B)),parts_within_bound_2mm=hits,minimum_conservative_bound=mins))
 report(D/'route.json',rows)
 for r in rows:print(r['motor_face'],r['driving_P4_Z'],min(r['minimum_conservative_bound'].values()),sorted({i for a in r['parts_within_bound_2mm'].values() for i in a}),flush=True)
if __name__=='__main__':run()
