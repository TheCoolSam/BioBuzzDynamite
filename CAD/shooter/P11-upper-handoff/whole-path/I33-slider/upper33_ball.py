"""Replay known I21 ball centroids through the I33 held slider endpoints."""
from upper33_motion import *
def run():
 prev=loadjson(HERE/'evidence/upper_height_seed.json')
 rows=[]
 for mode,r in rig.RADII.items():
  trial=next(v for v in prev[mode]['trials'] if v['receiver_z']==216.)
  drift,_=phase(trial['stroke'])
  all_parts={}
  for sign in (-1,1):
   move,root,pins,bearing,shaft=make(sign,21.,56.5)
   for key,s in [('seat',move),('bearing',bearing),('shaft allowance',shaft)]:
    add(all_parts,f'{sign}/{key}',mv(s,T(0.,sign*7.5*(mode=='Nectar'),0.)))
   for key,s in [('root',root),('pin left',pins[0]),('pin right',pins[1])]:add(all_parts,f'{sign}/{key}',s)
  obj=BallSet(packed_ram(all_parts,'I33ball-'+mode))
  worst=[float('inf')];over=0;ct=0
  for y,az in product((-1.,0.,1.),np.arange(-145.,145.01,2.5)):
   h=low(0.,y,r)+trial['stroke'];yaw=np.deg2rad(az)
   x0=drift*cos(yaw)+y*sin(yaw);y0=-drift*sin(yaw)+y*cos(yaw)
   last=trial['required_lateral_mm']
   for x in np.linspace(0.,last,int(np.ceil(last/.45))+1):
    xyz=[x+x0,y0,h+x*np.tan(np.deg2rad(35.))]
    gap,n,_,_=obj.gap(np.asarray(xyz),r)
    if gap<worst[0]:worst=[gap,n,az,y,xyz]
    over+=int(gap<-.05);ct+=1
  rows.append(dict(mode=mode,worst=worst,hard_flags=over,sampled_centers=ct))
  print(rows[-1],flush=True)
 report(HERE/'evidence/upper33_ball.json',dict(scope='Represented I33 parts, called with exact parameters; end-state balls only, no steady traction, tolerances, bearings under load, or whole-robot release.',rows=rows))
if __name__=='__main__':run()
