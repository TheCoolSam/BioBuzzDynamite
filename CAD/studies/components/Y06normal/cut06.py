"""Physical section and down-the-rail view, opened for inspection. Source is Build123d solids, not illustrations."""
from joint06 import *
from section03 import crop
from raster import Draw,Image,ImageDraw,ft,FG,OR,BG,GOLD,MUTED,RULE,SEA,COLORS
def empty():
 f=Model.__new__(Model);f.ps={};f.tools={};f.diam=96.
 return f
def collect():
 c=k3.Chassis(battery=False);a,m,t,d=model()
 g=world_solid(m)
 for n,p in c.parts.items():
  if n in ('Inner_L','RL_barrel','RL_mount','RL_bridge','FL_barrel','FL_mount','Across0') or n.startswith(('RL_motorbolt','RL_post','RL_inpost','RL_mountbolt','RL_pinion','RL_crown','RL_axle','RL_outpost','FL_mountbolt')):
   g[n]=p.solid
 print('collected',len(g),flush=True)
 # Check critical new pairs directly, avoiding coincident nominal threaded CAD.
 rpt={}
 for key,k1 in [('GLR','RL_barrel'),('GLR','YBar-1'),('GLR_Top1','YBridge'),('GLR_Top0','YBridge'),('GLR','Inner_L'),('GLF','FL_barrel'),('GLR','YawBase')]:
  v,q=g[key],g[k1];a0=gap(bounds(v,True),bounds(q,True))
  c0=0. if a0>0.001 else common(v,q)
  rpt[key+'|'+k1]=[round(a0,5),round(c0,7)]
  print(key,k1,rpt[key+'|'+k1],flush=True)
 Path('checks06.json').write_text(json.dumps(rpt,indent=1))
 # Rear upright section; thickness 3.6 mm looking from the front. Through axes of the fasteners.
 sl=box(-46.8,108.,74.,3.6,73.,105.)
 sec=empty();trans=Z(-90)
 plate=('YawBase','GLR','Inner_L','GLR_Top0','GLR_Top1','GLR_Side0','GLR_Side1','RL_barrel')
 for n in plate:
  sh=crop(g[n],sl)
  col={'YawBase':'silver','Inner_L':'metal','GLR':'aqua','RL_barrel':'bronze'}.get(n,'amber')
  print(n,'vol',round(sh.volume,4),flush=True)
  if sh.volume>1e-7:sec.add(n,sh,col,trans)
 v=Draw(sec)
 f,p=v.view(656,725,(0,-1,0),scale=2)
 f.save('cut06.png')
 # Interior, looking toward inner left side plate. Slice the plate to expose support faces, omit near wall.
 ass=empty();sl=box(-11.,85.,94.,224.,106.,160.)
 for n in ('YawBase','Inner_L','GLR','GLF','GLR_Top0','GLR_Top1','GLR_Side0','GLR_Side1','GLF_Top0','GLF_Top1','GLF_Side0','GLF_Side1','RL_barrel','RL_mount','RL_bridge','FL_barrel'):
  if n=='FL_barrel':continue
  sh=g[n]
  if n in ('YawBase','Inner_L'):sh=crop(sh,sl)
  col={'YawBase':'silver','Inner_L':'dark','GLR':'aqua','GLF':'aqua','RL_barrel':'bronze','RL_bridge':'metal','RL_mount':'guide'}.get(n,'amber')
  ass.add(n,sh,col)
 for n,sh in g.items():
  if n.startswith(('RL_motorbolt','RL_post','RL_inpost','RL_mountbolt','RL_pinion','RL_crown','RL_axle')):
   ass.add(n,sh,'metal' if 'bolt' not in n else 'silver')
 v=Draw(ass)
 f,p=v.view(1000,695,(0.82,-1.,-.29),scale=2);f.save('assembly06.png')
 print('done',flush=True)
if __name__=='__main__':collect()
