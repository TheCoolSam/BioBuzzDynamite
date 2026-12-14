"""Dark RAGNAR geometric preview of a held slider layout."""
from upper33_motion import *
j=A.Joined()
_,f,z,m,l=A.assemble(j.v,j.R,j.C,'Nectar',0.)
world={**f,**z,**m,**l}
p={}
for sign in (-1,1):
 move,root,pins,brg,shaft=make(sign,21.,56.5)
 add(p,f'Seat/{sign}',mv(move,T(0.,sign*7.5,0.)))
 add(p,f'Root/{sign}',root)
 add(p,f'Bearing/{sign}',mv(brg,T(0.,sign*7.5,0.)))
 for k,s in enumerate(pins):add(p,f'Pin/{sign}/{k}',s)
scene={k:v for k,v in world.items()if k in ('H/Spine','H/Tower_L','H/Rhino_R','H/Rhino_L')}
scene.update(packed_ram(p,'I33preview'))
picture(scene,'I33-slider-dark.png','RAGNAR V2  /  COMMON RECEIVER SLIDER','Nectar endpoint  •  One moving seat per side  •  Guide fit and retention on HOLD',eye=(-.9,-1.4,.65),focus=(30,0,229),span=177.,size=(1220,850))
