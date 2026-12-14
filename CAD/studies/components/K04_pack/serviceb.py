"""Repeat the assembled pull checks and the two optional studies against the replacement rail coordinates, then make a deterministic CAD review."""
import os,json
from screenb import *
import pull,wheel_access,option
def register():
 combineB()
 # All changes applied in RAM. Prevent repeated patch application inside scripted checks.
 overlay.combine=lambda e:None
 os.chdir(B)
 pull.compute()
 option.run('K04B.json')
 wheel_access.run('K04B.json')
def show():
 from render import Render,Bridge,Study,I,COLORS,Image,ImageDraw,ft,BG,SEA,GOLD,OR,MUTED,FG,RULE
 m=Study();target='K_FR_wheel'
 skip=guard_screws('R')+['K_Guard_R']+['K_FR_wheelbolt'+str(i)for i in range(4)]
 for n in e.keys('KYP'):
  if n in skip:continue
  data=e.unit(n);c=n[0]+'_'+data['tint'];COLORS[c]=data['hex']
  if n in ('K_RailR0','K_RailR2'):
   c='accent';COLORS[c]='#59beaf'
  M=I.copy();M[:3]=e.trans(n)
  if n==target:M[1,3]-=70.
  m.add(n,data['sku'],c,M,e.mesh(n))
 r=Render(Bridge(m))
 for i,look in enumerate([(-.79,-1.,.69)]):
  q,p=r.view(1730,1080,look,scale=2.)
  w,h=q.size
  out=Image.new('RGB',(w+100,h+260),BG);out.paste(q,(50,151));w,h=out.size;d=ImageDraw.Draw(out)
  d.text((52,26),'9225     /     RAGNAR  V2',font=ft(21,True),fill=OR)
  d.text((w-52,26),'SERVICE     /     K04B    +    Y06    +    P12',font=ft(21),fill=MUTED,anchor='ra')
  d.text((52,62),'One guard off, one wheel straight out',font=ft(42,True),fill=FG)
  d.text((52,119),'Right front wheel shown 70 mm out. The two lower rails in teal sit 2 mm higher. Upper mechanism hidden.',font=ft(23),fill=MUTED)
  d.line((52,h-78,w-52,h-78),fill=RULE,width=2)
  d.text((52,h-57),'12 guard screws, then 4 wheel bolts. The hub stays on the axle. Dry-fit seating, cables and hand access.',font=ft(21),fill=MUTED)
  d.text((w-52,h-57),'CAD REVIEW   /   HOLD',font=ft(21,True),fill=GOLD,anchor='ra')
  out.save('K04B_wheel_service.png')
  print('view',i,flush=True)
if __name__=='__main__':
 register();show()
