"""First-article evidence only. Uses the real reviewed DXF/BRep bridge and supplied shoe STL in its proposed bed orientation."""
from screenb import combineB,e,B
from render import Study,Render,Bridge,COLORS,Image,ImageDraw,ft,BG,GOLD,OR,MUTED,FG,RULE,SEA,I
import numpy as np
combineB()
src=B/'K04B_FIT_ONLY_Shoe_R.stl'
tris=np.frombuffer(src.read_bytes(),offset=84,dtype=[('normal','<3f'),('tri','<f4',(3,3)),('flags','<u2')])['tri'].astype('float64')
p,f=np.unique(tris.reshape(-1,3),axis=0,return_inverse=True);f=f.reshape(-1,3).astype('int32')
def view(key,kind,geom,look,wh):
 m=Study();m.add(key,key,kind,I,geom)
 return Render(Bridge(m)).view(*wh,look,scale=2)[0]
q=view('Bridge','bridge',e.mesh('K_FR_bridge'),(-.65,-1.,.4),(600,472))
r=view('Shoe','case',(p,f),(.52,-.80,.78),(720,472))
out=Image.new('RGB',(1630,983),BG);out.paste(q,(106,226));out.paste(r,(891,226));d=ImageDraw.Draw(out)
def text(x,y,s,size,color=FG,b=False,right=False):
 font=ft(size,b);assert d.textlength(s,font=font)<=1570;d.text((x,y),s,font=font,fill=color,anchor='ra' if right else 'la')
text(50,28,'9225     /     RAGNAR  V2',22,OR,True);text(1578,28,'CHASSIS     /     K04B',22,MUTED,False,True)
text(48,69,'Two fit checks before making the chassis',44,FG,True)
d.line((50,151,1580,151),fill=RULE,width=2);d.line((815,181,815,872),fill=RULE,width=2)
text(50,177,'01    Bearing bridge',29,FG,True);text(858,177,'02    Battery shoe',29,FG,True)
text(50,720,'One scrap piece    /    24 × 60 × 3.43 mm',25,SEA,True)
text(50,774,'Check the actual bearing and scrap bore first.',24)
text(50,816,'Nominal Ø14 seat. Four Ø4.4 holes on 11 × 48 mm centers.',22,MUTED)
text(858,720,'One fit print    /    83.36 × 49.06 × 26 mm',25,OR,True)
text(858,774,'Print with the side fence down, as shown.',24)
text(858,816,'Check both Ø4.4 bores, rail fit and battery case.',22,MUTED)
d.line((50,895,1580,895),fill=RULE,width=2)
text(50,925,'Independent views, not the same scale. No proof of load capacity, bearing retention or battery restraint.',21,MUTED)
text(1578,925,'FIT ONLY   /   HOLD',21,GOLD,True,True)
out.save(B/'K04B_first_article.png')
