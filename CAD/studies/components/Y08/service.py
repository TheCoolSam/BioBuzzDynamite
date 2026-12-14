"""CAD review 2/2. RAGNAR Y08."""
from picture import *
def draw():
 im,d=base('The cassette comes out at a service angle','  02  /  02')
 left,pa=view(975,733,(.10,-.33,1.),'service',pose=30.*360/140,slide=8.,lift=0.)
 right,pb=view(825,455,(.0001,-.001,1.),'template',zoom=2.73,center=(106,-86,108))
 im.paste(left,(42,242));im.paste(right,(1065,248))
 line(d,(1031,190),(1031,1081))
 text(d,55,193,'01    Park the upper assembly at +77.14°',27,FG,True)
 text(d,1070,193,'02    Release the pod from the fixed plate',27,FG,True)
 text(d,55,989,'Pull straight up only after the 8 mm slide.',26,TURQ,True)
 text(d,55,1031,'4.18 mm projected clearance in this stowed CAD pose.',23,MUTED)
 def loc(x,y):return np.array([1065,248])+pb([x,y,108.])
 for x in [76.06859,139.66859]:
  a=loc(x,-77.55343);b=loc(x,-86.05343);c=loc(x+6.68,-90.46)
  d.ellipse((*tuple(a-20),*tuple(a+20)),outline=HOLD,width=3)
  for p in (b,c):
   d.ellipse((*tuple(p-21),*tuple(p+21)),outline=TURQ,width=2)
 a=loc(73,-119.5)
 d.rounded_rectangle((*tuple(a-[23,49]),*tuple(a+[23,49])),12,outline=FG,width=2)
 x=loc(108,-71);e=loc(114.5,-75.5)
 d.line([tuple(x),tuple(e)],fill=FG,width=4)
 d.polygon([tuple(e),tuple(e-[15,2]),tuple(e-[6,15])],fill=FG)
 for y,t,s1,col in [(730,'1   Power off, unload, support the cassette.','Cut the tie at the white holes. Unlatch and park the lead.',FG),(846,'2   Remove three underside fasteners.','Two orange clamps and the center catch screw with disc.',HOLD),(962,'3   Slide both keys outboard together.','The slots guide the release. Recheck home after refitting.',TURQ)]:
  text(d,1068,y,t,24,col,True);text(d,1068,y+42,s1,21,MUTED)
 im.save('Y08-service.png')
if __name__=='__main__':draw()
