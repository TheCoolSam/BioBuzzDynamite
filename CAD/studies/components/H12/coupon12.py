"""Local fit check, approximate teammate hardware. No printable prescription or released cut geometry."""
from render12 import *
def run():
 W,H=1360,1470;im=Image.new('RGB',(W,H),BG);d=ImageDraw.Draw(im)
 def text(x,y,t,s,c=FG,h=False,anchor='la',width=1240):
  f=ft(s,h)
  if d.textlength(t,f)>width:f=ft(int(width*s/d.textlength(t,f)),h)
  d.text((x,y),t,font=f,fill=c,anchor=anchor)
 def line(x,y,u,v,c=RULE,w=2):d.line((x,y,u,v),fill=c,width=w)
 text(55,40,'9225     /     H12',25,SEA,True)
 text(W-55,40,'FIT COUPON ONLY    /    HOLD HARDWARE',24,GOLD,True,'ra')
 text(52,105,'Check one bushing before printing both',52,FG,True)
 text(55,189,'Section through the axle of the provisional team bushing. Dimensions in mm.',28,MUTED)
 line(55,250,W-55,250)
 q=44;x0,x1,z0,z1=-173.,-153.,-1.7,13.7
 I=np.zeros((round(q*(z1-z0)),round(q*(x1-x0)),3),np.uint8);I[:]=[18,36,51]
 for k,c in [('Orange_1',(236,102,55)),('Bridge12',(91,211,203)),('Bronze_1',(255,204,113)),('Guide_rod_1',(169,187,205))]:
  I[field(k,x0,x1,z0,z1,q)]=c
 X,Y0=57,287;wf=692;hf=int(wf*(z1-z0)/(x1-x0));im.paste(Image.fromarray(I).resize((wf,hf),Image.Resampling.LANCZOS),(X,Y0))
 def xy(x,z):return X+(x-x0)*wf/(x1-x0),Y0+(z1-z)*hf/(z1-z0)
 a,b=xy(-143.57-SL,12.68);u,v=xy(-143.57-SL+1.45,12.68)
 line(a,b,u,v,FG,3)
 for j in (a,u):line(j,b-10,j,b+12,FG,3)
 text((a+u)*.5,b-34,'1.45',21,FG,True,'ma')
 for i,(a,t,v,c) in enumerate([('Plain guide','Ø6.00 rod • measure the actual pair','No modeled running clearance.',FG),('Team bushing','Ø8 body • Ø12 × 1.20 flange','Assumed until measured.',GOLD),('Printed carrier','Ø8.10 bore • Ø12.40 recess','Try 1.45 recess depth in a coupon.',OR),('Retaining strip','Ø7.20 clearance, not a bearing','Flat blank; dimensions on hold.',SEA)]):
  z=290+136*i;text(789,z,a,29,c,True);text(789,z+46,t,24,FG,width=510);text(789,z+81,v,24,MUTED,width=510)
 line(55,862,W-55,862)
 for i,(a,t,v) in enumerate([('01','Measure the team parts','Check body, flange, bore, rod and stock thickness. Update the model if they differ.'),('02','Test one seat on the same print face','Match the cheek’s orientation. Check bore sag, fit, and flange capture under clamp.'),('03','Only then check both rods together','Use the rods as the jig. Tighten progressively; reject drag, rocking or a one-sided stop.')]):
  z=905+i*147;text(56,z,a,31,SEA,True);text(138,z,t,34,FG,True);text(138,z+56,v,27,MUTED,width=1162)
 line(55,1345,W-55,1345)
 text(56,1387,'0.25 mm nominal end float is a test assumption, not a print allowance or a cut instruction.',26,GOLD)
 im.save('coupon12.png');im.thumbnail((680,735));im.save('coupon_preview.png')
if __name__=='__main__':run()
