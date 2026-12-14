from PIL import Image,ImageFont,ImageDraw
from pathlib import Path
import json,sys
BG='#0e1926';FG='#eef3f9';MUTED='#b7c9db';SEA='#64d7d2';OR='#ff7047';GOLD='#f7bf6e';RULE='#304559'
def font(s,b=False):
 return ImageFont.truetype('DejaVuSans'+('-Bold' if b else '')+'.ttf',s)
def label(d,a,b,text,sz,col=FG,bold=False,anchor='la'):
 f=font(sz,bold)
 d.text((a,b),text,font=f,anchor=anchor,fill=col)
def page(top,header,hint):
 img=Image.new('RGB',(1760,1390),BG);d=ImageDraw.Draw(img)
 label(d,50,35,'DYNAMITE    /    9225',24,OR,True)
 label(d,1710,35,top,23,MUTED,False,'ra')
 label(d,48,77,header,49,FG,True)
 label(d,51,151,hint,26,MUTED)
 d.line((50,211,1710,211),width=2,fill=RULE)
 return img,d
def outside():
 img,d=page('K03    /    Y06    /    H09    /    P12','RAGNAR   •   Stowed assembly','Both rear drive sets rotated 4° about the wheel axes. Same deck height. Hood at −20° and yaw centered.')
 f=Image.open('outside06.base.png')
 img.paste(f,(50,221))
 d.line((50,1243,1710,1243),width=2,fill=RULE)
 label(d,50,1265,'Modeled bounds: 451.2 × 432.0 × 338.8 mm',27,FG,True)
 label(d,50,1318,'Provisional fit study. Lower handoff, cable travel and final inspection clearance are not proven.',23,MUTED)
 label(d,1710,1318,'NOT FOR FABRICATION',22,GOLD,True,'ra')
 img.save('outside06.png')
def detail():
 img,d=page('K03    /    Y06    /    REAR DRIVE','Upright brackets, same deck height','Both rear drive sets are tilted 4° about their wheel axes. No change to the front drives or bearing height.')
 label(d,50,253,'01    Inside the left wall',29,FG,True)
 label(d,50,307,'Wall and deck cut back to expose the joint.',23,MUTED)
 label(d,1103,253,'02    Through the rear bracket',29,FG,True)
 label(d,1103,307,'Section at X −45 mm. Motor shown in bronze.',22,MUTED)
 d.line((1070,242,1070,1155),width=2,fill=RULE)
 img.paste(Image.open('assembly06.png'),(50,377));img.paste(Image.open('cut06.png'),(1080,355))
 label(d,52,1091,'Stock 1204',24,SEA,True);label(d,274,1091,'M4 × 8',24,GOLD,True);label(d,452,1091,'3.43 mm aluminum plate',24,FG,True)
 label(d,1103,1091,'2.19 mm nominal gap to the motor',23,SEA,True)
 d.line((50,1162,1710,1162),width=2,fill=RULE)
 label(d,50,1194,'Fit the side screws before the wheels and hubs. Install the deck before the bearing.',28,FG,True)
 label(d,50,1256,'Two brackets per side, each fastened with two screws through the wall and two through the plate.',24,MUTED)
 label(d,50,1318,'Joint detail only. Drive clearance still needs a loaded hardware check.',23,MUTED)
 label(d,1710,1318,'NOT FOR FABRICATION',22,GOLD,True,'ra')
 img.save('detail06.png')
if __name__=='__main__':
 if 'outside' in sys.argv:outside()
 if 'detail' in sys.argv:detail()
