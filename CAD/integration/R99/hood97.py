"""R97. Raised bilateral H12 carriage, unchanged rotor, unchanged pitch drive/seat centers, shared twin outlet support.
In the new arm coordinates U=-X points to the rear. V=Z. The slide still acts along U. All dimensions in mm.
"""
from high96 import *
from localview import packed,view,rig,verts0
import studio
HT=116.
SIDE_R=115.
def pr(poly,thick=6.,y=0.,r=0.):
 A=b.Solid.extrude(b.Face(b.Wire.make_polygon([(-u,y,z)for u,z in poly],close=True)),(0,thick,0))
 if r:A=A.fillet(r,A.edges().filter_by(b.Axis.Y))
 return A
def gray(v,sign,ht=HT):
 s=restore(v['H']['Gray_'+str(sign)]['key'])
 # Preserve the four insert and pivot holes exactly at their original angular phase. Retain every rear bracket/brace hole.
 head=mv(s.intersect(bx(28,3,0,100,10,140)),Yrot(3.5))
 heel=mv(s.intersect(bx(-190,3,0,160,10,140)),T(0,0,ht))
 outline=[(19.5,-18.0),(32.,-14.),(55.,12.),(92.,ht-63.),(112.,ht-37.),(112.,ht+49.),(103.,ht+46.),(82.,ht+17.),(36.,55.),(19.5,20.)]
 bridge=pr(outline)
 cut=pr([(39.,14.),(60.,37.),(92.,ht-43.),(98.,ht-32.),(98.,ht+13.),(82.,ht-7.),(49.,50.),(39.,34.)],8,-1,4.)
 o=head.fuse(bridge,heel).cut(cut).clean()
 assert held(o),('gray',sign,o.is_valid,len(o.solids()))
 return o
def outlet(sign,ht=HT):
 th=np.arange(-21.,21.001,.25);w=np.deg2rad(th)
 points=lambda r:list(zip(r*np.cos(w),r*np.sin(w)))
 # Preserve the U31 discrete contact surface exactly. Put the flange behind the exit tangent.
 tab=[(111.,55.),(116.,ht-46.),(126.,ht-24.),(130.,ht-2.),(143.57,ht-2.),(143.57,ht-49.),(126.,ht-54.),(116.,54.)]
 o=pr(points(SIDE_R)+tab+points(SIDE_R+6)[::-1],6.,4. if sign>0 else -10.)
 rz=[-40.,-16.] if sign>0 else [-32.,-8.]
 o=o.cut(*[cyl((-139.57,-14.,ht+j),(0,1,0),2.2,28)for j in rz])
 assert held(o),('rail',sign,o.is_valid,len(o.solids()))
 return o
def mods(v,ht=HT):
 m={}
 def add(n,s,t,sku,kind='slide',col='#56c7c3'):
  m[n]=dict(s=mv(s,t),A=t,master=s,sku=sku,unit=kind,col=col)
 def bolt(n,L,t):
  sku='2800-0004-%04d'%L
  add(n,oem(sku),t@T(0,0,L),sku,'slide','#d6e2e7')
 for h in (-1,1):
  add('Gray_'+str(h),gray(v,h,ht),T(0,52 if h>0 else -58.,0),'R97 rising side '+str(h),'fixed','#768ea6')
  add('Outlet_'+str(h),outlet(h,ht),mat(),'R97 matched outlet '+str(h))
  for i,dv in enumerate(([-40.,-16.] if h>0 else [-32.,-8.])):
   bolt(f'OutletSeat_{h}_{i}',10,T(-139.57,10*h,ht+dv)@X(90*h))
 bridge=restore(v['H']['Bridge12']['key'])
 bridge=bridge.cut(*[cyl((-151.,0.,z),(1,0,0),2.2,14.)for z in [0.,8.]])
 assert held(bridge)
 add('Bridge12',bridge,T(0,0,ht),'R97 H12 flat bridge plus two bores','slide','#8cb8ca')
 add('OutletBack',oem('1145-0008-0064'),T(-135.57,0,ht-52.)@Yrot(-90),'1145-0008-0064','slide','#d89a52')
 for i,dz in enumerate((0.,8.)):bolt(f'BackSeat_{i}',10,T(-147.,0.,ht+dz)@Yrot(90))
 return m
def position(raw,p,s):
 u=basis96(p)
 return {'H/'+k:rig.placed(q,u@T(-s if q['unit']=='slide' else 0.,0.,0.)@q['T'])for k,q in raw.items()}
def assemble(v,R,B,tag='Pollen',p=-20.,s=None,travel=None,ht=HT,include_full=False):
 if s is None:s=20.7 if tag=='Nectar' else 0.
 if travel is None:travel=28. if tag=='Nectar'else 0.
 static,raised=relocate(v,tag,p,ht,s)
 raised.pop('H/Bridge12')
 installed=position(B,p,s)
 baseframe=scene(v,tag,pitch=p,slide=s)if include_full else {}
 baseframe={n:q for n,q in baseframe.items()if not n.startswith('H/') and n!='Y/Deck'}
 bracket={'I/'+n:q for n,q in moved(R,travel).items()}
 return baseframe,static,raised,installed,bracket
def candidate():
 v=updated(base())
 M=make();R=packed(M,'95');H=mods(v);C=packed(H,'97')
 print('NEW',len(C),[(n,len(q['s'].solids()),round(q['s'].volume,2))for n,q in H.items()if n.startswith(('Gray','Outlet_','Bridge'))],flush=True)
 return v,M,R,H,C
def checks(v,M,R,H,C):
 rows={}
 for tag,s in [('Pollen',0.),('Nectar',20.7)]:
  for p in (-20.,0.,20.):
   frame,static,raised,inst,land=assemble(v,R,C,tag,p,s)
   post={**static,**raised,**land}
   A=objs(inst);B=objs(post)
   combined=chk(A,B,1.8)
   internal=list(rig.pairs(inst,inst,1.0,True))
   print(tag,p,'CUSTOM',len(combined),'contacts',[n for n,x in combined.items()if x<0.][:24],flush=True)
   d={'assembled':combined,'within':internal,'bounds':rig.size_report({**post,**inst})}
   print('size',d['bounds']['minmax'].round(2).tolist(),flush=True)
   rows[str((tag,p))]=d
   if p==-20 and tag=='Pollen':
    view({**post,**inst},'R97  /  Elevated hood and loaded inlet','Pollen     •     Fixed Rhino axis, paired outlet guides and the two-rail compression drive     /     Fit study','R97-dark.png',eye=(.45,-1.5,.63),dim=(1540,1100))
 report(D/'local97.json',rows)
if __name__=='__main__':checks(*candidate())

