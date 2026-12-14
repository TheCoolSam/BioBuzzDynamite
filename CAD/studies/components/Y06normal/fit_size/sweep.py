from verify3 import *
from scipy.optimize import brentq
C,F,M,tools=update()
def bbox(A,B):
 return np.linalg.norm(np.maximum(0,np.maximum(A[0]-B[1],B[0]-A[1])))
target=133.38;want=degrees(asin((target-136)/82.5))
angles=np.sort(np.unique(np.r_[lo,N,-4.,-1.,want,np.linspace(lo,0,71)]))
sampleworst={};drops=[];zstop={}
# Fixed wheel and moving intake are treated as full cylinders, even in bands where the OEM rubber actually retracts.
for a in angles:
 c=pose(C,a);q={**c,**F,**M}
 for k in ('R','L'):
  for f,b in [('Arm','Stop0'),('Arm','Stop1'),('Arm0Retain','Stop0'),('Arm0Retain','Stop1'),('Arm1Retain','Stop1'),('Arm','guard'),('Arm','tie')]:
   b={'guard':'Guard_'+k,'tie':'Tie'+k+'3'}.get(b,k+b);j=k+f;D=bbox(q[j]['B'],q[b]['B'])
   if D>4.: continue
   d=pair(q[j],q[b],3.)
   if d is None:continue
   if d<0:d=0 if (f=='Arm' and (b.endswith('Stop0') and a==lo or b.endswith('Stop1')and a==0.)) else -1.
   if d<0:drops.append((j,b,a))
   sampleworst[j+' '+b]=min(sampleworst.get(j+' '+b,(4000,0.)),(round(float(d),5),round(float(a),6)))
   if a in (want,-1.,0.,lo):zstop[str(round(float(a),4))+j+' '+b]=d
 for j,b in [('IntakeBelt','Guard_R'),('W0','Guard_R'),('W1','Guard_R'),('SwingLock1','Guard_L'),('SwingLock0','Guard_L'),('IntakeAxle','Guard_R'),('IntakeAxle','Guard_L'),('IntakeAxle','Inner_R'),('IntakeAxle','Inner_L')]:
  D=bbox(q[j]['B'],q[b]['B'])
  if D>13.: continue
  d=pair(q[j],q[b],13.)
  if d is not None: sampleworst[j+' '+b]=min(sampleworst.get(j+' '+b,(4000,0.)),(round(float(d),5),round(float(a),6)))
 x=211.+82.5*cos(radians(a));z=136+82.5*sin(radians(a));gw=hypot(x-212,z-48.15)-48.147-24.
 sampleworst['Mec vs Vector']=min(sampleworst.get('Mec vs Vector',(4000,0.)),(round(gw,4),round(float(a),6)))
 for n in ['LVector0','RVector0','LVector1','RVector1','LVector3','RVector3','LVector4','RVector4']:
  G=q[n]['B'];G[:,0]=[x-24,x+24];G[:,2]=[z-24,z+24]
  for b,v in {**F,**M,**{k:r for k,r in c.items() if k.endswith(('Foot','Stop0','Stop1')) or 'StopBolt' in k or k in ('F1','CaseBelt','F2','Motor','LHub','RHub')}}.items():
   if b in ('FL_wheel','FR_wheel'):continue
   D=bbox(G,v['B'])
   if D>3.:continue
   if D<=0:drops.append((n,b,round(float(a),4)))
   sampleworst[n+' '+b]=min(sampleworst.get(n+' '+b,(4000,0.)),(round(float(D),5),round(float(a),6)))
print('sampled pairs',len(sampleworst),len(angles),'events',len(drops),drops[:6]);print('minimums',sampleworst);print('stops',zstop)
# Actual support function for the commercial hex. Test arbitrary post clock by radial extrema about centers.
def gate(j,low=True):
 x,z=[(-5,110.90345846654228-136),(33,25.5)][int(not low)]
 return brentq(lambda a:-x*sin(a)+z*cos(a)+(19.5+j if low else -22-j),radians(-50 if low else -8),radians(-24 if low else 7))
heights={}
for k in (3.5,3.992182293877361,4.,4.25):
 for low in (True,False):
  a=gate(k,low);heights[(str(k)+'_'+('lower' if low else 'upper'))]=[round(degrees(a),4),round(136+82.5*sin(a),4)]
print('upper needed',want,'post radial clock estimate',heights)
(base/'swept.json').write_text(json.dumps(dict(nangles=len(angles),drops=drops,nearest=sampleworst,stops=zstop,limit=heights,need=want),indent=2))
