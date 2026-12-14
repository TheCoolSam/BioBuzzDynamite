from kin import *
import scipy.optimize as op
P['field_ball']['Nectar_nom']=91.44
names=['Pollen','Nectar','Nectar_nom']
def path2(name,p=20.,overshoot=1.25,wall=52.5,lo=152,step=.8):
 R,a,s=pp(name);x=wall-R;h=48+R
 e=-deg(acos((90-x)/h))
 z=232+h*sin(rad(e))
 assert a+p>e
 zg=np.linspace(lo,z,max(2,math.ceil(abs(z-lo)/step)+1))
 ag=np.linspace(e,a+p+overshoot,math.ceil(rad(a+p+overshoot-e)*h/step)+1)
 B=np.concatenate((np.c_[x+zg*0,zg],O+h*cs(180-ag)))
 v=np.concatenate((cs(zg*0),cs(-ag)))
 return B,v
def trajectory(xx,B,v,R):
 H=xx[:2];L,r=xx[2:]
 f=tip(B,R,H,L,r)
 n=unit(B-f)
 theta=ang(f-H);q=ang(n)-theta
 return np.stack((theta,q,(v*n).sum(-1),(n*perp(v)).sum(-1),(n*perp(unit(f-H))).sum(-1),L+R+r-mag(B-H)),axis=-1)
def sleeve(name,p,idx=0):
 R,a,s=pp(name);base,dx,calc=work(P['working_d'])
 u,v=base[idx]+[dx+s,0.]
 return O+np.hypot(u,v)*cs(180-deg(math.atan2(v,u))-p-P['neutral'])
def check(xx,pr=False,wall=52.5,lo=152,hi=20):
 xx=np.array(xx)
 H=xx[:2];L,r=xx[2:];bs=[];results=[]
 for name in names[:2]:
  R,a,s=pp(name)
  B,v=path2(name,hi,1.25,wall,lo)
  k=trajectory(xx,B,v,R)
  for p in [-22,-10,0,10,20]:
   ep=trajectory(xx,*path2(name,p,1.25,wall,lo),R)[-1,:]
   F=H+L*cs(ep[0])
   gap=mag(F-sleeve(name,p))-r-12
   if pr: print(name,p,ep.round(2),round(gap,2))
   bs.append(gap/20.)
  if pr:print(name,'start',k[0,:].round(3),'lower bounds',k.min(0).round(3),'upper bounds',k.max(0).round(3))
  results.append(k)
  bs.extend([k[:,2].min(),k[:,3].min(),k[:,4].min(),k[:,5].min()/15])
 return min(bs),results
if __name__=='__main__':
 for xx in [[-94,173,60,42],[-94,176,75,28],[-98,176,80,25],[-90,177,70,30]]:
  print(xx);check(xx,True)
