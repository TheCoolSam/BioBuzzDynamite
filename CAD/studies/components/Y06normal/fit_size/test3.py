from mini import *
from transfer import relocate
from contextlib import redirect_stdout
from io import StringIO
base=Path(__file__).parent
def init(st):
 global C,F,M,S,PX,N,W,Z,ALL,tools
 ALL=load(st)
 PX=211;Z=136.;N=231;W=136.+sqrt(82.5**2-20.**2);m0=136+sqrt(64.5**2-18**2)*sqrt(1-((230-256)/64.5)**2)
 f=ALL
 with redirect_stdout(StringIO()):C=relocate(f,st,PX,Z,82.5)
 F={n:v for n,v in f.items()if v['model']!='p12'and n!='Guard_R'};M={};S={};tools={}
 for n,v in f.items():
  if v['model']!='p12':continue
  if n.startswith(('LAnchor','RAnchor')) and not n.endswith('Anchor')or n in ('LHub','RHub'): C[n]=shift(v,[-63.,0,0])
  if v['unit']=='motor':C[n]=shift(v,[1.,68.,W-m0])
  if n=='F1':C[n]=shift(v,[-63.,68.,0])
  if n=='F2':C[n]=shift(v,[1.,68.,W-m0])
  if 'Truss'in n and 'Outer'in n:M[n]=v
 for n in ('LVector2','RVector2','LVectorGap2','LVectorGap1','RVectorGap2','RVectorGap1'): C.pop(n)
 z=np.load(base/'support_v3.npz')
 for n1 in z.files:
  if n1[0]!='v':continue
  n=n1[1:];v=z[n1];ff=z['f'+n];A={'X':np.eye(4)[:3],'ref':('support',n),'B':np.array([v.min(0),v.max(0)]),'model':'support','unit':n,'name':n}
  if n=='Guard_R':F[n]=A
  elif 'Socket'in n or 'Bit'in n:tools[n]=A
  elif 'Nut'in n:M[n]=A
  else:C[n]=A
 files['support']=z
def coll(a,b,skip=None,offset=(0,0,0),diff=True):
 out=[]
 for n,v in a.items():
  w=shift(v,offset)
  for k,u in b.items():
   if k==n or (skip and skip(n,k)):continue
   if np.any(np.minimum(w['B'][1],u['B'][1])<np.maximum(w['B'][0],u['B'][0])-.001):continue
   if 'Vector'in n or 'Vector'in k:
    if diff:out.append(('vector broad',n,k))
    continue
   if pair(w,u)==-1.:out.append((n,k))
 return out
def test(st):
 init(st);h={}
 h['installed']=coll(C,F)
 h['drivers']=coll(tools,{**F,**C},lambda n,k: (n.startswith(k[0]+'Socket') and k.endswith('Foot')) or ('BlockBit'in n and k.startswith(('Block','LFoot'))))
 for n,v in tools.items():
  if 'BlockBit'in n:
   # threaded-face witness starts on the plate; replacing the actual bolt head
   pass
 h['carrier']=coll({n:v for n,v in C.items() if n.endswith('Foot')},{n:v for n,v in C.items() if not n.endswith(('Foot','Bearing'))and not n.startswith(('LAnchor','RAnchor','Block','Motor'))})
 h['foot_hardware']=coll(M,F,lambda n,k:'Truss'in n and k.startswith('Inner'))
 h['controls']=coll({n:v for n,v in C.items()if n.startswith(('Motor','Block','F2','CaseBelt'))},{n:v for n,v in C.items()if n.startswith(('LArm','LHub','LAnchor','PivotAxle','LPivot'))})
 print(st, h,flush=True)
 (base/(st+'-test.json')).write_text(json.dumps(h))
if __name__=='__main__':test('Pollen');test('Nectar')
