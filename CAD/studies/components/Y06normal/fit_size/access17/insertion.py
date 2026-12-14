from pathlib import Path
path=Path(__file__).resolve().parent
exec((path/'lkey.py').read_text().split("for n in ('F1'")[0])
def window(file):
 files['slot']=np.load(path/file);O['RFoot']=placed('RFoot',('slot','RFoot'));V['RFoot']=O['RFoot']['B'];get.cache_clear()
def insert(L=18.,ending=34.5,rad=1.75,handle=80.):
 v=np.array([211.,-150.5,136.])
 D=np.array([36.,0.,sqrt(82.5**2-36.**2)])/82.5
 N=np.array([-D[2],0.,D[0]]);S=np.array([0.,1.,0.])
 checkpoints=[(28.5,9.,31.,90.,0.),(28.5,9.,12.,90.,0.),(28.5,0.,12.,90.,0.),(28.5,0.,12.,0.,0.),(ending,0.,12.,0.,0.),(ending,0.,0.,0.,0.),(8.+L,0.,0.,0.,0.),(8.+L,0.,0.,0.,-32.),(8.+L,0.,0.,0.,32.)]
 for j,(c1,c2) in enumerate(zip(checkpoints,checkpoints[1:])):
  faults=[]
  for t in np.linspace(c1,c2,49):
   x,k,y,phi,alpha=t
   elbow=v+D*x+S*y+N*k
   inward=-D*cos(radians(phi))-N*sin(radians(phi))
   tip=elbow+L*inward;other=elbow+handle*(S*cos(radians(alpha))+N*sin(radians(alpha)))
   for part,first,last in [('short',tip,elbow),('handle',elbow,other)]:
    b=collision('F1' if j>=5 else 'na',first,last,rad)
    if b:faults.append((part,b))
   if j==5:
    if x-L>=16.3 and collision('na',tip,elbow,rad):faults.append(('mouth','hub'))
  if faults:print(' hit',j,'count',len(faults),set(faults),flush=True)
 print(' finished',L,ending,rad,flush=True)
for nm,L,z in [('slot.npz',18.,34.5),('slotB.npz',18.,34.5),('slotB.npz',18.,34.5)]:
 window(nm);print(nm,flush=True);insert(L,z,1.75)
