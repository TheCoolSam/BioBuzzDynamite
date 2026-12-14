"""Write real OCCT assembly STEP with shared definitions and component names. Never de-feature OEM.
Run in a separate process for each large module. A combined file may need a workstation with >=16 GB memory.
"""
from rig import *
import re,sys,os,json,gzip,shutil,resource
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString as Ext
from OCP.XCAFDoc import XCAFDoc_DocumentTool as DT,XCAFDoc_ShapeTool as ST,XCAFDoc_ColorType as CT
from OCP.TDataStd import TDataStd_Name as FN
from OCP.STEPCAFControl import STEPCAFControl_Writer,STEPCAFControl_Reader
from OCP.IFSelect import IFSelect_RetDone
from OCP.Interface import Interface_Static
from OCP.Quantity import Quantity_Color, Quantity_TOC_sRGB
from OCP.TopLoc import TopLoc_Location as Loc
from OCP.TDF import TDF_LabelSequence as LS, TDF_Label as Lab
def clean(s):
 return re.sub(r'[^A-Za-z0-9_ .()+/\-]+','_',str(s))[:100]
def label(l,n):FN.Set_s(l,Ext(clean(n)))
def product(l):
 a=FN()
 return a.Get().ToExtString() if l.FindAttribute(FN.GetID_s(),a)else ''
def newdoc():
 d=TDocStd_Document(Ext('MDTV-XCAF'))
 return d,DT.ShapeTool_s(d.Main()),DT.ColorTool_s(d.Main())
def output(d,path,title,compress=True,colors=True):
 path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
 assert not path.exists() and not Path(str(path)+'.gz').exists(),path
 doc,st,col=newdoc();st.SetAutoNaming_s(False)
 root=st.NewShape();label(root,title)
 keys={};solids={};kk={}
 for name,u in d.items():kk.setdefault(u['key'],[]).append((name,u))
 for k,actual in kk.items():
  a=restore(k);base=a.wrapped.Location()
  part=st.AddShape(a.wrapped.Located(Loc()),False,False)
  u=actual[0][1]
  label(part,k+' '+u['sku'])
  if colors:
   hx=u['col'];c=Quantity_Color(*[int(hx[i:i+2],16)/255 for i in (1,3,5)],Quantity_TOC_sRGB)
   col.SetColor(part,c,CT.XCAFDoc_ColorGen)
  solids[k]=len(a.solids())
  for name,g in actual:
   t=Loc(trsf(g['T']))*base
   cp=st.AddComponent(root,part,t);label(cp,name);keys[name]=dict(key=k,T=mat(g['T']),sku=g['sku'],kind=g['kind'],loc=mat(bd.Location(t.Transformation())),count=solids[k])
 st.UpdateAssemblies()
 w=STEPCAFControl_Writer()
 w.SetNameMode(True);w.SetColorMode(colors)
 Interface_Static.SetIVal_s('write.surfacecurve.mode',1)
 print('transferring',title,len(d),'placements',len(kk),'definitions','RSS KiB',resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,flush=True)
 assert w.Transfer(doc)
 assert w.Write(str(path))==IFSelect_RetDone
 print('wrote',path,path.stat().st_size,'RSS KiB',resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,flush=True)
 if compress:
  with path.open('rb')as a,gzip.GzipFile(str(path)+'.gz','xb',compresslevel=4,mtime=0)as f:shutil.copyfileobj(a,f,2**20)
  path=Path(str(path)+'.gz')
  print('compressed',path.stat().st_size,flush=True)
 with path.open('rb')as f:digest=hashlib.file_digest(f,'sha256').hexdigest()
 report(path.with_name(path.name.split('.')[0]+'.json'),dict(title=title,placements=keys,defs=solids,sha256=digest,bytes=path.stat().st_size))
def validate(path):
 path=Path(path)
 orig=loadjson(path.with_name(path.name.split('.')[0]+'.json'))
 doc,st,col=newdoc();reader=STEPCAFControl_Reader()
 assert reader.ReadFile(str(path))==IFSelect_RetDone
 assert reader.Transfer(doc)
 roots=LS();st.GetFreeShapes(roots)
 assert roots.Length()==1,roots.Length()
 root=roots.First();print('STEP root',product(root))
 children=LS();assert st.GetComponents_s(root,children,False)
 assert children.Length()==len(orig['placements']),children.Length()
 err=0;done=set();D={}
 for i in range(children.Length()):
  c=children.Value(i+1);n=product(c);ref=Lab();assert st.GetReferredShape_s(c,ref)
  p=product(ref);k=p.split(' ')[0];loc=st.GetLocation_s(c).Transformation()
  datum=np.array([[loc.Value(i,j)for j in range(1,5)]for i in range(1,4)])
  if n not in orig['placements']:raise ValueError((n,k,i,p))
  t=orig['placements'][n]
  if k not in D:D[k]=len(bd.Compound.cast(st.GetShape_s(ref)).solids())
  assert k==t['key'] and D[k]==t['count'],(k,n,D[k],t['count'])
  err=max(err,float(np.abs(datum-np.array(t['loc'])[:3]).max()));done.add(n)
 assert len(done)==len(orig['placements']) and err<1.e-5 and len(D)==len(orig['defs']),(len(done),err,len(D))
 msg=dict(instances=len(done),definitions=len(D),max_transform_delta=err,solids=sum(t['count']for t in orig['placements'].values()),rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
 print('STEP read-back',msg,flush=True);report(path.with_suffix('.check.json'),msg)
def split(d,code):
 if code=='P':return {n:t for n,t in d.items()if n.startswith('P/')and 'Vector' not in n or (n.startswith('P/') and 'Gap'in n)}
 if code=='V0':return {n:t for n,t in d.items()if t['key']=='P_002'}
 if code=='V1':return {n:t for n,t in d.items()if t['key']=='P_015'}
 if code=='min':return {n:t for n,t in d.items()if n in ['P/RArm','P/LArm','K/Guard_R','Y/StopShim1','Y/StopShim-1','H/Gray_1']}
 if code=='all':return d
 return {n:t for n,t in d.items() if n.split('/')[0] in code.split(',')}
if __name__=='__main__':
 if sys.argv[1]=='read':validate(sys.argv[2])
 else:
  from updateframe import updated
  v=updated(base());d=scene(v)
  code=sys.argv[1];a=split(d,code)
  output(a,Path('exports')/('R00_guard05_'+code+'.step'),'9225 RAGNAR V2 recovering assembly '+code+' HOLD')

