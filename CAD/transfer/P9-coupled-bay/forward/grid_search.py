"""Grid bounding-box sweep for relocated battery search; candidates are not approvals."""
from search import *
ORIG=np.array([-150.,-215.,0.]); STEP=3.; DIM=np.array([141,144,158])
def grid(B,pad):
    idx=np.floor((B+np.array([-pad,pad])[None,:,None]-ORIG)/STEP).astype(int)
    low=np.maximum(0,idx[:,0]);high=np.minimum(DIM,idx[:,1]+1)
    sel=np.all(low<high,axis=1)
    # Eight-corner difference array; a one-cell false-positive band is conservative.
    D=np.zeros(tuple(DIM+1),np.int32)
    low=low[sel];high=high[sel]
    for bits in product((0,1),repeat=3):
        C=np.where(np.array(bits),high,low)
        np.add.at(D,tuple(C.T),(-1)**sum(bits))
    for i in range(3):D=D.cumsum(axis=i,dtype=np.int32)
    R=np.zeros_like(D);R[1:,1:,1:]=(D[:-1,:-1,:-1]>0)
    for i in range(3):R=R.cumsum(axis=i,dtype=np.int32)
    return R
def occ(G,A):
    low=np.clip(np.floor((A[...,0,:]-ORIG)/STEP).astype(int),0,DIM)
    hi=np.clip(np.floor((A[...,1,:]-ORIG)/STEP).astype(int)+1,0,DIM)
    Q=np.zeros(low.shape[:-1],np.int32)
    for bits in product((0,1),repeat=3):
        ix=np.where(np.array(bits),low,hi)
        Q+=((-1)**sum(bits))*G[tuple(np.moveaxis(ix,-1,0))]
    return Q.sum(axis=1)
def main2():
    st,rot=posed(updated(base())); names,rb=yaw_boxes(rot,5)
    s_names=[n[0]for n in st]+['P9 drive']*len(caps());sb=np.stack([*st.values(),*caps()])
    GS=grid(sb,2.);GR=grid(rb,2.)
    x=np.arange(0.,255.,3.)
    path=np.concatenate([np.stack([x,0*x,91-(x-42.5)*10/192.5],axis=1),np.array([(0.,0.,z)for z in np.arange(88.,233.,3.)])])
    # Slightly widen lower search and include previously omitted Y=190 and 195.
    X=np.array(list(product(range(-115,231,5),(*range(-195,-89,5),*range(90,196,5)),range(32,201,6))))
    tested=Counter(); clear=[]; finalists=[]
    for az,tilt in product((0,45,90,135),(0,-15,15,-30,30,-45,45)):
        M=Z(az)@Yrot(tilt);A=make_volumes(M);B=bb(A.reshape(-1,3))
        off=X.copy().astype(float);off[:,2]-=B[0,2];E=B+off[:,None,:]
        idx=np.flatnonzero((E[:,0,0]>=-146)&(E[:,1,0]<=252)&(np.abs(E[:,:,1]).max(axis=1)<=210))
        tested['in dimensional window']+=len(idx)
        all_S=occ(GS,A+off[idx,None,None,:]);all_R=occ(GR,A+off[idx,None,None,:])
        rank=np.argsort(all_S+all_R)
        # Exact AABB candidate-list refinement for the shallowest voxel hits plus every zero.
        for ii in rank[:max(60,np.searchsorted((all_S+all_R)[rank],1))]:
            i=idx[ii];U=A+off[i]
            path_sq=np.min(dist_sq(U[:,None,:,:],np.repeat(path[:,None,:],2,axis=1)))
            if path_sq<50.6**2:continue
            bs=sorted(set(blocking(U,s_names,sb)));br=sorted(set(p[0]for p in blocking(U,names,rb)))
            row=dict(pose=[*X[i].tolist(),az,tilt],bounds=E[i],transform=T(*off[i])@M,static_flags=bs,rotating_flags=br,grid_count=[int(all_S[ii]),int(all_R[ii])],ball_path_spare_mm=float(np.sqrt(path_sq)-47.6))
            if not bs and not br: clear.append(row)
            else:finalists.append(row)
        print(az,tilt,'best voxel count',int((all_S+all_R).min()),'running passes',len(clear),flush=True)
    finalists.sort(key=lambda q:(len(q['static_flags'])+len(q['rotating_flags']),sum(q['grid_count']),q['pose'][2]))
    clear.sort(key=lambda q:(q['pose'][2],abs(q['pose'][1])))
    report(D/'grid_search.json',dict(tested=tested,passes=len(clear),preferred=clear[:50],nearest=finalists[:75],scope='Conservative boxes and sampled three pitches, two sizes, two intake running angles and raised case, with 5-degree yaw interpolation allowance. Capped shortlist refined geometrically; a nonpass is not global impossibility. No anchor, no egress, no harness, no release.'))
if __name__=='__main__':main2()
