from pathlib import Path
import numpy as np
def select(y,q):
    # Local votes from any compatible peak. Do not wrap at image boundaries.
    def support(axis,step,tol):
        result=np.zeros_like(q,bool)
        for k in range(y.shape[1]):
            adj=np.roll(y[:,k:k+1],step,axis=axis)
            result |= abs(y-adj)<tol
        edge=[slice(None)]*3
        edge[axis]=slice(0,step) if step>0 else slice(step,None)
        result[tuple(edge)]=False
        return result
    spatial=sum(support(2,i,2.5+abs(i)*.7).astype('i1') for i in [-3,-2,-1,1,2,3])
    temporal=sum(support(0,i,6+abs(i)*2).astype('i1') for i in [-2,-1,1,2])
    valid=((spatial>=4)&((temporal>=1)|(q>=12)))|((spatial>=1)&(temporal>=2)&(q>=7))|((spatial>=2)&(q>=32))
    rank=np.log1p(q)+spatial*.2+temporal*.36
    rank[:,-1]+=.6
    rank[~valid]=-1
    ix=rank.argmax(1)
    return valid,ix

def process(p):
    d=np.load(p/'candidates.npz')
    y,q=d['y'],d['q']
    # Legacy green-centred ridge is a fourth hypothesis for saturated blue.
    old=np.load(p/'paired05.npz')
    assert np.allclose(old['imu'],d['imu'])
    green=old['line'].astype('f4')[:,None,:]
    y=np.concatenate([y,green],axis=1)
    q=np.concatenate([q,np.where(np.isfinite(green),25.,0).astype('f4')],axis=1)
    colors=np.concatenate([d['rgb'],old['rgb'][:,None]],axis=1)
    valid,ix=select(y,q)
    i,j=np.indices(ix.shape)
    line=np.where(valid[i,ix,j],y[i,ix,j],np.nan)
    rgb=colors[i,ix,j]
    np.savez_compressed(p/'profiles_v2.npz',line=line,rgb=rgb,imu=d['imu'],valid=valid,choice=ix)
    print('primary, secondary chosen, extra candidates, top',np.isfinite(line).sum(),((ix>0)&np.isfinite(line)).sum(),valid.sum()-np.isfinite(line).sum(),(line<448).sum())
    for n in (0,10,50,150,180,190,196,200,208):
        if n<len(line):print(n,np.isfinite(line[n]).sum(),np.nanmedian(line[n]))
if __name__=='__main__':process(Path(__file__).resolve().parent)

