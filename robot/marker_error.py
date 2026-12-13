"""Error decomposition on the unchanged F26e measured motion. Distances in mm."""
import numpy as np


def frame(ends,first):
    delta=ends[:,1]-ends[:,0]
    xy=delta[:,:2]
    length=np.linalg.norm(xy,axis=1)
    if np.any(length<.001):
        raise ValueError("A measured horizontal support is required")
    a,b=(xy/length[:,None]).T
    axes=np.zeros((len(ends),3,3))
    axes[:,0,0]=a
    axes[:,0,1]=b
    axes[:,1,0]=-b
    axes[:,1,1]=a
    axes[:,2,2]=1.
    mid=ends.mean(axis=1)
    offset=(first-mid[0])@axes[0].T
    return axes,mid,offset


def components(actual,prediction):
    """One vector per marker and axis. Population moments over the first axis."""
    x,y=actual,prediction
    bias=y.mean(axis=0)-x.mean(axis=0)
    a=x-x.mean(axis=0)
    b=y-y.mean(axis=0)
    p=np.sqrt(np.mean(a*a,axis=0))
    q=np.sqrt(np.mean(b*b,axis=0))
    cov=(a*b).mean(axis=0)
    z=np.stack([bias*bias,(p-q)**2,2.*(p*q-cov)],axis=-1)
    if np.min(z)<-1.e-8:
        raise ArithmeticError("Negative variance contribution")
    return np.maximum(z,0.)


def vector(u):
    return np.mean(np.sum(u*u,axis=-1))


def shifts(x,y,limit=24):
    if not 0<2*limit<len(x)-1:
        raise ValueError("Interior motion too short")
    a=x[limit:-limit]
    a=a-a.mean(axis=0)
    error=[]
    for shift in range(-limit,limit+1):
        b=y[limit+shift:len(y)-limit+shift]
        error.append(np.sqrt(vector(b-b.mean(axis=0)-a)))
    index=min(range(len(error)),key=lambda i:(error[i],abs(i-limit),i))
    return dict(interior_frames=len(a),shift_frames=index-limit,centered_mm=error[limit],
                best_mm=error[index],profile_mm=error)


def analyze(values,pred,size,expected):
    f,nr,nc,k=values.shape
    if ((f,nr,nc,k)!=(601,3,4,3) or pred.shape!=(600,12,3) or
            not (np.isfinite(values).all() and np.isfinite(pred).all())):
        raise ValueError("Use the registered finite training prefix")
    reference=values.reshape(f,-1,3)
    R,mid,initial=frame(values[:,0,[0,-1]],reference[0])
    mask=np.ones((nr,nc),dtype=bool)
    mask[0,[0,-1]]=False

    def relative(z):
        q=np.einsum("fij,fnj->fni",R[60:],z-mid[60:,None])
        return 1000.*(q-initial)[:,mask.ravel()]

    truth=relative(reference[60:])
    inferred=relative(np.asarray(pred[59:],dtype=float))
    u=components(truth,inferred)
    terms=u.mean(axis=0).sum(axis=(0,1))
    row_ids=np.nonzero(mask)[0]
    rows=[u[row_ids==i].sum(axis=(0,1))/np.count_nonzero(row_ids==i) for i in range(nr)]
    per_axis=u.mean(axis=0)
    diff=max(abs(terms.sum()-expected**2),abs(vector(inferred-truth)-expected**2))
    if diff>1.e-4:
        raise ArithmeticError("Unshifted MSE did not close")
    chord=[]
    for dim,n in enumerate((nr,nc)):
        q=np.linalg.norm(np.diff(values,axis=dim+1),axis=3)*(n-1)/size[dim]-1.
        chord.append(dict(start_min=q[0].min(),start_max=q[0].max(),later_min=q[60:].min(),
                          later_max=q[60:].max(),later_mean=q[60:].mean()))
    return dict(mse_mm2=terms,closure_mm2=diff,by_axis_mm2=per_axis,by_row_mm2=rows,
                reference_mm=np.sqrt(vector(truth)),response_mm=np.sqrt(vector(inferred)),
                per_marker_mm=np.sqrt(u.sum(axis=(1,2))),chords=chord,**shifts(truth,inferred))
