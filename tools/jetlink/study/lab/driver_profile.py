"""Shadow driver speed profile. No planner outputs in fit or forecast.
v and hist speeds in m/s, k in 1/m, forecasts and external pairs in km/h.
"""
import numpy as np

GAIN_1=0.80
GAIN_2=0.55
LIMIT_1=6.0

def features(v,k,left,right,hist,vision):
    v,k,l,r,h,p=(np.asarray(a,dtype=np.float64) for a in (v,k,left,right,hist,vision))
    n=len(v)
    for x,d in zip((v,k,l,r,h,p),[(n,)]*4+[(n,6),(n,1560)]):
        if x.shape!=d or not np.isfinite(x).all():raise ValueError('input shape or value')
    # Short-term motion, braking vs acceleration, and rising vs unwinding curvature.
    tau=np.array([.2,.5,1.])
    acc=np.clip((v[:,None]-h[:,3:])/tau,-5,5)
    dk=(np.abs(k)[:,None]-np.abs(h[:,:3]))/tau
    load=np.minimum(5.,abs(k)*v**2)
    a=.7*acc[:,0]+.3*acc[:,1]
    state=np.column_stack([v,k,abs(k),l,r,l+r,h,abs(h[:,:3]),acc,abs(acc),dk,
                          abs(dk),acc[:,0]-acc[:,2],a,abs(a),load,a*load,v*a,v*dk[:,1]])
    # Identical kinematic reference for fitting and inference. No plan features.
    ref=(v[:,None]+a[:,None]*np.array([.65,.85]))*3.6
    return np.column_stack([state,p]),state.shape[1],ref

def forecast(inputs,model):
    x,n,ref=features(*inputs)
    width=model['mu'].size
    if width not in (n,x.shape[1]):raise ValueError('profile shape')
    raw=ref+((x[:,:width]-model['mu'])/model['scale'])@model['coef']+model['bias']
    if not np.isfinite(raw).all():raise ValueError('nonfinite forecast')
    return np.maximum(0.,raw)

def combine(base,personal):
    """Display and record only. Blend two speed forecasts at 1 s and 2 s."""
    b=np.asarray(base,dtype=float);p=np.asarray(personal,dtype=float)
    if b.ndim!=2 or b.shape!=p.shape or b.shape[1]!=2 or not np.isfinite(b).all() or not np.isfinite(p).all():
        raise ValueError('speed pair')
    y=b.copy()
    y[:,0]+=np.clip((p[:,0]-b[:,0])*GAIN_1,-LIMIT_1,LIMIT_1)
    y[:,1]+=(p[:,1]-b[:,1])*GAIN_2
    return y
