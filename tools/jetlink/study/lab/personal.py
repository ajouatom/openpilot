"""Offline companion. All features are available before the forecast, independent of Parallax version."""
import numpy as np
def features(v,k,d2,d4,d5,d10,base,i5,noo):
 return np.column_stack((v,k,d2,d4,d5,d10,base,i5,abs(k),abs(d4),abs(k)-abs(k-d4),v*k,v*d4,k*v*v,d2*2-d4,d4*2.5-d10,base-k,i5-k,noo))
def fit(x,y):
 assert np.isfinite(x).all() and np.isfinite(y).all()
 n=x.shape[1]
 s=x.std(0).clip(1e-4);s[:27]*=7
 if n>27:s[27:]*=np.sqrt(n-27)
 mu=x.mean(0);z=((x-mu)/s).clip(-12,12)
 trend=x[:,1]+x[:,3];delta=y-trend
 w=np.linalg.solve(z.T@z+np.eye(n)*(.035*len(x)),z.T@(delta-delta.mean()))
 return dict(mu=mu,scale=s,w=w,bias=delta.mean())
def predict(p,x):
 return x[:,1]+x[:,3]+((x-p['mu'])/p['scale']).clip(-12,12)@p['w']+p['bias']
def combine(base,img,x,vis):
 y=predict(base,x)
 sel=np.isfinite(vis).all(1)
 y[sel]=predict(img,np.column_stack((x[sel],vis[sel])))
 return y
