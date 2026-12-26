"""Owner turn study. The caller supplies current features, never the future trace."""
import numpy as np
T=np.arange(.25,2.26,.25)
K=.012
def onset(k):
 # signed sustained crossing in next two seconds, 0 = no prediction
 a=np.asarray(k); valid=(abs(a[...,:-1])>=K)&(abs(a[...,1:])>=K)&(a[...,1:]*a[...,:-1]>0)
 return np.where(valid.any(axis=-1),T[valid.argmax(axis=-1)],0.)
def features(v,k,l,r,hist,vision,base=None):
 s=np.column_stack([v,k,np.abs(k),l,r,hist])
 if base is not None:s=np.column_stack([s,base,abs(base[:,:len(T)])])
 if vision is None:return s,s.shape[1]
 return np.column_stack([s,vision]),s.shape[1]

from pathlib import Path

from .driver_profile import forecast, combine


class Fit:
  def __init__(self):
    self.params = {}
    shapes = {'mu': (1594,), 'scale': (1594,), 'coef': (1594, 2), 'bias': (2,)}
    with np.load(Path(__file__).with_name('driver_profile.npz'), allow_pickle=False) as f:
      self.profile = {k: f[k] for k in shapes}
    if any(a.shape != shapes[k] or not np.isfinite(a).all() for k, a in self.profile.items()) or not np.all(self.profile['scale'] > 0):
      raise ValueError('Invalid driver speed profile')
    for name in ('direct-gate','direct-time'):
      with np.load(Path(__file__).with_name(name+'.npz'), allow_pickle=False) as f:
        self.params[name] = tuple(f[k] for k in ('mu','scale','w','b'))

  def apply(self, name, x):
    mu, scale, w, b = self.params[name]
    return (x-mu)/scale @ w + b

  def predict(self, v, k, l, r, hist, vision, noo, px, straight):
    eta1, eta2 = onset(noo[:,:9]), onset(px[:,:9])
    aux = np.column_stack([noo[:,:9], px[:,:9], abs(noo[:,:9]), abs(px[:,:9]), eta1, eta2, eta1>0, eta2>0])
    x,_ = features(v,k,l,r,np.column_stack([hist,aux]),vision)
    eta = float(self.apply('direct-time',x)[0].clip(.01,2)) if straight and self.apply('direct-gate',x)[0]>=.5 else 0.
    # Only the final blend sees the Parallax speed. Fuse speed at both horizons for the observer.
    personal = forecast((v, k, l, r, hist, vision), self.profile)
    pair = combine(px[:, [12, 16]] * 3.6, personal)
    return eta, float(pair[0, 0]), float(pair[0, 1])
