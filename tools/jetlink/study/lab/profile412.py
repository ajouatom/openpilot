"""Prediction-only observer, no control interface. Coordinates in m and curvature in 1/m."""
from pathlib import Path
import numpy as np

def vectors(s, noo, px, vis):
  v,k,d2,d4,d5,d10,base,i5,p0,left,right = s.T
  # Only current and past observations; no future control/pose samples.
  trend = np.clip(k + d4, -.5, .5)
  state = np.column_stack((s, abs(k), abs(d4), abs(k)-abs(k-d4), v*k, v*d4, k*v*v, d2*2-d4,
                           d4*2.5-d10, base-k, i5-k, p0-k, noo, px, px-noo))
  image = np.column_stack((vis[:,:16384].reshape(-1,32,512).mean(1),
                           vis[:,:16384].reshape(-1,32,512).std(1),
                           vis[:,16384:19456].reshape(-1,128,24).mean(1),vis[:,19456:]))
  return np.column_stack((state,image)),state.shape[1],np.column_stack((trend,noo)),np.column_stack((p0,px))

class Profile:
  def __init__(self, filename=None):
    with np.load(filename or Path(__file__).with_name('route412.npz'),allow_pickle=False) as f:
      self.mu,self.scale,self.coef,self.bias,self.mix = (f[k] for k in ('mu','scale','coef','bias','mix'))
    if self.mix.shape != (10,3) or not np.allclose(self.mix.sum(axis=1),1.) or np.any(self.mix<0):
      raise ValueError('invalid blend')
    if not all(np.isfinite(x).all() for x in [self.mu,self.scale,self.coef,self.bias,self.mix]) or np.any(self.scale<=0):
      raise ValueError('invalid fit')
    if self.coef.shape!=(self.mu.shape[0],10) or self.scale.shape!=self.coef.shape or self.mu.shape!=self.coef.shape:
      raise ValueError('shape')
    self.projection = np.ascontiguousarray((self.coef / self.scale).T)
    self.offset = self.bias - np.sum(self.mu*(self.coef/self.scale),axis=0)
  def predict(self,s,n,p,v):
    x,_,a,b = vectors(s,n,p,v)
    # Separate training populations and normalization for each horizon.
    delta = (x @ self.projection.T) + self.offset
    ref = (a+b)*.5
    ref[:,0] = a[:,0]
    y = a*self.mix[:,0] + b*self.mix[:,1] + (ref+delta)*self.mix[:,2]
    if not np.isfinite(y).all():
      raise ValueError('invalid output')
    return y
