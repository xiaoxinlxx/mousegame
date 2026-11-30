"""Fit a common harmonic ellipse online from measured background translations."""
import math
import numpy as np


class EllipseMotion:
    def __init__(self):
        self.samples=[];self.model=None;self.last_fit=-1e6;self.error=None

    def observe(self,t,xy):
        self.samples.append((float(t),np.array(xy,copy=True)))
        self.samples=[s for s in self.samples if t-s[0]<9.]
        if len(self.samples)<12 or t-self.samples[0][0]<2. or t-self.last_fit<.25:return
        self.last_fit=t
        times=np.array([s[0] for s in self.samples]);ys=np.array([s[1] for s in self.samples]);origin=times[0];ts=times-origin
        best=None
        for omega in np.linspace(.55,2.5,80):
            if 2*math.pi/omega>3*(times[-1]-times[0]):continue
            design=np.column_stack((np.ones(len(ts)),np.sin(ts*omega),np.cos(ts*omega)))
            weights=np.ones(len(ts))
            for _ in range(2):
                beta=np.linalg.lstsq(design*weights[:,None],ys*weights[:,None],rcond=None)[0]
                residual=np.linalg.norm(design@beta-ys,axis=1)
                weights=np.minimum(1.,4./np.maximum(residual,1e-3))
            error=float(np.sqrt(np.mean(np.minimum(residual,12.)**2)))
            if best is None or error<best[0]:best=(error,omega,beta,origin)
        if best is not None and best[0]<5.:
            self.error=best[0];self.model=best[1:]
        else:self.model=None;self.error=None

    def predict(self,t):
        if self.model is None:return None
        omega,beta,origin=self.model
        return np.array([1.,math.sin((t-origin)*omega),math.cos((t-origin)*omega)])@beta
