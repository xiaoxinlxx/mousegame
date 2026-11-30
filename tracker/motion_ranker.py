"""Portable NumPy motion-evidence scorer; the detector's YOLO weights are unchanged."""
import os
import json
import hashlib
from pathlib import Path
import numpy as np


class MotionRanker:
    _cache={}

    @classmethod
    def load(cls,path=None):
        path=Path(path or os.environ.get('LIE_IDENTITY_WEIGHTS') or Path(__file__).resolve().parents[1]/'models/identity_motion_v1.json').resolve()
        key=str(path)
        if key not in cls._cache:cls._cache[key]=cls(path)
        return cls._cache[key]

    def __init__(self,path=None):
        self.weights_path=Path(path or os.environ.get('LIE_IDENTITY_WEIGHTS') or Path(__file__).resolve().parents[1]/'models/identity_motion_v1.json')
        payload=self.weights_path.read_bytes();self.sha256=hashlib.sha256(payload).hexdigest()
        model=json.loads(payload);self.mean=np.asarray(model['mean'],np.float32);self.std=np.asarray(model['std'],np.float32)
        self.weights={k:np.asarray(v,np.float32) for k,v in model['state'].items()}
        if self.mean.shape!=(36,) or self.std.shape!=(36,) or np.any(self.std<=0):raise ValueError('Invalid motion scorer feature normalization')
        for array in (self.mean,self.std,*self.weights.values()):array.setflags(write=False)

    def predict(self,features):
        if not len(features):return np.empty(0,np.float32)
        x=np.clip((np.asarray(features,np.float32)-self.mean)/self.std,-8,8)
        for layer in ('0','2'):
            x=np.maximum(0.,x@self.weights[layer+'.weight'].T+self.weights[layer+'.bias'])
        logits=(x@self.weights['4.weight'].T+self.weights['4.bias']).ravel()
        return 1./(1.+np.exp(-np.clip(logits,-35,35)))
