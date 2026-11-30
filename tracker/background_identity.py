"""Session-local rigid decoy identity and common ellipse motion."""
import math
import numpy as np
from scipy.optimize import linear_sum_assignment
from .ellipse_motion import EllipseMotion

class DecoyConstellation:
    def __init__(self):
        self.anchors=[]
        self.offset=np.zeros(2)
        self.velocity=np.zeros(2)
        self.last_time=None
        self.next_id=1
        self.matches={}
        self.orbit=EllipseMotion()
        self.enable_orbit=True

    def update(self,boxes,t,exclude,reach):
        centers=(boxes[:,:2]+boxes[:,2:4])*.5 if len(boxes) else np.empty((0,2))
        sizes=boxes[:,2:4]-boxes[:,:2] if len(boxes) else np.empty((0,2))
        dt=max(.001,t-self.last_time) if self.last_time is not None else 1/30
        predicted=self.offset+self.velocity*min(dt,.15)
        orbital=self.orbit.predict(t) if self.enable_orbit else None
        if orbital is not None:predicted=orbital
        old=self.offset.copy()
        good=[j for j in range(len(boxes)) if j not in exclude and max(sizes[j])<reach*1.7 and min(sizes[j])>reach*.35]
        matches={}
        if len(self.anchors)>=3 and len(good)>=3:
            anchors=np.array([a['point'] for a in self.anchors])
            dims=np.array([a['size'] for a in self.anchors])
            delta=centers[good,None,:]-anchors[None,:,:]
            size_error=np.max(np.abs(np.log(np.maximum(sizes[good,None,:],1)/np.maximum(dims[None,:,:],1))),axis=2)
            allowed=(np.linalg.norm(delta-predicted,axis=2)<max(reach*.65,20))&(size_error<.4)
            hypotheses=delta[allowed]
            tol=max(4.,reach*.075)
            if len(hypotheses):
                hypotheses=np.vstack((predicted,hypotheses))
                distances=np.linalg.norm(delta[None,:,:,:]-hypotheses[:,None,None,:],axis=3)
                distances=np.where(size_error[None,:,:]<.4,distances,1e6)
                nearest=distances.min(axis=2)
                scores=np.sum(np.maximum(0.,1-(nearest/tol)**2),axis=1)
                k=int(np.argmax(scores))
                if np.sum(nearest[k]<tol)>=3:
                    offset=hypotheses[k]
                    costs=np.linalg.norm(delta-offset,axis=2)
                    costs=np.where(size_error<.4,costs,1e6)
                    rr,cc=linear_sum_assignment(np.hstack((costs,np.full((len(good),len(good)),tol*1.5))))
                    pairs=[(good[r],c) for r,c in zip(rr,cc) if c<len(anchors) and costs[r,c]<tol*1.5]
                    if len(pairs)>=3:
                        self.offset=np.median([centers[j]-anchors[k] for j,k in pairs],axis=0)
                        if self.enable_orbit:self.orbit.observe(t,self.offset)
                        orbital=self.orbit.predict(t) if self.enable_orbit else None
                        if orbital is not None and np.linalg.norm(orbital-self.offset)<reach*.12:
                            self.offset=.6*self.offset+.4*orbital
                        for j,k in pairs:
                            a=self.anchors[k]
                            a['seconds']+=min(dt,.1);a['last']=t
                            # Slowly refine box-center jitter without chasing an independent mover.
                            a['point']=.97*a['point']+.03*(centers[j]-self.offset)
                            a['size']=.95*a['size']+.05*sizes[j]
                            matches[j]=a
                        instantaneous=(self.offset-old)/dt
                        self.velocity=.65*self.velocity+.35*instantaneous
        if not matches:
            self.offset=predicted
            self.velocity*=math.exp(-dt*3)
        # New objects are tentative: one observation is never enough to call a decoy.
        anchor_positions=np.array([a['point']+self.offset for a in self.anchors]).reshape(-1,2)
        for j in good:
            if j in matches:continue
            if len(anchor_positions) and np.any(np.linalg.norm(centers[j]-anchor_positions,axis=1)<reach*.28):continue
            a=dict(id=self.next_id,point=centers[j]-self.offset,size=sizes[j].copy(),seconds=0.,last=t)
            self.next_id+=1;self.anchors.append(a)
            # Include this new anchor in the next candidate's same-frame check.
            anchor_positions=np.vstack((anchor_positions,a['point']+self.offset))
        self.anchors=[a for a in self.anchors if t-a['last']<4.]
        self.matches=matches;self.last_time=t
        distances=[1e3]*len(boxes);strength=[0.]*len(boxes);ids=[None]*len(boxes)
        mature=[a for a in self.anchors if a['seconds']>=.4]
        if mature and len(boxes):
            points=np.array([a['point']+self.offset for a in mature])
            dimensions=np.array([a['size'] for a in mature])
            spatial=np.linalg.norm(centers[:,None,:]-points[None,:,:],axis=2)
            shape=np.linalg.norm(np.log(np.maximum(sizes[:,None,:],1)/np.maximum(dimensions[None,:,:],1)),axis=2)
            costs=(spatial/max(4.,reach*.085))**2+(shape/.18)**2
            rr,cc=linear_sum_assignment(np.hstack((costs,np.full((len(boxes),len(boxes)),9.))))
            for j,k in zip(rr,cc):
                if k>=len(mature) or costs[j,k]>=9.:continue
                distances[j]=float(spatial[j,k]);strength[j]=math.exp(-.5*costs[j,k]);ids[j]=mature[k]['id']
        return np.array(strength),distances,ids
