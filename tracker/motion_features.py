"""Motion-only features. No labels, absolute video coordinates, IDs or future frames."""
import numpy as np
from .background_identity import DecoyConstellation


class MotionEncoder:
    def __init__(self):self.background=DecoyConstellation();self.history=[]

    def encode(self,t,radius,dets,ratios,white,wc,rc):
        radius=max(5.,float(radius));n=len(dets)
        centers=(dets[:,:2]+dets[:,2:4])*.5 if n else np.empty((0,2))
        sizes=dets[:,2:4]-dets[:,:2] if n else np.empty((0,2))
        scores,_,ids=self.background.update(dets,t,{j for j in range(n) if white[j]>.2},radius*2.6)
        self.decoy_scores=scores.tolist();self.decoy_ids=ids
        q=centers-self.background.offset
        logs=np.log(np.maximum(np.array(ratios) if ratios is not None else np.ones(n),.05))
        log_mean=np.mean(logs) if n else 0.
        log_spread=np.std(logs)+.2 if n else .2
        references=[]
        for lag in (.1,.3,.6,1.2,2.4):
            past=[h for h in self.history if t-h[0]>=lag]
            references.append(past[-1] if past and len(past[-1][1]) else None)
        points=[];box_ids=[];types=[];offsets=[];residual_offsets=[]
        for j in range(n):
            alternatives=[centers[j]]+([np.asarray(rc[j])] if rc[j] is not None else [])
            for typ,point in enumerate(alternatives):
                points.append(point);box_ids.append(j);types.append(typ)
                # Keep the original scalar arithmetic for these two float32
                # norms; batch only the history comparisons below.
                offsets.append(np.linalg.norm(point-centers[j])/radius)
                residual_offsets.append(np.linalg.norm(np.asarray(rc[j])-centers[j])/radius if rc[j] is not None else 0.)
        box_ids=np.asarray(box_ids,dtype=np.int64)
        features=np.zeros((len(points),36),np.float32)
        if len(points):
            features[:,0]=types;features[:,1]=logs[box_ids]
            features[:,2]=((logs-log_mean)/log_spread)[box_ids]
            features[:,3]=dets[box_ids,4];features[:,4]=np.asarray(white)[box_ids]
            features[:,5]=scores[box_ids]
            features[:,6:8]=np.log(np.maximum(sizes,1)/radius)[box_ids]
            features[:,8]=offsets;features[:,9]=residual_offsets
            features[:,10]=np.asarray([c is not None for c in rc])[box_ids]
            residual_rows=np.flatnonzero(types)
            residual_q=np.asarray([points[i] for i in residual_rows])-self.background.offset if len(residual_rows) else None
            for lag,reference in enumerate(references):
                if reference is None:continue
                _,prev_q,prev_size=reference
                distances=np.linalg.norm(prev_q[None,:,:]-q[:,None,:],axis=2)
                nearest=np.argmin(distances,axis=1)
                box_distance=distances[np.arange(n),nearest]/radius
                size_difference=np.abs(np.log(np.maximum(sizes,1)/np.maximum(prev_size[nearest],1)))
                col=11+lag*5
                features[:,col]=box_distance[box_ids]
                features[:,col+1]=box_distance[box_ids]
                if len(residual_rows):
                    point_distance=np.linalg.norm(prev_q[None,:,:]-residual_q[:,None,:],axis=2).min(axis=1)/radius
                    features[residual_rows,col+1]=point_distance
                features[:,col+2:col+4]=size_difference[box_ids]
                features[:,col+4]=1.
        self.history=([h for h in self.history if t-h[0]<3.]+[(t,q.copy(),sizes.copy())])
        return features,np.array(points,np.float32).reshape(-1,2),box_ids
