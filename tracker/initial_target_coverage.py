"""Observe opening white-target coverage independently of YOLO detections.

This is diagnostic evidence, not proof about a model's training set. It must
never change the tracker measurement, candidate scores or selected identity.
"""
import math
import cv2
import numpy as np


class InitialTargetCoverage:
    MIN_WHITE_SECONDS = .5
    MIN_WHITE_OBSERVATIONS = 5
    MIN_MATCH_OBSERVATIONS = 3

    def __init__(self):
        self.status = 'pending'
        self.finalized = False
        self.started = None
        self.center = None
        self.radius = 0.
        self.white_observations = self.matched_observations = 0
        self.first_white = self.last_white = self.first_match = None
        self.white_seconds = 0.
        self.last_observation = None

    def start(self, timestamp, center, radius):
        self.started = float(timestamp)
        self.center = np.asarray(center, float).copy()
        self.radius = max(5., float(radius))

    def observe(self, solid, scale, boxes, timestamp):
        if self.finalized or self.center is None:
            return
        t = float(timestamp)
        dt = max(0., min(.1, t-self.last_observation)) if self.last_observation is not None else 0.
        self.last_observation = t
        # Only a small patch around the independently acquired white target is
        # examined. Countdown digits above it are not used as target evidence.
        r = self.radius*scale
        c = self.center*scale
        h,w = solid.shape
        x0,y0 = max(0,int(c[0]-1.8*r)),max(0,int(c[1]-1.8*r))
        x1,y1 = min(w,int(c[0]+1.8*r)+1),min(h,int(c[1]+1.8*r)+1)
        white_box = None
        if x1>x0 and y1>y0:
            mask = (solid[y0:y1,x0:x1]>.5).astype(np.uint8)
            n,_,stats,centers = cv2.connectedComponentsWithStats(mask,connectivity=8)
            choices = []
            for j in range(1,n):
                x,y,bw,bh,area = stats[j]
                point = centers[j]+[x0,y0]
                distance = float(np.linalg.norm(point-c))
                if (.18*math.pi*r*r <= area <= 5*math.pi*r*r
                        and .5*r <= min(bw,bh) and max(bw,bh) <= 3.5*r
                        and distance <= .95*r):
                    choices.append((distance,point,np.array([x+x0,y+y0,x+x0+bw,y+y0+bh],float)/scale))
            if choices:
                _,point,white_box = min(choices,key=lambda a:a[0])
                self.center = point/scale
        if white_box is not None:
            consecutive = self.last_white is not None and t-self.last_white<=.15
            self.white_seconds += dt if consecutive else 0.
            self.first_white = t if self.first_white is None else self.first_white
            self.last_white = t
            self.white_observations += 1
            for b in boxes:
                intersection = np.maximum(0.,np.minimum(b[2:4],white_box[2:])-np.maximum(b[:2],white_box[:2]))
                inter = float(np.prod(intersection))
                union = float(np.prod(b[2:4]-b[:2])+np.prod(white_box[2:]-white_box[:2])-inter)
                center = (b[:2]+b[2:4])*.5
                if union>0 and inter/union>=.25 and np.linalg.norm(center-self.center)<.9*self.radius:
                    self.matched_observations += 1
                    self.first_match = t if self.first_match is None else self.first_match
                    break
            if self.matched_observations>=self.MIN_MATCH_OBSERVATIONS:
                self.status='matched';self.finalized=True
            elif (self.white_seconds>=self.MIN_WHITE_SECONDS
                  and self.white_observations>=self.MIN_WHITE_OBSERVATIONS
                  and self.matched_observations==0):
                self.status='unmatched'
        elif self.last_white is not None and t-self.last_white>=.2:
            # A rapid fade with too few white observations is inconclusive.
            self.finalized=True
            if self.status!='unmatched':self.status='insufficient_evidence'
        if t-self.started>=5.:
            self.finalized=True
            if self.status=='pending':self.status='insufficient_evidence'

    def snapshot(self):
        unmatched = self.status=='unmatched'
        return dict(status=self.status, finalized=self.finalized,
                    model_missing_target_suspected=unmatched,
                    reason=('opening_white_target_continuously_unmatched_by_yolo' if unmatched else
                            'opening_white_target_matched_by_yolo' if self.status=='matched' else
                            'not_enough_opening_white_target_evidence'),
                    white_observations=self.white_observations,
                    yolo_matched_observations=self.matched_observations,
                    white_visible_seconds=round(self.white_seconds,6),
                    first_white_timestamp=self.first_white,last_white_timestamp=self.last_white,
                    first_yolo_match_timestamp=self.first_match,
                    recognition_branch='yolo',
                    opencv_fallback=dict(branch='baseline-v2.7-opencv',requested=unmatched,
                                         reserved=True,implemented=False,enabled=False))
