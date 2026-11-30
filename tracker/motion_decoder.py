"""Causal identity hypotheses, timed recovery and one output filter."""
import math
import numpy as np


def _length64(vector):
    # Decoder path arithmetic is float64. This is the same dot/sqrt reduction
    # as np.linalg.norm on a 1D float64 vector, without its generic dispatch.
    return math.sqrt(float(vector.dot(vector)))


class MotionDecoder:
    RECOVERY_CONFIRM_SECONDS = .14
    RECOVERY_MIN_OBSERVATIONS = 3
    RECOVERY_MIN_SUPPORT = .10
    EVIDENCE_SCALE_FLOOR = .35
    OBSERVATION_MIN_SUPPORT = .01

    def __init__(self,radius,max_speed,coordinate_scale=1.):
        self.radius=float(radius);self.max_speed=float(max_speed);self.coordinate_scale=float(coordinate_scale);self.beam=[]
        self.pending=[];self.clock=0.;self.recovery_info={}

    def seed(self,point):
        self.beam=[dict(p=np.array(point,float),v=np.zeros(2),score=0.,unseen=0.,j=None)]
        self.pending=[];self.clock=0.;self.recovery_info={}

    def output(self):
        # Average plausible paths during overlap; identity remains owned by the
        # highest-scoring path. This avoids a full jump on an ambiguous frame.
        scores=np.array([h['score'] for h in self.beam]);weights=np.exp((scores-scores.max())/2.);weights/=weights.sum()
        return np.sum(np.array([h['p'] for h in self.beam])*weights[:,None],axis=0)

    def coast(self,dt):
        self.clock+=dt
        for h in self.beam:
            h['p']=h['p']+h['v']*dt;h['v']*=.98**(dt*30)
            h['unseen']+=dt;h['j']=None
        return self.output()

    def _confirmed_recovery(self,points,probs,dt):
        """Confirm a challenger across fresh observations before global recovery.

        Box ordering is frame-local. Associate challengers by reachable motion,
        expire interrupted evidence and never let an old weak observation poison
        a later valid recovery. No decision uses future frames.
        """
        top=int(np.argmax(probs));point=points[top]
        self.pending=[p for p in self.pending if self.clock-p['last']<=.15
                      and p['support']>=self.RECOVERY_MIN_SUPPORT]
        match=min(self.pending,key=lambda p:np.linalg.norm(point-p['p']),default=None)
        if match is None or np.linalg.norm(point-match['p'])>self.max_speed*dt+self.radius*.3:
            match=dict(p=point.copy(),last=self.clock,seconds=0.,hits=1,support=float(probs[top]))
            self.pending.append(match)
        else:
            match['p']=point.copy();match['last']=self.clock;match['seconds']+=dt;match['hits']+=1
            match['support']=min(match['support'],float(probs[top]))
        current=self.beam[0]
        distance=float(np.linalg.norm(point-(current['p']+current['v']*dt)))
        # A short detection gap cannot explain an arbitrary jump across the arena.
        # Allow localization uncertainty plus physically reachable lost motion.
        reach=self.radius*1.5+self.max_speed*current['unseen']
        reason=('tracking' if current['unseen']<.2 else
                'weak_evidence' if match['support']<self.RECOVERY_MIN_SUPPORT else
                'awaiting_confirmation' if match['seconds']<self.RECOVERY_CONFIRM_SECONDS or match['hits']<self.RECOVERY_MIN_OBSERVATIONS else
                'unreachable' if distance>reach else 'confirmed')
        self.recovery_info=dict(reason=reason,seconds=match['seconds'],observations=match['hits'],
            minimum_support=match['support'],distance_px=distance,reachable_px=reach,point_index=top)
        return top if reason=='confirmed' else None

    def step(self,points,probs,dt):
        if not len(points):return self.coast(dt)
        dt=float(np.clip(dt,.001,.25));rate=round(dt*30,6);dt=rate/30
        reach=self.radius*2.6;expanded=[];decay=math.exp(-dt/.55)
        self.clock+=dt
        probs=np.maximum(probs,.001)
        # When every candidate is weak, winning a relative ranking alone must
        # not earn the same observation reward as a well-supported detection.
        logs=np.log(probs/max(probs.max(),self.EVIDENCE_SCALE_FLOOR))
        valid_observations=np.flatnonzero(probs>=self.OBSERVATION_MIN_SUPPORT)
        velocity_decay=.98**rate
        position_gain=1-.3**rate
        velocity_gain=.15*rate
        velocity_dt=max(dt,.01)
        measurement_sigma=reach*.25+5*self.coordinate_scale
        for h in self.beam:
            pred=h['p']+h['v']*dt
            expanded.append(dict(p=pred,v=h['v']*velocity_decay,score=decay*h['score']-.6*rate,unseen=h['unseen']+dt,j=None))
            for j in valid_observations:
                point=points[j];log=logs[j]
                error=point-pred;d=_length64(error)
                if d>reach*(.7+h['unseen']*.8):continue
                score=decay*h['score']+rate*(1.5+1.5*float(log)-.5*(d/measurement_sigma)**2)
                vel=h['v']+velocity_gain*error/velocity_dt;speed=_length64(vel)
                if speed>self.max_speed:vel*=self.max_speed/speed
                expanded.append(dict(p=pred+position_gain*error,v=vel,score=score,unseen=0.,j=int(j)))
        top=self._confirmed_recovery(points,probs,dt)
        if top is not None:
            previous=max(h['score'] for h in self.beam)
            expanded.append(dict(p=points[top].copy(),v=np.zeros(2),score=decay*previous-3.+1.5*rate,unseen=0.,j=top))
        expanded.sort(key=lambda h:h['score'],reverse=True);selected=[]
        for h in expanded:
            if any(_length64(h['p']-s['p'])<reach*.12 and _length64(h['v']-s['v'])<reach*.7 for s in selected):continue
            selected.append(h)
            if len(selected)>=10:break
        self.beam=selected
        return self.output()
