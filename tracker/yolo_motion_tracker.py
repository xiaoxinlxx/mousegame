"""YOLO observations + common-background identity + learned motion ranking."""
import numpy as np
from .yolo_startup_tracker import YoloStartupTracker
from .motion_features import MotionEncoder
from .motion_ranker import MotionRanker
from .motion_decoder import MotionDecoder
from .initial_target_coverage import InitialTargetCoverage


class YoloMotionTracker(YoloStartupTracker):
    algorithm_version='yolo-identity-v2-cpu3-startup-v2.7'

    def __init__(self,config=None,detector=None,identity_model=None):
        self.identity_model=identity_model or MotionRanker.load()
        super().__init__(config,detector=detector)

    def reset(self):
        super().reset();self.motion_encoder=MotionEncoder();self.decoder=None
        self.identity_diagnostics={};self._white_finished=False;self._transparent_since=None
        self._pending_duplicate=False;self._held_seconds=0.;self._frame_motion_support=[]
        self._source_height=768
        self.initial_target_coverage=InitialTargetCoverage()

    def _start(self,frame,res,t):
        super()._start(frame,res,t)
        self._source_height=frame.shape[0]
        self.initial_target_coverage.start(t,self.position,self.target_radius)

    def startup_probe(self,frame,timestamp):
        observation=super().startup_probe(frame,timestamp)
        self.startup_info=dict(self.startup_info,algorithm_version=self.algorithm_version,startup_version=self.startup_version)
        return observation

    def update(self,frame,timestamp=None):
        result=super().update(frame,timestamp)
        self.startup_info=dict(self.startup_info,algorithm_version=self.algorithm_version,startup_version=self.startup_version,
                               initial_target_coverage=self.initial_target_coverage.snapshot())
        return result

    def _track(self,frame,t):
        if self.initial_target_coverage.status=='unmatched':
            fallback=self._baseline_v27_opencv_unmatched_target(frame,t)
            if fallback is not None:return fallback
        self._pending_duplicate=False
        # The base tracker computes gray and duplicate status once. Sharing that
        # result avoids a second full-arena conversion, allocation and reduction.
        result=super()._track(frame,t)
        for j,candidate in enumerate(self.candidates):
            if j<len(self._frame_motion_support):candidate['motion_support']=self._frame_motion_support[j]
        return result

    def _baseline_v27_opencv_unmatched_target(self,frame,t):
        """Reserved fallback for a continuously unmatched opening white target.

        Deliberately not implemented: do not create an OpenCV tracker, suppress
        YOLO, or invent a successful fallback. A future implementation may return
        a TrackResult here. None keeps today's YOLO path and mouse behavior.
        """
        return None

    def _inference_status(self):
        # 诊断字段：桩检测器/未加载模型时不能因为缺这个方法就打断跟踪
        fn=getattr(self.detector,'inference_status',None)
        if fn is None:return {'mode':'unknown'}
        try:return fn()
        except Exception:return {'mode':'unknown'}

    def _smooth(self,raw,frame_shape):
        # MotionDecoder already filters measurements and hypotheses. A second
        # follower filter introduces avoidable delay after identity recovery.
        self.smooth_output=raw.copy();self.smooth_velocity=np.zeros(2,np.float32)

    def _weighted_centroid(self,weight,box):
        # Broadcast coordinate vectors instead of allocating two full integer
        # grids per detection. Arithmetic and float32 output match the base method.
        k=self._scale;ih,iw=weight.shape
        xa,xb=int(max(0,box[0]*k)),int(min(iw,box[2]*k))
        ya,yb=int(max(0,box[1]*k)),int(min(ih,box[3]*k))
        if xb<=xa or yb<=ya:return None
        patch=weight[ya:yb,xa:xb];total=float(patch.sum())
        if total<1e-3:return None
        # Reduce rows/columns before multiplying coordinates, rather than
        # allocating two full float64 images for every candidate rectangle.
        xs=np.arange(xa,xb);ys=np.arange(ya,yb)
        return np.array([np.dot(xs,patch.sum(axis=0,dtype=np.float64))/total/k,
                         np.dot(ys,patch.sum(axis=1,dtype=np.float64))/total/k],np.float32)

    def force_set_state(self,position,smooth_output,velocity=None):
        super().force_set_state(position,smooth_output,velocity)
        if self.decoder is not None:
            self.decoder.seed(position)
            self.decoder.beam[0]['v']=self.velocity.copy()

    def _coast(self,dt):
        if self.decoder is None:return super()._coast(dt)
        if self._pending_duplicate and self.mode not in ('FLASH','LOST'):
            # Identical pixels are stale information, not another motion update.
            # Hold the displayed result; use the elapsed time at the next new image.
            self._held_seconds+=dt
            self.identity_diagnostics=dict(self.identity_diagnostics,duplicate_frame=True)
            return
        self.position=self.decoder.coast(dt+self._held_seconds).astype(np.float32)
        self._held_seconds=0.
        self.velocity=self.decoder.beam[0]['v'].astype(np.float32)
        self._selected=None

    def _associate(self,dets,ratios,residual,solid,dt,t):
        self.initial_target_coverage.observe(solid,self._scale,dets,t)
        motion_dt=dt+self._held_seconds;self._held_seconds=0.
        if self.decoder is None:
            # Scale the motion bound by source height, independently of one-pixel
            # ROI-boundary variations that otherwise change crowded associations.
            scale=self._source_height/768.
            self.decoder=MotionDecoder(self.target_radius,450.*scale,coordinate_scale=scale)
            self.decoder.seed(self.position)
        white=[self._box_mean(solid,b,.6) for b in dets]
        # White centroids only participate in initial white-target acquisition;
        # the motion encoder consumes white fractions, not these centroids.
        wc=[self._weighted_centroid(solid,b) if not self._white_finished and white[j]>.2 else None
            for j,b in enumerate(dets)]
        rc=[self._weighted_centroid(residual,b) if residual is not None else None for b in dets]
        features,points,box_ids=self.motion_encoder.encode(t,self.target_radius,dets,ratios,white,wc,rc)
        probabilities=self.identity_model.predict(features)
        self._frame_motion_support=[float(np.max(probabilities[box_ids==j])) if np.any(box_ids==j) else 0. for j in range(len(dets))]
        self._selected=None;self._measurement=None
        bright=[j for j in range(len(dets)) if not self._white_finished and white[j]>.2 and wc[j] is not None]
        if bright:
            candidates=np.array([wc[j] for j in bright]);d=np.linalg.norm(candidates-self.decoder.beam[0]['p'],axis=1)
            if d.min()<self.target_radius*2.2:
                k=int(np.argmin(d));point=candidates[k];self.decoder.seed(point)
                self.position=point.astype(np.float32);self.velocity=np.zeros(2,np.float32)
                self._measurement=self.position.copy();self._selected=bright[k];self._last_seen_t=t
                self.mode='COUNTDOWN';self.confidence=.95;self._transparent_since=None
                ox,oy=self.dialog_roi[0],self.dialog_roi[1];b=dets[bright[k]];center=(b[:2]+b[2:4])*.5
                self.identity_diagnostics=dict(self.identity_diagnostics,center_probe=dict(
                    used=2,box=[float(center[0]+ox),float(center[1]+oy)],
                    residual=None if rc[bright[k]] is None else [float(rc[bright[k]][0]+ox),float(rc[bright[k]][1]+oy)],
                    white=[float(point[0]+ox),float(point[1]+oy)],
                    size=[float(b[2]-b[0]),float(b[3]-b[1])]),inference=self._inference_status())
                return
        if self._transparent_since is None:self._transparent_since=t
        if t-self._transparent_since>=.5:self._white_finished=True
        self.position=self.decoder.step(points,probabilities,motion_dt).astype(np.float32)
        best=self.decoder.beam[0];self.velocity=best['v'].astype(np.float32)
        probe=None
        if best['j'] is not None:
            point_id=best['j'];box_index=int(box_ids[point_id]);self._selected=box_index
            self._measurement=points[point_id].copy()
            self._last_seen_t=t;self.mode='TRACK';self.confidence=float(probabilities[point_id])
            # 诊断用：同一批框上的三个候选中心（框中心 / 残差质心 / 白色质心），
            # 供离线比较哪一种估计更稳。只读取已算好的量，不改变任何选择逻辑。
            ox,oy=self.dialog_roi[0],self.dialog_roi[1];b=dets[box_index]
            center=(b[:2]+b[2:4])*.5
            probe=dict(used=0 if np.linalg.norm(np.asarray(points[point_id],np.float32)-center)<=1e-3 else 1,
                       box=[float(center[0]+ox),float(center[1]+oy)],
                       residual=None if rc[box_index] is None else [float(rc[box_index][0]+ox),float(rc[box_index][1]+oy)],
                       white=None if wc[box_index] is None else [float(wc[box_index][0]+ox),float(wc[box_index][1]+oy)],
                       size=[float(b[2]-b[0]),float(b[3]-b[1])])
        else:self.mode='COAST';self.confidence=.35
        bank=self.motion_encoder.background
        self.identity_diagnostics=dict(background_offset=bank.offset.tolist(),ellipse_ready=bank.orbit.model is not None,
            decoy_ids=self.motion_encoder.decoy_ids,decoy_motion_support=self.motion_encoder.decoy_scores,
            ellipse_fit_error=bank.orbit.error,mode=self.mode,prediction_only=self._selected is None,
            center_probe=probe,
            recovery_confirmation=dict(self.decoder.recovery_info),
            point_motion_support=probabilities.tolist(),box_ids=box_ids.tolist(),
            inference=self._inference_status(),
            hypotheses=[dict(position=h['p'].tolist(),score=h['score'],unseen_seconds=h['unseen']) for h in self.decoder.beam])
