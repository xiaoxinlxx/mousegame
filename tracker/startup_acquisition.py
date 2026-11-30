"""v2.7 window-aware acquisition only; no ACTIVE tracking wrapper."""
from collections import deque
import cv2
import numpy as np
from .baseline_tracker import CausalShapeTracker as OriginalCore, TrackResult
from .dialog_detector import DialogDetector
from .startup_layout import BlueWindowDetector, WindowObservation, WindowEvidence
from .reticle_preprocess import repair_reticle

ALGORITHM_VERSION = 'yolo-v1-startup-v2.7'

def checkpoint(engine):
    state = engine.__dict__.copy()
    for key, value in state.items():
        if isinstance(value, np.ndarray) and value.size <= 16:
            state[key] = value.copy()
        elif isinstance(value, deque):
            state[key] = deque(value, maxlen=value.maxlen)
    return state

def check_rock_arena(frame: np.ndarray, dialog_roi: tuple[int, int, int, int] | None) -> bool:
    """Verifies whether the mini-game rock dialog is still physically open on the screen.

    Samples 4 corner patches inside dialog_roi to confirm the presence of characteristic
    golden-brown rock background texture. When the dialog closes, rock score drops to ~0.
    Executes in under 0.05ms.
    """
    if dialog_roi is None:
        return False

    bx, by, bw, bh = dialog_roi
    fh, fw = frame.shape[:2]
    if bx < 0 or by < 0 or bx + bw > fw or by + bh > fh or bw < 200 or bh < 150:
        return False

    # Extract 4 anchor patches from the inner corners of the dialog arena
    # Convert only the arena ROI to HSV instead of the entire 2K/4K frame (~0.2ms vs ~2.5ms)
    arena_bgr = frame[by : by + bh, bx : bx + bw]
    hsv = cv2.cvtColor(arena_bgr, cv2.COLOR_BGR2HSV)
    p_w, p_h = min(50, bw // 6), min(50, bh // 6)
    p1 = hsv[40 : 40 + p_h, 40 : 40 + p_w]
    p2 = hsv[40 : 40 + p_h, bw - 40 - p_w : bw - 40]
    p3 = hsv[bh - 40 - p_h : bh - 40, 40 : 40 + p_w]
    p4 = hsv[bh - 40 - p_h : bh - 40, bw - 40 - p_w : bw - 40]

    scores = []
    for p in (p1, p2, p3, p4):
        if p.size == 0:
            return False
        is_rock = (p[:, :, 0] >= 8) & (p[:, :, 0] <= 38) & (p[:, :, 1] >= 20) & (p[:, :, 2] >= 30)
        scores.append(float(np.mean(is_rock)))

    if float(np.mean(scores)) < 0.45:
        return False

    # Dual Verification: Sample the interior arena to distinguish the rock dialog
    # from natural background cliffs/rocks (e.g. leaf2 Maple map cliff background).
    # Subsampled 4x nearest neighbor executes in ~0.1ms.
    arena_small = cv2.resize(hsv, (max(1, bw // 4), max(1, bh // 4)), interpolation=cv2.INTER_NEAREST)
    arena_rock = float(np.mean(
        (arena_small[:, :, 0] >= 8) & (arena_small[:, :, 0] <= 38) &
        (arena_small[:, :, 1] >= 20) & (arena_small[:, :, 2] >= 30)
    ))
    return arena_rock >= 0.70

class LayoutCore(OriginalCore):
    def __init__(self,config=None):
        super().__init__(config);self._reset_startup()

    def _reset_startup(self):
        self._blue_detector=BlueWindowDetector();self._old_detector=DialogDetector()
        self._window_evidence=WindowEvidence();self._last_probe=-float('inf');self._probe_shape=None
        self._observation=WindowObservation();self._blue_ready=False;self._blue_roi_normalized=None
        self._startup_clock=0.;self._activation_profile='unknown';self._ui_repair=dict(repaired=False)
        self.startup_info={};self._last_attempt=-float('inf')

    def reset(self):
        super().reset();self._reset_startup()

    def startup_probe(self,frame,timestamp):
        if self.acquired:return self._observation
        if frame.shape[:2]!=self._probe_shape or timestamp-self._last_probe>=.2-1e-9:
            self._last_probe=timestamp;self._probe_shape=frame.shape[:2]
            self._observation=self._blue_detector.detect(frame)
            if self._observation.phase=='none':
                legacy=self._old_detector.detect(frame)
                if legacy.detected:self._observation=WindowObservation('legacy_gray','announcement',legacy.bbox)
            self._blue_ready=self._window_evidence.update(self._observation,frame,timestamp)
        self.startup_info=dict(algorithm_version=ALGORITHM_VERSION,profile=self._observation.profile,
            observed_phase=self._observation.phase,window_bbox=self._observation.bbox,
            arena_roi=self._observation.roi,window_evidence_ready=self._blue_ready,
            source_time=self._last_probe,ui_occlusion=self._ui_repair,
            admission='pending' if not self.acquired else 'active')
        return self._observation

    def _detect_dialog_arena(self,frame_norm,target_gx,target_gy,bw,bh,target_area=None):
        if self._blue_roi_normalized is None:
            return super()._detect_dialog_arena(frame_norm,target_gx,target_gy,bw,bh,target_area)
        # Keep v2.6 arena-size, aspect, center and target-size criteria.
        # New window background validation uses v6d's existing rock palette;
        # the independently verified blue UI replaces texture ray boundaries.
        x,y,w,h=self._blue_roi_normalized;fh,fw=frame_norm.shape[:2]
        if x<0 or y<0 or x+w>fw or y+h>fh:return None
        if w<600 or h<400 or h<int(fh*.40) or w<int(fw*.33):return None
        if not 1.44<=w/h<=1.56:return None
        if abs((target_gx-x)/w-.5)>.07 or abs((target_gy-y)/h-.5)>.07:return None
        if not .14<=max(bw,bh)/h<=.38:return None
        if target_area is not None and not .006<=target_area/(w*h)<=.045:return None
        hsv=cv2.cvtColor(frame_norm[y:y+h,x:x+w],cv2.COLOR_BGR2HSV)
        rock=(hsv[:,:,0]>=8)&(hsv[:,:,0]<=38)&(hsv[:,:,1]>=20)&(hsv[:,:,2]>=30)
        if rock.mean()<.70 or hsv[:,:,1].mean()<70:return None
        return (x,y,w,h)

    def update(self,frame,timestamp=None):
        now=float(timestamp) if timestamp is not None else self._startup_clock
        self._startup_clock=now+1/30
        if self.acquired:
            result=super().update(frame,timestamp)
            self.startup_info=dict(self.startup_info,admission='active' if result.initialized else 'ended')
            return result
        observation=self.startup_probe(frame,now)
        self._blue_roi_normalized=None
        if observation.profile=='blue_v1':
            if observation.phase!='arena' or not self._blue_ready or now-self._last_probe>.3:
                return TrackResult(0.,0.,0.,False)
            if now-self._last_attempt<.2-1e-9:return TrackResult(0.,0.,0.,False)
            self._last_attempt=now
            fh,fw=frame.shape[:2];scale=max(1.,fw/1920,fh/1080)
            nw,nh=round(fw/scale),round(fh/scale);sx=fw/nw;sy=fh/nh
            x,y,w,h=observation.roi
            x0,y0=round(x/sx),round(y/sy);x1,y1=round((x+w)/sx),round((y+h)/sy)
            self._blue_roi_normalized=(x0,y0,x1-x0,y1-y0)
            before=checkpoint(self)
            result=super().update(frame,timestamp)
            self._ui_repair=dict(repaired=False,reason='original_initialization_succeeded' if result.initialized else 'original_initialization_failed')
            if not result.initialized:
                processed,repair_info=repair_reticle(frame,observation.roi)
                self._ui_repair=repair_info
                if repair_info['repaired']:
                    self.__dict__.clear();self.__dict__.update(before)
                    self._ui_repair=repair_info
                    result=super().update(processed,timestamp)
            self._activation_profile='blue_v1'
            self.startup_info=dict(self.startup_info,ui_occlusion=self._ui_repair,
                core_initialized=bool(result.initialized),admission='initialized' if result.initialized else 'pending',
                initialization_shape_rules='unchanged_baseline_v2.6',
                arena_color_rules='v6d_palette_for_verified_blue_UI')
            return result
        if observation.phase=='announcement' and self._old_detector.detect(frame).detected:
            return TrackResult(0.,0.,0.,False)
        # v2.6 direct entry remains available, with the state machine admission
        # verifier independently rejecting a false rock window.
        result=super().update(frame,timestamp)
        if result.initialized:
            self._activation_profile='legacy_gray'
            self.startup_info=dict(self.startup_info,profile='legacy_gray',observed_phase='arena',arena_roi=result.dialog_roi)
        return result
