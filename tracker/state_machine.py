"""State Machine for the Lie Detector mini-game.

Guarantees:
1. Complete causal state machine: IDLE -> ACTIVE -> COOLDOWN -> IDLE.
2. High-speed 60+ FPS throughput via ultra-fast (0.6ms) candidate pre-filtering in IDLE mode.
3. Strict dialog alive verification (_check_dialog_rock_alive): actively monitors the rock
   texture in the 4 corners of dialog_roi. Once the mini-game ends and the dialog closes,
   the state machine immediately detects closure, revokes the blue box, and returns to standby.
4. The heavy causal shape tracking algorithm (anchor template matching, ring convolutions,
   dual-frame reticle suppression, smooth mouse follower) runs ONLY when in ACTIVE state.
5. In IDLE state, operates in low-overhead standby mode with zero active tracking artifacts.
"""

from __future__ import annotations

import enum
import time
from dataclasses import dataclass
from typing import Callable

import cv2
import numpy as np

from tracker.realtime_tracker import CausalShapeTracker, TrackResult, TrackerConfig
from tracker.dialog_detector import DialogDetector, DialogDetectionResult


class DetectorState(enum.Enum):
    IDLE = "IDLE"          # Standby mode, waiting for mini-game spawn
    COUNTDOWN = "COUNTDOWN"# Pre-announcement dialog detected (3s countdown)
    ACTIVE = "ACTIVE"      # Mini-game active, full tracking algorithm running
    COOLDOWN = "COOLDOWN"  # Mini-game just ended, brief refractory cooldown


@dataclass
class StateMachineResult:
    state: DetectorState
    frame_idx: int
    fps: float
    # Tracking output from causal tracker (None when IDLE/COOLDOWN/COUNTDOWN)
    track_result: TrackResult | None = None
    target_shape: str = "None"
    session_frames: int = 0
    session_duration: float = 0.0
    just_entered_active: bool = False
    just_exited_active: bool = False
    message: str = ""
    # Pre-announcement dialog detection metrics
    dialog_detected: bool = False
    dialog_bbox: tuple[int, int, int, int] | None = None
    dialog_center: tuple[int, int] | None = None
    startup_info: dict | None = None


class LieDetectorStateMachine:
    """Finite state machine managing the lifecycle of Lie Detector tracking."""

    def __init__(
        self,
        config: TrackerConfig | None = None,
        max_lost_frames: int = 6,
        min_session_frames: int = 15,
        cooldown_duration_sec: float = 1.0,
        on_state_change: Callable[[DetectorState, DetectorState], None] | None = None,
        enable_dialog_sentinel: bool = False,
        tracker_factory=None,
    ) -> None:
        self.config = config or TrackerConfig()
        self.max_lost_frames = max_lost_frames
        self.min_session_frames = min_session_frames
        self.cooldown_duration_sec = cooldown_duration_sec
        self.on_state_change = on_state_change
        self.enable_dialog_sentinel = enable_dialog_sentinel

        self.state = DetectorState.IDLE
        self._tracker_factory = tracker_factory or CausalShapeTracker
        self.tracker: CausalShapeTracker = self._tracker_factory(self.config)
        self._last_acquisition_attempt = -float("inf")
        self.dialog_detector: DialogDetector | None = (
            DialogDetector(downscale_factor=4) if enable_dialog_sentinel else None
        )

        # Pre-announcement dialog sentinel metrics
        self.countdown_start_time = 0.0
        self.dialog_last_seen_time = 0.0
        self.last_dialog_bbox: tuple[int, int, int, int] | None = None
        self.last_dialog_center: tuple[int, int] | None = None

        # Lifetime metrics
        self.total_frames = 0
        self.session_count = 0

        # Current active session metrics
        self.session_frames = 0
        self.session_start_time = 0.0
        self.consecutive_lost = 0
        self.last_dialog_roi: tuple[int, int, int, int] | None = None
        self.target_shape_name = "Unknown"
        self.cooldown_until = 0.0

        # Performance monitoring
        self._last_time = time.perf_counter()
        self.current_fps = 0.0

    def _set_state(self, new_state: DetectorState) -> None:
        old_state = self.state
        if old_state != new_state:
            self.state = new_state
            if self.on_state_change is not None:
                self.on_state_change(old_state, new_state)

    @staticmethod
    def _check_dialog_rock_alive(frame: np.ndarray, dialog_roi: tuple[int, int, int, int] | None) -> bool:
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

    @staticmethod
    def _check_white_candidate(frame: np.ndarray) -> bool:
        """Ultra-fast candidate pre-filter (executes in ~0.5ms):
        Mini-game spawn always places a solid symmetric pure-white target (>= 2500 pixels)
        inside the central arena region. We check via 4x downscaled connected components.
        """
        h, w = frame.shape[:2]
        cy0, cy1 = int(h * 0.04), int(h * 0.96)
        cx0, cx1 = int(w * 0.04), int(w * 0.96)
        crop = frame[cy0:cy1, cx0:cx1]

        small_crop = cv2.resize(crop, (crop.shape[1] // 4, crop.shape[0] // 4), interpolation=cv2.INTER_NEAREST)
        small_white = (small_crop[:, :, 0] > 210) & (small_crop[:, :, 1] > 210) & (small_crop[:, :, 2] > 210)
        num, _, stats, centroids = cv2.connectedComponentsWithStats(small_white.astype(np.uint8))

        sh, sw = small_crop.shape[:2]
        small_hsv = None
        for i in range(1, num):
            if stats[i, cv2.CC_STAT_AREA] >= 70 and stats[i, cv2.CC_STAT_WIDTH] >= 9 and stats[i, cv2.CC_STAT_HEIGHT] >= 9:
                bw, bh = stats[i, cv2.CC_STAT_WIDTH], stats[i, cv2.CC_STAT_HEIGHT]
                if min(bw, bh) / max(bw, bh) >= 0.60:
                    if small_hsv is None:
                        small_hsv = cv2.cvtColor(small_crop, cv2.COLOR_BGR2HSV)
                    cx, cy = centroids[i]
                    sr = max(bw, bh) * 0.70
                    ring_pts = []
                    for ang in (0.0, 1.047, 2.094, 3.141, 4.188, 5.235):
                        px = int(np.clip(cx + sr * np.cos(ang), 0, sw - 1))
                        py = int(np.clip(cy + sr * np.sin(ang), 0, sh - 1))
                        ring_pts.append(small_hsv[py, px])
                    ring = np.array(ring_pts)
                    is_rock = (ring[:, 0] >= 10) & (ring[:, 0] <= 36) & (ring[:, 1] >= 40) & (ring[:, 2] >= 35)
                    if np.mean(is_rock) >= 0.50:
                        return True
        return False

    def _scan_notice(self, frame, now):
        if not self.enable_dialog_sentinel:
            return DialogDetectionResult()
        probe = getattr(self.tracker, 'startup_probe', None)
        if probe is not None:
            observed = probe(frame, now)
            if observed.phase == 'announcement':
                return DialogDetectionResult(detected=True, bbox=observed.bbox,
                    center=(observed.bbox[0]+observed.bbox[2]//2, observed.bbox[1]+observed.bbox[3]//2))
            return DialogDetectionResult()
        return self.dialog_detector.detect(frame) if self.dialog_detector else DialogDetectionResult()

    def _attempt_acquisition(self, frame, now):
        if now-self._last_acquisition_attempt < .2-1e-9:
            return TrackResult(0., 0., 0., False)
        self._last_acquisition_attempt = now
        res = self.tracker.update(frame, timestamp=now)
        if res.initialized and not self._check_dialog_rock_alive(frame, res.dialog_roi):
            self.tracker.reset()
            return TrackResult(0., 0., 0., False)
        if res.initialized and hasattr(self.tracker, 'startup_info'):
            self.tracker.startup_info = dict(self.tracker.startup_info,
                admission='independently_verified', independent_rock_check=True,
                activation_path='announcement' if self.state == DetectorState.COUNTDOWN else 'direct')
        return res

    def update(self, frame: np.ndarray, timestamp: float | None = None) -> StateMachineResult:
        result = self._update_impl(frame, timestamp)
        result.startup_info = dict(getattr(self.tracker, 'startup_info', {}) or {})
        return result

    def _update_impl(self, frame: np.ndarray, timestamp: float | None = None) -> StateMachineResult:
        """Processes one causally arriving frame through the state machine."""
        now = float(timestamp) if timestamp is not None else time.perf_counter()
        dt = max(now - self._last_time, 1e-6)
        self._last_time = now
        self.current_fps = 1.0 / dt
        self.total_frames += 1

        just_entered = False
        just_exited = False
        message = ""
        track_res: TrackResult | None = None

        # ---------------- STATE: COOLDOWN ----------------
        if self.state == DetectorState.COOLDOWN:
            if now >= self.cooldown_until:
                self._set_state(DetectorState.IDLE)
                message = "Standby ready for next mini-game."
            else:
                return StateMachineResult(
                    state=self.state,
                    frame_idx=self.total_frames,
                    fps=self.current_fps,
                    track_result=None,
                    target_shape="None",
                    session_frames=0,
                    session_duration=0.0,
                    just_entered_active=False,
                    just_exited_active=False,
                    message="Cooldown standby...",
                )

        # ---------------- STATE: COUNTDOWN ----------------
        elif self.state == DetectorState.COUNTDOWN:
            # 1. Check if the stone disk game has spawned (transition to ACTIVE)
            if self._check_white_candidate(frame):
                res = self._attempt_acquisition(frame, now)
                if res.initialized:
                    self._set_state(DetectorState.ACTIVE)
                    just_entered = True
                    self.session_count += 1
                    self.session_frames = 1
                    self.session_start_time = now
                    self.consecutive_lost = 0
                    if res.dialog_roi is not None:
                        self.last_dialog_roi = res.dialog_roi
                    self.target_shape_name = "Circle" if self.tracker.is_circle else "Special/Square"
                    return StateMachineResult(
                        state=self.state,
                        frame_idx=self.total_frames,
                        fps=self.current_fps,
                        track_result=res,
                        target_shape=self.target_shape_name,
                        session_frames=1,
                        session_duration=0.0,
                        just_entered_active=True,
                        just_exited_active=False,
                        message=f"Mini-game #{self.session_count} started! Target: {self.target_shape_name}",
                        dialog_detected=False,
                    )

            # 2. Check if dialog is still open (cached at 5 Hz)
            if self.enable_dialog_sentinel:
                d_res = self._scan_notice(frame, now)
                if d_res.detected:
                    self.dialog_last_seen_time = now
                    self.last_dialog_bbox = d_res.bbox
                    self.last_dialog_center = d_res.center

            # 3. If dialog vanished and no game spawned for 2.5s (canceled or timeout), return to IDLE
            if now - self.dialog_last_seen_time > 2.5:
                self._set_state(DetectorState.IDLE)
                return StateMachineResult(
                    state=self.state,
                    frame_idx=self.total_frames,
                    fps=self.current_fps,
                    track_result=None,
                    target_shape="None",
                    session_frames=0,
                    session_duration=0.0,
                    just_entered_active=False,
                    just_exited_active=False,
                    message="Countdown expired. Standby ready.",
                    dialog_detected=False,
                )

            return StateMachineResult(
                state=self.state,
                frame_idx=self.total_frames,
                fps=self.current_fps,
                track_result=None,
                target_shape="None",
                session_frames=0,
                session_duration=0.0,
                just_entered_active=False,
                just_exited_active=False,
                message="Lie Detector dialog countdown in progress...",
                dialog_detected=True,
                dialog_bbox=self.last_dialog_bbox,
                dialog_center=self.last_dialog_center,
            )

        # ---------------- STATE: IDLE ----------------
        if self.state == DetectorState.IDLE:
            # 1. Pre-announcement dialog sentinel (only if enabled, cached at 5 Hz)
            if self.enable_dialog_sentinel and self.dialog_detector is not None:
                d_res = self._scan_notice(frame, now)
                if d_res.detected:
                    self._set_state(DetectorState.COUNTDOWN)
                    self.countdown_start_time = now
                    self.dialog_last_seen_time = now
                    self.last_dialog_bbox = d_res.bbox
                    self.last_dialog_center = d_res.center
                    return StateMachineResult(
                        state=self.state,
                        frame_idx=self.total_frames,
                        fps=self.current_fps,
                        track_result=None,
                        target_shape="None",
                        session_frames=0,
                        session_duration=0.0,
                        just_entered_active=False,
                        just_exited_active=False,
                        message="Lie Detector dialog detected! 3s countdown...",
                        dialog_detected=True,
                        dialog_bbox=d_res.bbox,
                        dialog_center=d_res.center,
                    )

            # 2. Ultra-fast candidate pre-filter (FAIL-SAFE: triggers immediately even if no dialog appears)
            has_white_candidate = self._check_white_candidate(frame)

            if not has_white_candidate:
                return StateMachineResult(
                    state=self.state,
                    frame_idx=self.total_frames,
                    fps=self.current_fps,
                    track_result=None,
                    target_shape="None",
                    session_frames=0,
                    session_duration=0.0,
                    just_entered_active=False,
                    just_exited_active=False,
                    message="Waiting for mini-game spawn...",
                )

            # Candidate present: run strict Stage 1 acquisition (rock arena + circularity + saturation check)
            res = self._attempt_acquisition(frame, now)

            if res.initialized:
                # Target confirmed! Transition to ACTIVE (Fail-safe sudden spawn or legacy trigger)
                self._set_state(DetectorState.ACTIVE)
                just_entered = True
                self.session_count += 1
                self.session_frames = 1
                self.session_start_time = now
                self.consecutive_lost = 0
                if res.dialog_roi is not None:
                    self.last_dialog_roi = res.dialog_roi
                self.target_shape_name = "Circle" if self.tracker.is_circle else "Special/Square"
                track_res = res
                message = f"Mini-game #{self.session_count} started! Target: {self.target_shape_name}"
            else:
                message = "Waiting for mini-game spawn..."
                track_res = None

        # ---------------- STATE: ACTIVE ----------------
        elif self.state == DetectorState.ACTIVE:
            self.session_frames += 1
            res = self.tracker.update(frame, timestamp=now)

            if res.dialog_roi is not None:
                self.last_dialog_roi = res.dialog_roi

            # Check if the rock dialog has closed on screen
            dialog_alive = (getattr(self.tracker, 'detects_dialog_close', False)
                            or self._check_dialog_rock_alive(frame, self.last_dialog_roi))

            if res.initialized and dialog_alive:
                self.consecutive_lost = 0
                track_res = res
                message = f"Tracking active | Pos: ({int(res.x)}, {int(res.y)})"
            else:
                # If dialog is physically gone from the screen, accelerate exit
                lost_step = 3 if not dialog_alive else 1
                self.consecutive_lost += lost_step
                track_res = res if (dialog_alive and res.initialized) else None

            # Mini-game completion criteria
            if self.consecutive_lost >= self.max_lost_frames:
                session_dur = max(now - self.session_start_time, 0.0)

                if self.session_frames >= self.min_session_frames:
                    message = (
                        f"Mini-game #{self.session_count} ended! "
                        f"Tracked {self.session_frames} frames in {session_dur:.2f}s. Returning to standby."
                    )
                    just_exited = True
                else:
                    message = f"Trigger aborted (transient pulse of {self.session_frames} frames)."
                    self.session_count = max(0, self.session_count - 1)

                # Transition to COOLDOWN to prevent bouncing
                self._set_state(DetectorState.COOLDOWN)
                self.cooldown_until = now + self.cooldown_duration_sec

                # Reset to clean tracker instance and clear dialog ROI
                self.tracker = self._tracker_factory(self.config)
                self.consecutive_lost = 0
                self.last_dialog_roi = None
                track_res = None  # Immediately revoke blue box and red crosshair!

        session_dur = (now - self.session_start_time) if self.state == DetectorState.ACTIVE else 0.0

        return StateMachineResult(
            state=self.state,
            frame_idx=self.total_frames,
            fps=self.current_fps,
            track_result=track_res,
            target_shape=self.target_shape_name,
            session_frames=self.session_frames,
            session_duration=session_dur,
            just_entered_active=just_entered,
            just_exited_active=just_exited,
            message=message,
        )

    def reset(self) -> None:
        """Manually resets state machine back to clean IDLE state."""
        self.state = DetectorState.IDLE
        self._last_acquisition_attempt = -float("inf")
        self.tracker = self._tracker_factory(self.config)
        self.session_frames = 0
        self.consecutive_lost = 0
        self.last_dialog_roi = None
        self.cooldown_until = 0.0
