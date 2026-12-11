"""背景相位对齐 3 通道时序灰度图 + 单类 YOLO11n + 因果 MotionDecoder 跟踪器。

核心优势（针对真假图形静态外观 100% 相同、长合框与重叠区抖动场景）：
1. 倒计时（COUNTDOWN）阶段保留原 Stage 1 白色实体目标捕获与锁定，不受“静止无运动”影响；
2. 运动阶段由 TemporalAssembler 将 `[aligned(t-100ms), aligned(t-50ms), gray(t)]` 组装为
   3 通道时序灰度图（同步修补/屏蔽独立移动的绿色准心），直接喂给单类 YOLO11n（仅 1 类 target）；
3. 假诱饵随背景刚体漂移在三通道中呈纯灰、真目标呈强彩色时空重影，检测阶段直接分离动静前景，
   不再依赖整盘 ~15 个诱饵框做星座匹配，从源头消除合框冻死与重叠区框喘息；
4. 检出候选送入因果 MotionDecoder（光束假设 + 速度滤波 + 闪白/跳切外推），兼顾精度与低延迟。
"""

from __future__ import annotations

import os
import time
from dataclasses import replace
from pathlib import Path

import cv2
import numpy as np

from .baseline_tracker import TrackResult
from .motion_decoder import MotionDecoder
from .temporal_assembler import TemporalAssembler
from .yolo_startup_tracker import YoloStartupTracker
from .yolo_tracker import (
    DUPLICATE_DIFF,
    MAX_UNUSABLE_SEC,
    MIN_UNUSABLE_FRAMES,
    PROFILE_STAGES,
    ROOT,
    YoloConfig,
    YoloShapeDetector,
    _thread_cpu_s,
    usable_dets,
)

_V3_TEMPORAL_WEIGHTS = ROOT / "models" / "lie_yolo11n_temporal_v3.pt"
DEFAULT_TEMPORAL_WEIGHTS = (
    _V3_TEMPORAL_WEIGHTS
    if _V3_TEMPORAL_WEIGHTS.is_file()
    else (ROOT / "models" / "lie_yolo11n_temporal.pt")
)


def is_temporal_detector(detector) -> bool:
    """按模型类别名或文件名判断检测器是否为单类时序模型（names={0:'target'}）。"""
    if detector is None:
        return False
    model = getattr(detector, "model", None)
    names = getattr(model, "names", None)
    if isinstance(names, dict) and len(names) == 1:
        only_name = str(next(iter(names.values()))).strip().lower()
        if only_name == "target":
            return True
    weights = getattr(detector, "weights", None)
    if weights is not None and "temporal" in Path(weights).name.lower():
        return True
    return False


class TemporalYoloTracker(YoloStartupTracker):
    """背景对齐 3 通道时序灰度图 + 单类 YOLO11n 跟踪器。"""

    algorithm_version = "temporal-yolo11n-v1"
    registration_version = "temporal-phase-dual-lag-100-50ms"

    def __init__(
        self,
        config=None,
        detector=None,
        *,
        weights: str | Path | None = None,
        far_lag_ms: float = 100.0,
        near_lag_ms: float = 50.0,
        max_reg_width: int = 384,
        inpaint_reticle: bool = True,
    ) -> None:
        self._far_lag_ms = float(far_lag_ms)
        self._near_lag_ms = float(near_lag_ms)
        self._max_reg_width = int(max_reg_width)
        self._inpaint_reticle = bool(inpaint_reticle)
        if detector is None:
            env_cfg = YoloConfig.from_env()
            w_path = str(
                weights
                or os.environ.get("LIE_TEMPORAL_YOLO_WEIGHTS", "")
                or DEFAULT_TEMPORAL_WEIGHTS
            )
            cfg = replace(
                env_cfg,
                weights=w_path,
                imgsz=env_cfg.imgsz or 640,
                conf=float(os.environ.get("LIE_TEMPORAL_CONF", "0.20") or 0.20),
                iou=float(os.environ.get("LIE_TEMPORAL_IOU", "0.50") or 0.50),
            )
            detector = YoloShapeDetector(cfg)
        super().__init__(config, detector=detector)

    def reset(self) -> None:
        super().reset()
        self.temporal_assembler = TemporalAssembler(
            far_lag_ms=self._far_lag_ms,
            near_lag_ms=self._near_lag_ms,
            max_reg_width=self._max_reg_width,
            inpaint_reticle=self._inpaint_reticle,
        )
        self.decoder: MotionDecoder | None = None
        self.identity_diagnostics: dict = {}
        self._white_finished = False
        self._transparent_since: float | None = None
        self._countdown_anchor: np.ndarray | None = None
        self._countdown_yolo_streak = 0
        self._pending_duplicate = False
        self._held_seconds = 0.0
        self._prev_gray_u8: np.ndarray | None = None
        self._source_height = 768

    def _start(self, frame: np.ndarray, res: TrackResult, t: float) -> None:
        super()._start(frame, res, t)
        self._source_height = frame.shape[0]
        self.temporal_assembler.reset()
        self._prev_gray_u8 = None
        self._white_finished = False
        self._transparent_since = None
        self._countdown_anchor = self.position.copy() if self.position is not None else None
        self._countdown_yolo_streak = 0
        scale = self._source_height / 768.0
        self.decoder = MotionDecoder(self.target_radius, 480.0 * scale, coordinate_scale=scale)
        self.decoder.seed(self.position)

    def _smooth(self, raw: np.ndarray, frame_shape) -> None:
        # 与 YoloMotionTracker 保持一致：MotionDecoder 已完成因果速度滤波，避免二级平滑引入滞后
        self.smooth_output = raw.copy()
        self.smooth_velocity = np.zeros(2, np.float32)

    def force_set_state(self, position, smooth_output, velocity=None) -> None:
        super().force_set_state(position, smooth_output, velocity)
        if self.decoder is not None:
            self.decoder.seed(position)
            self.decoder.beam[0]["v"] = self.velocity.copy()

    def _inference_status(self) -> dict:
        fn = getattr(self.detector, "inference_status", None)
        if fn is None:
            return {"mode": "unknown"}
        try:
            return fn()
        except Exception:
            return {"mode": "unknown"}

    def _coast(self, dt: float) -> None:
        if self.decoder is None:
            return super()._coast(dt)
        if self._pending_duplicate and self.mode not in ("FLASH", "LOST"):
            self._held_seconds += dt
            self.identity_diagnostics = dict(self.identity_diagnostics, duplicate_frame=True)
            return
        self.position = self.decoder.coast(dt + self._held_seconds).astype(np.float32)
        self._held_seconds = 0.0
        self.velocity = self.decoder.beam[0]["v"].astype(np.float32)
        self._selected = None

    def _find_countdown_white_point(self, arena_bgr: np.ndarray, anchor: np.ndarray) -> np.ndarray | None:
        """倒计时阶段：严格锁定在初始锚点近邻的不透明白色目标质心，防止被上方“1/开始”发光文字吸跑偏。"""
        hsv = cv2.cvtColor(arena_bgr, cv2.COLOR_BGR2HSV)
        solid = cv2.inRange(hsv, (0, 0, 201), (255, 54, 255))
        np.right_shift(solid, 7, out=solid)
        h, w = solid.shape[:2]
        # 收紧搜索半径至 1.35 * target_radius（约 55~75px），绝不触及上方 ~160px 处的倒计时/开始大字
        r = max(24, int(round(self.target_radius * 1.35)))
        cx, cy = int(round(float(anchor[0]))), int(round(float(anchor[1])))
        x0, y0 = max(0, cx - r), max(0, cy - r)
        x1, y1 = min(w, cx + r), min(h, cy + r)
        if x1 <= x0 or y1 <= y0:
            return None
        patch = solid[y0:y1, x0:x1]
        total = float(patch.sum())
        area_expected = max(16.0, np.pi * (self.target_radius * 0.55) ** 2)
        if total < area_expected * 0.25:
            return None
        xs = np.arange(x0, x1, dtype=np.float64)
        ys = np.arange(y0, y1, dtype=np.float64)
        wx = float(np.dot(xs, patch.sum(axis=0, dtype=np.float64)) / total)
        wy = float(np.dot(ys, patch.sum(axis=1, dtype=np.float64)) / total)
        pt = np.array([wx, wy], dtype=np.float32)
        # 倒计时白目标几乎静止，质心偏离初始锚点超过 28px 视为干扰（如开始发光字边缘侵入）直接拒收
        if float(np.linalg.norm(pt - anchor)) > 28.0:
            return None
        return pt

    def _track(self, frame: np.ndarray, t: float) -> TrackResult:
        x0, y0, w, h = self.dialog_roi
        arena = frame[y0:y0 + h, x0:x0 + w]
        if arena.shape[0] != h or arena.shape[1] != w:
            self.reset()
            return TrackResult(frame.shape[1] * 0.5, frame.shape[0] * 0.5, 0.0, False)
        dt = 1.0 / 30.0 if self._last_t is None else float(np.clip(t - self._last_t, 1e-3, 0.25))
        self._last_t = t
        self._dt = dt
        self._measurement = None
        self._pending_duplicate = False

        if t - self._start_t < 0.5:
            self._chrome_ref = self._chrome_bands(frame)
        elif self._chrome_changed(frame):
            return self._close_frame(frame, dt, x0, y0, w, h)
        self._closed_frames = 0
        if self._last_dets_t is None:
            self._last_dets_t = t

        prof = PROFILE_STAGES
        stage = self.stage_ms = {} if prof else None
        t_guard = time.perf_counter() if prof else 0.0
        cpu_guard = _thread_cpu_s() if prof else 0.0

        small_hsv = cv2.cvtColor(
            cv2.resize(arena, (max(1, w // 4), max(1, h // 4)), interpolation=cv2.INTER_NEAREST),
            cv2.COLOR_BGR2HSV,
        )
        if float(np.mean((small_hsv[:, :, 1] < 40) & (small_hsv[:, :, 2] > 215))) > 0.75:
            self.mode = "FLASH"
            self.candidates = []
            self.temporal_assembler.reset()
            self._prev_gray_u8 = None
            self._last_dets_t = t
            self._coast(dt)
            if prof:
                self._close_stage(stage, t_guard, cpu_guard)
            return self._result(frame.shape, 0.3)

        gray_u8 = cv2.cvtColor(arena, cv2.COLOR_BGR2GRAY)
        if (
            self._prev_gray_u8 is not None
            and self._prev_gray_u8.shape == gray_u8.shape
            and float(cv2.absdiff(gray_u8, self._prev_gray_u8).mean()) < DUPLICATE_DIFF
        ):
            self._pending_duplicate = True
            self._coast(dt)
            if prof:
                self._close_stage(stage, t_guard, cpu_guard)
            return self._result(frame.shape, self.confidence)
        self._prev_gray_u8 = gray_u8

        if prof:
            now_p = time.perf_counter()
            stage["guard"] = (now_p - t_guard) * 1000.0
            t_pre = now_p

        # 始终向时序缓存推帧，使倒计时一结束就有热好的 t-100ms / t-50ms
        tf = self.temporal_assembler.push_and_assemble(
            arena, t, gray_u8=gray_u8, compute_residual=False
        )
        if prof:
            now_p = time.perf_counter()
            stage["reg"] = (now_p - t_pre) * 1000.0
            t_detect = now_p

        if self.decoder is None:
            scale = self._source_height / 768.0
            self.decoder = MotionDecoder(self.target_radius, 480.0 * scale, coordinate_scale=scale)
            self.decoder.seed(self.position)

        # 1) 倒计时静止白目标阶段：永远以初始锚点 _countdown_anchor 为圆心查白块，
        #    绝不随漂移质心向上滚雪球吸进“1/开始”发光字幕；YOLO 连续锁定后立即切出
        if not self._white_finished:
            anchor = self._countdown_anchor if self._countdown_anchor is not None else self.decoder.beam[0]["p"]
            wp = self._find_countdown_white_point(arena, anchor)
            if wp is not None and self._transparent_since is not None:
                if float(np.linalg.norm(wp - anchor)) > 20.0:
                    wp = None
            if wp is not None:
                self._last_dets_t = t
                self._last_usable_t = t
                self._unusable_frames = 0
                self.decoder.seed(wp)
                self.position = wp
                if self._countdown_anchor is None:
                    self._countdown_anchor = wp.copy()
                self._countdown_yolo_streak = 0
                self.velocity = np.zeros(2, np.float32)
                self._measurement = wp.copy()
                self._selected = None
                self._last_seen_t = t
                self.mode = "COUNTDOWN"
                self.confidence = 0.95
                self._transparent_since = None
                self.candidates = []
                self.identity_diagnostics = dict(
                    mode=self.mode,
                    temporal_valid=tf.valid,
                    far_dt_ms=round(tf.far_dt_ms, 1),
                    near_dt_ms=round(tf.near_dt_ms, 1),
                    inference=self._inference_status(),
                )
                if prof:
                    stage["yolo"] = 0.0
                    stage["assoc"] = 0.0
                    self._close_stage(stage, t_guard, cpu_guard)
                return self._result(frame.shape, 0.95)
            if self._transparent_since is None:
                self._transparent_since = t
            elif t - self._transparent_since >= 0.45:
                self._white_finished = True

        # 2) 时序 3 通道单类 YOLO11n 推理
        if tf.valid:
            dets = self.detector.detect(tf.temporal_bgr)
        else:
            dets = np.empty((0, 5), dtype=np.float32)

        if usable_dets(dets, h, w):
            self._last_dets_t = t
            self._last_usable_t = t
            self._unusable_frames = 0
        elif len(dets) == 0:
            if tf.valid and self._empty_timeout(t):
                if prof:
                    self._close_stage(stage, t_guard, cpu_guard)
                return self._close_frame(frame, dt, x0, y0, w, h, need_frames=1)
        else:
            self._unusable_frames += 1
            if (
                self._unusable_frames >= MIN_UNUSABLE_FRAMES
                and t - self._last_usable_t > MAX_UNUSABLE_SEC
            ):
                self._unusable_frames = 0
                self._last_usable_t = t
                if prof:
                    self._close_stage(stage, t_guard, cpu_guard)
                return self._close_frame(frame, dt, x0, y0, w, h, need_frames=1)

        if prof:
            now_p = time.perf_counter()
            stage["yolo"] = (now_p - t_detect) * 1000.0
            t_assoc = now_p
            cpu_assoc = _thread_cpu_s()

        # 3) 因果 MotionDecoder 滤波与关联
        motion_dt = dt + self._held_seconds
        self._held_seconds = 0.0
        self._selected = None
        if len(dets):
            points = ((dets[:, :2] + dets[:, 2:4]) * 0.5).astype(np.float32)
            probs = np.clip(dets[:, 4].astype(np.float32), 0.001, 0.999)
            self.position = self.decoder.step(points, probs, motion_dt).astype(np.float32)
            best = self.decoder.beam[0]
            self.velocity = best["v"].astype(np.float32)
            if best["j"] is not None:
                idx = int(best["j"])
                self._selected = idx
                self._measurement = points[idx].copy()
                self._last_seen_t = t
                self.mode = "TRACK"
                self.confidence = float(probs[idx])
                if not self._white_finished:
                    moved_away = (
                        self._countdown_anchor is not None
                        and float(np.linalg.norm(self.position - self._countdown_anchor)) > 35.0
                    )
                    if self.confidence >= 0.55:
                        self._countdown_yolo_streak += 1
                    else:
                        self._countdown_yolo_streak = 0
                    if self._countdown_yolo_streak >= 2 or (moved_away and self.confidence >= 0.50):
                        self._white_finished = True
            else:
                self.mode = "COAST"
                self.confidence = 0.35
        else:
            self.position = self.decoder.coast(motion_dt).astype(np.float32)
            self.velocity = self.decoder.beam[0]["v"].astype(np.float32)
            self.mode = "COAST"
            self.confidence = 0.35

        self.candidates = [
            dict(
                box=[float(b[0] + x0), float(b[1] + y0), float(b[2] + x0), float(b[3] + y0)],
                conf=float(b[4]),
                ratio=None,
                motion_support=float(b[4]),
                selected=j == self._selected,
            )
            for j, b in enumerate(dets)
        ]

        probe = None
        if self._selected is not None and self._selected < len(dets):
            b = dets[self._selected]
            center = (b[:2] + b[2:4]) * 0.5
            probe = dict(
                used=0,
                box=[float(center[0] + x0), float(center[1] + y0)],
                residual=None,
                white=None,
                size=[float(b[2] - b[0]), float(b[3] - b[1])],
            )

        self.identity_diagnostics = dict(
            mode=self.mode,
            prediction_only=self._selected is None,
            temporal_valid=tf.valid,
            temporal_both_valid=tf.both_valid,
            far_dt_ms=round(tf.far_dt_ms, 1),
            near_dt_ms=round(tf.near_dt_ms, 1),
            far_response=round(tf.far_response, 3),
            near_response=round(tf.near_response, 3),
            center_probe=probe,
            recovery_confirmation=dict(self.decoder.recovery_info),
            inference=self._inference_status(),
            hypotheses=[
                dict(position=h["p"].tolist(), score=h["score"], unseen_seconds=h["unseen"])
                for h in self.decoder.beam
            ],
        )

        result = self._result(frame.shape, self.confidence)
        if prof:
            stage["assoc"] = (time.perf_counter() - t_assoc) * 1000.0
            stage["assoc_cpu"] = (_thread_cpu_s() - cpu_assoc) * 1000.0
            self._close_stage(stage, t_guard, cpu_guard)
        return result
