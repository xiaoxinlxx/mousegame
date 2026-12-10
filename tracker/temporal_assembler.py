"""背景相位对齐 + 连续 3 帧时序灰度图构建器（TemporalAssembler）。

核心原理（针对真假图形静态外观高度相似甚至 100% 一致的场景）：
1. 按真实时间戳（毫秒）从历史队列挑选最接近 ``t - 100ms`` 与 ``t - 50ms`` 的两帧灰度图，
   天然跨 15 / 20 / 30 / 60 FPS 帧率自适应；
2. 复用高精度亚像素 FFT 相位相关 ``PhaseRegistration`` 将两帧历史图配准到当前帧背景：
   - 随背景刚体漂移的假诱饵在 3 个通道里几乎完全重合（呈纯灰，零色散）；
   - 独立平移+自转的真目标在 3 个通道里产生强烈的彩色时空重影/色散边缘；
3. 同步屏蔽独立运动的绿色准心（3 帧准心并集置为中性当前灰度）和 warp 边界，避免假色散；
4. 同时输出「去拖尾三帧交集残差」 ``min(|I(t)-I_50|, |I(t)-I_100|)``：
   在旧位置 ``P(t-50)`` / ``P(t-100)`` 处两差必有一项为 0，仅在当前真实位置 ``P(t)`` 处两项同高，
   从而在数学上消除旧位置拖尾鬼影，将残差质心精确锚定在当前帧目标上。
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np

from .phase_registration import PhaseRegistration

DEFAULT_FAR_LAG_MS = 100.0
DEFAULT_NEAR_LAG_MS = 50.0
DEFAULT_MIN_LAG_MS = 20.0
DEFAULT_MAX_LAG_MS = 280.0
DEFAULT_MAX_REG_WIDTH = 384
DEFAULT_MIN_SHIFT_RESPONSE = 0.25
DEFAULT_MAX_SHIFT_RATIO = 0.22
DEFAULT_RESIDUAL_FLOOR = 12.0


@dataclass
class TemporalFrame:
    """单帧时序构建产物：既可直接喂给单类时序 YOLO，也可供残差追踪使用。"""

    temporal_bgr: np.ndarray  # HxWx3 uint8: [aligned(t-far), aligned(t-near), current_gray]
    valid: bool
    both_valid: bool
    far_valid: bool
    near_valid: bool
    far_dt_ms: float = 0.0
    near_dt_ms: float = 0.0
    far_shift: tuple[float, float] = (0.0, 0.0)
    near_shift: tuple[float, float] = (0.0, 0.0)
    far_response: float = 0.0
    near_response: float = 0.0
    residual: np.ndarray | None = None  # HxW float32 去拖尾残差图（未请求时为 None）


class TemporalAssembler:
    """将石盘 ROI 序列实时组装为背景对齐后的 3 通道时序灰度图。"""

    def __init__(
        self,
        *,
        far_lag_ms: float = DEFAULT_FAR_LAG_MS,
        near_lag_ms: float = DEFAULT_NEAR_LAG_MS,
        min_lag_ms: float = DEFAULT_MIN_LAG_MS,
        max_lag_ms: float = DEFAULT_MAX_LAG_MS,
        max_reg_width: int = DEFAULT_MAX_REG_WIDTH,
        min_shift_response: float = DEFAULT_MIN_SHIFT_RESPONSE,
        max_shift_ratio: float = DEFAULT_MAX_SHIFT_RATIO,
        residual_floor: float = DEFAULT_RESIDUAL_FLOOR,
        mask_green_reticle: bool = True,
        inpaint_reticle: bool = True,
        history_sec: float = 0.45,
        max_history: int = 32,
    ) -> None:
        self.far_lag_s = max(0.02, float(far_lag_ms) / 1000.0)
        self.near_lag_s = max(0.01, float(near_lag_ms) / 1000.0)
        if self.far_lag_s < self.near_lag_s:
            self.far_lag_s, self.near_lag_s = self.near_lag_s, self.far_lag_s
        self.min_lag_s = max(0.005, float(min_lag_ms) / 1000.0)
        self.max_lag_s = max(self.far_lag_s + 0.05, float(max_lag_ms) / 1000.0)
        self.max_reg_width = max(128, int(max_reg_width))
        self.min_shift_response = float(min_shift_response)
        self.max_shift_ratio = float(max_shift_ratio)
        self.residual_floor = float(residual_floor)
        self.mask_green_reticle = bool(mask_green_reticle)
        self.inpaint_reticle = bool(inpaint_reticle)
        self.history_sec = max(self.max_lag_s + 0.1, float(history_sec))
        self.max_history = max(8, int(max_history))

        self._shape: tuple[int, int] | None = None
        self._reg_scale: float = 1.0
        self._reg_shape: tuple[int, int] | None = None
        self._registration: PhaseRegistration | None = None
        # 条目：(t, gray_u8, reg_gray_f32, green_u8_or_None)
        self._history: list[tuple[float, np.ndarray, np.ndarray, np.ndarray | None]] = []
        self._dilate_kernel = np.ones((15, 15), np.uint8)

    def reset(self) -> None:
        """清空历史帧与相位配准缓存（闪白/切局/窗口尺寸变化时调用）。"""
        self._history.clear()
        if self._registration is not None:
            self._registration.clear()

    def _ensure_reg(self, h: int, w: int) -> None:
        if self._shape == (h, w) and self._registration is not None:
            return
        self._shape = (h, w)
        self._reg_scale = min(1.0, self.max_reg_width / float(max(1, w)))
        rw = max(16, int(round(w * self._reg_scale)))
        rh = max(16, int(round(h * self._reg_scale)))
        self._reg_shape = (rh, rw)
        win = cv2.createHanningWindow((rw, rh), cv2.CV_32F)
        self._registration = PhaseRegistration(
            win, cache_size=max(24, self.max_history), allow_cache_unpadded=True
        )
        self._history.clear()

    @staticmethod
    def detect_green_reticle(arena_bgr: np.ndarray) -> np.ndarray:
        """提取石盘内绿色准心二值掩码（0/1 uint8）。大图自动半分辨率提取以压缩单帧耗时。"""
        h, w = arena_bgr.shape[:2]
        if w >= 400 and h >= 250:
            hsv = cv2.cvtColor(arena_bgr[::2, ::2], cv2.COLOR_BGR2HSV)
            small = cv2.inRange(hsv, (32, 80, 120), (85, 255, 255))
            np.right_shift(small, 7, out=small)
            return cv2.resize(small, (w, h), interpolation=cv2.INTER_NEAREST)
        hsv = cv2.cvtColor(arena_bgr, cv2.COLOR_BGR2HSV)
        green = cv2.inRange(hsv, (32, 80, 120), (85, 255, 255))
        np.right_shift(green, 7, out=green)
        return green

    @staticmethod
    def _reticle_bbox_from_mask(green_mask: np.ndarray | None) -> tuple[int, int, int, int] | None:
        """从绿色准心掩码提取紧凑外接框 (x0, y0, x1, y1)；无有效准心或异常整屏绿返回 None。"""
        if green_mask is None:
            return None
        ys, xs = np.nonzero(green_mask)
        if len(ys) < 6:
            return None
        h, w = green_mask.shape[:2]
        x0, x1 = int(xs.min()), int(xs.max()) + 1
        y0, y1 = int(ys.min()), int(ys.max()) + 1
        if (x1 - x0) > w * 0.25 or (y1 - y0) > h * 0.25:
            return None
        return (x0, y0, x1, y1)

    @staticmethod
    def _detect_green_reticle_fast(arena_bgr: np.ndarray) -> tuple[tuple[int, int, int, int] | None, np.ndarray | None]:
        """快速定位绿色准心外接框及局部掩码（避免大图整帧 resize 与全图 warp/dilate）。"""
        h, w = arena_bgr.shape[:2]
        if w >= 400 and h >= 250:
            hsv = cv2.cvtColor(arena_bgr[::2, ::2], cv2.COLOR_BGR2HSV)
            small = cv2.inRange(hsv, (32, 80, 120), (85, 255, 255))
            ys, xs = np.nonzero(small)
            if len(ys) < 2:
                return None, None
            sx0, sx1 = int(xs.min()), int(xs.max()) + 1
            sy0, sy1 = int(ys.min()), int(ys.max()) + 1
            x0, x1 = max(0, sx0 * 2 - 2), min(w, sx1 * 2 + 2)
            y0, y1 = max(0, sy0 * 2 - 2), min(h, sy1 * 2 + 2)
            if (x1 - x0) > w * 0.25 or (y1 - y0) > h * 0.25:
                return None, None
            # 仅在紧凑局部区域（~50x50）精确提取全分辨率绿色掩码
            pad = 12
            px0, py0 = max(0, x0 - pad), max(0, y0 - pad)
            px1, py1 = min(w, x1 + pad), min(h, y1 + pad)
            sub_hsv = cv2.cvtColor(arena_bgr[py0:py1, px0:px1], cv2.COLOR_BGR2HSV)
            sub_mask = cv2.inRange(sub_hsv, (32, 80, 120), (85, 255, 255))
            return (x0, y0, x1, y1), (px0, py0, px1, py1, sub_mask)
        hsv = cv2.cvtColor(arena_bgr, cv2.COLOR_BGR2HSV)
        green = cv2.inRange(hsv, (32, 80, 120), (85, 255, 255))
        ys, xs = np.nonzero(green)
        if len(ys) < 6:
            return None, None
        x0, x1 = int(xs.min()), int(xs.max()) + 1
        y0, y1 = int(ys.min()), int(ys.max()) + 1
        if (x1 - x0) > w * 0.25 or (y1 - y0) > h * 0.25:
            return None, None
        pad = 12
        px0, py0 = max(0, x0 - pad), max(0, y0 - pad)
        px1, py1 = min(w, x1 + pad), min(h, y1 + pad)
        return (x0, y0, x1, y1), (px0, py0, px1, py1, green[py0:py1, px0:px1])

    @staticmethod
    def _inpaint_gray_reticle_patch(
        gray_u8: np.ndarray,
        patch_info: tuple[int, int, int, int, np.ndarray] | None,
    ) -> tuple[np.ndarray, tuple[int, int, int, int, np.ndarray] | None]:
        """在绿色准心的微小外接框（约 50x50）内快速修补灰度图（<0.3ms），并返回紧凑像素级掩码。

        只对准心绿环线条本身（膨胀 5x5）做中性灰化，绝不涂抹实心 54x54 大矩形挖空真目标中心。
        """
        if patch_info is None:
            return gray_u8, None
        px0, py0, px1, py1, sub_mask = patch_info
        if not np.any(sub_mask):
            return gray_u8, None
        sub_mask_inpaint = cv2.dilate(sub_mask, np.ones((7, 7), np.uint8))
        out = gray_u8.copy()
        out[py0:py1, px0:px1] = cv2.inpaint(out[py0:py1, px0:px1], sub_mask_inpaint, 2, cv2.INPAINT_TELEA)
        sub_mask_neutral = cv2.dilate(sub_mask, np.ones((9, 9), np.uint8)) > 0
        return out, (px0, py0, px1, py1, sub_mask_neutral)

    @staticmethod
    def _inpaint_gray_reticle(gray_u8: np.ndarray, green_mask: np.ndarray) -> np.ndarray:
        """兼容旧调用：按全图二值掩码修补绿色准心区域。"""
        bbox = TemporalAssembler._reticle_bbox_from_mask(green_mask)
        if bbox is None:
            return gray_u8
        x0, y0, x1, y1 = bbox
        h, w = gray_u8.shape[:2]
        pad = 12
        px0, py0 = max(0, x0 - pad), max(0, y0 - pad)
        px1, py1 = min(w, x1 + pad), min(h, y1 + pad)
        sub_mask = (green_mask[py0:py1, px0:px1] > 0).astype(np.uint8) * 255
        out, _ = TemporalAssembler._inpaint_gray_reticle_patch(gray_u8, (px0, py0, px1, py1, sub_mask))
        return out

    def _pick_history(self, t: float):
        """按真实时间戳挑出最接近 near_lag_s 与 far_lag_s 的历史帧。"""
        eligible = [
            item for item in self._history
            if self.min_lag_s <= (t - item[0]) <= self.max_lag_s
        ]
        if not eligible:
            return None, None
        near = min(eligible, key=lambda it: abs((t - it[0]) - self.near_lag_s))
        older = [it for it in eligible if it[0] < near[0] - 1e-4]
        if older:
            far = min(older, key=lambda it: abs((t - it[0]) - self.far_lag_s))
        else:
            far = min(eligible, key=lambda it: abs((t - it[0]) - self.far_lag_s))
        return far, near

    def _align_one(
        self,
        hist_item,
        cur_gray_u8: np.ndarray,
        cur_reg_f32: np.ndarray,
    ) -> tuple[bool, np.ndarray | None, np.ndarray | None, tuple[float, float], float, tuple[int, int]]:
        """将单帧历史灰度（及其绿色准心掩码）配准到当前帧坐标系。"""
        if hist_item is None or self._registration is None:
            return False, None, None, (0.0, 0.0), 0.0, (0, 0)
        _ht, hist_gray_u8, hist_reg_f32, hist_green = hist_item
        (rsx, rsy), response = self._registration.correlate(hist_reg_f32, cur_reg_f32)
        sx = float(rsx) / self._reg_scale
        sy = float(rsy) / self._reg_scale
        h, w = cur_gray_u8.shape[:2]
        if (
            not math.isfinite(sx)
            or not math.isfinite(sy)
            or float(response) < self.min_shift_response
            or abs(sx) >= w * self.max_shift_ratio
            or abs(sy) >= h * self.max_shift_ratio
        ):
            return False, None, None, (sx, sy), float(response), (0, 0)

        mat = np.float32([[1.0, 0.0, sx], [0.0, 1.0, sy]])
        warped = cv2.warpAffine(
            hist_gray_u8, mat, (w, h), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE
        )
        # 边界外推区回填当前灰度，避免平移边缘产生虚假彩色条纹
        bx = min(w // 3, int(math.ceil(abs(sx))) + 2)
        by = min(h // 3, int(math.ceil(abs(sy))) + 2)
        if bx > 0:
            warped[:, :bx] = cur_gray_u8[:, :bx]
            warped[:, w - bx:] = cur_gray_u8[:, w - bx:]
        if by > 0:
            warped[:by, :] = cur_gray_u8[:by, :]
            warped[h - by:, :] = cur_gray_u8[h - by:, :]

        warped_patch = None
        if hist_green is not None and self.mask_green_reticle:
            gx0, gy0, gx1, gy1, gmask = hist_green
            isx, isy = int(round(sx)), int(round(sy))
            # 将局部布尔掩码平移到当前坐标系并裁剪越界部分（0 全图 warp 开销）
            tx0, ty0 = gx0 + isx, gy0 + isy
            tx1, ty1 = gx1 + isx, gy1 + isy
            cx0, cy0 = max(0, tx0), max(0, ty0)
            cx1, cy1 = min(w, tx1), min(h, ty1)
            if cx1 > cx0 and cy1 > cy0:
                sub = gmask[cy0 - ty0:cy1 - ty0, cx0 - tx0:cx1 - tx0]
                warped_patch = (cx0, cy0, cx1, cy1, sub)
        return True, warped, warped_patch, (sx, sy), float(response), (bx, by)

    def push_and_assemble(
        self,
        arena_bgr: np.ndarray,
        timestamp: float,
        *,
        green_mask: np.ndarray | None = None,
        gray_u8: np.ndarray | None = None,
        compute_residual: bool = False,
        record_history: bool = True,
    ) -> TemporalFrame:
        """输入当前石盘 BGR 帧与时间戳，返回背景对齐后的 3 通道时序灰度图（及可选去拖尾残差）。"""
        t = float(timestamp)
        h, w = arena_bgr.shape[:2]
        self._ensure_reg(h, w)

        if gray_u8 is None:
            gray_u8 = cv2.cvtColor(arena_bgr, cv2.COLOR_BGR2GRAY)

        reticle_patch: tuple[int, int, int, int, np.ndarray] | None = None
        if self.mask_green_reticle:
            if green_mask is None:
                _rb, patch_info = self._detect_green_reticle_fast(arena_bgr)
                if patch_info is not None:
                    if self.inpaint_reticle:
                        gray_u8, reticle_patch = self._inpaint_gray_reticle_patch(gray_u8, patch_info)
                    else:
                        px0, py0, px1, py1, sub_m = patch_info
                        reticle_patch = (px0, py0, px1, py1, cv2.dilate(sub_m, np.ones((5, 5), np.uint8)) > 0)
            else:
                if green_mask.shape[:2] != (h, w):
                    green_mask = cv2.resize(green_mask, (w, h), interpolation=cv2.INTER_NEAREST)
                rb = self._reticle_bbox_from_mask(green_mask)
                if rb is not None:
                    x0, y0, x1, y1 = rb
                    pad = 12
                    px0, py0 = max(0, x0 - pad), max(0, y0 - pad)
                    px1, py1 = min(w, x1 + pad), min(h, y1 + pad)
                    sub_m = (green_mask[py0:py1, px0:px1] > 0).astype(np.uint8) * 255
                    if self.inpaint_reticle:
                        gray_u8, reticle_patch = self._inpaint_gray_reticle_patch(
                            gray_u8, (px0, py0, px1, py1, sub_m)
                        )
                    else:
                        reticle_patch = (px0, py0, px1, py1, cv2.dilate(sub_m, np.ones((5, 5), np.uint8)) > 0)

        # 仅做一次下采样供相位配准使用（省掉原先 inpaint 前后的重复 resize）
        if self._reg_scale < 1.0 and self._reg_shape is not None:
            rh, rw = self._reg_shape
            reg_f32 = cv2.resize(gray_u8, (rw, rh), interpolation=cv2.INTER_AREA).astype(np.float32)
        else:
            reg_f32 = gray_u8.astype(np.float32)

        far_item, near_item = self._pick_history(t)
        near_ok, ch_near, near_patch, near_shift, near_resp, near_b = self._align_one(
            near_item, gray_u8, reg_f32
        )
        if far_item is not None and near_item is not None and far_item[0] == near_item[0]:
            far_ok, ch_far, far_patch, far_shift, far_resp, far_b = (
                near_ok,
                ch_near.copy() if ch_near is not None else None,
                near_patch,
                near_shift,
                near_resp,
                near_b,
            )
        else:
            far_ok, ch_far, far_patch, far_shift, far_resp, far_b = self._align_one(
                far_item, gray_u8, reg_f32
            )

        far_dt_ms = (t - far_item[0]) * 1000.0 if far_item is not None else 0.0
        near_dt_ms = (t - near_item[0]) * 1000.0 if near_item is not None else 0.0

        valid = bool(near_ok or far_ok)
        both_valid = bool(near_ok and far_ok and far_item is not None and near_item is not None and far_item[0] != near_item[0])

        out_near = ch_near if near_ok and ch_near is not None else (ch_far if far_ok and ch_far is not None else gray_u8)
        out_far = ch_far if far_ok and ch_far is not None else out_near

        # 绿色准心屏蔽：仅对三帧准心细圆环线条本身（局部像素级布尔掩码）置为当前灰度，
        # 完整保留准心空心内部 85% 的真目标彩虹色散，防止准心盖住目标中心导致置信度暴跌
        if self.mask_green_reticle and valid:
            patches = [p for p in (reticle_patch, near_patch, far_patch) if p is not None]
            if patches:
                if out_near is not gray_u8:
                    out_near = out_near.copy()
                if out_far is not gray_u8:
                    out_far = out_far.copy()
                for rx0, ry0, rx1, ry1, sub_b in patches:
                    g_sub = gray_u8[ry0:ry1, rx0:rx1]
                    if out_near is not gray_u8:
                        n_sub = out_near[ry0:ry1, rx0:rx1]
                        n_sub[sub_b] = g_sub[sub_b]
                    if out_far is not gray_u8:
                        f_sub = out_far[ry0:ry1, rx0:rx1]
                        f_sub[sub_b] = g_sub[sub_b]

        # 通道顺序 BGR = [aligned(t-far), aligned(t-near), current_gray]
        temporal_bgr = np.empty((h, w, 3), dtype=np.uint8)
        temporal_bgr[:, :, 0] = out_far
        temporal_bgr[:, :, 1] = out_near
        temporal_bgr[:, :, 2] = gray_u8

        residual = None
        if compute_residual and valid:
            cur_f = gray_u8.astype(np.float32)
            d_near = cv2.absdiff(cur_f, out_near.astype(np.float32))
            if both_valid:
                d_far = cv2.absdiff(cur_f, out_far.astype(np.float32))
                # 三帧交集：P(t-50) 与 P(t-100) 的旧位置鬼影在两差中必有一项为 0，仅保留当前真目标 P(t)
                residual = np.minimum(d_near, d_far)
            else:
                residual = d_near
            np.subtract(residual, self.residual_floor, out=residual)
            np.maximum(residual, 0.0, out=residual)
            residual = cv2.GaussianBlur(residual, (0, 0), 2.5)

        if record_history:
            self._history.append((t, gray_u8.copy(), reg_f32, reticle_patch))
            cutoff = t - self.history_sec
            self._history = [it for it in self._history if it[0] >= cutoff][-self.max_history:]

        return TemporalFrame(
            temporal_bgr=temporal_bgr,
            valid=valid,
            both_valid=both_valid,
            far_valid=far_ok,
            near_valid=near_ok,
            far_dt_ms=far_dt_ms,
            near_dt_ms=near_dt_ms,
            far_shift=far_shift,
            near_shift=near_shift,
            far_response=far_resp,
            near_response=near_resp,
            residual=residual,
        )
