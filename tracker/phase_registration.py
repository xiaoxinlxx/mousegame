"""Full-resolution phase registration with bounded reference spectrum reuse.

Uses OpenCV's real packed DFT, spectrum operations and inverse DFT. The
normalization and 5x5 centroid follow OpenCV phaseCorrelate's conventions.
Never cache unpadded inputs: phaseCorrelate windows those arrays in place,
and the tracker subsequently reads them for residuals and duplicate checks.
"""
from __future__ import annotations

import cv2
import numpy as np


class PhaseRegistration:
    def __init__(
        self,
        window: np.ndarray,
        cache_size: int = 6,
        *,
        allow_cache_unpadded: bool = False,
    ) -> None:
        self.window = window
        self._cache_size = max(2, int(cache_size))
        h, w = window.shape
        self.shape = (cv2.getOptimalDFTSize(h), cv2.getOptimalDFTSize(w))
        self.padded = self.shape != window.shape
        self.use_cache = self.padded or bool(allow_cache_unpadded)
        if self.padded:
            self._window = cv2.copyMakeBorder(window, 0, self.shape[0] - h,
                                            0, self.shape[1] - w, cv2.BORDER_CONSTANT)
        else:
            self._window = np.ascontiguousarray(window, dtype=np.float32)
        # Strong references prevent id reuse. Six entries match tracker history.
        self._cache: list[tuple[np.ndarray, np.ndarray]] = []
        if self.use_cache:
            self._input = np.empty(self.shape, np.float32)
            self._cross = np.empty(self.shape, np.float32)
            self._magnitude_buffer = np.zeros(self.shape, np.float32)
            self._normalized = np.empty(self.shape, np.float32)
            pairs = (self.shape[1] - 1) // 2
            self._real = np.empty((self.shape[0], pairs), np.float32)
            self._imag = np.empty_like(self._real)

    def clear(self) -> None:
        self._cache.clear()

    def _spectrum(self, image: np.ndarray, protected: np.ndarray) -> np.ndarray:
        for original, spectrum in self._cache:
            if original is image:
                return spectrum
        h, w = image.shape
        if self.padded:
            cv2.copyMakeBorder(image, 0, self.shape[0] - h,
                               0, self.shape[1] - w, cv2.BORDER_CONSTANT, dst=self._input)
            cv2.multiply(self._input, self._window, dst=self._input)
        else:
            cv2.multiply(image, self._window, dst=self._input)
        if len(self._cache) >= self._cache_size:
            # The other spectrum may already be held by correlate(). Never
            # recycle that buffer, including when it is the oldest entry.
            victim = next(i for i, (original, _) in enumerate(self._cache)
                          if original is not protected)
            _, spectrum = self._cache.pop(victim)
        else:
            spectrum = np.empty(self.shape, np.float32)
        cv2.dft(self._input, dst=spectrum, flags=cv2.DFT_REAL_OUTPUT)
        self._cache.append((image, spectrum))
        return spectrum

    def _magnitude(self, packed: np.ndarray) -> np.ndarray:
        """Magnitude in CCS layout (float32 vectorized for low-latency registration)."""
        h, w = packed.shape
        end = w - (w % 2 == 0)
        # Imaginary slots remain zero for the buffer's entire lifetime.
        result = self._magnitude_buffer
        re, im = self._real, self._imag
        np.copyto(re, packed[:, 1:end:2])
        np.copyto(im, packed[:, 2:end:2])
        np.multiply(re, re, out=re)
        np.multiply(im, im, out=im)
        np.add(re, im, out=re)
        np.sqrt(re, out=re)
        result[:, 1:end:2] = re
        # DC and (for even widths) Nyquist columns pack their imaginary parts
        # vertically rather than horizontally.
        for x in (0, w - 1) if w % 2 == 0 else (0,):
            result[0, x] = abs(packed[0, x])
            if h % 2 == 0:
                result[-1, x] = abs(packed[-1, x])
            col_re = packed[1:h - 1:2, x]
            col_im = packed[2:h:2, x]
            result[1:h - 1:2, x] = np.hypot(col_re, col_im)
        return result

    def correlate(self, previous: np.ndarray, current: np.ndarray):
        if not self.use_cache:
            # Preserve OpenCV's observable in-place window multiplication.
            self.clear()
            return cv2.phaseCorrelate(previous, current, self.window)
        first = self._spectrum(previous, protected=current)
        second = self._spectrum(current, protected=previous)
        cross = cv2.mulSpectrums(first, second, 0, self._cross, conjB=True)
        magnitude = self._magnitude(cross)
        normalized = cv2.divSpectrums(cross, magnitude, 0, self._normalized)
        cv2.idft(normalized, dst=normalized)
        return self._peak(normalized)

    def _peak(self, correlation: np.ndarray):
        """Search shifted quadrants without copying the full correlation map."""
        h, w = self.shape
        hy, hx = h // 2, w // 2
        best = None
        # Each view is a contiguous set of rows with an unchanged row stride.
        # Resolve equal maxima in *shifted* row-major order, as minMaxLoc does.
        for sy, oy, nh in ((h - hy, 0, hy), (0, hy, h - hy)):
            for sx, ox, nw in ((w - hx, 0, hx), (0, hx, w - hx)):
                _, value, _, (px, py) = cv2.minMaxLoc(correlation[sy:sy + nh, sx:sx + nw])
                key = (value, -(py + oy), -(px + ox))
                if best is None or key > best:
                    best = key
        _, neg_y, neg_x = best
        px, py = -neg_x, -neg_y
        total = cx = cy = 0.0
        for y in range(max(0, py - 2), min(h, py + 3)):
            row = correlation[(y - hy) % h]
            for x in range(max(0, px - 2), min(w, px + 3)):
                value = float(row[(x - hx) % w])
                cx += x * value
                cy += y * value
                total += value
        denominator = total + np.finfo(np.float64).eps
        return ((self.shape[1] / 2.0 - cx / denominator,
                 self.shape[0] / 2.0 - cy / denominator),
                total / (self.shape[0] * self.shape[1]))
