"""背景相位对齐 3 通道时序灰度图（TemporalAssembler）与 TemporalYoloTracker 离线单测。"""

from __future__ import annotations

import math
import unittest

import cv2
import numpy as np

from tracker.baseline_tracker import TrackResult
from tracker.temporal_assembler import TemporalAssembler
from tracker.temporal_yolo_tracker import TemporalYoloTracker, is_temporal_detector


def _make_textured_bg(h: int = 360, w: int = 520, seed: int = 42) -> np.ndarray:
    """生成带清晰纹理的石盘背景（含 3 个静态诱饵三角形，随背景刚体漂移）。"""
    rng = np.random.RandomState(seed)
    base = rng.randint(60, 170, (h + 80, w + 80), dtype=np.uint8)
    base = cv2.GaussianBlur(base, (5, 5), 1.4)
    # 贴 3 个与真目标静态外观 100% 一致的浮雕诱饵
    for (dx, dy) in ((120, 120), (380, 150), (260, 290)):
        pts = np.array([[dx, dy - 28], [dx - 26, dy + 22], [dx + 26, dy + 22]], np.int32)
        cv2.fillPoly(base, [pts], 215)
        cv2.polylines(base, [pts], True, 35, 3)
    return cv2.cvtColor(base, cv2.COLOR_GRAY2BGR)


def _render_scene(
    bg_big: np.ndarray,
    bg_shift: tuple[float, float],
    target_pos: tuple[float, float] | None,
    *,
    h: int = 360,
    w: int = 520,
    reticle_pos: tuple[float, float] | None = None,
) -> np.ndarray:
    ox = int(round(40 - bg_shift[0]))
    oy = int(round(40 - bg_shift[1]))
    frame = bg_big[oy:oy + h, ox:ox + w].copy()
    if target_pos is not None:
        tx, ty = int(round(target_pos[0])), int(round(target_pos[1]))
        # 与诱饵 100% 相同外观与尺寸的独立运动真目标
        pts = np.array([[tx, ty - 28], [tx - 26, ty + 22], [tx + 26, ty + 22]], np.int32)
        cv2.fillPoly(frame, [pts], (215, 215, 215))
        cv2.polylines(frame, [pts], True, (35, 35, 35), 3)
    if reticle_pos is not None:
        rx, ry = int(round(reticle_pos[0])), int(round(reticle_pos[1]))
        cv2.circle(frame, (rx, ry), 11, (40, 235, 45), 2)
    return frame


class TemporalAssemblerTests(unittest.TestCase):
    def test_static_decoys_cancel_to_gray_while_moving_target_produces_strong_chroma(self):
        """真假图形静态外观 100% 一致时：假诱饵对齐后近纯灰，真目标产生强烈三通道色散。"""
        bg_big = _make_textured_bg()
        asm = TemporalAssembler(far_lag_ms=100.0, near_lag_ms=50.0, max_reg_width=384)
        tf = None
        for i in range(12):
            t = i / 60.0  # 60 FPS -> 12 帧覆盖 183ms
            bg_shift = (12.0 * math.sin(2.0 * t), 9.0 * math.cos(2.0 * t))
            target = (140.0 + 180.0 * t, 180.0 + 40.0 * t)
            frame = _render_scene(bg_big, bg_shift, target)
            tf = asm.push_and_assemble(frame, t, compute_residual=True)

        self.assertIsNotNone(tf)
        self.assertTrue(tf.valid)
        self.assertTrue(tf.both_valid)
        self.assertAlmostEqual(tf.near_dt_ms, 50.0, delta=10.0)
        self.assertAlmostEqual(tf.far_dt_ms, 100.0, delta=10.0)

        # 色散图 = max(B,G,R) - min(B,G,R)
        chroma = (
            np.max(tf.temporal_bgr, axis=2).astype(np.float32)
            - np.min(tf.temporal_bgr, axis=2).astype(np.float32)
        )
        # 真目标当前位置 (140 + 180*11/60 ≈ 173, 187) 区域色散应远强于静止诱饵区域
        tx, ty = int(round(140.0 + 180.0 * (11 / 60.0))), int(round(180.0 + 40.0 * (11 / 60.0)))
        target_chroma = float(chroma[ty - 32:ty + 32, tx - 32:tx + 32].mean())
        # 静态诱饵 #2 在大图 (380,150)，映射到画面坐标约 (340+bg_sx, 110+bg_sy)
        dx = int(round(340 + 12.0 * math.sin(2.0 * 11 / 60.0)))
        dy = int(round(110 + 9.0 * math.cos(2.0 * 11 / 60.0)))
        decoy_chroma = float(chroma[dy - 30:dy + 30, dx - 30:dx + 30].mean())

        self.assertGreater(target_chroma, decoy_chroma * 4.0, f"真目标色散({target_chroma:.2f})应远超静止诱饵({decoy_chroma:.2f})")
        self.assertLess(decoy_chroma, 6.0, f"对齐后的静态诱饵应接近纯灰，实际色散 {decoy_chroma:.2f}")

        # 三帧交集去拖尾残差质心应落在当前真目标位置附近，而不是落后到 t-50ms/t-100ms
        self.assertIsNotNone(tf.residual)
        ys, xs = np.nonzero(tf.residual > 5.0)
        self.assertGreater(len(xs), 20)
        w = tf.residual[ys, xs]
        rx = float((xs * w).sum() / w.sum())
        ry = float((ys * w).sum() / w.sum())
        self.assertLess(math.hypot(rx - tx, ry - ty), 15.0, f"去拖尾残差质心 ({rx:.1f},{ry:.1f}) 应紧贴当前目标 ({tx},{ty})")

    def test_green_reticle_is_neutralized_and_produces_zero_false_chroma(self):
        """独立移动的绿色准心应被屏蔽/修补，不得在 3 通道图中产生虚假彩色前景。"""
        bg_big = _make_textured_bg()
        asm = TemporalAssembler(far_lag_ms=100.0, near_lag_ms=50.0, mask_green_reticle=True, inpaint_reticle=True)
        tf = None
        for i in range(10):
            t = i / 60.0
            bg_shift = (10.0 * math.sin(2.0 * t), 6.0 * math.cos(2.0 * t))
            reticle = (100.0 + 220.0 * t, 220.0)
            frame = _render_scene(bg_big, bg_shift, target_pos=None, reticle_pos=reticle)
            tf = asm.push_and_assemble(frame, t, compute_residual=False)

        self.assertTrue(tf.both_valid)
        chroma = (
            np.max(tf.temporal_bgr, axis=2).astype(np.float32)
            - np.min(tf.temporal_bgr, axis=2).astype(np.float32)
        )
        rx = int(round(100.0 + 220.0 * (9 / 60.0)))
        reticle_chroma = float(chroma[200:240, rx - 20:rx + 20].max())
        self.assertLess(reticle_chroma, 5.0, f"绿色准心屏蔽后色散应归零，实际 max={reticle_chroma:.2f}")

    def test_fps_invariance_across_15_and_60_fps(self):
        """按毫秒选帧在 15 FPS 与 60 FPS 下均能自动适配历史跨度。"""
        bg_big = _make_textured_bg()
        for fps in (15.0, 60.0):
            asm = TemporalAssembler(far_lag_ms=100.0, near_lag_ms=50.0)
            tf = None
            n = int(round(0.26 * fps)) + 1
            for i in range(n):
                t = i / fps
                frame = _render_scene(bg_big, (8.0 * t, 4.0 * t), (120.0 + 160.0 * t, 170.0))
                tf = asm.push_and_assemble(frame, t)
            self.assertTrue(tf.both_valid, f"{fps} FPS 下应成功拼出双跨度时序图")
            self.assertGreaterEqual(tf.near_dt_ms, 30.0)
            self.assertGreater(tf.far_dt_ms, tf.near_dt_ms)


class _StubTemporalDetector:
    """桩单类时序检测器：直接取 3 通道图色散最强区域的包围盒，模拟训练后的 YOLO11n。"""

    def __init__(self):
        class _M:
            names = {0: "target"}

        self.model = _M()
        self.weights = "models/lie_yolo11n_temporal.pt"
        self.calls = 0

    def detect(self, temporal_bgr: np.ndarray) -> np.ndarray:
        self.calls += 1
        chroma = (
            np.max(temporal_bgr, axis=2).astype(np.float32)
            - np.min(temporal_bgr, axis=2).astype(np.float32)
        )
        chroma = cv2.GaussianBlur(chroma, (15, 15), 0)
        _minv, maxv, _minl, maxl = cv2.minMaxLoc(chroma)
        if maxv < 8.0:
            return np.empty((0, 5), dtype=np.float32)
        cx, cy = float(maxl[0]), float(maxl[1])
        return np.array([[cx - 28.0, cy - 28.0, cx + 28.0, cy + 28.0, 0.92]], dtype=np.float32)

    def inference_status(self) -> dict:
        return {"mode": "stub-temporal"}


class TemporalYoloTrackerTests(unittest.TestCase):
    def test_is_temporal_detector_distinguishes_target_vs_objects(self):
        det_t = _StubTemporalDetector()
        self.assertTrue(is_temporal_detector(det_t))

        class _Old:
            class _M:
                names = {0: "objects"}

            model = _M()
            weights = "models/lie_yolo11s.pt"

        self.assertFalse(is_temporal_detector(_Old()))

    def test_tracker_tracks_identical_texture_target_through_decoy_overlap(self):
        """端到端：与诱饵 100% 同外观的真目标穿过诱饵重叠区，TemporalYoloTracker 全程锁定。"""
        bg_big = _make_textured_bg(h=360, w=520)
        det = _StubTemporalDetector()
        tracker = TemporalYoloTracker(detector=det)

        # 用带边框的大图模拟含 chrome 条带的游戏画面
        def _full_frame(arena):
            full = np.full((460, 620, 3), 80, dtype=np.uint8)
            full[50:410, 50:570] = arena
            return full

        # 启动锁定在 (140, 150)，之后让真目标直接横穿 (260, 150) 诱饵重叠区
        arena0 = _render_scene(bg_big, (0.0, 0.0), (140.0, 150.0))
        init_res = TrackResult(50.0 + 140.0, 50.0 + 150.0, 0.95, True, dialog_roi=(50, 50, 520, 360))
        tracker._acquirer.dialog_roi = (50, 50, 520, 360)
        tracker._acquirer.target_radius = 26.0
        tracker._start(_full_frame(arena0), init_res, 0.0)
        tracker._white_finished = True

        errs = []
        for i in range(1, 25):
            t = i / 30.0
            bg_shift = (10.0 * math.sin(2.5 * t), 6.0 * math.cos(2.5 * t))
            tx = 140.0 + 220.0 * t
            ty = 150.0
            arena = _render_scene(bg_big, bg_shift, (tx, ty))
            res = tracker._track(_full_frame(arena), t)
            if i >= 5:
                errs.append(math.hypot(res.x - (50.0 + tx), res.y - (50.0 + ty)))

        self.assertGreater(det.calls, 15)
        self.assertEqual(tracker.mode, "TRACK")
        self.assertLess(float(np.mean(errs)), 20.0, f"平均跟踪误差过大：{np.mean(errs):.1f}px")

    def test_unpadded_384x256_uses_phase_cache_without_mutating_history(self):
        """751x501 下采样到 384x256（padded=False）时必须命中频谱缓存，且不得原地污染历史帧。"""
        bg_big = _make_textured_bg(h=560, w=820)
        asm = TemporalAssembler(max_reg_width=384)
        snapshots = []
        for i in range(8):
            t = i * 0.033
            dx = int(i * 2)
            dy = int(i)
            arena = bg_big[dy:dy + 501, dx:dx + 751].copy()
            tf = asm.push_and_assemble(arena, t)
            if i == 1:
                snapshots.append((asm._history[-1][2], asm._history[-1][2].copy()))
        self.assertIsNotNone(asm._registration)
        self.assertTrue(asm._registration.use_cache)
        self.assertGreater(len(asm._registration._cache), 0, "384x256 必须启用频谱缓存而非回退原生 phaseCorrelate")
        arr_ref, arr_orig = snapshots[0]
        self.assertTrue(np.array_equal(arr_ref, arr_orig), "历史帧 reg_f32 不得被原地乘汉宁窗污染")
        self.assertTrue(tf.both_valid)

    def test_countdown_white_point_ignores_start_banner_above_target(self):
        """倒计时白块褪色时，上方“1/开始”纯白发光大字绝不能把倒计时白点吸跑偏。"""
        det = _StubTemporalDetector()
        tracker = TemporalYoloTracker(detector=det)
        tracker.target_radius = 40.0
        # 构造 751x501 画面：中心 (375, 250) 已褪色无白块，但正上方 (375, 130) 出现大块“开始”白色发光字
        arena = np.full((501, 751, 3), (80, 100, 120), dtype=np.uint8)
        cv2.rectangle(arena, (310, 95), (440, 185), (255, 255, 255), -1)
        anchor = np.array([375.0, 250.0], dtype=np.float32)
        wp = tracker._find_countdown_white_point(arena, anchor)
        self.assertIsNone(wp, f"上方白色开始字不得被当成倒计时目标：{wp}")


if __name__ == "__main__":
    unittest.main()
