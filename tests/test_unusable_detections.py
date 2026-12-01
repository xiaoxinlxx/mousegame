"""「有框但一个都用不了」不能当成「画面正常」（D-045）。

实机证据（22:49 局，fp16-graph，`fallbacks 0`）：
    第 1 帧正常（16 个候选、白色质心判定 COUNTDOWN），第 2 帧起每帧
    `n=134 / 可用 0` —— 坐标非有限或退化，`candidate_snapshot` 全丢，`decoy_ids`
    长度 134 但 `motion_support` 恒为 6.3e-16，于是 `_associate` 的 `best['j']`
    一直是 None → 291 帧 COAST、`frames_with_target 1`、鼠标不动 14 秒。

旧逻辑的两处漏洞：
    1. `len(dets) > 0` 就刷新 `_last_dets_t` → `_empty_timeout` 永远不触发；
    2. 组合路径的 `fallbacks` 只统计异常/构图失败，不统计「输出是垃圾」。
"""

import json
import os
import tempfile
import unittest
from pathlib import Path

import numpy as np

from tools.profile_tracker_frame import StubDetector, activate, draw_target, make_window
from tracker.yolo_motion_tracker import YoloMotionTracker
from tracker.yolo_tracker import (DIAG_MAX_DUMPS, MIN_UNUSABLE_FRAMES, _pred_stats,
                                 usable_dets)

ROI = (584, 400, 751, 501)
W, H = ROI[2], ROI[3]
CX, CY = ROI[0] + W // 2, ROI[1] + H // 2


def _junk(n: int = 134) -> np.ndarray:
    """22:49 局那种输出：一堆坐标非有限/退化的框。"""
    rows = np.zeros((n, 5), np.float32)
    rows[:, 4] = 0.3
    rows[::3, :4] = np.nan
    return rows


def _empty() -> np.ndarray:
    return np.zeros((0, 5), np.float32)


class UsableDetsTest(unittest.TestCase):
    def test_normal_boxes_are_usable(self):
        dets = np.array([[10, 10, 120, 130, 0.9], [200, 60, 320, 180, 0.8]], np.float32)
        self.assertEqual(usable_dets(dets, 423, 635), 2)

    def test_non_finite_is_not_usable(self):
        dets = np.array([[np.nan, 10, 120, 130, 0.9], [0, 0, np.inf, 10, 0.8]], np.float32)
        self.assertEqual(usable_dets(dets, 423, 635), 0)

    def test_degenerate_is_not_usable(self):
        # 边长 < 1 px 或反向：`candidate_snapshot` 会把它们全丢掉
        dets = np.array([[10, 10, 10.4, 130, 0.9], [50, 50, 40, 80, 0.8]], np.float32)
        self.assertEqual(usable_dets(dets, 423, 635), 0)

    def test_fully_outside_is_not_usable(self):
        dets = np.array([[900, 700, 1000, 800, 0.9]], np.float32)
        self.assertEqual(usable_dets(dets, 423, 635), 0)

    def test_mixed_counts_only_usable(self):
        dets = np.array([[10, 10, 120, 130, 0.9], [np.nan] * 4 + [0.8], [10, 10, 10, 10, 0.7]], np.float32)
        self.assertEqual(usable_dets(dets, 423, 635), 1)

    def test_empty_and_none(self):
        self.assertEqual(usable_dets(_empty(), 423, 635), 0)
        self.assertEqual(usable_dets(None, 423, 635), 0)


class DetectorAuditTest(unittest.TestCase):
    """审计只在组合档生效：fp32 下重建模型没有意义。"""

    def _bare(self, half: bool):
        from tracker.yolo_tracker import YoloShapeDetector

        det = object.__new__(YoloShapeDetector)
        det.half = half
        det._graph = None
        det._pending_fp32 = False
        det._bad_dets = 0
        det._fp32_retries = 0
        det.graph_requested = half
        det.last_dets = {}
        det.graph_error = ""
        det.warm_error = ""
        det.warmup_ms = 0.0
        det.warm_shapes = []
        det.inference_mode = "fp16-graph" if half else "fp32-eager"
        det._last_pred = None
        det._dumps = 0
        det.graph_requested = True
        det.inference_mode = "fp16-graph"
        return det

    def test_two_bad_frames_fall_back_to_fp32(self):
        det = self._bare(half=True)
        det._audit_dets(_junk(), (423, 635))
        self.assertEqual(det._bad_dets, 1, "单帧不翻脸")
        self.assertFalse(det._pending_fp32)

        det._audit_dets(_junk(), (423, 635))
        self.assertTrue(det._pending_fp32, "连续两帧全不可用 → 下一帧重建 fp32")
        self.assertIsNone(det._graph)
        self.assertIn("检出全部不可用", det.graph_error)
        self.assertEqual(det.last_dets["n"], 134)
        self.assertEqual(det.last_dets["usable"], 0)

    def test_good_frame_clears_the_counter(self):
        det = self._bare(half=True)
        det._audit_dets(_junk(), (423, 635))
        det._audit_dets(np.array([[10, 10, 120, 130, 0.9]], np.float32), (423, 635))
        self.assertEqual(det._bad_dets, 0)
        det._audit_dets(_junk(), (423, 635))
        self.assertFalse(det._pending_fp32, "中间有可用帧就从头数")

    def test_empty_frame_is_not_a_fault(self):
        """闪白帧确实可能是 0 个框，那不算检测坏了。"""
        det = self._bare(half=True)
        for _ in range(5):
            det._audit_dets(_empty(), (423, 635))
        self.assertEqual(det._bad_dets, 0)
        self.assertFalse(det._pending_fp32)

    def test_fp32_does_not_rebuild(self):
        det = self._bare(half=False)
        for _ in range(5):
            det._audit_dets(_junk(), (423, 635))
        self.assertFalse(det._pending_fp32, "fp32 下重建的还是同一个模型")

    def test_status_exposes_last_dets(self):
        det = self._bare(half=False)
        det._audit_dets(np.array([[10, 10, 120, 130, 0.9]], np.float32), (423, 635))
        status = det.inference_status()
        self.assertEqual(status["dets"]["n"], 1)
        self.assertEqual(status["dets"]["usable"], 1)
        self.assertEqual(status["dets"]["x"], [10.0, 120.0])


class FaultDumpTest(unittest.TestCase):
    """判死时要把肇事帧落盘（D-046）：23:07 局的 `dets` 是「有限但全退化成 0」，
    只看数字分不清「画面不正常」还是「图 replay 出错」，必须留一张原图。"""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self._old = os.environ.get("LIE_YOLO_DIAG_DIR")
        os.environ["LIE_YOLO_DIAG_DIR"] = self.tmp.name

    def tearDown(self):
        if self._old is None:
            os.environ.pop("LIE_YOLO_DIAG_DIR", None)
        else:
            os.environ["LIE_YOLO_DIAG_DIR"] = self._old
        self.tmp.cleanup()

    def _det(self):
        from tracker.yolo_tracker import YoloShapeDetector

        det = object.__new__(YoloShapeDetector)
        det.half = True
        det._graph = None
        det._pending_fp32 = False
        det._bad_dets = 0
        det._fp32_retries = 0
        det.last_dets = {}
        det.graph_error = ""
        det.warm_error = ""
        det.warmup_ms = 0.0
        det.warm_shapes = []
        det._last_pred = None
        det._dumps = 0
        det.graph_requested = True
        det.inference_mode = "fp16-graph"
        return det

    def test_bad_frames_dump_both(self):
        """D-047：第一帧坏就留一张，判死那帧再留一张 —— 两张连续坏帧才能比画面。"""
        det = self._det()
        img = make_window(W, H, ROI)
        det._audit_dets(_junk(), (H, W), img)
        pngs = list(Path(self.tmp.name).glob("*.png"))
        self.assertEqual(len(pngs), 1, "第一帧坏也要留现场")
        self.assertTrue(det.last_dets.get("dump", "").endswith(".png"))
        det._audit_dets(_junk(), (H, W), img)
        pngs = list(Path(self.tmp.name).glob("*.png"))
        self.assertEqual(len(pngs), 2, "判死那帧再加一张")
        payload = json.loads(pngs[0].with_suffix(".json").read_text(encoding="utf-8"))
        self.assertEqual(payload["dets"]["n"], 134)
        self.assertEqual(payload["dets"]["usable"], 0)
        self.assertEqual(payload["image_shape"], list(img.shape))
        self.assertNotIn("pred_dtype", payload, "没有原始张量时不该编造 pred 字段")

    def test_good_frame_stops_dumping(self):
        """第一帧坏、第二帧好：留一张就够，不必等到判死。"""
        det = self._det()
        img = make_window(W, H, ROI)
        det._audit_dets(_junk(), (H, W), img)
        det._audit_dets(np.array([[10, 10, 120, 130, 0.9]], np.float32), (H, W), img)
        self.assertEqual(len(list(Path(self.tmp.name).glob("*.png"))), 1)
        self.assertFalse(det._pending_fp32)

    def test_dump_count_is_capped(self):
        det = self._det()
        img = make_window(W, H, ROI)
        det._dumps = DIAG_MAX_DUMPS
        det._audit_dets(_junk(), (H, W), img)
        det._audit_dets(_junk(), (H, W), img)
        self.assertFalse(list(Path(self.tmp.name).glob("*.png")), "到上限就不再写盘")
        self.assertNotIn("dump", det.last_dets)

    def test_status_reports_pending_fp32(self):
        det = self._det()
        det._audit_dets(_junk(), (H, W), make_window(W, H, ROI))
        self.assertFalse(det.inference_status()["pending_fp32"], "第一帧还没判死")
        det._audit_dets(_junk(), (H, W), make_window(W, H, ROI))
        status = det.inference_status()
        self.assertTrue(status["pending_fp32"], "「已回退但还没重建」要能在日志里区分")
        self.assertEqual(status["mode"], "fp32-eager")  # 兼容旧字段：此时模型其实还是半精度

    def test_pred_stats_separates_failure_modes(self):
        torch = __import__("torch")
        # 正常输出：框分支有值
        good = torch.zeros((1, 6, 4))
        good[:, :4] = torch.tensor([[[10.0, -5.0, 30.0, 60.0]]]).transpose(1, 2).repeat(1, 1, 4)
        stats = _pred_stats(good)
        self.assertEqual(stats["pred_shape"], [1, 6, 4])
        self.assertGreater(stats["box_absmax"], 0.0)
        self.assertEqual(stats["n_nan"], 0)
        # 23:07 局那种：框分支全 0，类别分支有余量
        zero = torch.zeros((1, 6, 130))
        zero[:, 4:] = 0.3
        stats = _pred_stats(zero)
        self.assertEqual(stats["box_absmax"], 0.0)
        self.assertEqual(stats["box_zero_frac"], 1.0)
        self.assertAlmostEqual(stats["cls_max"], 0.3, places=5)
        # 真 NaN
        nan = torch.full((1, 6, 8), float("nan"))
        self.assertEqual(_pred_stats(nan)["n_nan"], 48)


class UnusableWatchdogTest(unittest.TestCase):
    """跟踪器不能因为「有框」就永远 COAST。"""

    def _tracker(self, detector):
        frame = make_window(W, H, ROI)
        tracker = YoloMotionTracker()
        tracker.detector = detector
        activate(tracker, frame, ROI)
        return tracker, frame

    def _feed(self, tracker, frame, times, step=9):
        for i, t in enumerate(times):
            tracker._track(draw_target(frame, np.array([CX + step * i, CY], np.float32)), t)
            if not tracker.acquired:
                return i
        return None

    def test_endless_coast_becomes_reacquire(self):
        tracker, frame = self._tracker(StubDetector([W * 0.45, H * 0.45, W * 0.55, H * 0.55]))
        self._feed(tracker, frame, [0.0, 0.04])
        self.assertTrue(tracker.acquired)
        self.assertEqual(tracker.mode, "COUNTDOWN")

        # 从此每帧都是「有框但全不可用」，时间也过去了
        tracker.detector.box = _junk()
        times = [0.1 + 0.1 * i for i in range(MIN_UNUSABLE_FRAMES + 5)]
        self._feed(tracker, frame, times)

        self.assertFalse(tracker.acquired, "一直没可用框就重捕获，而不是永远 COAST")
        self.assertEqual(tracker.mode, "ACQUIRE")

    def test_short_burst_does_not_reset(self):
        tracker, frame = self._tracker(StubDetector([W * 0.45, H * 0.45, W * 0.55, H * 0.55]))
        self._feed(tracker, frame, [0.0, 0.04])
        tracker.detector.box = _junk()
        # 帧数够了但只过了 0.2 s：两条都要满足才动手
        self._feed(tracker, frame, [0.1 + 0.004 * i for i in range(MIN_UNUSABLE_FRAMES + 2)])
        self.assertTrue(tracker.acquired, "帧数与时间两个条件必须同时满足")

    def test_usable_frame_keeps_tracking(self):
        tracker, frame = self._tracker(StubDetector([W * 0.45, H * 0.45, W * 0.55, H * 0.55]))
        self._feed(tracker, frame, [0.0, 0.04])
        tracker.detector.box = _junk()
        self._feed(tracker, frame, [0.1 + 0.04 * i for i in range(6)])
        tracker.detector.box = np.array([[W * 0.45, H * 0.45, W * 0.55, H * 0.55, 0.9]], np.float32)
        self._feed(tracker, frame, [0.4 + 0.04 * i for i in range(3)])
        self.assertTrue(tracker.acquired)
        self.assertEqual(tracker._unusable_frames, 0, "恢复后计数要清零")


if __name__ == "__main__":
    unittest.main()
