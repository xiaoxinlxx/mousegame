"""逐阶段计时开关（`LIE_TRACK_PROFILE`）的行为约束。

用途：识别提速前要先知道 47 ms 落在 yolo / 相位配准 / 预处理哪一段。
开关本身必须满足两点：默认关闭时不往每帧塞字典（零成本），打开时各阶段
耗时之和不超过 total（否则归因就是错的）。
"""

import unittest

import numpy as np

import tracker.yolo_tracker as yt
from tracker.yolo_motion_tracker import YoloMotionTracker
from tools.profile_tracker_frame import StubDetector, activate, draw_target, make_window

ROI = (584, 400, 751, 501)
STAGES = ("guard", "pre", "yolo", "reg", "assoc", "total")


def _tracker() -> YoloMotionTracker:
    w, h = ROI[2], ROI[3]
    frame = make_window(w, h, ROI)
    tracker = YoloMotionTracker()
    tracker.detector = StubDetector([w * 0.45, h * 0.45, w * 0.55, h * 0.55])
    activate(tracker, frame, ROI)
    return tracker


class TrackProfileTests(unittest.TestCase):
    def setUp(self):
        self._original = yt.PROFILE_STAGES

    def tearDown(self):
        yt.PROFILE_STAGES = self._original

    def test_off_by_default(self):
        yt.PROFILE_STAGES = False
        tracker = _tracker()
        w, h = ROI[2], ROI[3]
        frame = make_window(w, h, ROI)
        for i in range(2):
            tracker._track(draw_target(frame, (ROI[0] + w / 2 + i * 8, ROI[1] + h / 2)), i / 30.0)
        self.assertIsNone(tracker.stage_ms)

    def test_stages_present_and_consistent(self):
        yt.PROFILE_STAGES = True
        tracker = _tracker()
        w, h = ROI[2], ROI[3]
        frame = make_window(w, h, ROI)
        # 第一帧没有参考帧，reg 为 0；第二帧才走完整路径
        for i in range(3):
            tracker._track(draw_target(frame, (ROI[0] + w / 2 + i * 8, ROI[1] + h / 2)), i / 30.0)
        stage = tracker.stage_ms
        self.assertIsNotNone(stage)
        for key in STAGES:
            self.assertIn(key, stage, f"缺少阶段 {key}")
        total = stage["total"]
        counted = sum(stage[k] for k in ("guard", "pre", "yolo", "reg", "assoc"))
        self.assertGreater(total, 0.0)
        # 各段相加不可能超过总耗时（允许计时误差 15%）
        self.assertLessEqual(counted, total * 1.15)
        self.assertGreater(stage["yolo"], 0.0)

    def test_wait_is_total_minus_thread_cpu(self):
        """wait = total - 本线程 CPU：它把「等 GIL / 抢不到核 / 别的线程在替我们干活」拆出来。

        只看 wall 会把等待算进某一个阶段（实机表现为 assoc 突然 5-20 ms），
        所以必须能把它单独拆出来，否则会把争用当成算法变慢。
        注意 CPU 时间取 TSC 周期（time.thread_time 在本机粒度 15.6 ms，无法用）。
        """
        yt.PROFILE_STAGES = True
        tracker = _tracker()
        w, h = ROI[2], ROI[3]
        frame = make_window(w, h, ROI)
        for i in range(3):
            tracker._track(draw_target(frame, (ROI[0] + w / 2 + i * 8, ROI[1] + h / 2)), i / 30.0)
        stage = tracker.stage_ms
        for key in ("cpu", "wait", "assoc_cpu"):
            self.assertIn(key, stage, f"缺少 {key}")
        self.assertGreater(stage["cpu"], 0.0)
        self.assertAlmostEqual(stage["wait"], stage["total"] - stage["cpu"], places=6)
        # 单线程离线跑：本线程 CPU 不应超过墙钟太多，也不该为负太多（标定误差）
        self.assertGreaterEqual(stage["wait"], -2.0)
        self.assertLess(stage["assoc_cpu"], stage["assoc"] + 0.5)


if __name__ == "__main__":
    unittest.main()
