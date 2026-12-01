"""对话框关闭判定：单帧卡顿不能把跟踪器打回 ACQUIRE（D-044）。

实机证据（21:51 局，fp16-graph）：
    第 1 帧 `stage_ms.yolo` **3145 ms**（新形状 512×768 没预热到 + 开局 GPU 争用），
    第 2 帧时间戳直接跳到 3.32 s。旧代码在**检测之前**用
    `t - _last_dets_t > MAX_EMPTY_SEC(2.5)` 判关 → 第 2 帧 LOST、第 3 帧 reset()，
    之后 17 秒都停在 ACQUIRE、`dialog_roi` 为 null，鼠标锁死不动。

现在时间门挪到检测之后，只有「这一帧真的没检出」才计数；标题栏/说明栏的内容级
判据保持原样（那才是对话框真的关了的证据）。
"""

import unittest

import numpy as np

from tools.profile_tracker_frame import StubDetector, activate, draw_target, make_window
from tracker.yolo_motion_tracker import YoloMotionTracker

ROI = (584, 400, 751, 501)
W, H = ROI[2], ROI[3]
CX, CY = ROI[0] + W // 2, ROI[1] + H // 2


def _tracker():
    frame = make_window(W, H, ROI)
    tracker = YoloMotionTracker()
    tracker.detector = StubDetector([W * 0.45, H * 0.45, W * 0.55, H * 0.55])
    activate(tracker, frame, ROI)
    return tracker, frame


def _shift(i: int) -> np.ndarray:
    """每帧把目标挪一点，避免被判成重复帧（重复帧不会走检测分支）。"""
    return np.array([CX + 6 * i, CY], np.float32)


class SlowFrameTest(unittest.TestCase):
    def test_single_slow_frame_does_not_close_dialog(self):
        tracker, frame = _tracker()
        tracker._track(draw_target(frame, _shift(0)), 0.0)
        self.assertTrue(tracker.acquired)

        # 一帧卡了 3.3 s（实机是 fp16 首帧 3145 ms + 采集）
        tracker._track(draw_target(frame, _shift(1)), 3.32)

        self.assertTrue(tracker.acquired, "单帧卡顿不能 reset 回 ACQUIRE")
        self.assertNotEqual(tracker.mode, "LOST", "这一帧检出了框，就不该判成关窗")
        self.assertEqual(tracker._closed_frames, 0)

        # 后续帧照常工作
        tracker._track(draw_target(frame, _shift(2)), 3.35)
        self.assertTrue(tracker.acquired)
        self.assertNotEqual(tracker.mode, "LOST")

    def test_still_tracks_after_the_stall(self):
        """卡顿之后目标点还在动，说明不是靠外推糊过去。"""
        tracker, frame = _tracker()
        tracker._track(draw_target(frame, _shift(0)), 0.0)
        before = float(tracker.position[0])
        tracker._track(draw_target(frame, _shift(6)), 3.32)
        after = float(tracker.position[0])
        self.assertNotAlmostEqual(before, after, places=2)
        self.assertNotEqual(tracker.mode, "LOST")


class EmptyTimeoutTest(unittest.TestCase):
    def _feed(self, tracker, frame, times, step=9):
        res = None
        for i, t in enumerate(times):
            res = tracker._track(draw_target(frame, _shift(i * step)), t)
            if not tracker.acquired:
                break
        return res

    def test_consecutive_empty_detections_eventually_close(self):
        tracker, frame = _tracker()
        self._feed(tracker, frame, [0.0, 0.04, 0.08])
        self.assertTrue(tracker.acquired)

        # 从此每帧都检不到东西（对话框真的没了）
        tracker.detector.box = np.zeros((0, 5), np.float32)
        self._feed(tracker, frame, [0.5, 1.5, 2.6, 2.65, 2.7])

        self.assertFalse(tracker.acquired, "连续空检出超过 MAX_EMPTY_SEC 仍要判关")
        self.assertEqual(tracker.mode, "ACQUIRE")

    def test_empty_before_timeout_does_not_close(self):
        tracker, frame = _tracker()
        self._feed(tracker, frame, [0.0, 0.04])
        tracker.detector.box = np.zeros((0, 5), np.float32)
        # 只空了 1 s，没到 2.5 s 阈值
        self._feed(tracker, frame, [1.0, 1.5, 2.0])
        self.assertTrue(tracker.acquired, "空检出但还没到时间阈值，不该提前放弃")


class ChromeChangeTest(unittest.TestCase):
    def test_title_band_change_closes_immediately(self):
        tracker, frame = _tracker()
        tracker._track(draw_target(frame, _shift(0)), 0.0)
        tracker._track(draw_target(frame, _shift(1)), 0.6)   # 过了 0.5 s 刷新窗
        self.assertTrue(tracker.acquired)

        blank = frame.copy()
        blank[: ROI[1] - 20, :] = 0                    # 标题栏整片变黑
        blank[ROI[1] + ROI[3] + 5: ROI[1] + ROI[3] + 50, :] = 0   # 说明栏也变黑
        tracker._track(draw_target(blank, _shift(2)), 0.64)
        self.assertEqual(tracker.mode, "LOST", "标题栏变了要先走 LOST 外推")
        tracker._track(draw_target(blank, _shift(3)), 0.68)
        self.assertFalse(tracker.acquired, "连续两帧标题栏异常才 reset")

    def test_one_band_alone_is_not_enough(self):
        """`CHROME_CHANGED` 取两条带里的**最小**差值：只变一条不算关窗。"""
        tracker, frame = _tracker()
        tracker._track(draw_target(frame, _shift(0)), 0.0)
        tracker._track(draw_target(frame, _shift(1)), 0.6)
        blank = frame.copy()
        blank[: ROI[1] - 20, :] = 0
        tracker._track(draw_target(blank, _shift(2)), 0.64)
        self.assertTrue(tracker.acquired)
        self.assertNotEqual(tracker.mode, "LOST")


if __name__ == "__main__":
    unittest.main()
