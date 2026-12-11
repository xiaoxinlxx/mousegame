# -*- coding: utf-8 -*-
"""tools/ring_buffer_recorder.py 单元测试：校验零内存开关、时间/内存淘汰、非阻塞异步 MP4 编码与自动清理。"""

from __future__ import annotations

import os
from pathlib import Path
import tempfile
import time
import unittest

import cv2
import numpy as np

from tools.input_controller import SettingsManager
from tools.ring_buffer_recorder import (
    FrameRingBufferRecorder,
    cleanup_old_recordings,
    compute_effective_fps,
)


def _make_test_frame(idx: int, w: int = 320, h: int = 180) -> np.ndarray:
    img = np.zeros((h, w, 3), dtype=np.uint8)
    img[:, :, 0] = (idx * 7) % 256
    img[:, :, 1] = 40
    img[:, :, 2] = 200
    cv2.putText(img, str(idx), (20, 90), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2)
    return img


class RingBufferRecorderTests(unittest.TestCase):
    def test_disabled_uses_zero_memory_and_clears_on_disable(self):
        with tempfile.TemporaryDirectory() as td:
            rec = FrameRingBufferRecorder(enabled=False, output_dir=td)
            for i in range(10):
                rec.push_frame(_make_test_frame(i), timestamp=1.0 + i * 0.03)
            st = rec.status()
            self.assertEqual(st["buffered_frames"], 0)
            self.assertEqual(st["buffered_mb"], 0.0)
            self.assertFalse(rec.schedule_save(now=2.0))

            # 开启后再关闭 -> 必须立刻清空释放内存
            rec.configure(enabled=True)
            for i in range(5):
                rec.push_frame(_make_test_frame(i), timestamp=3.0 + i * 0.03)
            self.assertEqual(rec.status()["buffered_frames"], 5)
            rec.configure(enabled=False)
            self.assertEqual(rec.status()["buffered_frames"], 0)
            self.assertEqual(rec.status()["buffered_mb"], 0.0)
            rec.close()

    def test_time_window_and_memory_cap_eviction(self):
        with tempfile.TemporaryDirectory() as td:
            # 1) 19 秒时间窗淘汰
            rec = FrameRingBufferRecorder(enabled=True, buffer_seconds=19.0, output_dir=td)
            for i in range(25):  # t = 0..24s
                rec.push_frame(_make_test_frame(i, 64, 48), timestamp=float(i))
            st = rec.status()
            self.assertEqual(st["buffered_frames"], 20)  # t = 5..24s 共 20 帧
            self.assertAlmostEqual(st["buffered_span_s"], 19.0, delta=0.05)
            rec.close()

            # 2) 硬内存上限淘汰（即使时间未过期也不得突破 max_memory_bytes）
            rec2 = FrameRingBufferRecorder(
                enabled=True, buffer_seconds=60.0, max_memory_mb=1.0, output_dir=td
            )
            rec2._max_memory_bytes = 250_000  # ~250 KB 上限
            frame = _make_test_frame(1, 320, 180)  # 320*180*3 = 172,800 B -> 最多留 1 帧
            for i in range(6):
                rec2.push_frame(frame, timestamp=float(i) * 0.03)
            self.assertLessEqual(rec2.status()["buffered_frames"], 2)
            rec2.close()

    def test_effective_fps_and_async_mp4_write_with_post_roll(self):
        self.assertAlmostEqual(compute_effective_fps([0.0, 0.5, 1.0]), 10.0)  # clamped >= 10 -> 10.0
        self.assertEqual(compute_effective_fps([0.0, 0.5, 1.0], min_fps=1.0), 2.0)
        timestamps_35 = [i / 35.0 for i in range(70)]
        self.assertAlmostEqual(compute_effective_fps(timestamps_35), 35.0, delta=0.1)

        with tempfile.TemporaryDirectory() as td:
            t_now = [0.0]
            rec = FrameRingBufferRecorder(
                enabled=True,
                buffer_seconds=19.0,
                post_roll_s=0.45,
                max_keep=20,
                output_dir=td,
                clock=lambda: t_now[0],
            )
            try:
                # 先推入 30 帧（t=0.00..0.967s @ 30fps）
                for i in range(30):
                    t_now[0] = i / 30.0
                    rec.push_frame(_make_test_frame(i, 320, 180), timestamp=t_now[0])

                # 游戏结束瞬间预约存盘（延迟 0.45s 收尾）
                end_t = t_now[0]
                self.assertTrue(rec.schedule_save(now=end_t, round_idx=7, target_shape="Circle"))
                self.assertTrue(rec.status()["pending_flush"])
                self.assertFalse(rec.poll_flush(now=end_t + 0.20))

                # 延迟收尾期间继续推入 15 帧（0.50s），到达 0.45s 时触发一次快照投递
                flushed = False
                for j in range(1, 16):
                    t_now[0] = end_t + j / 30.0
                    rec.push_frame(_make_test_frame(30 + j, 320, 180), timestamp=t_now[0])
                    if not flushed:
                        res = rec.poll_flush(now=t_now[0])
                        if t_now[0] < end_t + 0.45:
                            self.assertFalse(res)
                        elif res:
                            flushed = True
                self.assertTrue(flushed)

                # 到达 post_roll_s=0.45s（t = end_t + 14/30 = end_t + 0.467s）触发快照投递
                self.assertFalse(rec.status()["pending_flush"])
                self.assertTrue(rec.flush_and_wait(timeout=8.0))

                st = rec.status()
                self.assertEqual(st["saved_count"], 1)
                self.assertIsNone(st["last_error"])
                self.assertEqual(st["last_saved_frames"], 44)  # 30 + 14 帧
                self.assertAlmostEqual(st["last_saved_fps"], 30.0, delta=0.5)

                out_path = Path(st["last_saved_path"])
                self.assertTrue(out_path.is_file())
                self.assertIn("_r7.mp4", out_path.name)

                # 用 VideoCapture 读回校验真实 MP4 分辨率与帧数
                cap = cv2.VideoCapture(str(out_path))
                self.assertTrue(cap.isOpened())
                read_cnt = 0
                while True:
                    ok, fr = cap.read()
                    if not ok:
                        break
                    self.assertEqual(fr.shape, (180, 320, 3))
                    read_cnt += 1
                cap.release()
                self.assertEqual(read_cnt, 44)
            finally:
                rec.close()

    def test_cleanup_old_recordings_keeps_recent_n(self):
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            names = []
            for i in range(5):
                p = d / f"replay_{i}.mp4"
                p.write_bytes(b"mp4")
                os.utime(p, (1000 + i * 10, 1000 + i * 10))
                names.append(p)
            removed = cleanup_old_recordings(d, max_keep=2)
            self.assertEqual(len(removed), 3)
            remaining = sorted(p.name for p in d.glob("*.mp4"))
            self.assertEqual(remaining, ["replay_3.mp4", "replay_4.mp4"])

    def test_force_flush_saves_immediately_without_waiting_post_roll(self):
        """退出路径：不等 post_roll 到点，force_flush() 必须立刻结算并写出 MP4。"""
        with tempfile.TemporaryDirectory() as td:
            t_now = [0.0]
            rec = FrameRingBufferRecorder(
                enabled=True, buffer_seconds=19.0, post_roll_s=0.45,
                output_dir=td, clock=lambda: t_now[0],
            )
            try:
                for i in range(10):
                    t_now[0] = i / 30.0
                    rec.push_frame(_make_test_frame(i, 64, 48), timestamp=t_now[0])
                self.assertTrue(rec.schedule_save(now=t_now[0], round_idx=3))
                self.assertTrue(rec.status()["pending_flush"])
                self.assertFalse(rec.poll_flush(now=t_now[0] + 0.10))   # 还没到 0.45s
                self.assertTrue(rec.force_flush(now=t_now[0] + 0.10))   # 退出前强制结算
                self.assertTrue(rec.flush_and_wait(timeout=8.0))
                st = rec.status()
                self.assertEqual(st["saved_count"], 1)
                self.assertIn("_r3.mp4", Path(st["last_saved_path"]).name)
                self.assertFalse(st["pending_flush"])
                # 已无预约时再调用不应重复写盘
                self.assertFalse(rec.force_flush(now=t_now[0] + 0.20))
                self.assertEqual(rec.status()["saved_count"], 1)
            finally:
                rec.close()

    def test_settings_manager_replay_defaults(self):
        with tempfile.TemporaryDirectory() as td:
            sm = SettingsManager(config_path=str(Path(td) / "web_settings.json"))
            data = sm.load()
            self.assertTrue(data["replay_record_enabled"])
            self.assertEqual(data["replay_record_mode"], "builtin")
            self.assertEqual(data["replay_buffer_seconds"], 19.0)
            self.assertEqual(data["replay_post_roll_s"], 0.45)
            self.assertEqual(data["replay_max_keep"], 20)


if __name__ == "__main__":
    unittest.main()
