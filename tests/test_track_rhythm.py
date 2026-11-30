# -*- coding: utf-8 -*-
"""连续追踪的节奏统计：停顿口径 / 事件流还原 / 输出重采样 / 停顿时刻表。

测试数据的构造原则与 test_human_profile 一致：用与实现无关的方式造已知答案，
每条断言写清「真值 → 允许误差 → 为什么是这个量级」。
"""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tools import track_rhythm as tr  # noqa: E402


def timeline(gaps: np.ndarray, start: float = 0.0) -> np.ndarray:
    return np.concatenate([[start], start + np.cumsum(gaps)])


class EventStreamTest(unittest.TestCase):
    def test_unchanged_positions_collapse(self):
        t = np.arange(0.0, 1.0, 0.01)
        P = np.zeros((t.size, 2))
        P[50:] = 5.0
        et, eP = tr.event_stream(t, P)
        # 真值：只有「开头」和「第一次变化」两个样本 → 严格等于 2
        self.assertEqual(et.size, 2)
        self.assertAlmostEqual(et[1], 0.5, places=9)
        self.assertEqual(eP[-1][0], 5.0)

    def test_moving_every_sample_keeps_all(self):
        t = np.arange(0.0, 0.2, 0.004)
        P = np.column_stack([np.arange(t.size), np.zeros(t.size)]).astype(float)
        et, _ = tr.event_stream(t, P)
        self.assertEqual(et.size, t.size)


class PauseStructureTest(unittest.TestCase):
    def test_three_known_pauses(self):
        # 30 段 4 ms 的移动，中间插 3 次 100 ms 的完全静止
        gap = np.full(30, 0.004)
        gaps = np.concatenate([gap, [0.100], gap, [0.100], gap, [0.100], gap])
        t = timeline(gaps)
        s = tr.pause_structure(t)
        self.assertEqual(s["pause_n"], 3)
        self.assertAlmostEqual(s["pause_p50_ms"], 100.0, places=1)
        # 真值：静止 0.3 s / 总时长（0.004*120 + 0.3 = 0.78 s）= 38.5%
        self.assertAlmostEqual(s["still_share"], 0.3 / (0.004 * 120 + 0.3), places=3)
        self.assertAlmostEqual(s["pause_rate_hz"], 3 / (0.004 * 120 + 0.3), places=2)
        self.assertEqual(s["pause_buckets"]["80-150ms"], 3)

    def test_short_gaps_not_counted(self):
        gaps = np.full(50, 0.020)      # 20 ms < 50 ms 阈值
        s = tr.pause_structure(timeline(gaps))
        self.assertEqual(s["pause_n"], 0)
        self.assertEqual(s["still_share"], 0.0)
        self.assertAlmostEqual(s["gap_p50_ms"], 20.0, places=1)


class BurstStructureTest(unittest.TestCase):
    def test_single_straight_burst(self):
        t = np.arange(0.0, 1.0, 0.004)
        P = np.column_stack([np.linspace(0, 300, t.size), np.zeros(t.size)])
        s = tr.burst_structure(t, P)
        self.assertEqual(s["burst_n"], 1)
        self.assertAlmostEqual(s["burst_path_p50_px"], 300.0, places=1)
        self.assertAlmostEqual(s["burst_speed_p50_px_s"], 300.0, delta=5.0)
        # 直线 → 路径/净位移 = 1.0
        self.assertAlmostEqual(s["burst_straight_p50"], 1.0, places=2)

    def test_bursts_split_by_pause(self):
        gap = np.full(10, 0.004)
        gaps = np.concatenate([gap, [0.2], gap])
        t = timeline(gaps)
        P = np.column_stack([np.arange(t.size) * 5.0, np.zeros(t.size)])
        s = tr.burst_structure(t, P)
        self.assertEqual(s["burst_n"], 2)
        # 每段 10 个 4 ms 空档 = 40 ms 行程；两段各 45 px（10 步 × 5 px 中的 9 步 ×5）
        self.assertAlmostEqual(s["burst_dur_p50_ms"], 40.0, places=1)


class PauseScheduleTest(unittest.TestCase):
    """回归：`_next_on` 与 `_until` 的判定顺序写反时，冻结只维持一个 tick。

    第一版就是先判 `t < _next_on`，于是刚触发的停顿立刻被判否 —— 计划 21 次
    × 100 ms，事件流里只留下 4 段共 0.6 s。
    """

    def test_freeze_lasts_the_planned_duration(self):
        p = tr.PauseSchedule(rate_hz=1.5, p50_s=0.080, sigma=0.0, seed=7)
        tick = 1.0 / 120
        frozen = 0
        t = 0.0
        while t < 60.0:
            frozen += bool(p(t, None))
            t += tick
        # sigma=0 → 每次固定 80 ms；冻结 tick 数应≈计划总时长（允许 1 个 tick 的粒度误差）
        self.assertGreater(p.count, 60)                      # 60 s × 1.5/s ≈ 90 次
        self.assertAlmostEqual(frozen * tick, p.total_s, delta=p.count * tick + 0.05)

    def test_rate_matches_request(self):
        p = tr.PauseSchedule(rate_hz=2.0, p50_s=0.05, sigma=0.0, seed=3)
        t = 0.0
        while t < 100.0:
            p(t, None)
            t += 1.0 / 120
        self.assertAlmostEqual(p.count / 100.0, 2.0, delta=0.25)


class UpsampleTest(unittest.TestCase):
    def test_gaps_become_output_cadence(self):
        t = np.arange(0.0, 1.0, 1.0 / 120)
        P = np.column_stack([np.linspace(0, 240, t.size), np.zeros(t.size)])
        ot, oP = tr.upsample_stream(t, P, 250.0)
        d = np.diff(ot)
        # 250 Hz → 空档 ≈ 4 ms（允许 1 µs 的浮点误差与最后一段的补齐）
        self.assertLessEqual(float(d.max()), 1.0 / 250 + 1e-6)
        self.assertAlmostEqual(float(np.median(d)), 1.0 / 250, delta=1e-4)
        self.assertEqual(tuple(oP[0]), (0.0, 0.0))
        self.assertAlmostEqual(oP[-1][0], 240.0, places=6)
        # 时间单调
        self.assertTrue(np.all(d > 0))

    def test_rounds_to_integer_pixels(self):
        t = np.array([0.0, 0.1])
        P = np.array([[0.0, 0.0], [3.4, 7.6]])
        _, oP = tr.upsample_stream(t, P, 100.0)
        self.assertTrue(np.all(oP == np.round(oP)))
        self.assertEqual(tuple(oP[-1]), (3.0, 8.0))


class ResampleTargetsTest(unittest.TestCase):
    def test_quantized_and_limited_rate(self):
        t = np.arange(0.0, 2.0, 0.004)
        P = np.column_stack([np.arange(t.size) * 0.5, np.zeros(t.size)])
        times, targets = tr.resample_targets(t, P, 15.0)
        self.assertAlmostEqual(len(times), 30, delta=1)
        self.assertTrue(all(float(v).is_integer() for p in targets for v in p))
        self.assertAlmostEqual(times[1] - times[0], 1 / 15, places=6)


if __name__ == "__main__":
    unittest.main()
