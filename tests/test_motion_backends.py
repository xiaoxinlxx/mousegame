# -*- coding: utf-8 -*-
"""不移动真实鼠标的轨迹后端离线测试（贝塞尔后端）。"""

from __future__ import annotations

import math
import random
import unittest

from tools.motion_backends import BezierMotion


class BezierMotionTests(unittest.TestCase):
    def test_static_target_reaches_exact_position(self) -> None:
        motion = BezierMotion((100.0, 200.0), rng=random.Random(20261125))
        motion.set_target((540.0, 180.0))
        done = False
        for _ in range(360):
            done = motion.step(1.0 / 120.0, 1.0)
            motion.set_target((540.0, 180.0))
            if done:
                break
        self.assertTrue(done)
        self.assertEqual(motion.position, (540.0, 180.0))

    def test_moving_target_replans_and_ends_exactly(self) -> None:
        motion = BezierMotion((0.0, 0.0), rng=random.Random(20261125))
        targets = [(200.0, 100.0), (260.0, 80.0), (340.0, 140.0)]
        index = 0
        for _ in range(720):
            motion.set_target(targets[index])
            if motion.step(1.0 / 120.0, 1.0):
                index += 1
                if index == len(targets):
                    break
        self.assertEqual(index, len(targets))
        self.assertEqual(motion.position, targets[-1])
        self.assertLessEqual(len(motion.path), max(12, int(motion.duration * 120.0) + 2))

    def test_speed_scale_controls_duration(self) -> None:
        fast = BezierMotion((0.0, 0.0), rng=random.Random(7))
        slow = BezierMotion((0.0, 0.0), rng=random.Random(7))
        fast.set_target((500.0, 0.0))
        slow.set_target((500.0, 0.0))
        fast_steps = slow_steps = None
        for steps in range(1, 720):
            done_fast = fast.step(1.0 / 120.0, 2.0)
            done_slow = slow.step(1.0 / 120.0, 0.5)
            if done_fast and fast_steps is None:
                fast_steps = steps
            if done_slow and slow_steps is None:
                slow_steps = steps
            if fast_steps is not None and slow_steps is not None:
                break
        self.assertIsNotNone(fast_steps)
        self.assertIsNotNone(slow_steps)
        self.assertLess(fast_steps * 2, slow_steps)

    def test_nonlinear_speed_profile_eases_at_both_ends(self) -> None:
        """梯形变速：起步/收尾速度应接近 0，巡航段速度显著高于平均。"""
        motion = BezierMotion((0.0, 0.0), rng=random.Random(11))
        motion.set_target((600.0, 40.0))
        speeds: list[float] = []
        prev = motion.position
        for _ in range(720):
            if motion.step(1.0 / 120.0, 1.0):
                break
            cur = motion.position
            speeds.append(math.hypot(cur[0] - prev[0], cur[1] - prev[1]) * 120.0)
            prev = cur
        self.assertGreater(len(speeds), 24, "路径应包含足够采样点")
        nonzero = [s for s in speeds if s > 1e-3]
        self.assertGreater(len(nonzero), 24)
        peak = max(nonzero)
        mean = sum(nonzero) / len(nonzero)
        self.assertGreater(peak, mean * 1.2)
        self.assertLess(nonzero[-1], peak * 0.4)
        self.assertLess(nonzero[0], peak * 0.4)

    def test_long_distance_uses_multi_segment_spline(self) -> None:
        """长距离应生成多段样条（路径点偏离起止直线，带弧度）。"""
        motion = BezierMotion((0.0, 0.0), rng=random.Random(3))
        motion.set_target((900.0, 0.0))
        path = motion.path
        self.assertGreater(len(path), 24)
        max_deviation = 0.0
        for x, y in path[1:-1]:
            max_deviation = max(max_deviation, abs(y))
        self.assertGreater(max_deviation, 1.0, "多段样条应有可见曲率")
        self.assertEqual(path[-1], (900.0, 0.0))


if __name__ == "__main__":
    unittest.main()
