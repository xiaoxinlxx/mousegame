# -*- coding: utf-8 -*-
"""不移动真实鼠标的轨迹后端离线测试。"""

from __future__ import annotations

import math
import random
import unittest

from tools.input_controller import HumanizedMotion
from tools.motion_backends import ABCurvesMotion, BezierMotion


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
        # 路径点数为 int(duration*120)+1，但动态压缩后时长很短时有 12 点下限。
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
        # 端点低速、中段巡航：峰值明显高于均值，收尾段低于峰值的 40%。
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


class ABCurvesMotionTests(unittest.TestCase):
    def make_terminal(self, start):
        return HumanizedMotion(start, rng=random.Random(20261125))

    def test_target_tracking_and_terminal_convergence(self) -> None:
        try:
            motion = ABCurvesMotion(
                (100.0, 500.0),
                terminal_factory=self.make_terminal,
                pixels_per_count=8.0,
            )
        except ImportError:
            self.skipTest("当前解释器尚未安装可选依赖 abcurves")

        target = (350.0, 430.0)
        motion.set_target(target)
        done = False
        for _ in range(1200):
            motion.set_target(target)
            done = motion.step(1.0 / 120.0, 1.0)
            if done:
                break
        self.assertTrue(done)
        self.assertEqual(motion.position, target)

    def test_rebase_starts_from_new_cursor_position(self) -> None:
        try:
            motion = ABCurvesMotion(
                (0.0, 0.0),
                terminal_factory=self.make_terminal,
                pixels_per_count=8.0,
            )
        except ImportError:
            self.skipTest("当前解释器尚未安装可选依赖 abcurves")
        motion.set_target((300.0, 100.0))
        motion.step(1.0 / 120.0, 1.0)
        motion.rebase((1234.0, -456.0))
        target = (1260.0, -420.0)
        motion.set_target(target)
        done = False
        for _ in range(600):
            motion.set_target(target)
            done = motion.step(1.0 / 120.0, 1.0)
            if done:
                break
        self.assertTrue(done)
        self.assertEqual(motion.position, target)
        self.assertLessEqual(math.hypot(motion.x - target[0], motion.y - target[1]), 0.75)

    def _approach_steps(self, catchup_gain: float, distance: float = 200.0) -> int:
        motion = ABCurvesMotion(
            (0.0, 0.0),
            terminal_factory=self.make_terminal,
            pixels_per_count=4.0,
            time_rate=2.5,
            catchup_gain=catchup_gain,
        )
        target = (distance, 0.0)
        motion.set_target(target)
        for step in range(1, 2400):
            motion.set_target(target)
            if motion.step(1.0 / 120.0, 1.0):
                return step
        return 2400

    def test_catchup_scales_approach_speed(self) -> None:
        """大距离下纯模型会长时间漫游（实测 >2.4s 才接近 600px），
        追赶应将其压缩到一半以内；小距离下也不应比纯模型慢。"""
        try:
            pure_far = self._approach_steps(0.0, 600.0)
            fast_far = self._approach_steps(5.0, 600.0)
            pure_near = self._approach_steps(0.0, 120.0)
            fast_near = self._approach_steps(5.0, 120.0)
        except ImportError:
            self.skipTest("当前解释器尚未安装可选依赖 abcurves")
        self.assertLess(fast_far * 2, pure_far)
        self.assertLessEqual(fast_near, pure_near + 10)

    def test_step_output_is_continuously_moving(self) -> None:
        """模型死区/停顿期间光标仍应平滑推进，而不是冻结。"""
        try:
            motion = ABCurvesMotion(
                (0.0, 0.0),
                terminal_factory=self.make_terminal,
                pixels_per_count=4.0,
                time_rate=2.5,
            )
        except ImportError:
            self.skipTest("当前解释器尚未安装可选依赖 abcurves")
        target = (400.0, 120.0)
        motion.set_target(target)
        prev = motion.position
        done_at = None
        moved_ticks = 0
        total = 0
        for tick in range(1, 601):
            motion.set_target(target)
            done = motion.step(1.0 / 120.0, 1.0)
            cur = motion.position
            total += 1
            if math.hypot(cur[0] - prev[0], cur[1] - prev[1]) > 1e-6:
                moved_ticks += 1
            prev = cur
            if done:
                done_at = tick
                break
        self.assertIsNotNone(done_at)
        # 收敛前绝大多数 tick 应有非零位移（允许末端阻尼微调的少量静止 tick）。
        self.assertGreater(moved_ticks, total * 0.9)

    def test_moving_target_stays_in_dynamic_tracking_until_it_stops(self) -> None:
        """快速移动目标不能提前进入终点阻尼；停止后仍要精确吸附。"""
        try:
            motion = ABCurvesMotion(
                (500.0, 620.0),
                terminal_factory=self.make_terminal,
                pixels_per_count=4.0,
                time_rate=8.0,
                catchup_gain=20.0,
            )
        except ImportError:
            self.skipTest("当前解释器尚未安装可选依赖 abcurves")

        for tick in range(1, 121):
            t = tick / 120.0
            target = (500.0 + 220.0 * math.sin(2.0 * math.pi * t),
                      620.0 + 220.0 * math.cos(2.0 * math.pi * t))
            if tick % 4 == 0:
                motion.set_target(target)
            motion.step(1.0 / 120.0, 2.0)
            if tick > 20:
                self.assertIsNone(motion.terminal, "目标仍在快速移动时不应进入终点阻尼")

        stop_target = (720.0, 620.0)
        done = False
        for tick in range(1, 721):
            if tick % 4 == 0:
                motion.set_target(stop_target)
            done = motion.step(1.0 / 120.0, 2.0)
            if tick > 40:
                self.assertIsNotNone(motion.terminal, "目标停止后应进入终点校正")
            if done:
                break
        self.assertTrue(done)
        self.assertEqual(motion.position, stop_target)

    def test_dynamic_model_smoothing_reduces_high_frequency_reversals(self) -> None:
        """快速跟踪阶段的模型位移必须低通化，不能直接把高频往返分量打到光标。"""
        try:
            raw = ABCurvesMotion(
                (500.0, 620.0),
                terminal_factory=self.make_terminal,
                pixels_per_count=4.0,
                time_rate=2.5,
                catchup_gain=5.0,
            )
            smoothed = ABCurvesMotion(
                (500.0, 620.0),
                terminal_factory=self.make_terminal,
                pixels_per_count=4.0,
                time_rate=2.5,
                catchup_gain=5.0,
            )
        except ImportError:
            self.skipTest("当前解释器尚未安装可选依赖 abcurves")
        # 1.0 表示关闭低通，用于对照当前修复前的动态模型行为；
        # 关闭限幅以隔离验证低通本身的效果。
        raw.DYNAMIC_MODEL_FORWARD_ALPHA = 1.0
        raw.DYNAMIC_MODEL_REVERSE_ALPHA = 1.0
        raw.DYNAMIC_MODEL_CAP_SCALE = 1e9

        def dynamic_stats(motion: ABCurvesMotion) -> tuple[int, float]:
            reversals = 0
            accel_sum = 0.0
            accel_count = 0
            previous_cursor: tuple[float, float] | None = None
            previous_velocity: tuple[float, float] | None = None
            for tick in range(1, 241):
                t = tick / 120.0
                target = (500.0 + 220.0 * math.sin(2.0 * math.pi * t),
                          620.0 + 220.0 * math.cos(2.0 * math.pi * t))
                if tick % 4 == 0:
                    motion.set_target(target)
                motion.step(1.0 / 120.0, 1.5)
                cursor = motion.position
                if previous_cursor is not None:
                    velocity = (
                        (cursor[0] - previous_cursor[0]) * 120.0,
                        (cursor[1] - previous_cursor[1]) * 120.0,
                    )
                    if previous_velocity is not None:
                        accel_sum += math.hypot(
                            velocity[0] - previous_velocity[0],
                            velocity[1] - previous_velocity[1],
                        ) * 120.0
                        accel_count += 1
                        if (
                            math.hypot(*velocity) > 50.0
                            and velocity[0] * previous_velocity[0]
                            + velocity[1] * previous_velocity[1] < 0.0
                        ):
                            reversals += 1
                    previous_velocity = velocity
                previous_cursor = cursor
            return reversals, accel_sum / max(1, accel_count)

        raw_stats = dynamic_stats(raw)
        smoothed_stats = dynamic_stats(smoothed)
        self.assertLess(smoothed_stats[0], raw_stats[0])
        self.assertLess(smoothed_stats[1], raw_stats[1] * 0.70)

    def test_speed_scale_also_accelerates_catchup_response(self) -> None:
        """速度滑块不只作用于模型时间，也应加速一阶追赶本身。"""
        try:
            slow = ABCurvesMotion(
                (0.0, 0.0),
                terminal_factory=self.make_terminal,
                pixels_per_count=4.0,
                time_rate=0.5,
                catchup_gain=20.0,
            )
            fast = ABCurvesMotion(
                (0.0, 0.0),
                terminal_factory=self.make_terminal,
                pixels_per_count=4.0,
                time_rate=0.5,
                catchup_gain=20.0,
            )
        except ImportError:
            self.skipTest("当前解释器尚未安装可选依赖 abcurves")
        target = (600.0, 0.0)
        for _ in range(10):
            slow.set_target(target)
            fast.set_target(target)
            slow.step(1.0 / 120.0, 1.0)
            fast.step(1.0 / 120.0, 2.0)
        slow_error = math.hypot(target[0] - slow.x, target[1] - slow.y)
        fast_error = math.hypot(target[0] - fast.x, target[1] - fast.y)
        self.assertLess(fast_error * 2.0, slow_error)


if __name__ == "__main__":
    unittest.main()
