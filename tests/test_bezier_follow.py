# -*- coding: utf-8 -*-
"""贝塞尔后端的目标速度前馈 + paced 递送离线测试（不移动真实鼠标）。

注：离线回放不注入 capture→result 延迟，因此前馈在此处主要抵消“路径重放”自身的滞后；
实机提前量必须按延迟拆解实测的 p50 校准（D-016/D-018）。
"""

from __future__ import annotations

import math
import random
import unittest

from tools.motion_backends import BezierMotion


def _dist(a, b) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _prime_velocity(motion: BezierMotion, vx: float, vy: float, ticks: int = 60) -> None:
    """让前馈速度滤波收敛到目标值（生产环境每 tick 都会收到同向速度）。"""
    for _ in range(ticks):
        motion.set_target_velocity(vx, vy)
        motion.step(1.0 / 120.0, 1.0)


class BezierFeedforwardTests(unittest.TestCase):
    def test_lead_pushes_path_endpoint_ahead(self) -> None:
        motion = BezierMotion((100.0, 100.0), rng=random.Random(20261126))
        motion.configure_feedforward(True, 0.06)
        _prime_velocity(motion, 400.0, 0.0)
        motion.set_target_velocity(400.0, 0.0)
        motion.set_target((300.0, 100.0))
        # 400 px/s × 60 ms ≈ 24 px（ramp 已满、未触及 60 px 上限）。
        self.assertAlmostEqual(motion.path_target[0], 324.0, delta=1.0)
        self.assertAlmostEqual(motion.path_target[1], 100.0, delta=0.5)

    def test_disabled_feedforward_ends_on_target(self) -> None:
        motion = BezierMotion((100.0, 100.0), rng=random.Random(20261126))
        motion.configure_feedforward(False, 0.06)
        _prime_velocity(motion, 400.0, 0.0)
        motion.set_target_velocity(400.0, 0.0)
        motion.set_target((300.0, 100.0))
        self.assertEqual(motion.path_target, (300.0, 100.0))

    def test_lead_dropped_when_target_stale(self) -> None:
        motion = BezierMotion((100.0, 100.0), rng=random.Random(5))
        motion.configure_feedforward(True, 0.06)
        _prime_velocity(motion, 400.0, 0.0)
        target = (300.0, 100.0)
        motion.set_target_velocity(400.0, 0.0)
        motion.set_target(target)
        self.assertGreater(motion.path_target[0], target[0])
        # 目标 0.3 s 没有更新：视为静止，前馈撤销，不再把终点放在提前量上。
        for _ in range(36):
            motion.step(1.0 / 120.0, 1.0)
        motion.set_target(target)
        self.assertEqual(motion.path_target, target)

    def test_noise_velocity_does_not_produce_large_lead(self) -> None:
        motion = BezierMotion((100.0, 100.0), rng=random.Random(7))
        motion.configure_feedforward(True, 0.06)
        target = (300.0, 100.0)
        for index in range(40):
            # 逐帧反向抖动的检测噪声：滤波后不应累积成方向性提前量。
            motion.set_target_velocity(600.0 if index % 2 == 0 else -600.0, 0.0)
            motion.set_target(target)
            motion.step(1.0 / 120.0, 1.0)
        self.assertLess(abs(math.hypot(motion._ff_vx, motion._ff_vy)), BezierMotion.FEEDFORWARD_SPEED_FLOOR)


class BezierPacingTests(unittest.TestCase):
    @staticmethod
    def _run(pacing: bool, feedforward: bool, speed: float = 600.0):
        motion = BezierMotion((700.0, 500.0), rng=random.Random(11))
        motion.PACING_ENABLED = pacing
        motion.configure_feedforward(feedforward, 0.06)
        errors = []
        for frame in range(90):
            target = (400.0 + speed * frame / 30.0, 500.0)
            for _ in range(4):  # 120 Hz 执行 / 30 Hz 目标提交
                motion.set_target_velocity(speed, 0.0)
                motion.set_target(target)
                motion.step(1.0 / 120.0, 1.0)
            errors.append(_dist(motion.position, target))
        tail = sorted(errors[-45:])
        return tail[len(tail) // 2]

    def test_pacing_reduces_moving_target_error(self) -> None:
        baseline = self._run(pacing=False, feedforward=False)
        paced = self._run(pacing=True, feedforward=False)
        self.assertLess(paced, baseline * 0.5)

    def test_feedforward_error_bounded_by_lead(self) -> None:
        # 前馈使光标稳定领先目标约 lead_s 的行程；误差不应显著超过该量。
        lead_px = 600.0 * 0.06
        error = self._run(pacing=True, feedforward=True)
        self.assertLess(error, lead_px + 2.0)

    def test_moving_target_uses_catchup_floor(self) -> None:
        def advance(pacing: bool, ticks: int = 16) -> float:
            motion = BezierMotion((0.0, 0.0), rng=random.Random(3))
            motion.PACING_ENABLED = pacing
            motion.configure_feedforward(False, 0.06)
            for index in range(ticks):
                motion.set_target_velocity(300.0, 0.0)
                motion.set_target((600.0 + 300.0 * index / 120.0, 0.0))
                motion.step(1.0 / 120.0, 1.0)
            return math.hypot(motion.position[0], motion.position[1])

        # 目标在动时，远距离段应比纯自然梯形曲线更快（静止目标不加速，见下一测试）。
        self.assertGreater(advance(True), advance(False) * 1.2)

    def test_static_distant_target_keeps_natural_easing(self) -> None:
        motion = BezierMotion((0.0, 0.0), rng=random.Random(3))
        motion.configure_feedforward(False, 0.06)
        motion.set_target((900.0, 0.0))
        first = None
        for _ in range(12):
            motion.set_target((900.0, 0.0))
            motion.step(1.0 / 120.0, 1.0)
            if first is None:
                first = math.hypot(motion.position[0], motion.position[1])
        # 静止目标不做追赶加速，起步仍按梯形曲线缓加速。
        self.assertLess(first, 20.0)

    def test_static_target_still_settles_exactly(self) -> None:
        motion = BezierMotion((0.0, 0.0), rng=random.Random(13))
        motion.configure_feedforward(True, 0.06)
        motion.set_target_velocity(0.0, 0.0)
        motion.set_target((420.0, 260.0))
        done = False
        for _ in range(720):
            motion.set_target((420.0, 260.0))
            done = motion.step(1.0 / 120.0, 1.0) or done
            if done:
                break
        self.assertTrue(done)
        self.assertEqual(motion.position, (420.0, 260.0))


if __name__ == "__main__":
    unittest.main()
