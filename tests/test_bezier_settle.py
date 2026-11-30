"""贝塞尔贴脸死区（阶段 D）的行为约束。

目标：光标进入目标半径且目标基本静止后不再做 1 px 级追打；
移动目标不得被吸附卡住；关闭死区（SETTLE_PX=0）应退回旧行为。
"""

import math
import random
import unittest

from tools.motion_backends import BezierMotion

DT = 1.0 / 120.0


class BezierSettleTests(unittest.TestCase):
    def _run(self, target_fn, ticks: int, speed: float = 1.0, rng_seed: int = 11):
        motion = BezierMotion((0.0, 0.0), rng=random.Random(rng_seed))
        trace: list[tuple[float, float]] = []
        errors: list[float] = []
        for index in range(ticks):
            tx, ty = target_fn(index)
            motion.set_target_velocity(0.0, 0.0)
            motion.set_target((tx, ty))
            motion.step(DT, speed)
            trace.append(motion.position)
            errors.append(math.hypot(motion.x - tx, motion.y - ty))
        return motion, trace, errors

    def test_static_target_settles_exactly(self) -> None:
        motion, trace, errors = self._run(lambda i: (40.0, 0.0), 240)
        tail = trace[150:]
        moved = sum(1 for i in range(1, len(tail)) if abs(tail[i][0] - tail[i - 1][0]) > 1e-9)
        self.assertLessEqual(moved, 1, "静止目标进入死区后不应继续逐帧修正")
        self.assertLess(math.hypot(motion.x - 40.0, motion.y), 0.5, "死区吸附仍应精确落在目标上")

    def _count_moves(self, settle_px: float, amplitude: float = 1.5, freq: float = 1.5) -> int:
        """带小幅检测抖动的静止目标下，光标位置发生变化的 tick 数（抖动次数的直接度量）。"""
        original = BezierMotion.SETTLE_PX
        BezierMotion.SETTLE_PX = settle_px
        try:
            motion = BezierMotion((0.0, 0.0), rng=random.Random(11))
            moves = 0
            previous = None
            for index in range(600):
                tx = 40.0 + amplitude * math.sin(2 * math.pi * freq * index * DT)
                motion.set_target((tx, 0.0))
                motion.step(DT, 1.0)
                point = (round(motion.x, 3), round(motion.y, 3))
                if previous is not None and point != previous:
                    moves += 1
                previous = point
            return moves
        finally:
            BezierMotion.SETTLE_PX = original

    def test_settle_suppresses_micro_jitter(self) -> None:
        on = self._count_moves(3.0)
        off = self._count_moves(0.0)
        self.assertLess(on * 4, off, f"死区应显著减少微抖（关闭 {off} 次，开启 {on} 次）")

    def test_settle_disabled_keeps_micro_corrections(self) -> None:
        # A/B 对照：关闭死区应保留旧的逐帧追打行为。
        self.assertGreater(self._count_moves(0.0), 200)

    def test_fast_target_is_not_captured(self) -> None:
        def target(i: int) -> tuple[float, float]:
            return 40.0 + 200.0 * (i * DT), 0.0

        motion, trace, errors = self._run(target, 420)
        steady = errors[150:]
        self.assertLess(max(steady), 20.0, "高速目标必须持续跟上，不能被死区卡住")
        # 判据改成“有没有被误判为已吸附 + 光标是否持续前进”，而不是“必须有滞后”：
        # D-021 修正速度单位后，200 px/s 的直线目标稳态误差已能压到 1 px 以内，
        # 旧的 `max(steady) > 1.0` 会把“跟得更准”判成失败。
        self.assertFalse(motion._settled, "高速移动目标不应被判为已吸附")
        steps = [trace[i][0] - trace[i - 1][0] for i in range(300, 420)]
        self.assertGreater(min(steps), 200.0 * DT * 0.5, "高速目标下不应出现停滞的 tick")

    def test_slow_target_keeps_error_bounded(self) -> None:
        def target(i: int) -> tuple[float, float]:
            return 40.0 + 30.0 * (i * DT), 0.0

        _, trace, errors = self._run(target, 600)
        steady = errors[150:]
        self.assertLess(max(steady), 2.0, "慢速目标的误差应保持在死区量级内")
        # 不能出现“卡住不动再猛跳”的台阶：单帧位移应接近目标速度×dt。
        steps = [math.hypot(trace[i][0] - trace[i - 1][0], trace[i][1] - trace[i - 1][1]) for i in range(151, 600)]
        self.assertLess(max(steps), 2.0, "不应出现超过目标速度数倍的追赶跳变")

    def test_settle_does_not_fire_when_far(self) -> None:
        motion = BezierMotion((0.0, 0.0), rng=random.Random(5))
        motion.set_target((300.0, 0.0))
        motion.step(DT, 1.0)
        self.assertFalse(motion._settled, "远距离目标不应被判为已吸附")
        self.assertGreater(math.hypot(motion.x - 300.0, 0.0), 100.0)


if __name__ == "__main__":
    unittest.main()
