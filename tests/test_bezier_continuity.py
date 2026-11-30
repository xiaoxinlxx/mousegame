"""阶段 F：连续跟随（帧内不停顿、帧间不脉动）的行为约束。

背景：目标只在识别帧更新（本机约 21 Hz，合成场景 30 Hz），而轨迹线程按 120 Hz 推进。
旧实现把“到落点的路径”当成一帧内必须走完的行程，走完就静止等下一帧，
实机表现为 21 Hz 的“冲—停”脉冲（帧后 2–4 个 tick 完全不动，帧内速度比可达 5–9 倍）。
这里用“只在第 4 个 tick 更新目标”的模拟输入锁住该行为。
"""

import math
import random
import unittest

from tools.motion_backends import BezierMotion

DT = 1.0 / 120.0
FRAME_TICKS = 4        # 30 fps 目标 + 120 Hz 轨迹线程
SPEED = 200.0          # 目标速度 px/s


def _run(frame_ticks: int = FRAME_TICKS, ticks: int = 1200, speed: float = SPEED,
         stop_at: float | None = None) -> list[tuple[float, float]]:
    """目标每 frame_ticks 个 tick 才更新一次，返回逐 tick 光标位置。"""
    motion = BezierMotion((0.0, 0.0), rng=random.Random(7))
    motion.configure_feedforward(True, 0.020, False)
    trace: list[tuple[float, float]] = []
    measured = (0.0, 0.0)
    for index in range(ticks):
        t = index * DT
        if index % frame_ticks == 0:
            x = speed * (t if stop_at is None else min(t, stop_at))
            measured = (x, 0.0)
        motion.set_target_velocity(speed if (stop_at is None or t < stop_at) else 0.0, 0.0)
        motion.set_target(measured)
        motion.step(DT, 1.0)
        trace.append(motion.position)
    return trace


def _steps(trace: list[tuple[float, float]]) -> list[float]:
    return [math.hypot(trace[i][0] - trace[i - 1][0], trace[i][1] - trace[i - 1][1])
            for i in range(1, len(trace))]


class BezierContinuityTests(unittest.TestCase):
    def test_no_dead_ticks_while_target_moves(self) -> None:
        trace = _run()
        steps = _steps(trace)[300:]      # 跳过起步
        dead = sum(1 for s in steps if s < 0.3)
        self.assertEqual(dead, 0, f"目标继续移动时不应有完全静止的 tick（实测 {dead} 个）")

    def test_frame_pulse_is_small(self) -> None:
        """帧内速度比：旧实现约 5–9 倍，连续跟随应接近 1。"""
        steps = _steps(_run())[320:]
        buckets: dict[int, list[float]] = {}
        for index, value in enumerate(steps):
            buckets.setdefault(index % FRAME_TICKS, []).append(value)
        means = [sum(v) / len(v) for v in buckets.values()]
        ratio = max(means) / max(1e-6, min(means))
        self.assertLess(ratio, 2.0, f"帧内速度比应小于 2，实测 {ratio:.2f}")

    def test_prediction_not_double_counted_on_update(self) -> None:
        """新测量到达的瞬间不得再按“一帧”外推（否则凭空多推 v×一帧）。"""
        motion = BezierMotion((0.0, 0.0), rng=random.Random(3))
        motion.configure_feedforward(True, 0.020, False)
        # 先稳定跟随 1 s
        for index in range(120):
            t = index * DT
            if index % FRAME_TICKS == 0:
                measured = (SPEED * t, 0.0)
            motion.set_target_velocity(SPEED, 0.0)
            motion.set_target(measured)
            motion.step(DT, 1.0)
        # 再来一个新测量，检查落点与“新测量 + 20 ms 提前量”的偏差
        measured = (SPEED * 121 * DT, 0.0)
        motion.set_target(measured)
        lead = motion.path_target[0] - measured[0]
        self.assertLess(lead, SPEED * 0.020 + 2.0,
                        f"落点超出‘新测量 + 提前量’ {lead:.1f} px，说明按旧时钟重复外推")

    def test_stop_overshoot_is_bounded(self) -> None:
        trace = _run(stop_at=1.0, ticks=480)
        stop_x = SPEED * 1.0
        overshoot = max(p[0] for p in trace) - stop_x
        # 目标急停时允许一个识别周期量级的过冲，但不能继续冲很久。
        self.assertLess(overshoot, SPEED * 0.15, f"急停过冲 {overshoot:.1f} px 过大")
        tail = trace[-60:]
        self.assertLess(abs(tail[-1][0] - stop_x), 2.0, "停下后必须收敛到目标")

    def test_legacy_flags_restore_stalls(self) -> None:
        """A/B：关掉阶段 F 应能复现旧的“走完就停”行为。"""
        saved = (BezierMotion.CONTINUOUS_FOLLOW, BezierMotion.CONTINUOUS_PACE,
                 BezierMotion.PACE_SLEW_S, BezierMotion.FF_EXTRAPOLATE_AGE)
        BezierMotion.CONTINUOUS_FOLLOW = False
        BezierMotion.CONTINUOUS_PACE = False
        BezierMotion.PACE_SLEW_S = 0.0
        BezierMotion.FF_EXTRAPOLATE_AGE = False
        try:
            steps = _steps(_run())[300:]
        finally:
            (BezierMotion.CONTINUOUS_FOLLOW, BezierMotion.CONTINUOUS_PACE,
             BezierMotion.PACE_SLEW_S, BezierMotion.FF_EXTRAPOLATE_AGE) = saved
        dead = sum(1 for s in steps if s < 0.3)
        self.assertGreater(dead, 20, "旧行为应存在明显的静止 tick，否则本对照组失效")

    def test_no_prediction_when_target_static(self) -> None:
        motion = BezierMotion((0.0, 0.0), rng=random.Random(9))
        motion.configure_feedforward(True, 0.020, False)
        # 速度估计会衰减，长时间静止后落点必须回到目标本身。
        for _ in range(240):
            motion.set_target((50.0, 0.0))
            motion.step(DT, 1.0)
        self.assertAlmostEqual(motion.path_target[0], 50.0, places=3)
        self.assertLess(math.hypot(motion.x - 50.0, motion.y), 0.6)


if __name__ == "__main__":
    unittest.main()
