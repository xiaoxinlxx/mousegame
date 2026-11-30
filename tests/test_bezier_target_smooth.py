"""目标点平滑（阶段 G）的行为约束。

目标：移动目标的检测抖动不得原样透传到光标；静止目标是**死区**的地盘，
平滑不得在它身上留下静态偏差；关闭平滑（0）应完整退回 D-021 行为。
"""

import math
import random
import unittest

from tools.motion_backends import BezierMotion

DT = 1.0 / 120.0
FRAME_S = 0.05  # 20 fps 识别，接近本机实测 19.5 fps


def _run(tau: float, target_fn, noise: float, frames: int, seed: int = 5):
    """按 20 fps 投喂目标、120 Hz 步进；返回 (光标轨迹, 目标轨迹, 帧时刻)。"""
    motion = BezierMotion((0.0, 50.0), rng=random.Random(seed))
    motion.TARGET_SMOOTH_S = tau
    motion.configure_feedforward(True, 0.02, False)
    nrng = random.Random(seed + 1)
    ticks = int(frames * FRAME_S / DT)
    cursors: list[tuple[float, float]] = []
    targets: list[tuple[float, float]] = []
    times: list[float] = []
    last = None
    for index in range(ticks):
        t = index * DT
        if last is None or t - times[-1] >= FRAME_S:
            base = target_fn(t)
            measured = (base[0] + nrng.gauss(0.0, noise), base[1] + nrng.gauss(0.0, noise))
            if last is not None:
                dt_frame = max(1e-3, t - times[-1])
                motion.set_target_velocity((measured[0] - last[0]) / dt_frame,
                                           (measured[1] - last[1]) / dt_frame)
            motion.set_target(measured)
            last = measured
            times.append(t)
            targets.append(measured)
            cursors.append((motion.x, motion.y))
        motion.step(DT, 1.0)
    return cursors, targets, times


def _jitter(points: list[tuple[float, float]], skip: int = 40) -> float:
    """相对 3 点滑动平均的高频偏离 p90（px）——“摆不摆”的直接度量。"""
    dev: list[float] = []
    for i in range(skip + 1, len(points) - 1):
        a, b, c = points[i - 1], points[i], points[i + 1]
        mx = (a[0] + b[0] + c[0]) / 3.0
        my = (a[1] + b[1] + c[1]) / 3.0
        dev.append(math.hypot(b[0] - mx, b[1] - my))
    dev.sort()
    return dev[int(len(dev) * 0.9)] if dev else 0.0


class BezierTargetSmoothTests(unittest.TestCase):
    def test_off_is_passthrough(self) -> None:
        """平滑关闭时光标必须完全由原始点驱动（不能有隐藏的滤波残留）。"""
        cursors, targets, _ = _run(0.0, lambda t: (100.0 + 200.0 * t, 50.0), 0.0, 60)
        error = max(math.hypot(c[0] - t[0], c[1] - t[1]) for c, t in zip(cursors[20:], targets[20:]))
        self.assertLess(error, 12.0, "无噪声匀速目标下关闭平滑应保持常规跟随精度")

    def test_smoothing_reduces_jitter(self) -> None:
        """同一个带 ±1.5 px 抖动的匀速目标：开启平滑后光标高频偏离必须明显下降。"""
        args = (lambda t: (40.0 + 200.0 * t, 50.0), 1.5, 120)
        raw, _, _ = _run(0.0, *args)
        smooth, _, _ = _run(0.04, *args)
        self.assertLess(_jitter(smooth), _jitter(raw) * 0.85,
                        f"平滑未生效：抖动 {_jitter(raw):.2f} → {_jitter(smooth):.2f} px")

    def test_static_target_has_no_offset(self) -> None:
        """静止目标（含抖动）不得被平滑拖出静态偏差：终值必须落在死区量级内。"""
        motion = BezierMotion((0.0, 0.0), rng=random.Random(9))
        motion.TARGET_SMOOTH_S = 0.04
        nrng = random.Random(10)
        for index in range(400):
            measured = (60.0 + nrng.gauss(0.0, 1.5), 40.0 + nrng.gauss(0.0, 1.5))
            motion.set_target(measured)
            motion.step(DT, 1.0)
        # 死区半径由 SETTLE_PX 决定（默认 3.0），平滑不得再额外贡献偏差。
        self.assertLess(math.hypot(motion.x - 60.0, motion.y - 40.0), motion.SETTLE_PX + 0.5,
                        "静止目标上平滑留下了额外偏差")

    def test_teleport_resets_filter(self) -> None:
        """目标重锁/瞬移时不得拖出长尾：平滑器应立即接受新位置。"""
        motion = BezierMotion((0.0, 0.0), rng=random.Random(3))
        motion.TARGET_SMOOTH_S = 0.04
        for index in range(60):
            motion.set_target((40.0 + 200.0 * index * DT, 0.0))
            motion.step(DT, 1.0)
        motion.set_target((600.0, 300.0))
        self.assertAlmostEqual(motion.target[0], 600.0, delta=1.0, msg="瞬移后平滑器应重置")
        self.assertAlmostEqual(motion.target[1], 300.0, delta=1.0)

    def test_zero_speed_scale_does_not_change_smoothing(self) -> None:
        """平滑的 dt 必须走真实时间轴：1.0× 与 2.0× 的平滑强度应一致。"""
        def tail_positions(speed_scale: float):
            motion = BezierMotion((0.0, 0.0), rng=random.Random(21))
            motion.TARGET_SMOOTH_S = 0.04
            motion.configure_feedforward(True, 0.02, False)
            for index in range(240):
                motion.set_target((100.0 + 200.0 * index * DT, 0.0))
                motion.step(DT, speed_scale)
            return motion.target[0] - (100.0 + 200.0 * 239 * DT)

        self.assertAlmostEqual(tail_positions(1.0), tail_positions(2.0), delta=0.5,
                               msg="轨迹速度倍率不应改变目标点平滑的滞后量")


if __name__ == "__main__":
    unittest.main()
