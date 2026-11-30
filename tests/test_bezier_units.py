"""贝塞尔的时间/速度单位一致性（D-021）。

背景：`step(dt, speed_scale)` 里的 `speed_scale`（网页“轨迹速度”）只应缩放
**递送节奏**，不应改变“目标相对我移动多快”这类物理量。旧实现把目标 staleness
按运动时钟（dt×speed_scale）计算，导致 1.8× 下：
  - 外推量被放大 1.8 倍（速度是真实 px/s，乘的却是运动秒）；
  - 真实 51 ms 的识别间隔在 0.08 s 的门限处提前失效（1.8×51=92 ms > 80 ms），
    每帧末尾一段 tick 完全不做外推 → 落点停在陈旧目标上，误差 ~v×帧间隔；
  - pace 的像素增量用 `pace_speed × step_dt`，物理速度被放大 1.8 倍。
这些约束保证单位不再随倍率漂移。
"""

import math
import random
import unittest

from tools.motion_backends import BezierMotion

DT = 1.0 / 120.0
FRAME_S = 0.055  # 模拟本机真实识别间隔（19.5 fps ≈ 51 ms；用 0.055 才能让 1.8×
#                  下的运动时钟 age 越过 0.08 s 门限，复现旧实现的“帧末关外推”）
TARGET_V = 200.0


def _run_constant(speed_scale: float, ticks: int, lead_s: float = 0.02):
    """匀速目标 + 真实帧间隔：速度前馈按真实 px/s 提交。"""
    motion = BezierMotion((0.0, 0.0), rng=random.Random(7))
    motion.configure_feedforward(True, lead_s, False)
    motion.set_target_velocity(TARGET_V, 0.0)
    steps: list[float] = []
    errors: list[float] = []
    aims: list[float] = []
    x = 40.0
    last = (x, 0.0)
    for index in range(ticks):
        t = index * DT
        # 目标每 FRAME_S 才更新一次，与真实识别帧率一致
        if index % max(1, int(round(FRAME_S / DT))) == 0:
            x = 40.0 + TARGET_V * t
            last = (x, 0.0)
            motion.set_target_velocity(TARGET_V, 0.0)
            motion.set_target(last)
        else:
            motion.set_target(last)
        motion.step(DT, speed_scale)
        steps.append(motion.x)
        errors.append(math.hypot(motion.x - (40.0 + TARGET_V * t), motion.y))
        aims.append(motion.path_target[0] - last[0])
    return motion, steps, errors, aims


class BezierUnitTests(unittest.TestCase):
    def test_pace_speed_is_real_px_per_second(self) -> None:
        """pace 速度与每 tick 位移都必须按真实 px/s、真实 dt 解释。"""
        for scale in (1.0, 2.0):
            motion, steps, _, _ = _run_constant(scale, 600)
            tail = [steps[i] - steps[i - 1] for i in range(450, 600)]
            mean_step = sum(tail) / len(tail)
            self.assertAlmostEqual(
                mean_step, TARGET_V * DT, delta=TARGET_V * DT * 0.35,
                msg=f"speed={scale}: 每 tick 位移 {mean_step:.2f} px 应接近 {TARGET_V * DT:.2f} px",
            )
            self.assertAlmostEqual(
                motion._pace_speed, TARGET_V, delta=TARGET_V * 0.45,
                msg=f"speed={scale}: pace 速度 {motion._pace_speed:.1f} 应是真实 px/s",
            )

    def test_speed_multiplier_does_not_change_follow_dynamics(self) -> None:
        """同一目标速度下，1.0× 与 2.0× 的稳态误差应基本一致。"""
        _, _, err1, _ = _run_constant(1.0, 600)
        _, _, err2, _ = _run_constant(2.0, 600)
        steady1 = sum(err1[450:]) / 150
        steady2 = sum(err2[450:]) / 150
        self.assertLess(steady1, 6.0, f"1.0× 稳态误差过大：{steady1:.2f} px")
        self.assertLess(steady2, 6.0, f"2.0× 稳态误差过大：{steady2:.2f} px")
        self.assertAlmostEqual(
            steady1, steady2, delta=1.5,
            msg=f"速度倍率不应改变跟随动力学（1.0× {steady1:.2f} px vs 2.0× {steady2:.2f} px）",
        )

    def test_extrapolation_survives_high_speed_scale(self) -> None:
        """1.8× 下、50 ms 帧间隔必须全程保持外推（旧实现会在帧末关掉外推）。"""
        motion = BezierMotion((0.0, 0.0), rng=random.Random(3))
        motion.configure_feedforward(True, 0.0, False)  # 关掉额外提前量，只看外推
        lead_ticks = max(1, int(round(FRAME_S / DT)))
        ahead: dict[int, list[float]] = {}
        last = (40.0, 0.0)
        for index in range(lead_ticks * 40):
            if index % lead_ticks == 0:
                last = (40.0 + TARGET_V * index * DT, 0.0)
                motion.set_target(last)
            else:
                motion.set_target(last)
            # 真实链路每个 tick 都会提交一次速度估计
            motion.set_target_velocity(TARGET_V, 0.0)
            motion.step(DT, 1.8)
            if index >= lead_ticks * 20:  # 跳过滤波收敛段
                ahead.setdefault(index % lead_ticks, []).append(motion.path_target[0] - last[0])

        for k, values in sorted(ahead.items()):
            if k == 0:
                # 刚收到新测量：age=0，外推量就该是 0
                self.assertLess(sum(values) / len(values), 0.5, "新测量到达时不应凭空外推")
                continue
            lead = sum(values) / len(values)
            self.assertGreater(lead, 0.5, f"帧内第 {k} 个 tick 没有外推，落点退回了陈旧目标")
            expected = TARGET_V * k * DT
            # 旧实现乘的是运动秒（×1.8），会在 k=4 处多出一倍被抓住
            self.assertAlmostEqual(lead, expected, delta=expected * 0.35,
                                   msg=f"帧内第 {k} 个 tick 外推 {lead:.2f} px，应约为 {expected:.2f} px")


if __name__ == "__main__":
    unittest.main()
