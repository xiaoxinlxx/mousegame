"""贴近静默（阶段 H）的行为约束。

目标：误差进入保持带后不再逐 tick 修正（整数坐标下 1 px 追打会让光标原地换向），
误差涨到退出带才恢复；目标高速移动时不得静默（等于放弃跟随）。
默认关闭（HOLD_ENTER_PX=0）必须与未实装前逐位一致。
"""

import math
import random
import unittest

from tools.motion_backends import BezierMotion

DT = 1.0 / 120.0


class BezierHoldTests(unittest.TestCase):
    def setUp(self) -> None:
        self._orig = (BezierMotion.HOLD_ENTER_PX, BezierMotion.HOLD_EXIT_PX,
                      BezierMotion.HOLD_MAX_TARGET_SPEED)
        BezierMotion.HOLD_ENTER_PX = 0.0
        BezierMotion.HOLD_EXIT_PX = 0.0
        BezierMotion.HOLD_MAX_TARGET_SPEED = 150.0

    def tearDown(self) -> None:
        (BezierMotion.HOLD_ENTER_PX, BezierMotion.HOLD_EXIT_PX,
         BezierMotion.HOLD_MAX_TARGET_SPEED) = self._orig

    def _enable(self, enter: float, exit_px: float, max_speed: float = 150.0) -> None:
        BezierMotion.HOLD_ENTER_PX = enter
        BezierMotion.HOLD_EXIT_PX = exit_px
        BezierMotion.HOLD_MAX_TARGET_SPEED = max_speed

    def test_disabled_by_default(self) -> None:
        self.assertEqual(self._orig[0], 0.0, "贴近静默默认必须关闭")
        motion = BezierMotion((0.0, 0.0), rng=random.Random(3))
        held = 0
        moved = 0.0
        previous = (motion.x, motion.y)
        for i in range(240):
            motion.set_target((60.0 + 150.0 * i * DT, 0.0))
            motion.step(DT, 1.0)
            held += int(motion._holding)
            moved += math.hypot(motion.x - previous[0], motion.y - previous[1])
            previous = (motion.x, motion.y)
        self.assertEqual(held, 0, "保持带为 0 时不得进入静默状态")
        self.assertGreater(moved, 100.0, "关闭静默时仍须正常跟随")

    def test_freezes_inside_band(self) -> None:
        self._enable(2.0, 4.0)
        motion = BezierMotion((0.0, 0.0), rng=random.Random(7))
        # 目标以 10 px/s 缓慢移动：进入保持带后应冻结在位置上
        entered = None
        frozen_ticks = 0
        for i in range(240):
            tx = 1.0 + 10.0 * (i * DT)
            motion.set_target((tx, 0.0))
            before = (motion.x, motion.y)
            motion.step(DT, 1.0)
            if motion._holding:
                if entered is None:
                    entered = i
                elif (motion.x, motion.y) == before:
                    frozen_ticks += 1
        self.assertIsNotNone(entered, "慢速目标进入保持带后应触发静默")
        self.assertGreater(frozen_ticks, 20, "静默期间位置必须冻结")

    def test_releases_when_target_leaves(self) -> None:
        self._enable(2.0, 8.0)
        motion = BezierMotion((0.0, 0.0), rng=random.Random(9))
        for _ in range(120):
            motion.set_target((1.0, 0.0))
            motion.step(DT, 1.0)
        self.assertTrue(motion._holding, "贴近慢速目标时应处于静默")
        # 目标瞬移到远处：必须解除静默并真正开始移动
        start = (motion.x, motion.y)
        for _ in range(20):
            motion.set_target((120.0, 0.0))
            motion.step(DT, 1.0)
        self.assertFalse(motion._holding, "目标走远后必须解除静默")
        moved = math.hypot(motion.x - start[0], motion.y - start[1])
        self.assertGreater(moved, 2.0, "解除静默后必须重新跟随，不能沿旧路径爬")

    def test_hysteresis_keeps_following_after_release(self) -> None:
        """释放后误差落在(保持带, 退出带]之间时，不应立刻再次冻结。"""
        self._enable(2.0, 6.0)
        motion = BezierMotion((0.0, 0.0), rng=random.Random(13))
        for _ in range(120):
            motion.set_target((1.0, 0.0))
            motion.step(DT, 1.0)
        self.assertTrue(motion._holding)
        motion.set_target((30.0, 0.0))
        for _ in range(4):
            motion.step(DT, 1.0)
        self.assertFalse(motion._holding)
        error = math.hypot(motion.x - 30.0, motion.y)
        # 误差仍在退出带内，但已解除静默；此时必须继续动，不得在门槛上反复开关
        before = (motion.x, motion.y)
        motion.set_target((30.0, 0.0))
        motion.step(DT, 1.0)
        self.assertGreater(error, 2.0)
        self.assertNotEqual((motion.x, motion.y), before, "误差大于保持带时应继续跟随")

    def test_fast_target_never_holds(self) -> None:
        # 上限 150 px/s、目标 300 px/s：必须一次都不静默。
        # 注意不能用 120 px/s——那在上限内，且稳态误差本来就小，
        # 它会合法地进入保持带，测出来的「静默」是正确行为而不是缺陷。
        self._enable(2.0, 4.0, max_speed=150.0)
        motion = BezierMotion((0.0, 0.0), rng=random.Random(17))
        held = 0
        for i in range(420):
            # 起点离光标 100 px：避开“目标正好出生在光标上”的那一两帧，
            # 那种情形误差本来就 ≈0，静默与否没有区别，会干扰判据。
            tx = 100.0 + 300.0 * (i * DT)
            motion.set_target((tx, 0.0))
            motion.set_target_velocity(300.0, 0.0)
            motion.step(DT, 1.0)
            held += int(motion._holding)
        self.assertEqual(held, 0, "目标速度超过上限时不得静默")


class HoldSettingsTests(unittest.TestCase):
    """`_bezier_hold()` 的取值兜底：退出带不大于保持带时必须自动拉开滞回区。"""

    class _Settings:
        def __init__(self, data):
            self._data = dict(data)

        def get(self, key, default=None):
            return self._data.get(key, default)

    def _follower(self, data):
        from tools.input_controller import MouseFollower
        obj = MouseFollower.__new__(MouseFollower)
        obj.settings_manager = self._Settings(data)
        return obj

    def test_disabled_reads_zero(self) -> None:
        f = self._follower({"mouse_bezier_hold_px": 0.0})
        self.assertEqual(f._bezier_hold()[0], 0.0)

    def test_exit_auto_widens(self) -> None:
        f = self._follower({"mouse_bezier_hold_px": 3.0, "mouse_bezier_hold_exit_px": 3.0})
        enter, exit_px, _ = f._bezier_hold()
        self.assertEqual(enter, 3.0)
        self.assertGreater(exit_px, enter, "退出带必须大于保持带，否则滞回区为空")

    def test_clamped(self) -> None:
        f = self._follower({"mouse_bezier_hold_px": 99.0, "mouse_bezier_hold_exit_px": 999.0,
                            "mouse_bezier_hold_max_speed": 9999.0})
        enter, exit_px, max_speed = f._bezier_hold()
        self.assertLessEqual(enter, 12.0)
        self.assertLessEqual(exit_px, 16.0)
        self.assertLessEqual(max_speed, 600.0)


if __name__ == "__main__":
    unittest.main()
