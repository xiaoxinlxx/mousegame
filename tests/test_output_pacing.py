# -*- coding: utf-8 -*-
"""D-035：输出节拍（120→250 Hz）与停—动节奏（PauseSchedule）的在线接入测试。

不写真实指针：与 `test_mouse_follower_safety` 同样的做法——替换
`GetCursorPos` / `_write_cursor` / `GetAsyncKeyState`。

三条断言各自的口径：
1. 节拍映射：设置 → 周期必须精确，越界要夹取，脏值退回默认（250）。
2. 停顿门：调度器在整个会话上推进时，冻结占比应≈λ×中位时长；落后超过
   `max_err` 时必须不停（这是「追不上就先追，别装人」的硬约束）。
3. 实机节拍：同一个人为拉远的目标下，250 Hz 的 tick 次数应显著高于 120 Hz
   （相对比较，避免依赖机器绝对性能）。
"""

from __future__ import annotations

import ctypes
import os
import sys
import tempfile
import time
import unittest
from ctypes import wintypes

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from tools import input_controller  # noqa: E402
from tools import pause_schedule  # noqa: E402
from tools import track_rhythm  # noqa: E402
from tools.input_controller import MouseFollower, SettingsManager  # noqa: E402


class FakePointer:
    """最小 Win32 替身：记住指针位置与每次写入，用于离线驱动工作线程。"""

    def __init__(self) -> None:
        self.pointer = (100.0, 100.0)
        self.writes: list[tuple[int, int]] = []

    def install(self, follower: MouseFollower) -> None:
        follower._write_cursor = self._write  # type: ignore[method-assign]
        input_controller.u32.GetCursorPos = self._get_cursor_pos
        input_controller.u32.GetAsyncKeyState = lambda vk: 0

    def _write(self, x: int, y: int) -> None:
        self.pointer = (float(x), float(y))
        self.writes.append((x, y))

    def _get_cursor_pos(self, point):
        value = ctypes.cast(point, ctypes.POINTER(wintypes.POINT)).contents
        value.x = int(round(self.pointer[0]))
        value.y = int(round(self.pointer[1]))
        return 1


class SettingsCase(unittest.TestCase):
    def setUp(self) -> None:
        self.path = os.path.join(tempfile.gettempdir(), f"ws_pace_{os.getpid()}_{id(self)}.json")
        self.settings = SettingsManager(self.path)
        self.settings.save({"mouse_control_enabled": True, "mouse_humanized_enabled": True})
        self.fake = FakePointer()
        self._orig_get = input_controller.u32.GetCursorPos
        self._orig_key = input_controller.u32.GetAsyncKeyState
        self.follower = MouseFollower(self.settings)
        self.fake.install(self.follower)

    def tearDown(self) -> None:
        input_controller.u32.GetCursorPos = self._orig_get
        input_controller.u32.GetAsyncKeyState = self._orig_key
        self.follower.on_game_ended()
        if os.path.exists(self.path):
            os.remove(self.path)


class OutputPeriodTest(SettingsCase):
    def test_period_matches_setting(self) -> None:
        self.settings.save({"mouse_output_hz": 250})
        self.assertAlmostEqual(self.follower._output_period(), 0.004, places=9)
        self.settings.save({"mouse_output_hz": 120})
        self.assertAlmostEqual(self.follower._output_period(), 1.0 / 120.0, places=9)
        self.settings.save({"mouse_output_hz": 60})
        self.assertAlmostEqual(self.follower._output_period(), 1.0 / 60.0, places=9)

    def test_out_of_range_is_clamped(self) -> None:
        self.settings.save({"mouse_output_hz": 1000})
        self.assertAlmostEqual(self.follower._output_hz(), input_controller.MAX_OUTPUT_HZ)
        self.settings.save({"mouse_output_hz": 1})
        self.assertAlmostEqual(self.follower._output_hz(), input_controller.MIN_OUTPUT_HZ)

    def test_garbage_falls_back_to_default(self) -> None:
        self.settings.save({"mouse_output_hz": "fast"})
        self.assertAlmostEqual(self.follower._output_hz(), input_controller.DEFAULT_OUTPUT_HZ)


class PauseGateTest(SettingsCase):
    def test_shared_schedule_class(self) -> None:
        # 离线工具与在线链路必须是同一个调度器，否则两边的「1.5 次/秒」不是一回事。
        self.assertIs(track_rhythm.PauseSchedule, pause_schedule.PauseSchedule)

    def test_frozen_share_matches_lambda_times_duration(self) -> None:
        """λ=2/s、固定 60 ms → 冻结占比 ≈ dur/(间隔+dur)，且每段必须是整段而不是单个 tick。

        分两段测，因为「占比」本身是个随机量：
        1. `PauseSchedule` 直接给定种子 → 确定值。更新过程的理论占比是
           0.06/(0.5+0.06)=0.107，种子 2026 的 20 s 样本是 0.133（44 次停顿）。
        2. 在线门（真机用 `seed=None`，每局节奏不同才像人）只断言「确实会冻结、
           每段是整段、占比落在合理带宽」——原来用 ±0.03 卡 0.12，本机 8 次跑
           3 次翻车（单次 20 s 只有 ~40 次停顿，样本占比 0.07–0.15 都正常）。
        """
        self.settings.save({"mouse_pause_enabled": True, "mouse_pause_rate_hz": 2.0,
                            "mouse_pause_ms": 60.0, "mouse_pause_sigma": 0.0,
                            "mouse_pause_max_err_px": 1e6})
        tick = 0.004

        # --- 1) 调度器：固定种子，结果确定
        plan = pause_schedule.PauseSchedule(rate_hz=2.0, p50_s=0.06, sigma=0.0, seed=2026)
        frozen = 0
        runs: list[int] = []
        run = 0
        for i in range(int(20.0 / tick)):
            once = plan(i * tick, None)
            frozen += int(once)
            if once:
                run += 1
            elif run:
                runs.append(run)
                run = 0
        share = frozen * tick / 20.0
        self.assertAlmostEqual(share, 0.133, delta=0.005, msg=f"调度器冻结占比 {share:.3f}")
        self.assertEqual(plan.count, 44)
        # 每段至少 60 ms / 4 ms = 15 tick（首末各允许 1 tick 的边界误差）
        self.assertGreaterEqual(min(runs), 14)

        # --- 2) 在线门：走真实链路（种子由 OS 熵决定），只要求性质成立
        motion = _stub_motion()
        t0 = time.perf_counter()
        frozen = 0
        runs = []
        run = 0
        for i in range(int(20.0 / tick)):
            once = self.follower._pause_gate(t0 + i * tick, motion)
            frozen += int(once)
            if once:
                run += 1
            elif run:
                runs.append(run)
                run = 0
        share = frozen * tick / 20.0
        self.assertTrue(runs, "20 秒内一次都没停，说明门根本没生效")
        self.assertGreaterEqual(min(runs), 14, "每个冻结段都该是整段（≥15 tick）")
        # 宽带宽：单次样本的标准差约 2%，0.05–0.20 是 5σ 以上
        self.assertGreater(share, 0.05, f"冻结占比 {share:.3f} 偏低")
        self.assertLess(share, 0.20, f"冻结占比 {share:.3f} 偏高")

    def test_no_pause_while_far_behind(self) -> None:
        """落后 200 px 时不许停：那是主动放弃跟随，不是「拟人」。"""
        self.settings.save({"mouse_pause_enabled": True, "mouse_pause_rate_hz": 2.0,
                            "mouse_pause_ms": 60.0, "mouse_pause_max_err_px": 25.0})
        far = _stub_motion(target=(500.0, 500.0))
        near = _stub_motion(target=(102.0, 100.0))
        t0 = time.perf_counter()
        far_hits = sum(bool(self.follower._pause_gate(t0 + i * 0.004, far)) for i in range(500))
        self.assertEqual(far_hits, 0)
        # 同一时刻换成「跟上了」的位置，立刻能停（说明门限是唯一原因）
        near_hits = sum(bool(self.follower._pause_gate(t0 + (500 + i) * 0.004, near)) for i in range(500))
        self.assertGreater(near_hits, 20)

    def test_disabled_never_freezes(self) -> None:
        self.settings.save({"mouse_pause_enabled": False, "mouse_pause_max_err_px": 1e6})
        motion = _stub_motion()
        t0 = time.perf_counter()
        self.assertFalse(any(self.follower._pause_gate(t0 + i * 0.004, motion) for i in range(500)))


class LoopRateTest(SettingsCase):
    def test_250hz_ticks_are_about_twice_120hz(self) -> None:
        """相对比较：同一机器上 250 Hz 的 tick 次数应显著高于 120 Hz。"""

        def count_ticks(hz: float, seconds: float = 0.4) -> int:
            self.settings.save({"mouse_output_hz": hz, "mouse_pause_enabled": False,
                                "mouse_motion_backend": "bezier"})
            hits = {"n": 0}
            original = self.follower._pause_gate

            def probe(now, motion):
                hits["n"] += 1
                return False          # 恒不停顿，纯测节拍

            self.follower._pause_gate = probe  # type: ignore[method-assign]
            try:
                self.fake.pointer = (60.0, 60.0)
                self.follower.reset_for_new_game()
                # 目标放在 2000 px 外：0.4 s 内不会到达，后端一直在走
                with self.follower.condition:
                    self.follower.pending_target = (2060, 60)
                    self.follower.condition.notify_all()
                time.sleep(seconds)
            finally:
                self.follower.on_game_ended()
                self.follower._pause_gate = original  # type: ignore[method-assign]
            return hits["n"]

        ticks_120 = count_ticks(120.0)
        ticks_250 = count_ticks(250.0)
        self.assertGreater(ticks_120, 20, "120 Hz 侧 tick 太少，环境可能卡住了")
        ratio = ticks_250 / max(ticks_120, 1)
        self.assertGreater(ratio, 1.4, f"250 Hz 没有明显更快：{ticks_250} vs {ticks_120}")


def _stub_motion(target=(102.0, 100.0), x: float = 100.0, y: float = 100.0):
    """最小运动对象：`_pause_gate` 只用 target / x / y 三个字段。"""

    class _Motion:
        pass

    m = _Motion()
    m.target = target
    m.x, m.y = x, y
    return m


class MotionParamsTelemetryTest(SettingsCase):
    """D-041：会话日志里的 `motion.motion_params` 必须能看出节拍与停顿的真实配置。

    背景：250 Hz 与停—动节奏都是「只影响手感、不影响 stage_ms」的改动，
    离线耗时对比看不出来。唯一的判据是日志里这两个字段，所以必须锁死。
    """

    def _stub_window(self):
        """把窗口相关 Win32 调用换成常量；返回恢复函数。"""
        originals = (input_controller.u32.GetClientRect, input_controller.u32.ClientToScreen,
                     input_controller.u32.IsWindow, input_controller.u32.IsIconic)

        def fake_rect(hwnd, rect):
            value = ctypes.cast(rect, ctypes.POINTER(wintypes.RECT)).contents
            value.left, value.top, value.right, value.bottom = 0, 0, 1000, 800
            return 1

        def fake_convert(hwnd, point):
            value = ctypes.cast(point, ctypes.POINTER(wintypes.POINT)).contents
            value.x += 100
            value.y += 50
            return 1

        input_controller.u32.GetClientRect = fake_rect
        input_controller.u32.ClientToScreen = fake_convert
        input_controller.u32.IsWindow = lambda hwnd: 1
        input_controller.u32.IsIconic = lambda hwnd: 0

        def restore():
            (input_controller.u32.GetClientRect, input_controller.u32.ClientToScreen,
             input_controller.u32.IsWindow, input_controller.u32.IsIconic) = originals

        return restore

    def test_snapshot_has_pacing_keys(self) -> None:
        snap = self.follower._motion_params()
        self.assertIn("output_hz", snap)
        self.assertAlmostEqual(snap["output_hz"], input_controller.DEFAULT_OUTPUT_HZ, places=3)
        self.assertIn("pause", snap)
        for key in ("enabled", "rate_hz", "p50_ms", "sigma", "max_err_px"):
            self.assertIn(key, snap["pause"])

    def test_snapshot_follows_settings(self) -> None:
        self.settings.save({"mouse_output_hz": 120, "mouse_pause_enabled": False,
                            "mouse_pause_rate_hz": 1.5, "mouse_pause_ms": 80.0,
                            "mouse_pause_max_err_px": 12.0})
        snap = self.follower._motion_params()
        self.assertAlmostEqual(snap["output_hz"], 120.0, places=3)
        self.assertFalse(snap["pause"]["enabled"])
        self.assertAlmostEqual(snap["pause"]["rate_hz"], 1.5, places=3)
        self.assertAlmostEqual(snap["pause"]["p50_ms"], 80.0, places=3)
        self.assertAlmostEqual(snap["pause"]["max_err_px"], 12.0, places=3)

    def test_update_position_records_params(self) -> None:
        """端到端：真正提交目标的那一帧，telemetry 记录里必须带非空参数。"""
        restore = self._stub_window()
        try:
            self.follower.reset_for_new_game()
            self.follower.telemetry.begin_frame(100.0)
            self.assertTrue(self.follower.update_position(123, 500.0, 400.0, 1000, 800))
            rec = self.follower.telemetry.close_frame()
        finally:
            restore()

        self.assertIsNotNone(rec)
        self.assertIsNotNone(rec["target_submit_ts"])
        params = rec["motion_params"]
        self.assertTrue(params, "提交目标的帧不应是空参数")
        self.assertAlmostEqual(params["output_hz"], input_controller.DEFAULT_OUTPUT_HZ, places=3)
        self.assertTrue(params["pause"]["enabled"])
        # 与 `_motion_params()` 同源：字段集合必须一致，避免两处漂移。
        self.assertEqual(set(params), set(self.follower._motion_params()))


if __name__ == "__main__":
    unittest.main()
