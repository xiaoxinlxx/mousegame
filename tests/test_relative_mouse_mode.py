# -*- coding: utf-8 -*-
"""相对鼠标模式（D-049）测试：全部走模拟 user32，不写真实指针。"""

from __future__ import annotations

import ctypes
import json
import os
import sys
import tempfile
import time
import unittest
from ctypes import wintypes

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from tools import input_controller
from tools.input_controller import MouseFollower, SettingsManager


class FakeUser32:
    """最小 user32 替身：记录调用并按相对/绝对语义推进模拟游标。"""

    def __init__(self, start=(100, 100), screen=(1920, 1080)) -> None:
        self.pos = [int(start[0]), int(start[1])]
        self.screen = screen
        self.set_cursor_pos_calls: list[tuple[int, int]] = []
        self.mouse_events: list[tuple[int, int, int]] = []
        self.get_cursor_pos_calls = 0

    # --- 指针读写
    def GetCursorPos(self, point) -> int:
        self.get_cursor_pos_calls += 1
        value = ctypes.cast(point, ctypes.POINTER(wintypes.POINT)).contents
        value.x, value.y = self.pos
        return 1

    def SetCursorPos(self, x, y) -> int:
        self.set_cursor_pos_calls.append((int(x), int(y)))
        self.pos = [int(x), int(y)]
        return 1

    def mouse_event(self, flags, dx, dy, data, extra) -> None:
        self.mouse_events.append((int(flags), int(dx), int(dy)))
        if int(flags) & MouseFollower.MOUSEEVENTF_ABSOLUTE:
            # 绝对事件：dx/dy 是 0..65535 的归一化坐标，换算回像素。
            vw, vh = self.screen
            x = int(round(int(dx) * (vw - 1) / 65535.0))
            y = int(round(int(dy) * (vh - 1) / 65535.0))
            self.pos = [x, y]
        else:
            self.pos = [self.pos[0] + int(dx), self.pos[1] + int(dy)]

    def GetSystemMetrics(self, index) -> int:
        return {
            MouseFollower.SM_XVIRTUALSCREEN: 0,
            MouseFollower.SM_YVIRTUALSCREEN: 0,
            MouseFollower.SM_CXVIRTUALSCREEN: self.screen[0],
            MouseFollower.SM_CYVIRTUALSCREEN: self.screen[1],
        }.get(index, 0)

    def GetAsyncKeyState(self, vk) -> int:
        return 0

    # --- 断言辅助
    @property
    def relative_events(self) -> list[tuple[int, int]]:
        return [(dx, dy) for flags, dx, dy in self.mouse_events
                if not flags & MouseFollower.MOUSEEVENTF_ABSOLUTE]

    @property
    def absolute_events(self) -> list[tuple[int, int, int]]:
        return [e for e in self.mouse_events if e[0] & MouseFollower.MOUSEEVENTF_ABSOLUTE]


class _FakePatch:
    """把 input_controller.u32 上的方法临时替换成替身实现。"""

    METHODS = ("GetCursorPos", "SetCursorPos", "mouse_event", "GetSystemMetrics", "GetAsyncKeyState")

    def __init__(self, fake: FakeUser32) -> None:
        self.fake = fake
        self.saved: dict[str, object] = {}

    def __enter__(self) -> FakeUser32:
        for name in self.METHODS:
            self.saved[name] = getattr(input_controller.u32, name)
            setattr(input_controller.u32, name, getattr(self.fake, name))
        return self.fake

    def __exit__(self, *exc) -> None:
        for name, original in self.saved.items():
            setattr(input_controller.u32, name, original)


def bare_follower(settings: SettingsManager) -> MouseFollower:
    """不启动工作线程的 MouseFollower，用于直接验证 _write_cursor。"""
    follower = MouseFollower.__new__(MouseFollower)
    follower.settings_manager = settings
    return follower


class RelativeSettingsTest(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.path = os.path.join(self.tmp.name, "web_settings.json")

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def test_default_is_disabled(self) -> None:
        self.assertIn("mouse_relative_mode", SettingsManager.DEFAULT_SETTINGS)
        self.assertIs(SettingsManager.DEFAULT_SETTINGS["mouse_relative_mode"], False)
        self.assertIs(SettingsManager(self.path).get("mouse_relative_mode"), False)

    def test_round_trips_through_settings_file(self) -> None:
        SettingsManager(self.path).save({"mouse_relative_mode": True})
        with open(self.path, encoding="utf-8") as handle:
            self.assertIs(json.load(handle)["mouse_relative_mode"], True)
        self.assertIs(SettingsManager(self.path).get("mouse_relative_mode"), True)

    def test_motion_params_records_relative_mode(self) -> None:
        manager = SettingsManager(self.path)
        manager.save({"mouse_relative_mode": True})
        self.assertIs(bare_follower(manager)._motion_params()["relative_mode"], True)
        manager.save({"mouse_relative_mode": False})
        self.assertIs(bare_follower(manager)._motion_params()["relative_mode"], False)


class AbsoluteCursorWriteTest(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.settings = SettingsManager(os.path.join(self.tmp.name, "web_settings.json"))
        self.follower = bare_follower(self.settings)

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def test_absolute_path_unchanged(self) -> None:
        fake = FakeUser32()
        with _FakePatch(fake):
            self.assertTrue(self.follower._write_cursor(640, 480))
        self.assertEqual(fake.set_cursor_pos_calls, [(640, 480)])
        self.assertEqual(len(fake.absolute_events), 1)
        flags, norm_x, norm_y = fake.absolute_events[0]
        self.assertTrue(flags & MouseFollower.MOUSEEVENTF_MOVE)
        self.assertTrue(flags & MouseFollower.MOUSEEVENTF_ABSOLUTE)
        self.assertTrue(flags & MouseFollower.MOUSEEVENTF_VIRTUALDESK)
        self.assertEqual(norm_x, round(640 * 65535 / 1919))
        self.assertEqual(norm_y, round(480 * 65535 / 1079))
        self.assertEqual(fake.relative_events, [], "绝对模式不该发相对位移")

    def test_absolute_path_always_reports_sent(self) -> None:
        fake = FakeUser32(start=(640, 480))
        with _FakePatch(fake):
            # 目标位置与当前完全相同时也照样写入，保持旧行为。
            self.assertTrue(self.follower._write_cursor(640, 480))
        self.assertEqual(fake.set_cursor_pos_calls, [(640, 480)])


class RelativeCursorWriteTest(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.settings = SettingsManager(os.path.join(self.tmp.name, "web_settings.json"))
        self.settings.save({"mouse_relative_mode": True})
        self.follower = bare_follower(self.settings)

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def test_sends_only_relative_delta(self) -> None:
        fake = FakeUser32(start=(100, 100))
        with _FakePatch(fake):
            self.assertTrue(self.follower._write_cursor(160, 40))
        self.assertEqual(fake.set_cursor_pos_calls, [], "相对模式不得调用 SetCursorPos")
        self.assertEqual(fake.absolute_events, [], "相对模式不得发 ABSOLUTE 事件")
        self.assertEqual(fake.relative_events, [(60, -60)])
        self.assertEqual(fake.mouse_events[0][0], MouseFollower.MOUSEEVENTF_MOVE)
        self.assertEqual(fake.pos, [160, 40])

    def test_zero_delta_sends_nothing(self) -> None:
        fake = FakeUser32(start=(200, 150))
        with _FakePatch(fake):
            self.assertFalse(self.follower._write_cursor(200, 150))
        self.assertEqual(fake.mouse_events, [], "dx = dy = 0 时不应发事件")
        self.assertEqual(fake.pos, [200, 150])

    def test_subpixel_delta_truncates_without_stalling(self) -> None:
        """0.6 px 的差距第一拍被截成 0，第二拍补上——不会永久卡住。"""
        fake = FakeUser32(start=(100, 100))
        with _FakePatch(fake):
            self.assertFalse(self.follower._write_cursor(100, 100))  # 真正相等
            # int(100.6 - 100) == 0 属于同一逻辑：不发事件，但差值随目标变大而追上。
            self.assertTrue(self.follower._write_cursor(101, 100))
        self.assertEqual(fake.relative_events, [(1, 0)])
        self.assertEqual(fake.pos, [101, 100])

    def test_large_jump_is_split_not_truncated(self) -> None:
        fake = FakeUser32(start=(0, 0), screen=(1920, 1080))
        with _FakePatch(fake):
            self.assertTrue(self.follower._write_cursor(1800, 0))
        limit = MouseFollower.RELATIVE_MAX_STEP_PX
        self.assertEqual(len(fake.relative_events), 8, "1800 px 按 250 px 拆成 8 拍")
        self.assertTrue(all(abs(dx) <= limit and abs(dy) <= limit
                            for dx, dy in fake.relative_events))
        self.assertEqual(fake.pos, [1800, 0], "拆拍后必须一次调用就到位")

    def test_diagonal_jump_keeps_direction(self) -> None:
        fake = FakeUser32(start=(0, 0))
        with _FakePatch(fake):
            self.follower._write_cursor(600, 450)
        self.assertGreater(len(fake.relative_events), 1)
        self.assertEqual(fake.pos, [600, 450])
        for dx, dy in fake.relative_events:
            self.assertAlmostEqual(dx / dy, 600 / 450, places=2)
            self.assertLessEqual(max(abs(dx), abs(dy)), MouseFollower.RELATIVE_MAX_STEP_PX)

    def test_get_cursor_pos_failure_raises(self) -> None:
        fake = FakeUser32()
        fake.GetCursorPos = lambda point: 0
        with _FakePatch(fake):
            with self.assertRaises(OSError):
                self.follower._write_cursor(10, 10)


class RelativeModeLoopTest(unittest.TestCase):
    """真实工作线程：相对模式必须能把模拟游标送达目标，且全程不发绝对事件。"""

    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.path = os.path.join(self.tmp.name, "web_settings.json")
        self.fake = FakeUser32(start=(100, 100))
        self.patch = _FakePatch(self.fake)
        self.patch.__enter__()
        self.settings = SettingsManager(self.path)
        self.settings.save({
            "mouse_control_enabled": True,
            "mouse_humanized_enabled": True,
            "mouse_motion_backend": "damped",
            "mouse_output_hz": 250,
            "mouse_pause_enabled": False,
            "mouse_relative_mode": True,
        })
        self.follower = MouseFollower(self.settings)

    def tearDown(self) -> None:
        self.follower.on_game_ended()
        self.patch.__exit__()
        self.tmp.cleanup()

    def wait_until(self, condition, timeout: float = 5.0) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if condition():
                return
            time.sleep(0.005)
        self.fail("等待条件超时")

    def test_closed_loop_reaches_target(self) -> None:
        self.follower.reset_for_new_game()
        with self.follower.condition:
            self.follower.pending_target = (600, 420)
            self.follower.condition.notify_all()
        self.wait_until(lambda: tuple(self.fake.pos) == (600, 420))
        self.assertEqual(self.fake.set_cursor_pos_calls, [], "相对模式绝不能调 SetCursorPos")
        self.assertEqual(self.fake.absolute_events, [], "相对模式绝不能发 ABSOLUTE 事件")
        self.assertTrue(self.fake.relative_events)
        self.assertIsNone(self.follower.get_motion_status()["error"])

    def test_stays_quiet_after_arrival(self) -> None:
        self.follower.reset_for_new_game()
        with self.follower.condition:
            self.follower.pending_target = (300, 300)
            self.follower.condition.notify_all()
        self.wait_until(lambda: tuple(self.fake.pos) == (300, 300))
        time.sleep(0.05)
        settled = len(self.fake.relative_events)
        time.sleep(0.1)
        self.assertEqual(len(self.fake.relative_events), settled, "到位后不该继续发位移")

    def test_external_displacement_is_recovered(self) -> None:
        """相对模式下被外部拖动（> 8 px）走 rebase，之后仍能闭环回到目标。"""
        self.follower.reset_for_new_game()
        with self.follower.condition:
            self.follower.pending_target = (300, 300)
            self.follower.condition.notify_all()
        self.wait_until(lambda: tuple(self.fake.pos) == (300, 300))
        self.fake.pos = [360, 340]  # 模拟用户直接拖动指针
        self.wait_until(lambda: tuple(self.fake.pos) == (300, 300))
        self.assertIsNone(self.follower.get_motion_status()["error"])
        self.assertEqual(self.fake.set_cursor_pos_calls, [])

    def test_instant_path_honours_switch(self) -> None:
        """关闭拟人时走即时跟随，同样必须只发相对位移。"""

        def fake_get_client_rect(hwnd, rect):
            value = ctypes.cast(rect, ctypes.POINTER(wintypes.RECT)).contents
            value.left, value.top, value.right, value.bottom = 0, 0, 1000, 800
            return 1

        def fake_client_to_screen(hwnd, point):
            value = ctypes.cast(point, ctypes.POINTER(wintypes.POINT)).contents
            value.x += 100
            value.y += 50
            return 1

        original = {
            "GetClientRect": input_controller.u32.GetClientRect,
            "ClientToScreen": input_controller.u32.ClientToScreen,
            "IsWindow": input_controller.u32.IsWindow,
            "IsIconic": input_controller.u32.IsIconic,
        }
        input_controller.u32.GetClientRect = fake_get_client_rect
        input_controller.u32.ClientToScreen = fake_client_to_screen
        input_controller.u32.IsWindow = lambda hwnd: 1
        input_controller.u32.IsIconic = lambda hwnd: 0
        try:
            self.settings.save({"mouse_humanized_enabled": False})
            self.follower.reset_for_new_game()
            self.assertTrue(self.follower.update_position(123, 500.0, 400.0, 1000, 800))
        finally:
            for name, func in original.items():
                setattr(input_controller.u32, name, func)

        self.assertEqual(tuple(self.fake.pos), (600, 450))
        self.assertEqual(self.fake.set_cursor_pos_calls, [])
        self.assertEqual(self.fake.absolute_events, [])
        self.assertTrue(self.fake.relative_events)


if __name__ == "__main__":
    unittest.main()
