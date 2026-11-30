# -*- coding: utf-8 -*-
"""模拟 Win32 的 MouseFollower 安全测试；不会写入真实指针。"""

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

from tools import input_controller
from tools.input_controller import MouseFollower, SettingsManager
from tools.motion_backends import _load_abcurves


class FakeMouseIntegrationTests(unittest.TestCase):
    def setUp(self) -> None:
        self.settings_path = os.path.join(tempfile.gettempdir(), f"web_settings_motion_{os.getpid()}.json")
        if os.path.exists(self.settings_path):
            os.remove(self.settings_path)
        self.settings = SettingsManager(self.settings_path)
        self.settings.save({"mouse_control_enabled": True, "mouse_humanized_enabled": True})
        self.follower = MouseFollower(self.settings)

        self.pointer = (100.0, 100.0)
        self.writes: list[tuple[int, int]] = []
        self.follower._write_cursor = self._fake_write_cursor  # type: ignore[method-assign]

        def fake_get_cursor_pos(point):
            fake_point = ctypes.cast(point, ctypes.POINTER(wintypes.POINT)).contents
            fake_point.x = int(round(self.pointer[0]))
            fake_point.y = int(round(self.pointer[1]))
            return 1

        self.original_get_cursor_pos = input_controller.u32.GetCursorPos
        input_controller.u32.GetCursorPos = fake_get_cursor_pos
        self.original_key_state = input_controller.u32.GetAsyncKeyState
        input_controller.u32.GetAsyncKeyState = lambda vk: 0

    def tearDown(self) -> None:
        input_controller.u32.GetCursorPos = self.original_get_cursor_pos
        input_controller.u32.GetAsyncKeyState = self.original_key_state
        self.follower.on_game_ended()
        if os.path.exists(self.settings_path):
            os.remove(self.settings_path)

    def _fake_write_cursor(self, x: int, y: int) -> None:
        self.pointer = (float(x), float(y))
        self.writes.append((x, y))

    def wait_until(self, condition, timeout: float = 3.0) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if condition():
                return
            time.sleep(0.005)
        self.fail("等待条件超时")

    def submit_target(self, target=(400, 260)) -> None:
        self.follower.reset_for_new_game()
        self.follower.pending_target = target
        with self.follower.condition:
            self.follower.condition.notify_all()

    def test_each_backend_moves_and_ends_without_real_output(self) -> None:
        try:
            _load_abcurves()
            abc_available = True
        except ImportError:
            abc_available = False
        for backend in ("damped", "bezier", "abcurves"):
            with self.subTest(backend=backend):
                self.writes.clear()
                self.pointer = (100.0, 100.0)
                self.settings.save({"mouse_motion_backend": backend})
                self.submit_target()
                self.wait_until(lambda: self.pointer == (400.0, 260.0), timeout=5.0)
                status = self.follower.get_motion_status()
                if backend == "abcurves" and not abc_available:
                    self.assertEqual(status["active"], "damped")
                    self.assertIsNotNone(status["error"])
                else:
                    self.assertEqual(status["active"], backend)
                    self.assertIsNone(status["error"])
                self.follower.on_game_ended()
                count = len(self.writes)
                time.sleep(0.05)
                self.assertEqual(len(self.writes), count, f"{backend} 结束后仍有残留输出")

    def test_f7_interrupt_stops_pending_motion(self) -> None:
        self.settings.save({"mouse_motion_backend": "bezier"})
        self.submit_target()
        self.wait_until(lambda: len(self.writes) >= 1)

        def f7_down(vk):
            return 0x8000 if vk == 0x76 else 0

        input_controller.u32.GetAsyncKeyState = f7_down
        self.wait_until(lambda: self.follower.interrupted)
        count = len(self.writes)
        time.sleep(0.08)
        self.assertEqual(len(self.writes), count)
        self.assertTrue(self.follower.get_motion_status()["error"] is None)

    def test_f7_second_press_resumes_current_game(self) -> None:
        self.settings.save({"mouse_motion_backend": "damped"})
        key_down = {"value": False}
        input_controller.u32.GetAsyncKeyState = lambda vk: 0x8000 if key_down["value"] and vk == 0x76 else 0
        self.submit_target()
        self.wait_until(lambda: len(self.writes) >= 1)

        key_down["value"] = True
        self.wait_until(lambda: self.follower.interrupted)
        stopped_count = len(self.writes)
        time.sleep(0.08)
        self.assertEqual(len(self.writes), stopped_count)
        self.assertTrue(self.follower.interrupted, "持续按住 F7 不应自动恢复")

        key_down["value"] = False
        self.wait_until(lambda: not self.follower._interrupt_hotkey_down)
        key_down["value"] = True
        self.wait_until(lambda: not self.follower.interrupted)
        with self.follower.condition:
            self.follower.pending_target = (400, 260)
            self.follower.condition.notify_all()
        self.wait_until(lambda: self.pointer == (400.0, 260.0))
        resumed_count = len(self.writes)
        time.sleep(0.08)
        self.assertEqual(len(self.writes), resumed_count)
        self.assertFalse(self.follower.interrupted, "恢复后持续按住 F7 不应再次暂停")

        key_down["value"] = False

    def test_new_game_automatically_resumes_after_f7(self) -> None:
        self.settings.save({"mouse_motion_backend": "damped"})
        key_down = {"value": False}
        input_controller.u32.GetAsyncKeyState = lambda vk: 0x8000 if key_down["value"] and vk == 0x76 else 0
        self.submit_target()
        self.wait_until(lambda: len(self.writes) >= 1)

        key_down["value"] = True
        self.wait_until(lambda: self.follower.interrupted)
        key_down["value"] = False
        self.wait_until(lambda: not self.follower._interrupt_hotkey_down)
        stopped_count = len(self.writes)

        # 第一局结束只释放控制；第二局开始必须无需再按 F7 就自动恢复。
        self.follower.on_game_ended()
        self.assertFalse(self.follower.interrupted)
        self.assertFalse(self.follower.is_active)
        time.sleep(0.05)
        self.assertEqual(len(self.writes), stopped_count)

        self.submit_target()
        self.assertFalse(self.follower.interrupted)
        self.assertTrue(self.follower.is_active)
        self.wait_until(lambda: self.pointer == (400.0, 260.0))

    def test_game_end_cancels_pending_motion(self) -> None:
        self.settings.save({"mouse_motion_backend": "bezier"})
        self.submit_target()
        self.wait_until(lambda: len(self.writes) >= 1)
        self.follower.on_game_ended()
        count = len(self.writes)
        time.sleep(0.08)
        self.assertEqual(len(self.writes), count)
        self.assertFalse(self.follower.is_active)

    def test_optional_backend_failure_falls_back_to_damped(self) -> None:
        class BrokenABCurves:
            def __init__(self, *args, **kwargs):
                raise ImportError("模拟可选依赖缺失")

        original = input_controller.ABCurvesMotion
        input_controller.ABCurvesMotion = BrokenABCurves
        self.follower.motion_cache.clear()
        try:
            self.pointer = (20.0, 30.0)
            self.settings.save({"mouse_motion_backend": "abcurves"})
            self.submit_target()
            self.wait_until(lambda: self.follower.get_motion_status()["error"] is not None, timeout=3.0)
            with self.follower.condition:
                self.follower.pending_target = (400, 260)
                self.follower.condition.notify_all()
            self.wait_until(lambda: self.pointer == (400.0, 260.0), timeout=3.0)
            status = self.follower.get_motion_status()
            self.assertEqual(status["selected"], "abcurves")
            self.assertEqual(status["active"], "damped")
            self.assertIn("ImportError", status["error"])
            self.assertIn("模拟可选依赖缺失", status["error"])
        finally:
            input_controller.ABCurvesMotion = original

    def test_disabled_humanized_mode_keeps_instant_path(self) -> None:
        def fake_get_client_rect(hwnd, rect):
            value = ctypes.cast(rect, ctypes.POINTER(wintypes.RECT)).contents
            value.left, value.top, value.right, value.bottom = 0, 0, 1000, 800
            return 1

        def fake_client_to_screen(hwnd, point):
            value = ctypes.cast(point, ctypes.POINTER(wintypes.POINT)).contents
            value.x += 100
            value.y += 50
            return 1

        original_rect = input_controller.u32.GetClientRect
        original_convert = input_controller.u32.ClientToScreen
        original_is_window = input_controller.u32.IsWindow
        original_is_iconic = input_controller.u32.IsIconic
        input_controller.u32.GetClientRect = fake_get_client_rect
        input_controller.u32.ClientToScreen = fake_client_to_screen
        input_controller.u32.IsWindow = lambda hwnd: 1
        input_controller.u32.IsIconic = lambda hwnd: 0
        try:
            self.settings.save({"mouse_humanized_enabled": False})
            self.follower.reset_for_new_game()
            self.assertTrue(self.follower.update_position(123, 500.0, 400.0, 1000, 800))
            self.assertEqual(self.writes[-1], (600, 450))
            self.assertEqual(self.pointer, (600.0, 450.0))
        finally:
            input_controller.u32.GetClientRect = original_rect
            input_controller.u32.ClientToScreen = original_convert
            input_controller.u32.IsWindow = original_is_window
            input_controller.u32.IsIconic = original_is_iconic


if __name__ == "__main__":
    unittest.main()
