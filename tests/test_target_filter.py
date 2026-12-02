# -*- coding: utf-8 -*-
"""目标低通（D-050）测试：滤波数学、重置条件、以及两条跟随路径的接线。"""

from __future__ import annotations

import ctypes
import math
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


def bare_follower(settings: SettingsManager) -> MouseFollower:
    follower = MouseFollower.__new__(MouseFollower)
    follower.settings_manager = settings
    follower._filtered_target = None
    follower._filter_ts = 0.0
    return follower


class TargetFilterMathTest(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.manager = SettingsManager(os.path.join(self.tmp.name, "web_settings.json"))
        self.follower = bare_follower(self.manager)

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def test_disabled_passes_through(self) -> None:
        self.manager.save({"mouse_target_filter_ms": 0})
        self.assertEqual(self.follower._filter_target((640, 480)), (640, 480))
        self.assertIsNone(self.follower._filtered_target, "关闭时不应保留状态")

    def test_first_sample_passes_through(self) -> None:
        self.manager.save({"mouse_target_filter_ms": 80})
        self.assertEqual(self.follower._filter_target((100, 100)), (100, 100))
        self.assertEqual(self.follower._filtered_target, (100.0, 100.0))

    def test_moves_partway_without_overshoot(self) -> None:
        self.manager.save({"mouse_target_filter_ms": 80})
        self.follower._filter_target((0, 0))
        time.sleep(0.02)
        out = self.follower._filter_target((30, 0))
        self.assertGreater(out[0], 0, "应当朝目标前进")
        self.assertLess(out[0], 30, "一阶低通不该一步到位")
        self.assertEqual(out[1], 0)
        # 连续采样应单调逼近且不过冲
        prev = out[0]
        for _ in range(20):
            time.sleep(0.01)
            cur = self.follower._filter_target((30, 0))[0]
            self.assertGreaterEqual(cur, prev - 1, "不应回退")
            self.assertLessEqual(cur, 30, "不应过冲")
            prev = cur
        self.assertGreater(prev, 20, "0.2 s（≈2.5τ）内应收敛大半")

    def test_large_jump_snaps(self) -> None:
        self.manager.save({"mouse_target_filter_ms": 160})
        self.follower._filter_target((100, 100))
        time.sleep(0.02)
        jump = (100 + int(MouseFollower.TARGET_FILTER_RESET_PX) + 40, 100)
        self.assertEqual(self.follower._filter_target(jump), jump, "换目标要直接吸附")

    def test_stale_target_snaps(self) -> None:
        self.manager.save({"mouse_target_filter_ms": 160})
        self.follower._filter_target((100, 100))
        self.follower._filter_ts -= MouseFollower.TARGET_FILTER_RESET_S + 0.1
        self.assertEqual(self.follower._filter_target((140, 100)), (140, 100), "长时间停更后要吸附")

    def test_reset_clears_state(self) -> None:
        self.manager.save({"mouse_target_filter_ms": 80})
        self.follower._filter_target((10, 10))
        self.follower._reset_target_filter()
        self.assertIsNone(self.follower._filtered_target)
        self.assertEqual(self.follower._filter_target((500, 500)), (500, 500))

    def test_clamped_to_sane_range(self) -> None:
        self.manager.save({"mouse_target_filter_ms": -5})
        self.assertEqual(self.follower._target_filter_s(), 0.0)
        self.manager.save({"mouse_target_filter_ms": 9999})
        self.assertAlmostEqual(self.follower._target_filter_s(), 0.3, places=3)

    def test_motion_params_records_filter(self) -> None:
        self.manager.save({"mouse_target_filter_ms": 80})
        self.assertAlmostEqual(self.follower._motion_params()["target_filter_ms"], 80.0, places=1)
        self.manager.save({"mouse_target_filter_ms": 0})
        self.assertEqual(self.follower._motion_params()["target_filter_ms"], 0.0)


class TargetFilterWiringTest(unittest.TestCase):
    """确认只有拟人链路会走低通；即时跟随保持原来的一步到位。"""

    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.path = os.path.join(self.tmp.name, "web_settings.json")
        self.settings = SettingsManager(self.path)
        self.settings.save({
            "mouse_control_enabled": True,
            "mouse_target_filter_ms": 80,
        })
        self.follower = MouseFollower(self.settings)
        self.writes: list[tuple[int, int]] = []
        self.follower._write_cursor = self._fake_write  # type: ignore[method-assign]

        self.saved = {
            "GetClientRect": input_controller.u32.GetClientRect,
            "ClientToScreen": input_controller.u32.ClientToScreen,
            "IsWindow": input_controller.u32.IsWindow,
            "IsIconic": input_controller.u32.IsIconic,
            "GetAsyncKeyState": input_controller.u32.GetAsyncKeyState,
        }

        def fake_get_client_rect(hwnd, rect):
            value = ctypes.cast(rect, ctypes.POINTER(wintypes.RECT)).contents
            value.left, value.top, value.right, value.bottom = 0, 0, 1000, 800
            return 1

        def fake_client_to_screen(hwnd, point):
            value = ctypes.cast(point, ctypes.POINTER(wintypes.POINT)).contents
            value.x += 100
            value.y += 50
            return 1

        input_controller.u32.GetClientRect = fake_get_client_rect
        input_controller.u32.ClientToScreen = fake_client_to_screen
        input_controller.u32.IsWindow = lambda hwnd: 1
        input_controller.u32.IsIconic = lambda hwnd: 0
        input_controller.u32.GetAsyncKeyState = lambda vk: 0

    def tearDown(self) -> None:
        for name, func in self.saved.items():
            setattr(input_controller.u32, name, func)
        self.follower.on_game_ended()
        self.tmp.cleanup()

    def _fake_write(self, x: int, y: int) -> bool:
        self.writes.append((x, y))
        return True

    def test_instant_path_skips_filter(self) -> None:
        self.settings.save({"mouse_humanized_enabled": False})
        self.follower.reset_for_new_game()
        self.assertTrue(self.follower.update_position(123, 500.0, 400.0, 1000, 800))
        self.assertEqual(self.writes[-1], (600, 450), "即时跟随不该被低通拖慢")

    def test_humanized_path_uses_filter(self) -> None:
        self.settings.save({"mouse_humanized_enabled": True})
        self.follower.reset_for_new_game()
        calls: list[tuple[int, int]] = []
        original = self.follower._filter_target

        def spy(target):
            calls.append(target)
            return original(target)

        self.follower._filter_target = spy  # type: ignore[method-assign]
        self.assertTrue(self.follower.update_position(123, 500.0, 400.0, 1000, 800))
        self.assertEqual(calls, [(600, 450)], "拟人链路必须先过目标低通")
        self.assertEqual(self.follower.last_target_screen, (600, 450), "首个样本原样通过")


if __name__ == "__main__":
    unittest.main()
