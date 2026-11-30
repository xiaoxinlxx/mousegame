# -*- coding: utf-8 -*-
"""阶段 C/D：速度前馈、短时外推与会话时间线装载的离线回归。

全部为纯数学仿真：不依赖 Win32，不移动真实鼠标。
"""

from __future__ import annotations

import json
import math
import os
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.compare_motion_modes import load_motion_session_timeline, replay_backend
from tools.input_controller import HumanizedMotion


def _drive(feedforward: bool, lead_s: float = 0.06, seconds: float = 3.0,
           target_speed: float = 200.0, submit_hz: float = 30.0):
    """120 Hz 步进、按 submit_hz 提交匀速目标，返回 (时间, 光标, 目标)。"""
    motion = HumanizedMotion((400.0, 500.0))
    motion.configure_feedforward(feedforward, lead_s, False)
    dt = 1.0 / 120.0
    step_per_submit = int(round(120.0 / submit_hz))
    times, cursors, targets = [], [], []
    velocity = (target_speed, 0.0)
    for k in range(int(seconds * 120)):
        t = k * dt
        if k % step_per_submit == 0:
            point = (400.0 + target_speed * t, 500.0)
            motion.set_target_velocity(*velocity)
            motion.set_target(point)
            submitted = point
        motion.step(dt, 1.0)
        times.append(t)
        cursors.append((motion.x, motion.y))
        targets.append(submitted)
    return times, cursors, targets


def _mean_error(times, cursors, targets, skip_s=1.0):
    errors = [math.hypot(c[0] - g[0], c[1] - g[1])
              for t, c, g in zip(times, cursors, targets) if t >= skip_s]
    return sum(errors) / len(errors)


class FeedforwardTest(unittest.TestCase):
    def test_feedforward_reduces_constant_velocity_lag(self):
        t_off, c_off, g_off = _drive(False)
        t_on, c_on, g_on = _drive(True)
        off = _mean_error(t_off, c_off, g_off)
        on = _mean_error(t_on, c_on, g_on)
        self.assertGreater(off, 10.0, "旧行为应存在明显稳态滞后，否则本测试无意义")
        self.assertLess(on, off * 0.75, f"前馈应把匀速滞后降低至少 25%（off={off:.2f}, on={on:.2f}）")

    def test_feedforward_does_not_affect_static_target(self):
        motion = HumanizedMotion((100.0, 100.0))
        motion.configure_feedforward(True, 0.06, False)
        # 先给一个高速速度估计，再让目标静止：前馈必须随速度估计衰减而消失。
        motion.set_target_velocity(600.0, 0.0)
        target = (160.0, 100.0)
        motion.set_target(target)
        for _ in range(240):
            motion.step(1.0 / 120.0, 1.0)
        self.assertAlmostEqual(motion.x, target[0], delta=0.51)
        self.assertAlmostEqual(motion.y, target[1], delta=0.51)

    def test_no_overshoot_after_target_stops(self):
        motion = HumanizedMotion((0.0, 0.0))
        motion.configure_feedforward(True, 0.06, False)
        moved = (300.0, 0.0)
        motion.set_target_velocity(800.0, 0.0)
        for k in range(120):  # 1s 逼近移动目标
            motion.set_target((moved[0] + 800.0 * k / 120.0, 0.0))
            motion.set_target_velocity(800.0, 0.0)
            motion.step(1.0 / 120.0, 1.0)
        stop = (moved[0] + 800.0, 0.0)
        motion.set_target(stop)
        motion.set_target_velocity(0.0, 0.0)
        peak = -1e9
        for _ in range(360):
            motion.step(1.0 / 120.0, 1.0)
            peak = max(peak, motion.x)
        # 目标停止后允许极小惯性前冲，但不得越过目标 2px 以上。
        self.assertLess(peak - stop[0], 2.0)
        self.assertAlmostEqual(motion.x, stop[0], delta=0.51)


class CoastReplayTest(unittest.TestCase):
    def test_coast_keeps_motion_through_short_gap(self):
        times = [i / 30.0 for i in range(31)]
        targets = [(400.0 + 300.0 * t, 500.0) for t in times]
        gap = list(targets)
        for idx in (10, 11):
            gap[idx] = None  # 两帧识别丢失（约 67 ms），落在 80 ms 外推窗口内
        _, cur_no, _ = replay_backend("damped", times, gap, (400.0, 500.0), 1.0, coast_s=0.0)
        _, cur_coast, _ = replay_backend("damped", times, gap, (400.0, 500.0), 1.0, coast_s=0.08)
        # 缺口位于约 t=0.33–0.37 s，对应 tick ≈ 40–44。
        self.assertIsNone(cur_no[42], "关闭外推时该 tick 应无运动（目标丢失即丢弃 motion）")
        self.assertIsNotNone(cur_coast[42], "开启外推时缺口内应继续推进")
        # 外推必须有界：外推窗口内（tick 40–45）相对最后目标的位移不超过 24px + 一帧位移。
        last = targets[9]
        for idx in range(40, 46):
            c = cur_coast[idx]
            self.assertIsNotNone(c, f"外推窗口内 tick {idx} 应有连续输出")
            self.assertLess(math.hypot(c[0] - last[0], c[1] - last[1]), 24.0 + 12.0)
            self.assertGreater(c[0], cur_coast[idx - 1][0], "缺口期间应沿目标方向继续前进")


class SessionTimelineTest(unittest.TestCase):
    def test_loads_jsonl_target_timeline(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "s.jsonl"
            lines = [{"record_type": "session_header", "id": "unit"}]
            for idx in range(5):
                lines.append({
                    "frame_idx": idx,
                    "motion": {
                        "capture_ts": 100.0 + idx / 30.0,
                        "target_point": [500.0 + idx, 300.0] if idx != 3 else None,
                    },
                })
            path.write_text("\n".join(json.dumps(ln) for ln in lines), encoding="utf-8")
            times, targets, info = load_motion_session_timeline(path)
            self.assertEqual(info["id"] if "id" in info else info["video"], "unit")
            self.assertEqual(len(times), 5)
            self.assertAlmostEqual(times[0], 0.0, places=6)
            self.assertAlmostEqual(times[-1], 4 / 30.0, places=6)
            self.assertIsNone(targets[3])
            self.assertEqual(targets[0], (500.0, 300.0))


if __name__ == "__main__":
    unittest.main()
