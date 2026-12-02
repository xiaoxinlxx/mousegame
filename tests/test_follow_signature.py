# -*- coding: utf-8 -*-
"""连续跟随签名（D-051）：本游戏不点击，菲茨前提不成立，改测「节律 / 步长 / 微停顿 / 40 ms 尺度」。

测试数据全部合成，且**用与实现无关的方式造**：给定「每拍位移 + 每拍时间」直接累加，
真值可以手算。断言里写清「真值 → 容差 → 为什么」。

特别注意两个容易写错的地方：
- 40 ms 尺度只在 100–250 px/s 的相邻两拍上算。合成数据的每拍速度要么明确落进区间、
  要么明确落出去，不能踩在边界上（浮点会让 `<=` 抖）。
- `rint()` 是银行家舍入，0.5 px 会进到 0；所以步长分桶用 1.0 / 2.0 / 3.0 这种整数值。
"""

from __future__ import annotations

import io
import json
import sys
import unittest
from contextlib import redirect_stdout
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tools import human_profile as hp  # noqa: E402


def walk(dx: float, dy: float, dt: float, n: int, t0: float = 0.0,
         x0: float = 500.0, y0: float = 500.0) -> list[tuple]:
    """匀速直线：生成 n+1 个采样点，每拍位移 (dx,dy)、间隔 dt。"""
    ev = [(t0, x0, y0, "move")]
    for i in range(1, n + 1):
        ev.append((t0 + i * dt, x0 + i * dx, y0 + i * dy, "move"))
    return ev


def click_runs(n: int = 30, dist: float = 200.0) -> list[tuple]:
    """n 次「静止 0.3 s → 移动 0.3 s → 按下 → 抬起」，用于验证有点击时仍走瞄准画像。"""
    ev: list[tuple] = []
    t = 0.0
    x = 100.0
    steps = 60
    for _ in range(n):
        ev.append((t, x, 300.0, "move"))
        t += 0.3
        for i in range(1, steps + 1):
            s = i / steps
            u = s * s * (3.0 - 2.0 * s)
            ev.append((t - 0.3 + 0.3 * u, x + dist * u, 300.0, "move"))
        ev.append((t, x + dist, 300.0, "down"))
        ev.append((t + 0.08, x + dist, 300.0, "up"))
        t += 0.08
        x += dist
    return ev


class ConstantSpeedTests(unittest.TestCase):
    """225 px/s 匀速直线：所有量都能手算。"""

    def setUp(self):
        # 每拍 0.9 px / 4 ms = 225 px/s，落在 100–250 匹配区间内部（不踩边界）
        self.events = walk(0.9, 0.0, 0.004, 500)
        self.sig = hp.follow_signature(self.events)

    def test_rate_and_gap(self):
        # 501 点跨 2 s → 250.5 拍/s；采样间隔均匀 4 ms
        self.assertAlmostEqual(self.sig["rate_hz"], 250.0, delta=1.0)
        for q in ("p50", "p90", "p99"):
            self.assertAlmostEqual(self.sig["gap_ms"][q], 4.0, delta=0.2)

    def test_step_is_quantized_to_one_pixel(self):
        self.assertAlmostEqual(self.sig["step_px"]["p50"], 0.9, delta=0.01)
        self.assertEqual(self.sig["step_px"]["frac_eq_1"], 1.0)
        self.assertEqual(self.sig["step_px"]["frac_eq_2"], 0.0)

    def test_uniform_motion_has_no_acceleration_or_turn(self):
        """匀速直线的 dv/v 和 >45° 急转都必须是 0——这是 40 ms 尺度的零点校准。"""
        sc = self.sig["scale_40ms"]
        self.assertGreater(sc["n"], 30)          # 2 s / 40 ms ≈ 49 拍，够比
        self.assertLess(sc["dv_over_v_mean"], 0.01)
        self.assertEqual(sc["turn_gt45_share"], 0.0)

    def test_no_pauses_in_uniform_stream(self):
        self.assertEqual(self.sig["micro_pause"]["n"], 0)
        self.assertEqual(self.sig["away"]["n"], 0)


class PauseTests(unittest.TestCase):
    """插入一个 0.1 s 微停顿和一个 0.8 s 真离开，各数一次。"""

    def setUp(self):
        ev = walk(0.9, 0.0, 0.004, 40)
        t = ev[-1][0] + 0.1                 # 微停顿
        x = ev[-1][1]
        ev.append((t, x, 500.0, "move"))
        for i in range(1, 41):
            ev.append((t + i * 0.004, x + i * 0.9, 500.0, "move"))
        t = ev[-1][0] + 0.8                 # 真离开（看下一帧/走神）
        ev.append((t, ev[-1][1], 500.0, "move"))
        self.events = ev
        self.sig = hp.follow_signature(ev)

    def test_micro_pause_counted_once(self):
        self.assertEqual(self.sig["micro_pause"]["n"], 1)
        self.assertAlmostEqual(self.sig["micro_pause"]["p50_ms"], 100.0, delta=8.0)

    def test_away_counted_once(self):
        self.assertEqual(self.sig["away"]["n"], 1)

    def test_pause_share_is_pause_over_duration(self):
        dur = self.sig["duration_s"]
        self.assertAlmostEqual(self.sig["micro_pause"]["share"], 0.104 / dur, delta=0.01)


class StepBucketTests(unittest.TestCase):
    """步长 1/2/3 px 各三分之一（r_int 分桶本身）。"""

    def test_buckets(self):
        ev = [(0.0, 100.0, 100.0, "move")]
        t = 0.0
        x = 100.0
        for i in range(30):
            t += 0.02
            x += (1.0, 2.0, 3.0)[i % 3]
            ev.append((t, x, 100.0, "move"))
        sig = hp.follow_signature(ev)
        self.assertAlmostEqual(sig["step_px"]["frac_eq_1"], 1 / 3, delta=0.02)
        self.assertAlmostEqual(sig["step_px"]["frac_eq_2"], 1 / 3, delta=0.02)
        self.assertAlmostEqual(sig["step_px"]["frac_eq_3"], 1 / 3, delta=0.02)


class SpeedGateTests(unittest.TestCase):
    """速度门控：慢速段一律不进 40 ms 尺度。

    单独造匀速 50 px/s（1 px / 20 ms），40 ms 一格正好 2 px = 50 px/s，稳在 100–250
    之外。**不要**用「步长 1/2/3 交替」来测门控：两拍组合后会出现 3 px/40 ms = 75、
    5 px/40 ms = 125 这类值，125 本来就该进区间，测出来 n>0 不是 bug。
    """

    def test_slow_motion_is_excluded(self):
        ev = walk(1.0, 0.0, 0.02, 100)      # 50 px/s
        sig = hp.follow_signature(ev)
        self.assertGreater(sig["events"], 50)
        self.assertEqual(sig["scale_40ms"]["n"], 0)
        self.assertIsNone(sig["scale_40ms"]["dv_over_v_mean"])
        self.assertIsNone(sig["scale_40ms"]["turn_gt45_share"])


class TurnTests(unittest.TestCase):
    """折返要能被 `turn_gt45_share` 抓到。"""

    def test_single_reversal_registers(self):
        """一次折返只影响相邻两拍，所以看的是 share 而不是 p90。

        2 s / 40 ms ≈ 49 个相邻对，1 次反向 = 1/49 ≈ 0.02；p90 仍是 0（分位数
        定义如此），这正是签名里 share 与 p90 要都留着的理由：share 抓稀疏事件，
        p90 抓整体抖动水平。
        """
        ev = walk(0.5, 0.0, 0.004, 250)     # 125 px/s
        t = ev[-1][0]
        x = ev[-1][1]
        for i in range(1, 251):
            ev.append((t + i * 0.004, x - i * 0.5, 500.0, "move"))
        sig = hp.follow_signature(ev)
        sc = sig["scale_40ms"]
        self.assertGreater(sc["n"], 20)
        self.assertGreater(sc["turn_gt45_share"], 0.0)

    def test_high_frequency_zigzag_is_averaged_out(self):
        """32 ms 锯齿在 40 ms 尺度上互相抵消 → 重采样速度掉出区间，n=0。

        这不是漏测，是口径的性质：40 ms 尺度看**宏观方向变化**，不是像素级抖动。
        缸齿的净位移接近 0，插值后速度很低，本来就不该进 100–250 的匹配集。
        像素级抖动用 `jitter_px` / `step_px` 看（那两个在原生 250 Hz 上算）。
        """
        ev = [(0.0, 500.0, 500.0, "move")]
        t = 0.0
        x = 500.0
        d = 0.5
        for i in range(600):
            t += 0.004
            if i % 8 == 7:
                d = -d
            x += d
            ev.append((t, x, 500.0, "move"))
        sig = hp.follow_signature(ev)
        self.assertGreater(sig["events"], 500)
        self.assertEqual(sig["scale_40ms"]["n"], 0)
        # 但原生尺度上它是动的：步长中位数 0.5 px，抖动非零
        self.assertGreater(sig["jitter_px"], 0.0)


class BuildFallbackTests(unittest.TestCase):
    """build_profile 的路由：没点击 → 签名；有点击 → 还是原来的瞄准画像。"""

    def test_no_click_falls_back_to_follow(self):
        ev = walk(0.9, 0.0, 0.004, 500)
        prof = hp.build_profile(ev, header={"source_file": "synthetic.jsonl"})
        self.assertEqual(prof["mode"], "follow")
        self.assertEqual(prof["counts"]["fallback"], "follow")
        self.assertEqual(prof["generator"], {})          # 绝不能带生成器
        self.assertTrue(prof["signature"]["rate_hz"] > 0)
        self.assertIn("连续跟随", prof["note"])

    def test_click_recording_still_builds_aim_profile(self):
        prof = hp.build_profile(click_runs(30))
        self.assertNotEqual(prof.get("mode"), "follow")
        self.assertGreater(prof["counts"]["clicks_used"], 0)
        self.assertGreater(prof["counts"]["submoves_used"], 0)
        self.assertTrue(prof["generator"])

    def test_without_events_old_behaviour_is_unchanged(self):
        """不传 events 时（老调用方）不产生签名，也不多出 mode 键。"""
        prof = hp.build_from_strokes([], header={"source_file": "x"})
        self.assertNotIn("mode", prof)
        self.assertEqual(prof["pooled"], {})

    def test_follow_profile_is_json_safe(self):
        prof = hp.build_profile(walk(0.9, 0.0, 0.004, 120))
        text = json.dumps(prof, ensure_ascii=False, allow_nan=False)
        self.assertIn("scale_40ms", text)
        json.loads(text)

    def test_short_recording_yields_empty_signature(self):
        ev = [(0.0, 1.0, 1.0, "move"), (0.004, 2.0, 1.0, "move")]
        prof = hp.build_profile(ev)
        self.assertEqual(prof["mode"], "follow")
        self.assertEqual(prof["signature"], {})


class SafetyTests(unittest.TestCase):
    """签名绝不能反过来影响控鼠：apply_profile 看到空生成器要自己卸下。"""

    def test_apply_profile_rejects_follow_signature(self):
        from tools.motion_backends import BezierMotion

        prof = hp.build_profile(walk(0.9, 0.0, 0.004, 300))
        motion = BezierMotion((100.0, 100.0))
        motion.apply_profile(prof)
        self.assertIsNone(motion._profile)
        self.assertIsNone(motion._profile_gen_for((300.0, 300.0)))

    def test_report_does_not_crash(self):
        prof = hp.build_profile(walk(0.9, 0.0, 0.004, 300))
        buf = io.StringIO()
        with redirect_stdout(buf):
            hp.print_report(prof)
        text = buf.getvalue()
        self.assertIn("连续跟随签名", text)
        self.assertIn("不能当 human_profile.json 用", text)

    def test_report_of_empty_signature_does_not_crash(self):
        prof = hp.build_profile([(0.0, 1.0, 1.0, "move")] * 3)
        buf = io.StringIO()
        with redirect_stdout(buf):
            hp.print_report(prof)
        self.assertIn("有效采样不足", buf.getvalue())


if __name__ == "__main__":
    unittest.main()
