# -*- coding: utf-8 -*-
"""BezierMotion 挂真人画像（阶段 I）的接线测试。

只测「画像 → 轨迹形状」这三处映射：时长、弧偏、时间曲线。
跟随/前馈/吸附/静默的行为由既有 41 项测试守住，这里不重复。
"""

from __future__ import annotations

import json
import math
import os
import random
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tools.motion_backends import BezierMotion  # noqa: E402


def profile(**gen_over) -> dict:
    gen = {
        "a": 0.12, "b": 0.060, "t_std_s": 0.0,
        "arc_mean": 0.06, "arc_std": 0.0,
        "head": 0.27, "mid": 0.36, "tail": 0.37,
        "hold_mean_s": 0.09, "hold_std_s": 0.02,
        "ov_prob": 0.0, "ov_px": 0.0, "jitter_px": 0.0,
    }
    gen.update(gen_over)
    return {"schema_version": 1, "params": {"min_bin_n": 12},
            "generator": gen, "pooled": {"generator": gen}, "by_direction": {}}


def rebuild(distance: float, dx: float = 1.0, dy: float = 0.0, prof: dict | None = None,
            seed: int = 3) -> BezierMotion:
    m = BezierMotion((500.0, 500.0), rng=random.Random(seed))
    if prof is not None:
        m.apply_profile(prof)
    m.x, m.y = 500.0, 500.0
    m._rebuild((500.0 + dx * distance, 500.0 + dy * distance))
    return m


def max_arc(m: BezierMotion, dx: float = 1.0, dy: float = 0.0, distance: float = 1.0) -> float:
    nx, ny = -dy, dx
    dev = [(px - 500.0) * nx + (py - 500.0) * ny for px, py in m.path]
    return max(abs(v) for v in dev) / distance


class ProfileDurationTests(unittest.TestCase):
    def test_duration_follows_fitts(self):
        for dist in (80.0, 300.0, 600.0, 1000.0):
            m = rebuild(dist, prof=profile())
            self.assertAlmostEqual(m.duration, 0.12 + 0.060 * math.log2(dist + 1), delta=0.005)

    def test_duration_clamped(self):
        # 极端位移不能把时长拖到不可用（真人不会为了 3000 px 花 3 秒慢慢挪）
        m = rebuild(3000.0, prof=profile())
        self.assertLessEqual(m.duration, BezierMotion.PROFILE_MAX_DURATION_S)
        m2 = rebuild(3.0, prof=profile())
        self.assertGreaterEqual(m2.duration, BezierMotion.PROFILE_MIN_DURATION_S)

    def test_old_formula_still_faster(self):
        """没有画像时必须还是旧行为：0.12 + D/1800。"""
        m = rebuild(300.0)
        self.assertAlmostEqual(m.duration, 0.12 + 300.0 / 1800.0, delta=1e-6)

    def test_fitts_is_slower_than_old_formula(self):
        """画像模式在同一段距离上必须比旧式明显更慢——这就是「真人没那么利落」。"""
        old = rebuild(300.0).duration
        new = rebuild(300.0, prof=profile()).duration
        self.assertGreater(new, old * 1.5)


class ProfileArcTests(unittest.TestCase):
    def test_arc_matches_profile(self):
        for dist in (80.0, 300.0, 600.0, 1000.0):
            m = rebuild(dist, prof=profile())
            self.assertAlmostEqual(max_arc(m, distance=dist), 0.06, delta=0.006)

    def test_arc_sign_follows_profile(self):
        m = rebuild(400.0, dx=1.0, dy=0.0, prof=profile(arc_mean=-0.08))
        nx = 0.0
        ny = 1.0  # 向右移动时 n=(0,1) = 屏幕下方（右手侧）
        dev = [(px - 500.0) * nx + (py - 500.0) * ny for px, py in m.path]
        self.assertLess(min(dev), 0.0)  # 负弧偏 = 往上方弯
        self.assertAlmostEqual(max(abs(v) for v in dev) / 400.0, 0.08, delta=0.006)

    def test_zero_arc_gives_straight_line(self):
        m = rebuild(400.0, prof=profile(arc_mean=0.0, arc_std=0.0))
        self.assertLess(max_arc(m, distance=400.0), 0.002)

    def test_short_move_gets_arc_too(self):
        """D<150 时旧实现是单段直线（弧偏恒 0），画像模式必须强制两段。"""
        m = rebuild(90.0, prof=profile(arc_mean=0.10))
        self.assertAlmostEqual(max_arc(m, distance=90.0), 0.10, delta=0.01)


class ProfileCurveTests(unittest.TestCase):
    def test_time_curve_uses_measured_fractions(self):
        # head=0.5 表示「一半时间只走完 20% 路程」
        m = rebuild(400.0, prof=profile(head=0.5, mid=0.3, tail=0.2))
        self.assertAlmostEqual(m._time_warp(0.5), 0.2, delta=0.02)
        self.assertAlmostEqual(m._time_warp(0.0), 0.0, delta=1e-6)
        self.assertAlmostEqual(m._time_warp(1.0), 1.0, delta=1e-6)

    def test_trapezoid_curve_when_no_profile(self):
        m = rebuild(400.0)
        self.assertIsNone(m._warp_fn)
        self.assertGreater(m._time_warp(0.5), 0.4)  # 梯形中点为线性附近

    def test_curve_is_monotonic(self):
        m = rebuild(400.0, prof=profile(head=0.35, mid=0.30, tail=0.35))
        prev = -1.0
        for i in range(101):
            v = m._time_warp(i / 100.0)
            self.assertGreaterEqual(v, prev - 1e-9)
            prev = v


class ProfileBinTests(unittest.TestCase):
    def _two_bin(self) -> dict:
        p = profile()
        p["by_direction"] = {
            "E": {"n": 40, "generator": dict(p["generator"], a=0.60)},
            "S": {"n": 40, "generator": dict(p["generator"], a=0.05)},
        }
        return p

    def test_bin_selected_by_direction(self):
        p = self._two_bin()
        east = rebuild(200.0, dx=1.0, dy=0.0, prof=p)
        south = rebuild(200.0, dx=0.0, dy=1.0, prof=p)
        self.assertAlmostEqual(east.duration, 0.60 + 0.06 * math.log2(201), delta=0.005)
        self.assertAlmostEqual(south.duration, 0.05 + 0.06 * math.log2(201), delta=0.005)
        self.assertGreater(east.duration - south.duration, 0.5)

    def test_small_bin_falls_back_to_pooled(self):
        p = self._two_bin()
        p["by_direction"]["E"]["n"] = 3  # 样本太少
        east = rebuild(200.0, dx=1.0, dy=0.0, prof=p)
        self.assertAlmostEqual(east.duration, 0.12 + 0.06 * math.log2(201), delta=0.005)

    def test_group_table_used_between_bin_and_pooled(self):
        p = self._two_bin()
        p["by_direction"] = {}  # 没有细方向桶
        p["by_group"] = {"水平": {"n": 30, "generator": dict(p["generator"], a=0.40)}}
        east = rebuild(200.0, dx=1.0, dy=0.0, prof=p)
        self.assertAlmostEqual(east.duration, 0.40 + 0.06 * math.log2(201), delta=0.005)


class ProfileLifecycleTests(unittest.TestCase):
    def test_apply_none_restores_defaults(self):
        m = rebuild(300.0, prof=profile())
        m.apply_profile(None)
        self.assertIsNone(m._warp_fn)
        m.x, m.y = 500.0, 500.0
        m._rebuild((800.0, 500.0))
        self.assertAlmostEqual(m.duration, 0.12 + 300.0 / 1800.0, delta=1e-6)

    def test_empty_profile_is_ignored(self):
        m = BezierMotion((0.0, 0.0), rng=random.Random(1))
        m.apply_profile({})
        self.assertIsNone(m._profile_gen_for((100.0, 100.0)))

    def test_no_oscillation_between_rebuilds(self):
        """同方向连续重建，时长不应忽长忽短（弧偏是每段重抽的，时长不是）。"""
        m = BezierMotion((500.0, 500.0), rng=random.Random(4))
        m.apply_profile(profile())
        seen = []
        for _ in range(10):
            m.x, m.y = 500.0, 500.0
            m._rebuild((800.0, 500.0))
            seen.append(m.duration)
        self.assertLess(max(seen) - min(seen), 1e-6)

    def test_arc_is_kept_between_rebuilds(self):
        """弧偏不能在每次重建时重抽。

        目标持续移动时 `CONTINUOUS_FOLLOW` 每 tick 都重建（120 Hz），而路径的初始
        切向被弧偏旋转 atan(arc/0.18)。若每 tick 重抽，等于给方向灌 120 Hz 白噪声。
        """
        m = BezierMotion((500.0, 500.0), rng=random.Random(11))
        m.apply_profile(profile(arc_std=0.10))
        m._real_s = 0.0
        m._rebuild((800.0, 500.0))
        first = m._arc_target
        for k in range(1, 46):          # 0.375 s 内重建 45 次，仍在 0.40 s 保持期内
            m._real_s = k / 120.0
            m._rebuild((800.0, 500.0))
            self.assertEqual(m._arc_target, first)
        # 过了保持期才换一个
        changed = False
        for k in range(60, 400):
            m._real_s = k / 120.0
            m._rebuild((800.0, 500.0))
            if m._arc_target != first:
                changed = True
                break
        self.assertTrue(changed)

    def test_arc_resample_zero_restores_old_behaviour(self):
        m = BezierMotion((500.0, 500.0), rng=random.Random(11))
        m.ARC_RESAMPLE_S = 0.0
        m.apply_profile(profile(arc_std=0.10))
        values = set()
        for _ in range(10):
            m._rebuild((800.0, 500.0))
            values.add(m._arc_target)
        self.assertGreater(len(values), 1)


class ConfigTests(unittest.TestCase):
    """`mouse_bezier_profile` 的读取路径与缓存失效（不启动 MouseFollower 线程）。"""

    def _stub(self, profile_path: str):
        from tools.input_controller import MouseFollower, SettingsManager

        class Stub:
            pass

        stub = Stub()
        stub.settings_manager = SettingsManager.__new__(SettingsManager)
        stub.settings_manager.settings = {"mouse_bezier_profile": profile_path}
        stub.settings_manager.get = lambda key, default=None: stub.settings_manager.settings.get(key, default)
        stub._profile_cache = None
        return stub, MouseFollower._bezier_profile

    def test_empty_setting_returns_none(self):
        stub, load = self._stub("")
        self.assertIsNone(load(stub))

    def test_missing_file_returns_none(self):
        stub, load = self._stub("outputs/__no_such_profile__.json")
        self.assertIsNone(load(stub))

    def test_loads_and_caches(self):
        import time

        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "p.json"
            path.write_text(json.dumps(profile()), encoding="utf-8")
            stub, load = self._stub(str(path))
            first = load(stub)
            self.assertIsNotNone(first)
            self.assertIs(load(stub), first)  # 命中缓存
            # 改写文件 → mtime 变 → 必须重新读
            path.write_text(json.dumps(profile(a=0.7)), encoding="utf-8")
            os.utime(path, (time.time() + 5, time.time() + 5))
            second = load(stub)
            self.assertIsNot(second, first)
            self.assertAlmostEqual(second["generator"]["a"], 0.7)

    def test_broken_json_returns_none(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "bad.json"
            path.write_text("{not json", encoding="utf-8")
            stub, load = self._stub(str(path))
            self.assertIsNone(load(stub))


if __name__ == "__main__":
    unittest.main()
