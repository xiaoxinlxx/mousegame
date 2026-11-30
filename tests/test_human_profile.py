# -*- coding: utf-8 -*-
"""真人画像：切段 / 五参数恢复 / 方向分桶 / 生成器闭环。

测试数据的构造原则：**用与实现无关的方式造数据**。合成轨迹用对称 smoothstep 缓动、
独立的控制点公式，不调用 `sample_move`，否则就是在测「自己等于自己」。
每条断言都写清「真值 → 允许误差 → 为什么是这个量级」。
"""

from __future__ import annotations

import json
import math
import random
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tools import human_profile as hp  # noqa: E402


def make_stroke(t0: float, x0: float, y0: float, angle_deg: float, dist: float, duration: float,
                arc: float = 0.0, hold: float = 0.085, jitter: float = 0.0,
                rng: random.Random | None = None, hump: float = 0.6) -> list[tuple]:
    """造一段「静止 → 移动 → down → up」的事件序列。

    轨迹是三次贝塞尔，控制点侧偏 `dist*arc/hump`，所以最大法向偏移恰为 `arc*dist`
    （与 `hp.BEZIER_ARC_GAIN` 无关——这里用独立公式生成，只保证几何量可预测）。
    """
    rng = rng or random.Random(0)
    ux, uy = math.cos(math.radians(angle_deg)), math.sin(math.radians(angle_deg))
    nx, ny = -uy, ux
    x1, y1 = x0 + ux * dist, y0 + uy * dist
    off = dist * arc / hump
    c1 = (x0 + ux * dist * 0.3 + nx * off, y0 + uy * dist * 0.3 + ny * off)
    c2 = (x0 + ux * dist * 0.7 + nx * off * 0.6, y0 + uy * dist * 0.7 + ny * off * 0.6)
    n = max(6, int(duration / 0.004))
    events = [(t0, x0, y0, "move")] if False else []
    t = 0.0
    for i in range(1, n + 1):
        s = i / n
        u = s * s * (3.0 - 2.0 * s)
        v = 1.0 - u
        bx = v ** 3 * x0 + 3 * v * v * u * c1[0] + 3 * v * u * u * c2[0] + u ** 3 * x1
        by = v ** 3 * y0 + 3 * v * v * u * c1[1] + 3 * v * u * u * c2[1] + u ** 3 * y1
        if i < n and jitter > 0:
            bx += rng.gauss(0.0, jitter)
            by += rng.gauss(0.0, jitter)
        t += duration / n
        events.append((t0 + t, bx, by, "move"))
    down_t = t0 + duration
    events.append((down_t, x1, y1, "down"))
    events.append((down_t + hold, x1, y1, "up"))
    return events


def concat(strokes: list[list[tuple]], gap: float = 0.5) -> list[tuple]:
    out: list[tuple] = []
    base = 0.0
    for ev in strokes:
        out.extend([(t + base, x, y, e) for t, x, y, e in ev])
        base += ev[-1][0] + gap
    return out


class SegmentTests(unittest.TestCase):
    def test_stroke_is_cut_on_idle_gap(self):
        ev = concat([make_stroke(0, 100, 100, 0, 300, 0.4),
                     make_stroke(0, 400, 100, 90, 250, 0.35)], gap=0.8)
        seg = hp.segment_strokes(ev)
        self.assertEqual(len(seg.strokes), 2)
        self.assertAlmostEqual(seg.strokes[0].chord, 300.0, delta=1.0)
        self.assertAlmostEqual(seg.strokes[1].chord, 250.0, delta=1.0)

    def test_idle_gap_is_not_counted_in_duration(self):
        # 局间停顿 2 s：T 必须只含移动时间，否则菲茨截距会被拖高
        ev = concat([make_stroke(0, 100, 100, 0, 300, 0.40),
                     make_stroke(0, 400, 100, 0, 300, 0.40)], gap=2.0)
        seg = hp.segment_strokes(ev)
        for s in seg.strokes:
            self.assertAlmostEqual(s.duration, 0.40, delta=0.02)

    def test_click_without_move_is_dropped(self):
        ev = [(0.0, 500.0, 500.0, "down"), (0.08, 500.0, 500.0, "up")]
        seg = hp.segment_strokes(ev)
        self.assertEqual(len(seg.strokes), 0)
        self.assertIn("无移动直接点击", seg.reasons)

    def test_drag_is_dropped(self):
        # down 之后还在动 = 拖拽，不是一次瞄准点击
        ev = [(0.0, 100.0, 100.0, "move"),
              (0.05, 200.0, 100.0, "move"),
              (0.10, 300.0, 100.0, "down"),
              (0.15, 340.0, 100.0, "move"),
              (0.20, 380.0, 100.0, "move"),
              (0.25, 400.0, 100.0, "up")]
        seg = hp.segment_strokes(ev)
        self.assertEqual(len(seg.strokes), 0)
        self.assertIn("按下后拖拽", seg.reasons)

    def test_teleport_start_is_guarded(self):
        # 上一个静止点在 1200 px 外（换窗口/重锁），弦长不能被它污染
        ev = [(0.00, 1200.0, 900.0, "move"),
              (0.10, 1200.0, 900.0, "up"),
              (1.00, 200.0, 200.0, "move"),
              (1.05, 201.0, 200.5, "move"),
              (1.30, 300.0, 200.0, "down"),
              (1.38, 300.0, 200.0, "up")]
        seg = hp.segment_strokes(ev)
        self.assertEqual(len(seg.strokes), 1)
        self.assertLess(seg.strokes[0].chord, 120.0)

    def test_short_movement_is_filtered(self):
        ev = [(0.0, 100.0, 100.0, "move"), (0.05, 103.0, 100.0, "move"),
              (0.09, 104.0, 100.0, "down"), (0.15, 104.0, 100.0, "up")]
        seg = hp.segment_strokes(ev)
        self.assertEqual(len(seg.strokes), 0)
        self.assertIn("位移过小", seg.reasons)


class MetricTests(unittest.TestCase):
    def test_fitts_recovery(self):
        """真值 a=0.12 b=0.060 σ=0.025 → 拟合误差容差 0.02 / 0.008 / 0.008。"""
        rng = random.Random(5)
        strokes = []
        for i in range(150):
            dist = rng.uniform(60, 420)
            dur = 0.12 + 0.060 * math.log2(dist + 1) + rng.gauss(0, 0.025)
            strokes.append(make_stroke(0, 900, 600, (i * 45) % 360, dist, dur, rng=rng))
        seg = hp.segment_strokes(concat(strokes, 0.3))
        prof = hp.build_from_strokes(seg.strokes, {"min_bin_n": 12})
        f = prof["pooled"]["fitts"]
        # 截距会被「T 从第一个位移采样算起」压低约一个采样间隔（4 ms），故放宽 a
        self.assertAlmostEqual(f["a_s"], 0.12, delta=0.02)
        self.assertAlmostEqual(f["b_s_per_bit"], 0.060, delta=0.008)
        self.assertAlmostEqual(f["t_std_s"], 0.025, delta=0.008)
        self.assertGreater(f["r2"], 0.7)

    def test_arc_recovery(self):
        rng = random.Random(6)
        strokes = [make_stroke(0, 900, 600, (i * 45) % 360, 300, 0.4, arc=0.08, rng=rng)
                   for i in range(40)]
        seg = hp.segment_strokes(concat(strokes, 0.3))
        prof = hp.build_from_strokes(seg.strokes, {"min_bin_n": 12})
        # 峰值取平滑后的 |偏移|，σ=0 时应在 1% 内
        self.assertAlmostEqual(prof["pooled"]["arc"]["mean"], 0.08, delta=0.008)

    def test_arc_is_robust_to_jitter(self):
        # σ=1.5 px 的抖动在 D=120 上逐点取最大会虚高 ~0.02；平滑后应留在 0.01 内
        rng = random.Random(7)
        strokes = [make_stroke(0, 900, 600, 0, 120, 0.4, arc=0.0, jitter=1.5, rng=rng)
                   for _ in range(30)]
        seg = hp.segment_strokes(concat(strokes, 0.3))
        prof = hp.build_from_strokes(seg.strokes, {"min_bin_n": 12})
        self.assertLess(abs(prof["pooled"]["arc"]["mean"]), 0.02)

    def test_time_fraction_reads_slow_start(self):
        """构造「50% 的时间只走完 20% 路程」→ head 必须读到 0.5。

        采样按 1 px 一步（≈250 Hz 打中速动作的密度）。注意 T 的口径是「第一个位移
        采样 → 按下」：第一点已经离开静止点，所以期望值应为 (0.5-f0)/(1-f0)，
        f0=0.025 时是 0.487。这不是误差，是「无法观测到手掌离桌那一刻」的固有量。
        """
        events = [(0.0, 0.0, 0.0, "move")]
        T = 1.0
        for x in range(1, 101):
            if x <= 20:
                f = 0.5 * x / 20.0
            else:
                f = 0.5 + 0.5 * (x - 20) / 80.0
            events.append((T * f, float(x), 0.0, "move"))
        events.append((T, 100.0, 0.0, "down"))
        events.append((T + 0.08, 100.0, 0.0, "up"))
        seg = hp.segment_strokes(events, {"min_duration_s": 0.01})
        prof = hp.build_from_strokes(seg.strokes, {"min_bin_n": 12})
        tf = prof["pooled"]["time_fraction"]
        self.assertAlmostEqual(tf["head"], 0.487, delta=0.03)
        # 前 20% 路程花了近一半时间，就是「起步磨蹭」
        self.assertGreater(tf["head"], 0.44)

    def test_hold_time(self):
        rng = random.Random(8)
        strokes = [make_stroke(0, 900, 600, 0, 300, 0.4, hold=0.105, rng=rng)
                   for _ in range(20)]
        seg = hp.segment_strokes(concat(strokes, 0.3))
        prof = hp.build_from_strokes(seg.strokes, {"min_bin_n": 12})
        self.assertAlmostEqual(prof["pooled"]["hold_ms"]["mean"], 105.0, delta=1.0)

    def test_overshoot_detection(self):
        # 冲过终点 15 px 再拉回：过冲率 1.0，量级 15 px
        events = [(0.0, 0.0, 0.0, "move")]
        for x in np.linspace(0, 150, 30):
            events.append((x / 300.0, float(x), 0.0, "move"))
        for x in np.linspace(150, 100, 10)[1:]:
            events.append((0.5 + (150 - x) / 300.0, float(x), 0.0, "move"))
        events.append((0.7, 100.0, 0.0, "down"))
        events.append((0.78, 100.0, 0.0, "up"))
        seg = hp.segment_strokes(events)
        prof = hp.build_from_strokes(seg.strokes, {"min_bin_n": 12, "overshoot_px": 8.0})
        ov = prof["pooled"]["overshoot"]
        self.assertEqual(ov["prob"], 1.0)
        self.assertAlmostEqual(ov["px_p50"], 50.0, delta=2.0)  # 冲了 50 px

    def test_direction_bins(self):
        cases = {(1, 0): "E", (0, 1): "S", (-1, 0): "W", (0, -1): "N",
                 (1, 1): "SE", (-1, 1): "SW", (-1, -1): "NW", (1, -1): "NE"}
        for (dx, dy), want in cases.items():
            self.assertEqual(hp.direction_of(dx, dy), want, msg=f"{dx},{dy}")

    def test_bin_split_separates_directions(self):
        rng = random.Random(9)
        strokes = []
        for _ in range(20):
            strokes.append(make_stroke(0, 900, 600, 0, 300, 0.4, arc=0.10, rng=rng))
        for _ in range(20):
            strokes.append(make_stroke(0, 900, 600, 90, 300, 0.4, arc=-0.02, rng=rng))
        seg = hp.segment_strokes(concat(strokes, 0.3))
        prof = hp.build_from_strokes(seg.strokes, {"min_bin_n": 12})
        self.assertAlmostEqual(prof["by_direction"]["E"]["arc"]["mean"], 0.10, delta=0.02)
        self.assertAlmostEqual(prof["by_direction"]["S"]["arc"]["mean"], -0.02, delta=0.02)


class GeneratorTests(unittest.TestCase):
    def _profile(self, **over) -> dict:
        gen = dict(hp.DEFAULT_GENERATOR)
        gen.update({"a": 0.12, "b": 0.060, "t_std_s": 0.0, "jitter_px": 0.0,
                    "arc_mean": 0.05, "arc_std": 0.0, "ov_prob": 0.0})
        gen.update(over)
        return {"params": {"min_bin_n": 12}, "generator": gen}

    def test_lands_exactly_on_target(self):
        pts = hp.sample_move(10.0, 20.0, 610.0, 420.0, self._profile(), rng=random.Random(1))
        self.assertEqual((pts[-1][0], pts[-1][1]), (610.0, 420.0))

    def test_short_move_collapses(self):
        pts = hp.sample_move(0, 0, 1, 1, self._profile())
        self.assertEqual(len(pts), 1)

    def test_duration_follows_fitts(self):
        prof = self._profile(t_std_s=0.0)
        for dist in (80.0, 300.0, 600.0):
            pts = hp.sample_move(0, 0, dist, 0, prof, rng=random.Random(2))
            total = sum(p[2] for p in pts)
            self.assertAlmostEqual(total, 0.12 + 0.060 * math.log2(dist + 1), delta=0.01)

    def test_arc_amplitude_matches_request(self):
        """请求弧偏 0.05 → 生成轨迹的最大法向偏移/D 必须也是 0.05。"""
        for dist in (80.0, 300.0, 600.0):
            pts = hp.sample_move(0, 0, dist, 0, self._profile(), rng=random.Random(3))
            arr = np.vstack([[0.0, 0.0], [[x, y] for x, y, _ in pts]])
            self.assertAlmostEqual(float(np.abs(arr[:, 1]).max() / dist), 0.05, delta=0.005)

    def test_overshoot_injection(self):
        prof = self._profile(ov_prob=1.0, ov_px=12.0)
        pts = hp.sample_move(0, 0, 400, 0, prof, rng=random.Random(4))
        xs = [p[0] for p in pts]
        self.assertGreater(max(xs), 405.0)          # 确实冲过了
        self.assertEqual((pts[-1][0], pts[-1][1]), (400.0, 0.0))

    def test_hold_sampling_range(self):
        prof = self._profile()
        prof["generator"].update({"hold_mean_s": 0.10, "hold_std_s": 0.02})
        rng = random.Random(5)
        vals = [hp.sample_hold(prof, rng) for _ in range(200)]
        self.assertAlmostEqual(float(np.mean(vals)), 0.10, delta=0.005)
        self.assertTrue(all(v >= 0.02 for v in vals))

    def test_bin_fallback_when_few_samples(self):
        prof = self._profile()
        prof["by_direction"] = {"E": {"n": 3, "generator": {"a": 9.0}, "fallback": True}}
        gen, tag = hp._resolve(prof, 100.0, 0.0)
        self.assertEqual(tag, "pooled")
        self.assertAlmostEqual(gen["a"], 0.12)

    def test_bin_used_when_enough_samples(self):
        prof = self._profile()
        prof["by_direction"] = {"E": {"n": 40, "generator": dict(prof["generator"], a=0.2)}}
        gen, tag = hp._resolve(prof, 100.0, 0.0)
        self.assertEqual(tag, "dir:E")
        self.assertAlmostEqual(gen["a"], 0.2)

    def test_round_trip_through_learning(self):
        """生成 → 切段 → 再学习，a/b/弧偏/按住四项要回到输入值附近。"""
        prof = self._profile(t_std_s=0.025, jitter_px=0.6)
        prof["generator"]["hold_mean_s"], prof["generator"]["hold_std_s"] = 0.085, 0.0
        rng = random.Random(11)
        events: list[tuple] = []
        base = 0.0
        for k in range(90):
            ang = (k * 45) % 360
            dist = rng.uniform(60, 420)
            x0, y0 = 900.0, 600.0
            x1 = x0 + math.cos(math.radians(ang)) * dist
            y1 = y0 + math.sin(math.radians(ang)) * dist
            pts = hp.sample_move(x0, y0, x1, y1, prof, rng=rng)
            t = 0.0
            for x, y, dt in pts:
                t += dt
                events.append((base + t, x, y, "move"))
            events.append((base + t, x1, y1, "down"))
            events.append((base + t + 0.085, x1, y1, "up"))
            base += t + 0.4
        seg = hp.segment_strokes(events)
        learned = hp.build_from_strokes(seg.strokes, {"min_bin_n": 12})
        f = learned["pooled"]["fitts"]
        self.assertAlmostEqual(f["b_s_per_bit"], 0.060, delta=0.005)
        self.assertAlmostEqual(learned["pooled"]["arc"]["mean"], 0.05, delta=0.01)
        self.assertAlmostEqual(learned["pooled"]["hold_ms"]["mean"], 85.0, delta=2.0)


class IOTests(unittest.TestCase):
    def test_jsonl_and_json_are_equivalent(self):
        events = concat([make_stroke(0, 100, 100, 0, 300, 0.4)], gap=0.5)
        with tempfile.TemporaryDirectory() as tmp:
            jsonl = Path(tmp) / "a.jsonl"
            with jsonl.open("w", encoding="utf-8") as fh:
                fh.write(json.dumps({"type": "header", "backend": "pynput", "duration_s": 3.0}) + "\n")
                for t, x, y, e in events:
                    fh.write(json.dumps({"t": t + 10.0, "x": x, "y": y, "ev": e}) + "\n")
                fh.write('{"t": 1e9, "x": ')  # 被截断的尾行必须被忽略
            js = Path(tmp) / "a.json"
            js.write_text(json.dumps({"records": [
                {"t": t + 10.0, "x": x, "y": y, "ev": e} for t, x, y, e in events]}),
                encoding="utf-8")
            ev1, h1 = hp.load_events(jsonl)
            ev2, _ = hp.load_events(js)
        self.assertEqual(len(ev1), len(events))
        self.assertEqual(len(ev2), len(events))
        self.assertEqual(h1["backend"], "pynput")
        self.assertAlmostEqual(ev1[0][0], 0.0, delta=1e-9)  # 时间已归零

    def test_pynput_style_event_names(self):
        raw = [{"t": 0.0, "x": 1.0, "y": 1.0, "ev": "move"},
               {"t": 0.2, "x": 50.0, "y": 1.0, "ev": "left_down"},
               {"t": 0.3, "x": 50.0, "y": 1.0, "ev": "left_up"}]
        norm = [hp._normalize_event(r) for r in raw]
        self.assertEqual([n[3] for n in norm], ["move", "down", "up"])

    def test_build_writes_schema(self):
        events = concat([make_stroke(0, 100, 100, 0, 300, 0.4, rng=random.Random(1))
                         for _ in range(15)], gap=0.4)
        prof = hp.build_profile(events, {"min_bin_n": 5})
        self.assertEqual(prof["schema_version"], hp.SCHEMA_VERSION)
        for key in ("params", "counts", "pooled", "by_direction", "by_group", "generator"):
            self.assertIn(key, prof)
        self.assertEqual(prof["counts"]["strokes_used"], 15)
        # JSON 可序列化（不能有 numpy 标量漏出去）
        json.dumps(prof)


class MovementTimeTests(unittest.TestCase):
    """T 的口径：必须止于最后一次移动，按下前的停留单独计量。"""

    def _one(self, hold_pause=0.0, mid_pause=0.0):
        ev = [(0.0, 0.0, 0.0, "move")]
        t = 0.0
        for i in range(1, 21):
            t += 0.005
            ev.append((t, i * 5.0, 0.0, "move"))
            if i == 10 and mid_pause:
                t += mid_pause
        t += hold_pause
        ev.append((t, 100.0, 0.0, "down"))
        ev.append((t + 0.08, 100.0, 0.0, "up"))
        seg = hp.segment_strokes(ev)
        return seg.strokes[0]

    def test_press_delay_is_not_movement_time(self):
        s = self._one(hold_pause=0.30)
        self.assertAlmostEqual(s.move_duration, 0.10, delta=0.01)
        self.assertAlmostEqual(s.press_delay, 0.30, delta=0.01)
        # 旧口径（到按下）会把 0.3 s 的停顿算进 T，误差 3 倍
        self.assertAlmostEqual(s.duration, 0.40, delta=0.01)

    def test_metrics_use_movement_time(self):
        s = self._one(hold_pause=0.30)
        m = hp.stroke_metrics(s)
        self.assertAlmostEqual(m["T"], 0.10, delta=0.01)
        self.assertAlmostEqual(m["press_delay"], 0.30, delta=0.01)

    def test_pause_splits_into_submoves(self):
        s = self._one(mid_pause=0.20)
        parts = hp.split_submovements(s, 0.10)
        self.assertEqual(len(parts), 2)
        self.assertLess(parts[0].chord, parts[1].chord * 1.1)
        self.assertTrue(all(p.duration < 0.10 for p in parts))

    def test_no_pause_keeps_single_submove(self):
        s = self._one(mid_pause=0.0)
        self.assertEqual(len(hp.split_submovements(s, 0.10)), 1)

    def test_press_delay_aggregated_once_per_click(self):
        # 一次点击切出两个子动作，press_delay 只能算一次（挂在最后一个上）
        events = [(0.0, 0.0, 0.0, "move")]
        t = 0.0
        for i in range(1, 7):                    # 0 → 30 px
            t += 0.005
            events.append((t, i * 5.0, 0.0, "move"))
        t += 0.20                                 # 停顿 → 切成两个子动作
        for i in range(7, 13):                    # 30 → 60 px
            t += 0.005
            events.append((t, i * 5.0, 0.0, "move"))
        t += 0.15
        events.append((t, 60.0, 0.0, "down"))
        events.append((t + 0.08, 60.0, 0.0, "up"))
        seg = hp.segment_strokes(events, {"min_distance_px": 3.0})
        prof = hp.build_from_strokes(seg.strokes, {"min_bin_n": 1})
        node = prof["pooled"]
        self.assertEqual(node["n"], 2)          # 两个子动作
        self.assertAlmostEqual(node["press_delay_ms"]["mean"], 150.0, places=3)


class DurationCurveTests(unittest.TestCase):
    """耗时模型：必须单调、不能把中段压平、必须能外推。"""

    def test_monotone_and_not_flat(self):
        # 真值：T = 0.05 + 0.5*(1-e^{-D/150})，中段必须跟着涨
        rng = np.random.default_rng(0)
        D = np.concatenate([rng.uniform(10, 900, 300)])
        T = 0.05 + 0.5 * (1 - np.exp(-D / 150)) + rng.normal(0, 0.02, len(D))
        m = hp._fit_duration_curve(D, T)
        self.assertTrue(m)
        self.assertAlmostEqual(m["t_inf_s"], 0.55, delta=0.08)
        self.assertAlmostEqual(m["d0_px"], 150, delta=50)
        pred = [m["t0_s"] + (m["t_inf_s"] - m["t0_s"]) * (1 - math.exp(-d / m["d0_px"]))
                for d in (30, 100, 200, 400, 800)]
        self.assertEqual(pred, sorted(pred))
        # 200 px 处不能像 PAVA 那样被压平（旧实现实测少算 40%）
        self.assertGreater(pred[2], 0.35)
        self.assertGreater(pred[3] - pred[2], 0.05)

    def test_degenerate_input_returns_empty(self):
        self.assertEqual(hp._fit_duration_curve(np.array([10.0, 11.0]), np.array([0.1, 0.2])), {})

    def test_duration_for_uses_model(self):
        gen = {"duration_model": {"t0_s": 0.05, "t_inf_s": 0.55, "d0_px": 150.0},
               "t_log_sigma": 0.0}
        self.assertAlmostEqual(hp.duration_for(gen, 150.0), 0.05 + 0.5 * (1 - math.exp(-1)), places=3)
        # 无模型时退回菲茨
        self.assertAlmostEqual(hp.duration_for({"a": 0.1, "b": 0.06, "t_std_s": 0.0}, 100.0),
                               0.1 + 0.06 * math.log2(101.0), places=6)

    def test_jitter_scale_zero_is_deterministic(self):
        gen = {"duration_model": {"t0_s": 0.05, "t_inf_s": 0.55, "d0_px": 150.0},
               "t_log_sigma": 0.5}
        vals = {hp.duration_for(gen, 200.0, rng=random.Random(3), jitter_scale=0.0)
                for _ in range(20)}
        self.assertEqual(len(vals), 1)


class TraceTests(unittest.TestCase):
    def test_resample_gates_the_curvature_metric(self):
        # 同一段圆周：250 Hz 下每步只有 ~2 px，曲率口径要求两步都 ≥3 px，
        # 于是**一个样本都不剩**（nan）。这正是「曲率不能跨采样率比」的机制。
        t = np.arange(0, 4.0, 0.004)
        P = np.column_stack([200 * np.cos(t * 2.0), 200 * np.sin(t * 2.0)])
        events = [(float(a), float(b), float(c), "move") for a, b, c in
                  np.column_stack([t, P[:, 0], P[:, 1]])]
        a250 = hp.analyze_trace(events, fps=250.0)
        a20 = hp.analyze_trace(events, fps=20.0)
        self.assertTrue(math.isnan(a250["resampled"]["curv_p50"]))
        self.assertGreater(a20["resampled"]["curv_p50"], 0.0)
        # 原生口径（速度/步长）与帧率无关，两边一致
        self.assertAlmostEqual(a250["speed_px_s"]["p50"], a20["speed_px_s"]["p50"], delta=2.0)

    def test_native_stats_are_frame_rate_free(self):
        t = np.arange(0, 2.0, 0.004)
        P = np.column_stack([100.0 * t, np.zeros_like(t)])  # 100 px/s 匀速直线
        events = [(float(a), float(b), float(c), "move") for a, b, c in
                  np.column_stack([t, P[:, 0], P[:, 1]])]
        st = hp.analyze_trace(events, fps=20.0)
        self.assertAlmostEqual(st["speed_px_s"]["p50"], 100.0, delta=2.0)
        self.assertAlmostEqual(st["path_px"], 200.0, delta=2.0)
        self.assertEqual(st["pause"]["gt50ms_n"], 0)


if __name__ == "__main__":
    unittest.main()
