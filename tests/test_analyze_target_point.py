"""`tools/analyze_target_point.py` 的口径测试（真实日志不在仓库里，用合成序列锁行为）。"""

from __future__ import annotations

import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.analyze_target_point import (
    equivalent_tau,
    frontier,
    jitter,
    load,
    single_pole,
    summarize,
)


def _ramp(n=200, dt=0.05, speed=137.0) -> tuple[np.ndarray, np.ndarray]:
    t = np.arange(n) * dt
    return np.column_stack([speed * t, 0.4 * speed * t]), t


class JitterTest(unittest.TestCase):
    def test_straight_line_has_no_jitter(self):
        series, _ = _ramp()
        self.assertLess(jitter(series), 0.05)

    def test_smooth_curvature_is_far_below_noise(self):
        # 匀速圆周：二阶差分只剩曲率的二阶残余（≈R·dt²），应远小于半径
        t = np.arange(200) * 0.05
        radius = 300.0
        series = np.column_stack([radius * np.cos(t), radius * np.sin(t)])
        self.assertLess(jitter(series), 1.5)

    def test_white_noise_recovered(self):
        rng = np.random.default_rng(7)
        series, _ = _ramp(n=400)
        noise = rng.normal(0.0, 3.0, series.shape)
        measured = jitter(series + noise)
        self.assertAlmostEqual(measured, 3.0, delta=0.35)  # 增益校正后单次实现在 ±10% 内

    def test_short_input_is_nan(self):
        self.assertTrue(math.isnan(jitter(np.zeros((2, 2)))))

    def test_acceleration_is_not_counted_as_jitter(self):
        # 匀加速（真实轨迹的常见形态）必须整段被二次拟合吃掉，不能算成抖动
        n = np.arange(300, dtype=float)
        series = np.column_stack([0.02 * n**2 + 3 * n, -0.01 * n**2 + 2 * n])
        self.assertLess(jitter(series), 0.05)


class SinglePoleTest(unittest.TestCase):
    def test_smoothing_monotonic_in_tau(self):
        rng = np.random.default_rng(11)
        series, t = _ramp(n=400)
        noisy = series + rng.normal(0.0, 3.0, series.shape)
        curve = frontier(noisy, t, taus=(0.01, 0.04, 0.08, 0.16))
        values = [j for _, j in curve]
        self.assertEqual(values, sorted(values, reverse=True))

    def test_tiny_tau_is_transparent(self):
        rng = np.random.default_rng(3)
        series, t = _ramp(n=200)
        noisy = series + rng.normal(0.0, 2.0, series.shape)
        smoothed = single_pole(noisy, t, 1e-4)
        self.assertLess(float(np.abs(smoothed - noisy).max()), 0.05)

    def test_equivalent_tau_recovers_known_filter(self):
        rng = np.random.default_rng(5)
        series, t = _ramp(n=500)
        noisy = series + rng.normal(0.0, 3.0, series.shape)
        known = 0.06
        target = jitter(single_pole(noisy, t, known))
        estimate = equivalent_tau(frontier(noisy, t), target)
        self.assertAlmostEqual(estimate, known, delta=0.02)

    def test_equivalent_tau_clamps_outside_range(self):
        curve = [(0.01, 3.0), (0.02, 1.0)]
        self.assertAlmostEqual(equivalent_tau(curve, 9.0), 0.01)
        self.assertAlmostEqual(equivalent_tau(curve, 0.1), 0.02)


def _write_session(path: Path, rows: list[dict], initialized: bool = True) -> None:
    frames = []
    for i, row in enumerate(rows):
        frames.append({
            "frame_idx": i,
            "time_offset_sec": i * 0.05,
            "initialized": initialized,
            "confidence": 0.85,
            "global_target_x": row["target"][0],
            "global_target_y": row["target"][1],
            "global_diff_x": row["meas"][0],
            "global_diff_y": row["meas"][1],
            "dialog_roi": [100, 100, 600, 500],
            "tracking_diagnostics": {
                "mode": "TRACK",
                "candidates": [{"id": 1, "box": row["box"], "selected": True, "conf": 0.9}],
                "identity_info": row.get("probe_payload", {}),
            },
        })
    path.write_text(json.dumps({"frames": frames}, ensure_ascii=False), encoding="utf-8")


class LoadTest(unittest.TestCase):
    def test_matches_box_nearest_output_and_skips_without_candidates(self):
        rows = [
            {"target": [200, 200], "meas": [205, 200], "box": [180, 180, 220, 220]},
            {"target": [210, 200], "meas": [215, 200], "box": [190, 180, 230, 220]},
            {"target": [220, 200], "meas": [225, 200], "box": [200, 180, 240, 220]},
        ]
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "s.json"
            _write_session(path, rows)
            data = json.loads(path.read_text(encoding="utf-8"))
            # 中间一帧没有候选 → 必须被跳过，而不是用上一帧冒充
            data["frames"][1]["tracking_diagnostics"]["candidates"] = []
            path.write_text(json.dumps(data, ensure_ascii=False), encoding="utf-8")
            sess = load(path, skip_start=0.0)
        self.assertEqual(len(sess["t"]), 2)
        self.assertAlmostEqual(sess["box"][0][0], 200.0)
        self.assertAlmostEqual(sess["box"][-1][0], 220.0)

    def test_uninitialized_frames_are_ignored(self):
        rows = [{"target": [200, 200], "meas": [200, 200], "box": [180, 180, 220, 220]}] * 8
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "s.json"
            _write_session(path, rows, initialized=False)
            sess = load(path, skip_start=0.0)
        self.assertEqual(len(sess["t"]), 0)

    def test_probe_split_is_reported(self):
        rows = []
        for i in range(10):
            rows.append({"target": [200 + i, 200], "meas": [200 + i, 200],
                         "box": [180 + i, 180, 220 + i, 220],
                         "probe_payload": {"center_probe": {"used": i % 2, "box": [200.0 + i, 200.0],
                                                            "residual": None, "white": None}}})
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "s.json"
            _write_session(path, rows)
            summary = summarize(load(path, skip_start=0.0))
        self.assertEqual(summary["chosen_split"].get("box"), 5)
        self.assertEqual(summary["chosen_split"].get("residual"), 5)

    def test_summarize_reports_attenuation(self):
        rng = np.random.default_rng(2)
        rows = []
        for i in range(120):
            base = 200 + i * 6.0
            noisy = base + rng.normal(0.0, 3.0)
            rows.append({"target": [base, 200], "meas": [noisy, 200],
                         "box": [noisy - 20, 180, noisy + 20, 220]})
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "s.json"
            _write_session(path, rows)
            summary = summarize(load(path, skip_start=0.0))
        # 输出就是真值（无噪声）→ 抖动应显著低于框中心
        self.assertGreater(summary["jitter_box"], summary["jitter_out"])
        self.assertLess(summary["attenuation"], 0.2)


if __name__ == "__main__":
    unittest.main()
