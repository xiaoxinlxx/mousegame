"""compare_yolo_precision 的纯函数测试（不需要 GPU / 权重 / 视频）。

脚本本身要真机跑（`run` / `survey`），但「怎么判同一个框」「偏差怎么拆成系统与随机」
「多少算可接受」这三件事决定结论，必须锁死。另外 `_boxes` 要同时吃 4 列（run）与
5 列（survey 带 conf）两种记录——这个坑真踩过（reshape 崩在 5 列上）。
"""
import unittest

import numpy as np

from tools.compare_yolo_precision import (
    _boxes,
    compare_runs,
    compare_survey,
    decompose,
    delta_stats,
    fit_slope,
    id_map_consistent,
    judge,
    match_boxes,
    pct,
)


def _box(x, y, w, h, conf=None):
    row = [x, y, x + w, y + h]
    return row + ([conf] if conf is not None else [])


def _frame(i, boxes, x=100.0, y=100.0, init=True, sel=0, white=None, ratios=None, decoy=None):
    return {"i": i, "state": "ACTIVE", "mode": "TRACK", "init": init,
            "x": x if init else None, "y": y if init else None, "meas": None, "conf": 0.9,
            "boxes": boxes, "white": white, "ratios": ratios, "sel": sel, "decoy": decoy}


def _run(frames, label="a", half=False):
    return {"label": label, "half": half, "video": "v.avi", "imgsz": 768, "fps": 60.0,
            "target_radius": 48.0, "frames": frames}


class StatsTest(unittest.TestCase):
    def test_pct_interpolates(self):
        self.assertEqual(pct([1.0, 2.0, 3.0], 0.5), 2.0)
        self.assertAlmostEqual(pct([0.0, 1.0], 0.9), 0.9, places=6)
        self.assertEqual(pct([], 0.5), 0.0)
        self.assertEqual(pct([5.0], 0.9), 5.0)

    def test_delta_stats_empty(self):
        self.assertEqual(delta_stats([])["n"], 0)

    def test_decompose_separates_offset_from_jitter(self):
        # 全部同向偏 1 px：系统偏移 1，随机 0
        s = decompose([1.0, 1.0, 1.0], [0.0, 0.0, 0.0])
        self.assertAlmostEqual(s["systematic_px"], 1.0, places=6)
        self.assertAlmostEqual(s["random_px"], 0.0, places=6)
        # 正负各半：没有系统偏移，随机 1
        j = decompose([1.0, -1.0, 1.0, -1.0], [0.0, 0.0, 0.0, 0.0])
        self.assertAlmostEqual(j["systematic_px"], 0.0, places=6)
        self.assertAlmostEqual(j["random_px"], 1.0, places=6)

    def test_fit_slope_detects_scale_error(self):
        xs = [100.0, 200.0, 300.0, 400.0]
        ds = [float(v) * 0.001 for v in xs]  # 1‰ 的尺度误差
        fit = fit_slope(xs, ds)
        self.assertAlmostEqual(fit["slope"], 0.001, places=6)
        self.assertGreater(fit["r"], 0.99)

    def test_fit_slope_constant_series_is_safe(self):
        # 确定性重跑时 Δ 恒为 0，不能返回 nan 触发除零警告
        fit = fit_slope([100.0, 200.0, 300.0], [0.0, 0.0, 0.0])
        self.assertEqual(fit["slope"], 0.0)
        self.assertEqual(fit["r"], 0.0)


class MatchBoxesTest(unittest.TestCase):
    def test_pairs_nearest_by_centre(self):
        a = np.array([_box(0, 0, 10, 10), _box(100, 100, 10, 10)], np.float32)
        b = np.array([_box(100.2, 100.0, 10, 10), _box(0.0, 0.1, 10, 10)], np.float32)
        pairs = match_boxes(a, b)
        self.assertEqual(len(pairs), 2)
        self.assertIn((0, 1), [(x, y) for x, y, _ in pairs])  # 顺序不同也能配对上

    def test_gate_rejects_far_boxes(self):
        a = np.array([_box(0, 0, 10, 10)], np.float32)
        b = np.array([_box(50, 50, 10, 10)], np.float32)
        self.assertEqual(match_boxes(a, b, gate=6.0), [])

    def test_one_to_one_never_double_uses_a_box(self):
        a = np.array([_box(0, 0, 10, 10)], np.float32)
        b = np.array([_box(1, 0, 10, 10), _box(-1, 0, 10, 10)], np.float32)
        pairs = match_boxes(a, b)
        self.assertEqual(len(pairs), 1)

    def test_empty_sides(self):
        self.assertEqual(match_boxes(np.zeros((0, 4), np.float32), np.zeros((0, 4), np.float32)), [])


class IdMapTest(unittest.TestCase):
    def test_consistent_bijection(self):
        info = id_map_consistent([(1, 7), (2, 8), (1, 7)])
        self.assertEqual(info["conflicts"], 0)
        self.assertTrue(info["injective"])

    def test_conflict_detected(self):
        info = id_map_consistent([(1, 7), (1, 8)])
        self.assertEqual(info["conflicts"], 1)

    def test_not_injective(self):
        info = id_map_consistent([(1, 7), (2, 7)])
        self.assertFalse(info["injective"])


class BoxRecordTest(unittest.TestCase):
    def test_accepts_four_and_five_column_rows(self):
        self.assertEqual(_boxes({"boxes": [_box(1, 2, 3, 4)]}).shape, (1, 4))
        self.assertEqual(_boxes({"boxes": [_box(1, 2, 3, 4, 0.9)]}).shape, (1, 4))
        self.assertEqual(_boxes({"boxes": []}).shape, (0, 4))
        self.assertEqual(_boxes({}).shape, (0, 4))

    def test_five_column_survey_compare_works(self):
        # 回归：5 列记录曾让 reshape(-1,4) 直接抛 ValueError
        a = {"label": "a", "frames": [{"i": 0, "file": "x.bmp",
                                      "boxes": [_box(10, 10, 20, 20, 0.9)]}]}
        b = {"label": "b", "frames": [{"i": 0, "file": "x.bmp",
                                      "boxes": [_box(10.1, 10, 20, 20, 0.9)]}]}
        rep = compare_survey(a, b)
        self.assertEqual(rep["frames_compared"], 1)
        self.assertAlmostEqual(rep["center_delta"]["max"], 0.1, places=4)


class CompareRunsTest(unittest.TestCase):
    def _pair(self, boxes_b, x_b=100.0, sel_b=0, mode_b="TRACK"):
        fa = [_frame(0, [_box(0, 0, 40, 40)], x=100.0, y=100.0, sel=0)]
        fb = [_frame(0, boxes_b, x=x_b, y=100.0, sel=sel_b)]
        fb[0]["mode"] = mode_b
        return _run(fa), _run(fb)

    def test_identical_passes(self):
        a, b = self._pair([_box(0, 0, 40, 40)])
        rep = compare_runs(a, b)
        self.assertTrue(rep["verdict"]["all_pass"])
        self.assertEqual(rep["target_point"]["delta"]["max"], 0.0)

    def test_subpixel_target_shift_still_passes(self):
        a, b = self._pair([_box(0, 0, 40, 40)], x_b=100.4)
        rep = compare_runs(a, b)
        self.assertAlmostEqual(rep["target_point"]["delta"]["p50"], 0.4, places=3)
        self.assertTrue(rep["verdict"]["target_point_within_1px_p90"])

    def test_large_target_shift_fails_accuracy(self):
        a, b = self._pair([_box(0, 0, 40, 40)], x_b=103.0)
        rep = compare_runs(a, b)
        self.assertFalse(rep["verdict"]["target_point_within_1px_p90"])

    def test_box_count_change_fails(self):
        a, b = self._pair([_box(0, 0, 40, 40), _box(200, 200, 20, 20)])
        rep = compare_runs(a, b)
        self.assertEqual(rep["boxes"]["count_mismatch_frames"], 1)
        self.assertFalse(rep["verdict"]["box_counts_identical"])

    def test_selected_box_moved_fails_identity(self):
        a, b = self._pair([_box(0, 0, 40, 40)], sel_b=0)
        b["frames"][0]["boxes"] = [_box(5, 0, 40, 40)]  # 选中框整体右移 5 px
        rep = compare_runs(a, b)
        self.assertEqual(rep["identity"]["selected_disagreements"], 1)
        self.assertFalse(rep["verdict"]["identity_identical"])

    def test_evidence_argmax_flip_fails_identity(self):
        fa = [_frame(0, [_box(0, 0, 40, 40), _box(200, 0, 40, 40)], ratios=[2.0, 1.0], white=[0.1, 0.1])]
        fb = [_frame(0, [_box(0, 0, 40, 40), _box(200, 0, 40, 40)], ratios=[1.0, 2.0], white=[0.1, 0.1])]
        rep = compare_runs(_run(fa), _run(fb))
        self.assertEqual(rep["identity"]["evidence"]["ratio_argmax_disagreements"], 1)
        self.assertFalse(rep["verdict"]["identity_identical"])

    def test_availability_mismatch_fails(self):
        fa = [_frame(0, [_box(0, 0, 40, 40)], init=True)]
        fb = [_frame(0, [], init=False)]
        rep = compare_runs(_run(fa), _run(fb))
        self.assertEqual(rep["target_point"]["init_mismatch_frames"], 1)
        self.assertFalse(rep["verdict"]["availability_identical"])

    def test_missing_target_point_side_does_not_crash_stats(self):
        fa = [_frame(0, [_box(0, 0, 40, 40)], init=True)]
        fb = [_frame(0, [_box(0, 0, 40, 40)], init=False)]
        rep = compare_runs(_run(fa), _run(fb))
        self.assertEqual(rep["target_point"]["delta"]["n"], 0)


class JudgeTest(unittest.TestCase):
    def _report(self, p90=0.2, max_=0.5, mismatch=0):
        return {
            "frames_compared": 100,
            "boxes": {"count_mismatch_frames": mismatch, "unmatched_a": 0, "unmatched_b": 0},
            "identity": {"selected_disagreements": 0, "mode_mismatch_frames": 0,
                         "selected_is_decoy_a": 0, "selected_is_decoy_b": 0,
                         "decoy_id_map": {"conflicts": 0, "injective": True},
                         "evidence": {"ratio_argmax_disagreements": 0, "white_argmax_disagreements": 0}},
            "target_point": {"init_mismatch_frames": 0, "delta": {"p90": p90, "max": max_}},
        }

    def test_boundary_p90_exactly_one_px_passes(self):
        self.assertTrue(judge(self._report(p90=1.0, max_=2.0))["target_point_within_1px_p90"])

    def test_over_one_px_p90_fails(self):
        self.assertFalse(judge(self._report(p90=1.01))["target_point_within_1px_p90"])

    def test_max_over_two_px_fails(self):
        self.assertFalse(judge(self._report(max_=2.01))["target_point_within_1px_p90"])

    def test_any_count_mismatch_fails_all(self):
        self.assertFalse(judge(self._report(mismatch=1))["all_pass"])


if __name__ == "__main__":
    unittest.main()
