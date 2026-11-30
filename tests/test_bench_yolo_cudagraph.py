"""bench_yolo_cudagraph 的纯函数测试（不需要 GPU / 权重）。

三条路径本身要真机跑（`python tools/bench_yolo_cudagraph.py --load --half`），
但「一致性怎么判」「省了多少算不算达标」这两个决定结论的逻辑必须锁死——
它们错了，测出来的数再漂亮也是假的。
"""
import unittest

import numpy as np

from tools.bench_yolo_cudagraph import compare_boxes, judge, summarise


def _box(x, y, w, h, conf):
    return [x, y, x + w, y + h, conf]


class CompareBoxesTest(unittest.TestCase):
    def test_identical_gives_zero(self):
        a = np.array([_box(10, 10, 20, 20, 0.9), _box(50, 50, 10, 10, 0.5)], np.float32)
        info = compare_boxes(a, a.copy())
        self.assertTrue(info["same_count"])
        self.assertEqual(info["max_xy"], 0.0)
        self.assertEqual(info["max_center"], 0.0)
        self.assertEqual(info["max_conf"], 0.0)

    def test_half_pixel_shift_is_reported(self):
        a = np.array([_box(10, 10, 20, 20, 0.9)], np.float32)
        b = np.array([_box(10.5, 10, 20, 20, 0.9)], np.float32)
        info = compare_boxes(a, b)
        self.assertAlmostEqual(info["max_xy"], 0.5, places=6)
        self.assertAlmostEqual(info["max_center"], 0.5, places=6)

    def test_diagonal_shift_uses_euclidean_centre(self):
        # 中心距离是欧氏范数，不是切比雪夫：两个轴各偏 0.5 → 0.707
        a = np.array([_box(10, 10, 20, 20, 0.9)], np.float32)
        b = np.array([_box(10.5, 10.5, 20, 20, 0.9)], np.float32)
        info = compare_boxes(a, b)
        self.assertAlmostEqual(info["max_center"], 0.5 * 2 ** 0.5, places=5)

    def test_center_can_be_smaller_than_corner(self):
        # 只把右边界挪 2 px：角点差 2，中心只差 1
        a = np.array([_box(0, 0, 10, 10, 0.8)], np.float32)
        b = np.array([_box(0, 0, 12, 10, 0.8)], np.float32)
        info = compare_boxes(a, b)
        self.assertAlmostEqual(info["max_xy"], 2.0, places=6)
        self.assertAlmostEqual(info["max_center"], 1.0, places=6)

    def test_count_mismatch_flagged(self):
        a = np.array([_box(0, 0, 10, 10, 0.8)], np.float32)
        b = np.zeros((0, 5), np.float32)
        info = compare_boxes(a, b)
        self.assertFalse(info["same_count"])
        self.assertEqual(info["got_n"], 0)
        self.assertIsNone(info["max_xy"])

    def test_reordered_boxes_show_up_in_nearest_neighbour(self):
        # 顺序反了：逐位配对会给出很大的 Δxy，但最近邻应接近 0
        a = np.array([_box(0, 0, 10, 10, 0.9), _box(100, 100, 10, 10, 0.8)], np.float32)
        b = a[::-1].copy()
        info = compare_boxes(a, b)
        self.assertTrue(info["same_count"])
        self.assertGreater(info["max_xy"], 50.0)
        self.assertLess(info["nn_max"], 1e-6)


class SummariseTest(unittest.TestCase):
    def test_quantiles(self):
        s = summarise([float(i) for i in range(101)])
        self.assertEqual(s["n"], 101)
        self.assertEqual(s["p50"], 50.0)
        self.assertEqual(s["p10"], 10.0)
        self.assertEqual(s["p90"], 90.0)

    def test_empty(self):
        self.assertEqual(summarise([]), {})


class JudgeTest(unittest.TestCase):
    @staticmethod
    def _block(full_old, full_new, same=True, xy=0.0):
        return {
            "eager_full": {"p50": full_old}, "graph_full": {"p50": full_new},
            "eager_fwd_wall": {"p50": full_old}, "graph_fwd_wall": {"p50": full_new},
            "eager_fwd_gpu": {"p50": full_old}, "graph_fwd_gpu": {"p50": full_new},
            "consistency": {"graph_vs_eager": [
                {"same_count": same, "max_xy": xy, "nn_max": xy, "max_center": xy}]},
        }

    def test_4ms_is_the_line(self):
        self.assertTrue(judge(self._block(14.0, 10.0))["meets_4ms"])
        self.assertFalse(judge(self._block(14.0, 10.01))["meets_4ms"])

    def test_consistency_needs_count_and_01px(self):
        self.assertTrue(judge(self._block(14.0, 10.0, xy=0.1))["consistent"])
        self.assertFalse(judge(self._block(14.0, 10.0, xy=0.1001))["consistent"])

    def test_count_mismatch_breaks_consistency(self):
        j = judge(self._block(14.0, 10.0, same=False))
        self.assertFalse(j["consistent"])
        self.assertEqual(j["graph_vs_eager"]["same_count_frames"], 0)

    def test_saving_reported_for_both_axes(self):
        j = judge(self._block(16.0, 9.0))
        self.assertAlmostEqual(j["saving_p50_ms"]["full"], 7.0)
        self.assertAlmostEqual(j["saving_p50_ms"]["forward_gpu"], 7.0)


if __name__ == "__main__":
    unittest.main()
