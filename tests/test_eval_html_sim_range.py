# -*- coding: utf-8 -*-
"""tools/eval_html_sim_range.py 纯逻辑单元测试（不启动浏览器）。"""

from __future__ import annotations

import unittest

from tools.eval_html_sim_range import (
    _make_metrics_bucket,
    _summarize_bucket,
    build_episode_plan,
    parse_shapes,
)


class HtmlSimRangeTests(unittest.TestCase):
    def test_parse_shapes_default_covers_all_70(self):
        shapes = parse_shapes("")
        self.assertEqual(len(shapes), 70)
        self.assertEqual(sum(1 for st, _ in shapes if st == 1), 20)
        self.assertEqual(sum(1 for st, _ in shapes if st == 2), 50)

    def test_parse_shapes_subset_and_validation(self):
        sub = parse_shapes("s1:0, s2:12, 2:49")
        self.assertEqual(sub, [(1, 0), (2, 12), (2, 49)])
        with self.assertRaises(ValueError):
            parse_shapes("s1:20")
        with self.assertRaises(ValueError):
            parse_shapes("s3:0")

    def test_build_episode_plan_levels_and_negatives(self):
        shapes = parse_shapes("")
        eps = build_episode_plan([1, 2, 3, 4, 5], shapes, episodes_per_level=14, neg_per_level=3, frames_per_episode=24)
        pos = [e for e in eps if not e["is_neg"]]
        neg = [e for e in eps if e["is_neg"]]
        self.assertEqual(len(pos), 70)
        self.assertEqual(len(neg), 15)
        self.assertEqual(len({(e["stage"], e["shape"]) for e in pos}), 70)
        self.assertEqual({e["level"] for e in pos}, {0, 1, 2, 3, 4})

    def test_summarize_bucket_metrics(self):
        b = _make_metrics_bucket()
        b["pos_frames"] = 10
        b["track_frames"] = 9
        b["hit25_frames"] = 8
        b["hit15_frames"] = 7
        b["errs"] = [2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 18.0, 30.0]
        b["neg_frames"] = 20
        b["neg_fp_frames"] = 1
        b["total_ms"] = [14.0, 16.0]
        s = _summarize_bucket(b)
        self.assertEqual(s["track_pct"], 90.0)
        self.assertEqual(s["hit25_pct"], 80.0)
        self.assertEqual(s["hit15_pct"], 70.0)
        self.assertEqual(s["fp_pct"], 5.0)
        self.assertEqual(s["mean_ms"], 15.0)


if __name__ == "__main__":
    unittest.main()
