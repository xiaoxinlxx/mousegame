"""会话路径对照（`compare_session_paths`）的行为约束。

用途：拿两局录制数据比行为时，最容易踩的坑是「两种日志格式的坐标系不同」和
「按帧算的转向角随帧率变化」。这里钉住三件事：
1. 两种格式（本机 `motion.cursor_point` / 参照 `shape_track`+`screen_point`）都能读；
2. 参照格式的固定窗口偏移被消掉，不会伪装成跟随误差；
3. 曲率与反向密度是长度归一化的，改采样率时不应改变结论。
"""

import json
import math
import tempfile
import unittest
from pathlib import Path

from tools.compare_session_paths import load, metrics


def _write(payload) -> Path:
    fh = tempfile.NamedTemporaryFile("w", suffix=".json", delete=False, encoding="utf-8")
    json.dump(payload, fh, ensure_ascii=False)
    fh.close()
    return Path(fh.name)


def _ours_points(cursor, target, dt=0.05):
    return {
        "frames": [
            {
                "frame_idx": i,
                "time_offset_sec": i * dt,
                "motion": {
                    "cursor_point": list(cursor[i]),
                    "target_point": list(target[i]),
                    "motion_backend": "bezier",
                    "cursor_age_ms": 8.0,
                },
            }
            for i in range(len(cursor))
        ]
    }


def _ref_points(cursor, target, offset=(4.0, 114.0), dt=0.05):
    return {
        "frames": [
            {
                "source_time": 1000.0 + i * dt,
                "shape_track": {"initialized": True, "x": target[i][0], "y": target[i][1]},
                "input_control": {
                    "last_follow": {
                        "screen_point": [cursor[i][0] + offset[0], cursor[i][1] + offset[1]],
                        "moved": True,
                    }
                },
            }
            for i in range(len(cursor))
        ]
    }


LINE = [(float(x), 0.0) for x in range(0, 41, 10)]


class CompareSessionPathsTest(unittest.TestCase):
    def test_loads_ours_schema(self):
        tr = load(_write(_ours_points(LINE, LINE)), 0.0, "ours")
        self.assertEqual(len(tr), 5)
        self.assertEqual(tr.kind, "ours")
        self.assertEqual(tr.cx, [0.0, 10.0, 20.0, 30.0, 40.0])

    def test_reference_offset_is_removed(self):
        """参照格式的固定窗口偏移（screen_point 与 shape_track 不同原点）不该算成误差。"""
        tr = load(_write(_ref_points(LINE, LINE, offset=(4.0, 114.0))), 0.0, "ref")
        self.assertEqual(tr.kind, "ref")
        self.assertAlmostEqual(tr.cx[0], 0.0, places=6)
        self.assertAlmostEqual(tr.cy[0], 0.0, places=6)
        m = metrics(tr)
        self.assertLess(m["err_p50"], 1e-6)
        self.assertAlmostEqual(m["err_p90"], 0.0, places=6)

    def test_straight_line_has_no_reversal(self):
        m = metrics(load(_write(_ours_points(LINE, LINE)), 0.0, "line"))
        self.assertEqual(m["rev_pct"], 0.0)
        self.assertAlmostEqual(m["curv_p50"], 0.0, places=6)
        self.assertAlmostEqual(m["path_ratio"], 1.0, places=6)
        self.assertAlmostEqual(m["err_p50"], 0.0, places=6)

    def test_zigzag_reverses_every_step(self):
        zig = [(0.0, 0.0), (10.0, 0.0), (0.0, 0.0), (10.0, 0.0), (0.0, 0.0)]
        m = metrics(load(_write(_ours_points(zig, zig)), 0.0, "zigzag"))
        self.assertAlmostEqual(m["rev_pct"], 100.0, places=6)

    def test_curvature_is_length_normalized(self):
        """同一条直线，采样密一倍，曲率（°/100px）都该是 0，不会因步长变小而放大。"""
        dense = [(float(x), 0.0) for x in range(0, 101, 5)]
        sparse = [(float(x), 0.0) for x in range(0, 101, 20)]
        cd = metrics(load(_write(_ours_points(dense, dense)), 0.0, "dense"))["curv_p50"]
        cs = metrics(load(_write(_ours_points(sparse, sparse)), 0.0, "sparse"))["curv_p50"]
        self.assertAlmostEqual(cd, 0.0, places=6)
        self.assertAlmostEqual(cs, 0.0, places=6)

    def test_zero_length_path_does_not_crash(self):
        still = [(5.0, 5.0)] * 6
        m = metrics(load(_write(_ours_points(still, still)), 0.0, "still"))
        self.assertEqual(m["idle_pct"], 100.0)
        self.assertTrue(math.isnan(m["path_ratio"]) or m["path_ratio"] == 0.0)


if __name__ == "__main__":
    unittest.main()
