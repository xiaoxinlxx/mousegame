"""会话切段（`compare_with_reference.split_by_param`）的行为约束。

用途：一次实机会话里用户会把滑块拖过多个值（40→80→120），日志是连在一起的一条。
切段必须做到：按逐帧参数值切开、缺参数的帧向前填充、切滑块时的零碎过渡段丢掉、
每段自己的时间轴从 0 开始（否则方向窗/速度计算会跨段串味）。
"""

import unittest

from tools.compare_with_reference import split_by_param


def _session(values):
    """构造最小会话：values 里 None 表示该帧没有 motion_params（沿用上一帧）。"""
    ts = [i * 0.05 for i in range(len(values))]
    frame_params = [{} if v is None else {"target_smooth_ms": v} for v in values]
    return {
        "name": "fake",
        "kind": "ours",
        "ts": ts,
        "targets": [(100.0, 100.0)] * len(values),
        "cursors": [(90.0, 100.0)] * len(values),
        "infer_ms": [],
        "c2r_ms": [],
        "backends": {},
        "params": {},
        "paced": [],
        "frame_params": frame_params,
    }


class SplitByParamTests(unittest.TestCase):
    def test_cuts_at_value_change_and_forward_fills(self):
        # 400 帧 40 ms（其中夹着无参数帧）→ 400 帧 80 ms
        values = [40.0] * 200 + [None] * 200 + [80.0] * 400
        pieces = split_by_param(_session(values), "target_smooth_ms", min_frames=120)
        self.assertEqual([p["params"]["target_smooth_ms"] for p in pieces], [40.0, 80.0])
        self.assertEqual(len(pieces[0]["ts"]), 400)
        self.assertEqual(len(pieces[1]["ts"]), 400)

    def test_time_axis_rebased_per_piece(self):
        values = [40.0] * 200 + [120.0] * 200
        pieces = split_by_param(_session(values), "target_smooth_ms")
        self.assertAlmostEqual(pieces[0]["ts"][0], 0.0)
        self.assertAlmostEqual(pieces[1]["ts"][0], 0.0)
        self.assertAlmostEqual(pieces[1]["ts"][-1], 199 * 0.05)

    def test_short_transition_run_is_dropped(self):
        # 中间只有 10 帧的 60 ms：切滑块时的零碎帧，不该单独成段
        values = [40.0] * 200 + [60.0] * 10 + [40.0] * 200
        pieces = split_by_param(_session(values), "target_smooth_ms", min_frames=120)
        self.assertEqual(len(pieces), 2)
        for piece in pieces:
            self.assertEqual(piece["params"]["target_smooth_ms"], 40.0)

    def test_missing_key_returns_whole_session(self):
        session = _session([None] * 300)
        pieces = split_by_param(session, "target_smooth_ms")
        self.assertEqual(len(pieces), 1)
        self.assertIs(pieces[0], session)


if __name__ == "__main__":
    unittest.main()
