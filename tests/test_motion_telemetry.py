# -*- coding: utf-8 -*-
"""阶段 A/B：全链路埋点与延迟分析的离线回归（不依赖 Win32、不移动真实鼠标）。"""

from __future__ import annotations

import json
import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.motion_telemetry import MotionTelemetry, SessionJSONLWriter, summarize
from tools.analyze_session_latency import analyze, follow_metrics, load_session, speed_bucket


class SummarizeTest(unittest.TestCase):
    def test_empty(self):
        stats = summarize([])
        self.assertEqual(stats["n"], 0)
        self.assertIsNone(stats["p50"])

    def test_percentiles_and_none_filtered(self):
        stats = summarize([None, 10, 20, 30, 40])
        self.assertEqual(stats["n"], 4)
        self.assertEqual(stats["mean"], 25.0)
        self.assertEqual(stats["p50"], 25.0)
        self.assertEqual(stats["max"], 40.0)
        self.assertGreater(stats["p95"], stats["p50"])


class MotionTelemetryTest(unittest.TestCase):
    def test_frame_lifecycle_timestamps(self):
        tel = MotionTelemetry(enabled=True)
        tel.begin_frame(100.0)
        tel.mark_infer_done(100.012)
        tel.mark_target_submitted((500, 300), "bezier", {"speed": 1.5}, ts=100.015)
        tel.note_cursor_write((498, 301), "bezier", ts=100.020)
        rec = tel.close_frame()

        self.assertEqual(rec["infer_ms"], 12.0)
        self.assertEqual(rec["capture_to_result_ms"], 15.0)
        self.assertEqual(rec["target_point"], [500.0, 300.0])
        self.assertEqual(rec["cursor_point"], [498, 301])
        self.assertEqual(rec["last_cursor_write_offset_ms"], 20.0)
        self.assertEqual(rec["motion_params"]["speed"], 1.5)
        self.assertEqual(tel.recent_summary()["submit_to_cursor_ms"]["n"], 1)
        self.assertEqual(tel.recent_summary()["submit_to_cursor_ms"]["p50"], 5.0)

    def test_frame_without_target_keeps_keys(self):
        tel = MotionTelemetry(enabled=True)
        tel.begin_frame(50.0)
        tel.mark_infer_done(50.008)
        rec = tel.close_frame()
        self.assertIsNone(rec["capture_to_result_ms"])
        self.assertIsNone(rec["target_point"])
        self.assertIsNone(rec["cursor_point"])
        self.assertEqual(rec["infer_ms"], 8.0)
        # 没提交目标的帧（COUNTDOWN / COAST / LOST）参数必须是空 dict 而不是缺键，
        # 否则下游按 `frame["motion"]["motion_params"]` 取值会 KeyError。
        self.assertEqual(rec["motion_params"], {})

    def test_motion_params_are_snapshotted(self):
        """D-041：节拍/停顿配置必须能在日志里读出来，且是当帧的值快照。"""
        tel = MotionTelemetry(enabled=True)
        params = {
            "speed": 1.8,
            "output_hz": 250.0,
            "pause": {"enabled": True, "rate_hz": 0.4, "p50_ms": 60.0,
                      "sigma": 0.73, "max_err_px": 25.0},
        }
        tel.begin_frame(10.0)
        tel.mark_target_submitted((5, 6), "bezier", params, ts=10.01)
        rec = tel.close_frame()

        self.assertEqual(rec["motion_params"]["speed"], 1.8)
        self.assertEqual(rec["motion_params"]["output_hz"], 250.0)
        self.assertEqual(rec["motion_params"]["pause"]["rate_hz"], 0.4)
        self.assertEqual(rec["motion_params"]["pause"]["max_err_px"], 25.0)

        # 落盘后改调用方的参数（含嵌套 pause），不能污染已记录的帧。
        params["output_hz"] = 120.0
        params["pause"]["enabled"] = False
        self.assertEqual(rec["motion_params"]["output_hz"], 250.0)
        self.assertTrue(rec["motion_params"]["pause"]["enabled"])

    def test_motion_params_none_is_empty(self):
        tel = MotionTelemetry(enabled=True)
        tel.begin_frame(1.0)
        tel.mark_target_submitted((1, 2), "instant", None, ts=1.005)
        rec = tel.close_frame()
        self.assertEqual(rec["motion_params"], {})
        self.assertEqual(rec["motion_backend"], "instant")

    def test_close_without_begin_returns_none(self):
        tel = MotionTelemetry(enabled=True)
        self.assertIsNone(tel.close_frame())

    def test_disabled_is_inert(self):
        tel = MotionTelemetry(enabled=False)
        tel.begin_frame(1.0)
        tel.mark_infer_done(1.1)
        tel.mark_target_submitted((1, 2), "bezier", ts=1.2)
        tel.note_cursor_write((1, 2), "bezier", ts=1.3)
        self.assertIsNone(tel.close_frame())
        self.assertEqual(tel.recent_summary()["frames_recorded"], 0)


class SessionWriterTest(unittest.TestCase):
    def test_incremental_flush_and_reload(self):
        with tempfile.TemporaryDirectory() as tmp:
            writer = SessionJSONLWriter(tmp, prefix="unittest", flush_every=10, flush_interval=999)
            writer.write({"record_type": "session_header", "id": "s1"})
            for idx in range(25):
                writer.write({"frame_idx": idx, "motion": {"capture_to_result_ms": 10.0 + idx}})
            # 超过 flush_every 后即使未 close，磁盘上也必须已有完整行（增量写）。
            with open(writer.path, "r", encoding="utf-8") as fh:
                on_disk = [ln for ln in fh.read().splitlines() if ln.strip()]
            self.assertGreaterEqual(len(on_disk), 11)

            writer.write({"record_type": "session_footer", "id": "s1"})
            writer.close()
            header, frames, footer = load_session(writer.path)
            self.assertEqual(header["id"], "s1")
            self.assertEqual(len(frames), 25)
            self.assertEqual(footer["id"], "s1")
            self.assertEqual(frames[3]["frame_idx"], 3)


class AnalyzerTest(unittest.TestCase):
    def _frame(self, idx, ts, target, cursor, submit_lag_ms=10.0):
        motion = {
            "capture_ts": ts,
            "infer_ms": 8.0,
            "capture_to_result_ms": submit_lag_ms,
            "target_submit_ts": ts + submit_lag_ms / 1000.0,
            "target_point": list(target) if target else None,
            "cursor_point": list(cursor) if cursor else None,
            "last_cursor_write_offset_ms": 20.0 if cursor else None,
        }
        return {"frame_idx": idx, "motion": motion}

    def test_constant_velocity_follow_and_buckets(self):
        # 目标 200 px/s 匀速，光标恒定落后 6 px → 应落在 150-300 桶，误差恒为 6。
        frames = []
        for idx in range(60):
            ts = 100.0 + idx / 30.0
            tx = 1000.0 + 200.0 * (idx / 30.0)
            frames.append(self._frame(idx, ts, (tx, 500.0), (tx - 6.0, 500.0)))
        result = analyze(frames)
        overall = result["follow_error_px"]["overall"]
        self.assertEqual(overall["n"], 60)
        self.assertAlmostEqual(overall["mean"], 6.0, places=2)
        self.assertEqual(overall["le8_pct"], 100.0)
        bucket = result["follow_error_px"]["by_target_speed"]["150-300"]
        self.assertEqual(bucket["n"], 59)
        self.assertAlmostEqual(bucket["mean"], 6.0, places=2)
        self.assertEqual(result["latency_ms"]["capture_to_result"]["p50"], 10.0)
        # 写入时刻 = 采集+20ms，提交 = 采集+10ms → 提交到写入 10ms。
        self.assertAlmostEqual(result["latency_ms"]["submit_to_cursor"]["p50"], 10.0, places=1)

    def test_speed_bucket_boundaries(self):
        self.assertEqual(speed_bucket(0.0), "0-50")
        self.assertEqual(speed_bucket(49.9), "0-50")
        self.assertEqual(speed_bucket(50.0), "50-150")
        self.assertEqual(speed_bucket(300.0), "300-inf")

    def test_follow_metrics_thresholds(self):
        metrics = follow_metrics([2.0, 6.0, 9.0, 20.0])
        self.assertEqual(metrics["le8_pct"], 50.0)
        self.assertEqual(metrics["le16_pct"], 75.0)
        self.assertEqual(metrics["n"], 4)
        self.assertTrue(math.isfinite(metrics["p90"]))


if __name__ == "__main__":
    unittest.main()
