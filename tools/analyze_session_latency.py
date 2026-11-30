# -*- coding: utf-8 -*-
"""会话链路日志分析（跟随效率优化 阶段 B + 阶段 E 的指标口径）。

输入：`SessionLogger` 产出的 JSONL（首行 record_type=session_header，随后每帧一行）。
输出：
1. 全链路延迟拆解：采集→算法完成(infer)、采集→目标提交(capture_to_result)、
   目标提交→其后首次真实写指针(submit_to_cursor，按帧对齐量化)。
2. 与 UnifiedMonitor 同口径的跟随误差：mean / p50 / p90 / ≤8px / ≤16px 占比，
   并按目标速度分段（0–50 / 50–150 / 150–300 / >300 px/s）。

误差口径：`|cursor_point - target_point|`，cursor_point 为该帧时刻最近一次真实写入的指针位置，
与对方的 last_follow 字段口径一致（都是“识别目标 vs 已递送光标”，不是真值标定）。
跨场景（不同素材/游戏）指标不可直接对表，见 PLAN 第四节。

用法：
    python tools/analyze_session_latency.py outputs/sessions/xxx.jsonl
    python tools/analyze_session_latency.py xxx.jsonl --json outputs/report.json
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.motion_telemetry import summarize

SPEED_BUCKETS = ((0.0, 50.0), (50.0, 150.0), (150.0, 300.0), (300.0, float("inf")))


def load_session(path: str) -> tuple[dict, list[dict], dict | None]:
    header, frames, footer = {}, [], None
    with open(path, "r", encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            rec = json.loads(line)
            kind = rec.get("record_type")
            if kind == "session_header":
                header = rec
            elif kind == "session_footer":
                footer = rec
            elif rec.get("frame_idx") is not None:
                frames.append(rec)
    return header, frames, footer


def _pct(data: list[float], q: float) -> float | None:
    if not data:
        return None
    data = sorted(data)
    pos = (len(data) - 1) * q
    low = int(pos)
    high = min(low + 1, len(data) - 1)
    return data[low] + (data[high] - data[low]) * (pos - low)


def follow_metrics(errors: list[float]) -> dict:
    """与 UnifiedMonitor 对齐的误差统计（单位 px）。"""
    if not errors:
        return {"n": 0, "mean": None, "p50": None, "p90": None, "le8_pct": None, "le16_pct": None}
    n = len(errors)
    return {
        "n": n,
        "mean": round(sum(errors) / n, 2),
        "p50": round(_pct(errors, 0.50), 2),
        "p90": round(_pct(errors, 0.90), 2),
        "le8_pct": round(100.0 * sum(1 for e in errors if e <= 8.0) / n, 1),
        "le16_pct": round(100.0 * sum(1 for e in errors if e <= 16.0) / n, 1),
    }


def speed_bucket(speed: float) -> str:
    for low, high in SPEED_BUCKETS:
        if low <= speed < high:
            return f"{int(low)}-{int(high) if math.isfinite(high) else 'inf'}"
    return "unknown"


def analyze(frames: list[dict]) -> dict:
    motions = [f["motion"] for f in frames if f.get("motion")]
    capture_to_result = [m["capture_to_result_ms"] for m in motions if m.get("capture_to_result_ms") is not None]
    infer = [m["infer_ms"] for m in motions if m.get("infer_ms") is not None]

    # 目标提交→其后首次真实写指针（帧对齐，量化误差约为一个识别帧间隔）。
    writes = sorted(
        (m["capture_ts"] + m["last_cursor_write_offset_ms"] / 1000.0, m["cursor_point"])
        for m in motions
        if m.get("last_cursor_write_offset_ms") is not None and m.get("cursor_point")
    )
    write_times = [w[0] for w in writes]
    submit_to_cursor = []
    for m in motions:
        submit = m.get("target_submit_ts")
        if submit is None:
            continue
        later = [t for t in write_times if t >= submit]
        if later:
            submit_to_cursor.append((min(later) - submit) * 1000.0)

    # 跟随误差与目标速度分段
    errors, buckets = [], {name: [] for name in ("0-50", "50-150", "150-300", "300-inf")}
    prev = None
    for f in frames:
        m = f.get("motion")
        if not m or not m.get("target_point") or not m.get("cursor_point"):
            continue
        tx, ty = m["target_point"]
        cx, cy = m["cursor_point"]
        if not all(math.isfinite(v) for v in (tx, ty, cx, cy)):
            continue
        ts = m["capture_ts"]
        err = math.hypot(tx - cx, ty - cy)
        speed = 0.0
        if prev is not None:
            dt = ts - prev[0]
            if dt > 1e-6:
                speed = math.hypot(tx - prev[1], ty - prev[2]) / dt
        prev = (ts, tx, ty)
        errors.append(err)
        buckets[speed_bucket(speed)].append(err)

    return {
        "frames": len(frames),
        "frames_with_target": sum(1 for m in motions if m.get("target_point")),
        "latency_ms": {
            "infer": summarize(infer),
            "capture_to_result": summarize(capture_to_result),
            "submit_to_cursor": summarize(submit_to_cursor),
        },
        "follow_error_px": {
            "overall": follow_metrics(errors),
            "by_target_speed": {name: follow_metrics(vals) for name, vals in buckets.items()},
        },
    }


def format_report(result: dict, path: str) -> str:
    lines = [f"会话链路分析: {os.path.basename(path)}",
             f"帧数 {result['frames']}，含目标帧 {result['frames_with_target']}", "", "== 延迟拆解 (ms) =="]
    for name, stats in result["latency_ms"].items():
        lines.append(f"{name:20s} n={stats['n']:<5d} mean={stats['mean']} p50={stats['p50']} p95={stats['p95']} max={stats['max']}")
    lines += ["", "对方标杆（UnifiedMonitor，RTX2060+DirectML，仅对照）: capture_to_result p50=36.6 p95=49.1，infer mean=24.6",
              "", "== 跟随误差 (px，光标到识别目标) =="]
    ov = result["follow_error_px"]["overall"]
    lines.append(f"{'overall':12s} n={ov['n']:<5d} mean={ov['mean']} p50={ov['p50']} p90={ov['p90']} ≤8px={ov['le8_pct']}% ≤16px={ov['le16_pct']}%")
    for name, stats in result["follow_error_px"]["by_target_speed"].items():
        lines.append(f"{name:12s} n={stats['n']:<5d} mean={stats['mean']} p50={stats['p50']} p90={stats['p90']} ≤8px={stats['le8_pct']}% ≤16px={stats['le16_pct']}%")
    lines += ["", "对方标杆: overall mean=5.5 p50=2.8 ≤8px=93.4%；>300px/s 段 ≤8px=46.2%（跨场景不可直接对表）"]
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description="分析会话链路日志的延迟与跟随误差")
    parser.add_argument("session", help="SessionLogger 输出的 JSONL 文件")
    parser.add_argument("--json", dest="json_out", help="可选：把结果写成 JSON")
    args = parser.parse_args()

    _, frames, _ = load_session(args.session)
    if not frames:
        raise SystemExit("该文件没有帧记录（需要 schema>=4、含 motion 字段的会话日志）")
    result = analyze(frames)
    print(format_report(result, args.session))
    if args.json_out:
        os.makedirs(os.path.dirname(os.path.abspath(args.json_out)), exist_ok=True)
        with open(args.json_out, "w", encoding="utf-8") as fh:
            json.dump(result, fh, ensure_ascii=False, indent=2)
        print(f"\n指标已写入: {args.json_out}")


if __name__ == "__main__":
    main()
