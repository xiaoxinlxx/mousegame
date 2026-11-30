# -*- coding: utf-8 -*-
"""目标点平滑强度扫描：同一条真实目标时间线上把 τ 从 0 扫到 120 ms。

为什么不能直接比「用户分别跑的那几段」：
    40/80/120 ms 是三次不同对局，目标速度分布、转弯密度都不一样，误差差异
    里混着工况差异。这里用**同一段真实识别帧序列**回放，只改 `TARGET_SMOOTH_S`，
    其余参数（速度倍率、前馈、coast、settle）完全一致，差异只剩平滑本身。

两个层面分别看，因为它们回答的是两个不同问题：
    帧层（识别帧时刻的落点，与 compare_with_reference 同口径）——准不准；
    tick 层（120 Hz 递送的每一步）——顺不顺，即肉眼看到的那层抖动。

用法：
    python tools/sweep_target_smooth.py outputs/sessions/xxx.jsonl
    python tools/sweep_target_smooth.py xxx.jsonl --values 0 40 80 120 --min-speed 30
"""

from __future__ import annotations

import argparse
import json
import math
import statistics as st
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.analyze_smoothness import interpolated_truth, smoothness_metrics
from tools.compare_motion_modes import TICK_HZ, replay_backend
from tools.compare_with_reference import frame_metrics, load_ours, load_reference
from tools.motion_backends import BezierMotion


def mask_static(session: dict, min_speed: float) -> dict:
    """把「目标速度低于阈值」的帧光标置空，只留有效运动帧参与统计。

    真值仍用完整序列插值，所以遮罩不会改变误差基准，只是不让静止帧稀释均值。
    """
    ts, targets = session["ts"], session["targets"]
    truth = interpolated_truth(ts, targets)
    keep = [False] * len(ts)
    for i in range(1, len(ts)):
        if truth[i] is None or truth[i - 1] is None:
            continue
        dt = ts[i] - ts[i - 1]
        if dt <= 1e-6:
            continue
        v = math.hypot(truth[i][0] - truth[i - 1][0], truth[i][1] - truth[i - 1][1]) / dt
        if v >= min_speed:
            keep[i] = True
    out = dict(session)
    out["cursors"] = [c if keep[i] else None for i, c in enumerate(session["cursors"])]
    return out


def tick_jitter(ticks_t, ticks_cursor, ticks_target, moving_speed: float = 30.0) -> dict:
    """120 Hz 递送层的抖动指标（只看目标在动的 tick）。

    注意：真实输出是整数像素，低速时 1 个 tick 只有 0.5 px，`SetCursorPos` 会
    输出 1,0,1,0 的交错——这属于**整数量化**，不是算法抖动。所以方向反向率
    只统计单步 ≥2 px 的 tick，否则量化噪声会淹没真实的方向翻转。
    """
    truth = interpolated_truth(ticks_t, ticks_target)
    heads: list[float] = []
    rev = tot = 0
    steps = 0
    for i in range(1, len(ticks_t)):
        cur, prev = ticks_cursor[i], ticks_cursor[i - 1]
        if cur is None or prev is None or truth[i] is None or truth[i - 1] is None:
            continue
        dt = ticks_t[i] - ticks_t[i - 1]
        if dt <= 1e-6:
            continue
        v = math.hypot(truth[i][0] - truth[i - 1][0], truth[i][1] - truth[i - 1][1]) / dt
        if v < moving_speed:
            continue
        steps += 1
        d = math.hypot(cur[0] - prev[0], cur[1] - prev[1])
        if d < 2.0:
            continue
        heads.append(math.atan2(cur[1] - prev[1], cur[0] - prev[0]))
        if len(heads) >= 2:
            delta = abs(math.degrees(heads[-1] - heads[-2]))
            if delta > 180.0:
                delta = 360.0 - delta
            tot += 1
            if delta > 90.0:
                rev += 1
    return {
        "rev2_pct": round(100.0 * rev / max(1, tot), 2),
        "rev2_n": tot,
        "tick_moving": steps,
    }


def sample_ticks(ticks_t, ticks_cursor, eval_ts):
    sampled = []
    j = 0
    for t in eval_ts:
        while j + 1 < len(ticks_t) and ticks_t[j + 1] <= t:
            j += 1
        sampled.append(ticks_cursor[j])
    return sampled


def main() -> None:
    parser = argparse.ArgumentParser(description="目标点平滑强度扫描")
    parser.add_argument("file", help="我方会话 JSONL")
    parser.add_argument("--values", type=float, nargs="+",
                        default=[0.0, 20.0, 40.0, 60.0, 80.0, 120.0],
                        help="τ 取值（毫秒）")
    parser.add_argument("--min-speed", type=float, default=30.0,
                        help="只统计目标速度 ≥ 该值的帧（px/s）")
    parser.add_argument("--speed", type=float, default=1.8, help="速度倍率")
    parser.add_argument("--lead-ms", type=float, default=20.0)
    parser.add_argument("--coast-ms", type=float, default=100.0)
    parser.add_argument("--json", help="结果写 JSON")
    args = parser.parse_args()

    path = Path(args.file)
    base = load_ours(path) if path.suffix.lower() == ".jsonl" else load_reference(path)
    keep = [i for i, p in enumerate(base["targets"]) if p is not None]
    times = [base["ts"][i] for i in keep]
    points = [base["targets"][i] for i in keep]
    start = (points[0][0] - 40.0, points[0][1])
    eval_ts = times

    original = BezierMotion.TARGET_SMOOTH_S
    rows = []
    try:
        for ms in args.values:
            BezierMotion.TARGET_SMOOTH_S = ms / 1000.0
            ticks_t, ticks_cursor, ticks_target = replay_backend(
                "bezier", times, points, start, args.speed,
                feedforward=True, feedforward_lead_s=args.lead_ms / 1000.0,
                coast_s=args.coast_ms / 1000.0,
            )
            session = {
                "name": f"τ={ms:g}ms",
                "kind": "replay",
                "ts": eval_ts,
                "targets": [base["targets"][i] for i in keep],
                "cursors": sample_ticks(ticks_t, ticks_cursor, eval_ts),
                "infer_ms": [], "c2r_ms": [], "backends": {}, "params": {}, "paced": [],
            }
            m = frame_metrics(mask_static(session, args.min_speed))
            sm = smoothness_metrics(ticks_t, ticks_cursor, ticks_target)
            tj = tick_jitter(ticks_t, ticks_cursor, ticks_target, args.min_speed)
            rows.append({"tau_ms": ms, **m, "tick": {**tj,
                         "idle_pct": round(sm["idle_pct"], 1),
                         "pulse_ratio": round(sm["pulse_ratio"], 2),
                         "tick_dir50_p90": round(sm["dir50_p90"], 1)}})
    finally:
        BezierMotion.TARGET_SMOOTH_S = original

    print(f"== {base['name']}   有效运动帧 |v|≥{args.min_speed:g} px/s，"
          f"速度倍率 {args.speed:g}×，lead {args.lead_ms:g}ms")
    hdr = (f"{'τ(ms)':>6} | {'帧误差 mean':>10} {'p50':>6} {'p90':>6} {'≤8px':>6}"
           f" | {'反向%(≥2px)':>11} {'转向90':>7} {'脉动':>6} {'死tick%':>7}")
    print(hdr)
    print("-" * 78)
    for r in rows:
        t = r["tick"]
        print(f"{r['tau_ms']:>6g} | {r['err_mean']:>10.2f} {r['err_p50']:>6.2f} {r['err_p90']:>6.2f}"
              f" {r['err_le8_pct']:>5.1f}%"
              f" | {t['rev2_pct']:>10.2f}% {t['tick_dir50_p90']:>6.1f}°"
              f" {t['pulse_ratio']:>6.2f} {t['idle_pct']:>6.1f}%")

    print("\n== 分速度段帧误差 mean / p50 px")
    band_keys = ["50-150", "150-300", "300-inf"]
    head = f"{'τ(ms)':>6} | " + " | ".join(f"{k:>18}" for k in band_keys)
    print(head)
    print("-" * len(head))
    for r in rows:
        cells = []
        for k in band_keys:
            b = r["bands"].get(k)
            cells.append(f"{b['mean']:7.2f} / {b['p50']:6.2f}".rjust(18) if b else "—".rjust(18))
        print(f"{r['tau_ms']:>6g} | " + " | ".join(cells))

    if args.json:
        Path(args.json).write_text(json.dumps(rows, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"\n已写入 {args.json}")


if __name__ == "__main__":
    main()
