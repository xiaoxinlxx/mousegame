# -*- coding: utf-8 -*-
"""贴近静默扫描：同一条真实目标时间线上扫 保持带 / 退出带，其余参数不动。

为什么必须回放而不是比两局：
    保持带会把「我们该不该动」这件事改掉，误差、反向率、曲率全都会跟着变；
    只有固定同一条目标序列，差异才只剩静默参数本身。

口径（与 D-029 一致，便于直接对表）：
    帧层  —— 识别帧时刻的落点：误差、≤8 px 占比、反向率、曲率、静止帧占比；
    tick 层 —— 120 Hz 递送：真正写到游标上的比例（整数位置变化才算一次写）。

用法：
    python tools/sweep_settle_hold.py --session D:/Downloads/session_20261129_225546_1.json
    python tools/sweep_settle_hold.py --session x.json --pairs 2,4 3,6 4,8
"""

from __future__ import annotations

import argparse
import json
import math
import statistics as st
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.compare_motion_modes import TICK_HZ, replay_backend
from tools.compare_session_paths import load as load_track
from tools.motion_backends import BezierMotion


def frame_stats(ts, tx, ty, cx, cy) -> dict:
    """帧层指标。全部基于**整数化后的游标**，与真实写入一致。"""
    dx = np.diff(cx)
    dy = np.diff(cy)
    step = np.hypot(dx, dy)
    err = np.hypot(tx - cx, ty - cy)
    dt = np.diff(ts)
    with np.errstate(divide="ignore", invalid="ignore"):
        tv = np.hypot(np.diff(tx), np.diff(ty)) / np.where(dt > 0, dt, np.nan)
    tpath = float(np.nansum(np.hypot(np.diff(tx), np.diff(ty))))
    cpath = float(step.sum())

    # 反向率：单步 ≥2 px（整数量化下 1 px 交错不是方向），与前一步夹角 >120°
    rev = cnt = 0
    prev = None
    curv = []
    for i in range(len(step)):
        if step[i] < 2.0:
            prev = None
            continue
        if prev is not None:
            dot = (dx[i] * prev[0] + dy[i] * prev[1]) / (step[i] * prev[2])
            ang = math.degrees(math.acos(max(-1.0, min(1.0, dot))))
            cnt += 1
            if ang > 120.0:
                rev += 1
            curv.append(ang / max(1e-6, (step[i] + prev[2]) / 2.0) * 100.0)
        prev = (dx[i], dy[i], step[i])

    # 方向一致性：目标在快走且我们跟得住时，游标位移与目标位移的夹角
    ok = (tv > 150.0) & (err[1:] < 20.0) & ~np.isnan(tv)
    if ok.sum() >= 20:
        a = np.stack([np.diff(tx), np.diff(ty)], 1)[ok]
        b = np.stack([dx, dy], 1)[ok]
        na = np.linalg.norm(a, axis=1)
        nb = np.linalg.norm(b, axis=1)
        keep = (na > 1e-6) & (nb > 1e-6)
        cosang = np.sum(a[keep] * b[keep], 1) / (na[keep] * nb[keep])
        ang = np.degrees(np.arccos(np.clip(cosang, -1.0, 1.0)))
        dir_p50, dir_p90 = float(np.median(ang)), float(np.percentile(ang, 90))
    else:
        dir_p50 = dir_p90 = float("nan")

    return {
        "err_p50": float(np.median(err)),
        "err_p90": float(np.percentile(err, 90)),
        "err_le8": float(100.0 * (err <= 8.0).mean()),
        "rev_pct": 100.0 * rev / max(1, cnt),
        "curv_p50": float(np.median(curv)) if curv else float("nan"),
        "path_ratio": cpath / tpath if tpath > 0 else float("nan"),
        "static_pct": float(100.0 * (step < 0.5).mean()),
        "cursor_speed_p50": float(np.median(step / np.where(dt > 0, dt, np.nan))),
        "dir_p50": dir_p50,
        "dir_p90": dir_p90,
    }


def hold_runs(ticks_t, ticks_cursor, ticks_target) -> dict:
    """停顿结构：连续不写游标的时长分布，以及停顿时目标在不在快走。

    冻结在「目标慢」时是人味，在「目标快」时是卡顿——同样多的静止帧，含义相反。
    """
    runs = []
    run_start = None
    fast_ticks = 0
    hold_ticks = 0
    prev = None
    for i, c in enumerate(ticks_cursor):
        moving_fast = False
        if i > 0 and ticks_target[i] and ticks_target[i - 1]:
            dt = ticks_t[i] - ticks_t[i - 1]
            if dt > 1e-6:
                v = math.hypot(ticks_target[i][0] - ticks_target[i - 1][0],
                               ticks_target[i][1] - ticks_target[i - 1][1]) / dt
                moving_fast = v > 100.0
        if c is None:
            if run_start is not None:
                runs.append((i - run_start) * (ticks_t[1] - ticks_t[0]) * 1000.0)
                run_start = None
            prev = None
            continue
        if prev is not None and c == prev:
            if run_start is None:
                run_start = i - 1
            hold_ticks += 1
            if moving_fast:
                fast_ticks += 1
        else:
            if run_start is not None:
                runs.append((i - run_start) * (ticks_t[1] - ticks_t[0]) * 1000.0)
                run_start = None
        prev = c
    if run_start is not None:
        runs.append((len(ticks_cursor) - run_start) * (ticks_t[1] - ticks_t[0]) * 1000.0)
    runs = [r for r in runs if r >= 4.0]
    return {
        "hold_ms_p50": float(st.median(runs)) if runs else 0.0,
        "hold_ms_p90": float(np.percentile(runs, 90)) if runs else 0.0,
        "hold_runs": len(runs),
        "hold_fast_pct": 100.0 * fast_ticks / max(1, hold_ticks),
    }


def tick_stats(ticks_cursor) -> dict:
    """tick 层：真正产生游标写入的比例（整数位置变化才算一次写）。"""
    writes = static = total = 0
    prev = None
    for c in ticks_cursor:
        if c is None:
            prev = None
            continue
        if prev is not None:
            total += 1
            if c == prev:
                static += 1
            else:
                writes += 1
        prev = c
    return {
        "write_pct": 100.0 * writes / max(1, total),
        "hold_tick_pct": 100.0 * static / max(1, total),
    }


def sample(ticks_t, ticks_cursor, eval_ts):
    out = []
    j = 0
    for t in eval_ts:
        while j + 1 < len(ticks_t) and ticks_t[j + 1] <= t:
            j += 1
        out.append(ticks_cursor[j])
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description="贴近静默参数扫描")
    ap.add_argument("--session", required=True, help="我方会话 JSON/JSONL（提供目标时间线）")
    ap.add_argument("--pairs", nargs="+", default=["0,0", "2,4", "3,6", "4,8", "5,10"],
                    help="保持带,退出带 组合（px），0,0 为关闭基线")
    ap.add_argument("--max-speed", type=float, default=45.0, help="启用静默的目标速度上限 px/s")
    ap.add_argument("--settle", type=float, default=None,
                    help="贴脸死区半径（默认用当前配置值，便于对齐实机）")
    ap.add_argument("--speed", type=float, default=1.8)
    ap.add_argument("--lead-ms", type=float, default=20.0)
    ap.add_argument("--coast-ms", type=float, default=100.0)
    ap.add_argument("--skip-start", type=float, default=3.0)
    ap.add_argument("--json", help="结果写 JSON")
    args = ap.parse_args()

    tr = load_track(Path(args.session), args.skip_start)
    keep = [i for i, t in enumerate(tr.t) if t >= args.skip_start and tr.tx[i] is not None]
    times = [tr.t[i] for i in keep]
    points = [(tr.tx[i], tr.ty[i]) for i in keep]
    ref_cursor = [(tr.cx[i], tr.cy[i]) for i in keep]
    start = (points[0][0] - 40.0, points[0][1])

    # 基线：录下来的那一局（不是回放），作为「现在什么样」的参照
    base = frame_stats(np.array(times), np.array([p[0] for p in points]),
                       np.array([p[1] for p in points]),
                       np.array([c[0] for c in ref_cursor]),
                       np.array([c[1] for c in ref_cursor]))

    orig = (BezierMotion.HOLD_ENTER_PX, BezierMotion.HOLD_EXIT_PX,
            BezierMotion.HOLD_MAX_TARGET_SPEED, BezierMotion.SETTLE_PX)
    if args.settle is not None:
        BezierMotion.SETTLE_PX = args.settle
    rows = []
    try:
        for spec in args.pairs:
            enter_s, exit_s = spec.split(",")
            enter, exit_ = float(enter_s), float(exit_s)
            BezierMotion.HOLD_ENTER_PX = enter
            BezierMotion.HOLD_EXIT_PX = max(exit_, enter)
            BezierMotion.HOLD_MAX_TARGET_SPEED = args.max_speed
            ticks_t, ticks_cursor, ticks_target = replay_backend(
                "bezier", times, points, start, args.speed,
                feedforward=True, feedforward_lead_s=args.lead_ms / 1000.0,
                coast_s=args.coast_ms / 1000.0,
            )
            sampled = sample(ticks_t, ticks_cursor, times)
            good = [(i, c) for i, c in enumerate(sampled) if c is not None]
            idx = [i for i, _ in good]
            f = frame_stats(np.array([times[i] for i in idx]),
                            np.array([points[i][0] for i in idx]),
                            np.array([points[i][1] for i in idx]),
                            np.array([c[0] for _, c in good]),
                            np.array([c[1] for _, c in good]))
            rows.append({"enter": enter, "exit": exit_, **f, **tick_stats(ticks_cursor),
                         **hold_runs(ticks_t, ticks_cursor, ticks_target)})
    finally:
        (BezierMotion.HOLD_ENTER_PX, BezierMotion.HOLD_EXIT_PX,
         BezierMotion.HOLD_MAX_TARGET_SPEED, BezierMotion.SETTLE_PX) = orig

    hdr = (f"{'保持/退出':>10} | {'误差p50':>7} {'p90':>6} {'≤8px':>6}"
           f" | {'反向%':>6} {'曲率':>6} {'静止%':>6} {'路径比':>6}"
           f" | {'方向p50':>7} {'写游标%':>7} {'停顿ms':>7} {'最长':>6}")
    print(f"== {tr.label}  静默上限 {args.max_speed:g} px/s  速度 {args.speed:g}×  "
          f"lead {args.lead_ms:g}ms")
    print(f"{'实测(该局)':>10} | {base['err_p50']:>7.2f} {base['err_p90']:>6.2f} {base['err_le8']:>5.1f}%"
          f" | {base['rev_pct']:>6.2f} {base['curv_p50']:>6.1f} {base['static_pct']:>6.1f}"
          f" {base['path_ratio']:>6.3f} | {base['dir_p50']:>7.1f} {'—':>7}")
    print(hdr)
    print("-" * len(hdr))
    for r in rows:
        tag = "关闭" if r["enter"] <= 0 else f"{r['enter']:g}/{r['exit']:g}"
        print(f"{tag:>10} | {r['err_p50']:>7.2f} {r['err_p90']:>6.2f} {r['err_le8']:>5.1f}%"
              f" | {r['rev_pct']:>6.2f} {r['curv_p50']:>6.1f} {r['static_pct']:>6.1f}"
              f" {r['path_ratio']:>6.3f} | {r['dir_p50']:>7.1f} {r['write_pct']:>6.1f}%"
              f" {r['hold_ms_p50']:>7.0f} {r['hold_ms_p90']:>6.0f}")

    if args.json:
        Path(args.json).write_text(json.dumps({"baseline": base, "rows": rows},
                                              ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"\n已写入 {args.json}")


if __name__ == "__main__":
    main()
