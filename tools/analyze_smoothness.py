"""跟随流畅度分析：把会话/合成场景的目标流重放一遍，量化“顿挫”而不只是平均误差。

平均跟随误差小并不等于看起来顺滑：光标可能 30% 的时间完全不动、再用一次
16 px 的冲刺补上来，误差指标看不到，眼睛却看得很清楚。本工具因此额外统计：

- 停顿率 idle%：目标在动、光标整数坐标却不变（120 Hz tick 计）；
- 单 tick 位移分布 step p50/p99：量化“一顿一冲”的冲程；
- 速度抖动 |Δv| p95 与换向率：量化顿挫与左右摆；
- 按目标速度分段的跟随误差：确认流畅度改善不是拿滞后来换的。

用法:
    python tools/analyze_smoothness.py <session.jsonl> [--speed 1.8]
    python tools/analyze_smoothness.py --synthetic circle --speed 1.8
    python tools/analyze_smoothness.py <session> --legacy      # 关掉阶段 F 做 A/B
"""

from __future__ import annotations

import argparse
import json
import math
import statistics as st
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from tools.compare_motion_modes import load_target_timeline, replay_backend  # noqa: E402
from tools.motion_backends import BezierMotion  # noqa: E402
from tools.synthetic_scenes import SCENES, make_scene  # noqa: E402

MOVE_EPS_PX = 0.5          # 整数坐标下位移不超过该值视为这一 tick 没动
MOVING_SPEED = 60.0        # 目标速度高于该值才算“目标在动”
SPEED_WINDOW_S = 0.12      # 目标速度估计窗口


def _first_cursor(session_path: Path) -> tuple[float, float] | None:
    """仅在 schema>=4 的会话 JSONL 里能拿到起始光标；其它输入返回 None。"""
    if Path(session_path).suffix.lower() != ".jsonl":
        return None
    for line in Path(session_path).read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line:
            continue
        try:
            data = json.loads(line)
        except json.JSONDecodeError:
            continue
        if not isinstance(data, dict):
            continue
        motion = data.get("motion") or {}
        point = motion.get("cursor_point")
        if point and motion.get("target_point"):
            return float(point[0]), float(point[1])
    return None


def _target_speed(ticks_t, ticks_target, index: int) -> float:
    back = max(0, index - int(round(SPEED_WINDOW_S * 120)))
    if ticks_target[index] is None or ticks_target[back] is None:
        return 0.0
    span = ticks_t[index] - ticks_t[back]
    if span <= 1e-6:
        return 0.0
    a, b = ticks_target[back], ticks_target[index]
    return math.hypot(b[0] - a[0], b[1] - a[1]) / span


def smoothness_metrics(ticks_t, ticks_cursor, ticks_target) -> dict:
    steps: list[float] = []
    speeds: list[float] = []
    idle = 0
    moving_ticks = 0
    accel: list[float] = []
    reversals = 0
    headings: list[float] = []
    for i in range(1, len(ticks_t)):
        cur, prev = ticks_cursor[i], ticks_cursor[i - 1]
        if cur is None or prev is None:
            headings = []
            continue
        dt = ticks_t[i] - ticks_t[i - 1]
        if dt <= 1e-6:
            continue
        d = math.hypot(cur[0] - prev[0], cur[1] - prev[1])
        if _target_speed(ticks_t, ticks_target, i) > MOVING_SPEED:
            moving_ticks += 1
            if d <= MOVE_EPS_PX:
                idle += 1
        steps.append(d)
        speeds.append(d / dt)
        if d > MOVE_EPS_PX:
            headings.append(math.atan2(cur[1] - prev[1], cur[0] - prev[0]))
            if len(headings) >= 2:
                delta = abs(math.degrees(headings[-1] - headings[-2]))
                if delta > 180.0:
                    delta = 360.0 - delta
                if delta > 90.0:
                    reversals += 1
    for i in range(1, len(speeds)):
        accel.append(abs(speeds[i] - speeds[i - 1]))

    def q(values: list[float], frac: float) -> float:
        if not values:
            return 0.0
        ordered = sorted(values)
        return ordered[min(len(ordered) - 1, int(len(ordered) * frac))]

    moving_steps = [s for s in steps if s > 0.0]
    return {
        "ticks": len(steps),
        "idle_pct": 100.0 * idle / max(1, moving_ticks),
        "moving_ticks": moving_ticks,
        "step_p50": q(steps, 0.5),
        "step_p90": q(steps, 0.9),
        "step_p99": q(steps, 0.99),
        "step_max": max(steps) if steps else 0.0,
        "speed_mean": st.mean(speeds) if speeds else 0.0,
        "accel_p95": q(accel, 0.95),
        "accel_mean": st.mean(accel) if accel else 0.0,
        "reversal_pct": 100.0 * reversals / max(1, len(moving_steps)),
        "moving_px": sum(moving_steps),
        **pulse_metrics(ticks_t, ticks_cursor, ticks_target),
        **direction_stability(ticks_t, ticks_cursor),
    }


def pulse_metrics(ticks_t, ticks_cursor, ticks_target, bin_s: float = 0.01, bins: int = 6) -> dict:
    """识别周期内的速度脉动：按“距上一次目标更新”的时间分箱统计光标速度。

    目标只在识别帧更新（本机约 21 Hz）。若路径/落点按帧规划，光标会在一帧内
    “先冲后停”，肉眼就是 21 Hz 的顿挫；峰值/谷值比越高越明显。
    """
    samples: list[tuple[float, float]] = []
    last_point = None
    last_change_t = None
    for i, (t, point) in enumerate(zip(ticks_t, ticks_target)):
        if point is not None and (last_point is None or point != last_point):
            last_point, last_change_t = point, t
        if last_change_t is None or ticks_cursor[i] is None or ticks_cursor[i - 1] is None:
            continue
        dt = ticks_t[i] - ticks_t[i - 1]
        if dt <= 1e-6:
            continue
        a, b = ticks_cursor[i - 1], ticks_cursor[i]
        samples.append((t - last_change_t, math.hypot(b[0] - a[0], b[1] - a[1]) / dt))
    buckets: dict[int, list[float]] = {}
    for age, speed in samples:
        index = int(age / bin_s)
        if 0 <= index < bins:
            buckets.setdefault(index, []).append(speed)
    means = [st.mean(v) for v in buckets.values() if v]
    if len(means) < 2:
        return {"pulse_ratio": 0.0, "pulse_mean_speed": st.mean(means) if means else 0.0}
    return {"pulse_ratio": max(means) / max(1.0, min(means)), "pulse_mean_speed": st.mean(means)}


def direction_stability(ticks_t, ticks_cursor, window_s: float = 0.05) -> dict:
    """50 ms 尺度的转向稳定性（比逐 tick 航向更接近肉眼观感：1 px 抖动不可见，
    ±5 px 的摆动很明显）。"""
    headings: list[tuple[float, float]] = []
    for i in range(len(ticks_t)):
        if ticks_cursor[i] is None:
            continue
        k = i
        while k > 0 and ticks_t[i] - ticks_t[k] < window_s:
            k -= 1
        if i - k < 2 or ticks_cursor[k] is None:
            continue
        dx = ticks_cursor[i][0] - ticks_cursor[k][0]
        dy = ticks_cursor[i][1] - ticks_cursor[k][1]
        if math.hypot(dx, dy) < 1.5:
            continue
        headings.append((ticks_t[i], math.atan2(dy, dx)))
    deltas: list[float] = []
    for (ta, ha), (tb, hb) in zip(headings, headings[1:]):
        if tb - ta > 0.09:
            continue
        delta = abs(math.degrees(hb - ha))
        deltas.append(360.0 - delta if delta > 180.0 else delta)
    if not deltas:
        return {"dir50_p90": 0.0, "dir50_over45_pct": 0.0}
    deltas.sort()
    return {
        "dir50_p90": deltas[min(len(deltas) - 1, int(len(deltas) * 0.9))],
        "dir50_over45_pct": 100.0 * sum(1 for d in deltas if d > 45.0) / len(deltas),
    }



def interpolated_truth(ticks_t, ticks_target) -> list[tuple[float, float] | None]:
    """把按帧给出的目标点线性插值成逐 tick 真值。

    目标只在识别帧更新，两次更新之间它实际上是线性移动的。拿“上一帧的旧值”
    当参照会系统性地奖励滞后、惩罚预测（const400@30fps 凭空多 13 px），
    所以误差一律对插值真值计算。
    """
    truth: list[tuple[float, float] | None] = [None] * len(ticks_t)
    last_idx = None
    for i, point in enumerate(ticks_target):
        if point is None:
            continue
        if last_idx is None:
            for j in range(0, i + 1):
                truth[j] = point
        else:
            t0, p0 = ticks_t[last_idx], ticks_target[last_idx]
            span = ticks_t[i] - t0
            for j in range(last_idx, i + 1):
                frac = 0.0 if span <= 1e-9 else (ticks_t[j] - t0) / span
                truth[j] = (p0[0] + (point[0] - p0[0]) * frac, p0[1] + (point[1] - p0[1]) * frac)
        last_idx = i
    if last_idx is not None:
        for j in range(last_idx, len(truth)):
            truth[j] = ticks_target[last_idx]
    return truth


def error_bands(ticks_t, ticks_cursor, ticks_target, max_truth_speed: float = 1200.0) -> dict:
    """跟随误差（对插值真值），按真值速度分段。

    `max_truth_speed` 用于剔除“瞬移”样本：steps 场景里目标一帧跳 100 px，
    插值真值速度高达 3000 px/s，这类样本只会把均值淹没，不代表跟随能力。
    """
    truth = interpolated_truth(ticks_t, ticks_target)
    bands = [(0.0, 50.0), (50.0, 150.0), (150.0, 300.0), (300.0, math.inf)]
    buckets: dict[str, list[float]] = {f"{int(lo)}-{('inf' if hi == math.inf else int(hi))}": [] for lo, hi in bands}
    every: list[float] = []
    for i, (cur, point) in enumerate(zip(ticks_cursor, truth)):
        if cur is None or point is None:
            continue
        speed = _target_speed(ticks_t, truth, i)
        if speed > max_truth_speed:
            continue
        err = math.hypot(cur[0] - point[0], cur[1] - point[1])
        every.append(err)
        for lo, hi in bands:
            if lo <= speed < hi:
                buckets[f"{int(lo)}-{('inf' if hi == math.inf else int(hi))}"].append(err)
                break

    def summary(values: list[float]) -> dict:
        if not values:
            return {"n": 0}
        ordered = sorted(values)
        return {
            "n": len(values),
            "mean": st.mean(values),
            "p50": ordered[len(ordered) // 2],
            "p90": ordered[min(len(ordered) - 1, int(len(ordered) * 0.9))],
        }

    return {"overall": summary(every), "bands": {k: summary(v) for k, v in buckets.items()}}


def main() -> None:
    parser = argparse.ArgumentParser(description="跟随流畅度分析（重放会话/合成场景）")
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("session", nargs="?", help="真实会话 JSONL")
    source.add_argument("--synthetic", choices=SCENES, help="改用合成场景")
    parser.add_argument("--backend", default="bezier", choices=["bezier", "damped", "abcurves"])
    parser.add_argument("--speed", type=float, default=1.8, help="速度倍率（与实机滑块一致）")
    parser.add_argument("--lead-ms", type=float, default=20.0, help="前馈提前量（D-020 起代码默认 20）")
    parser.add_argument("--coast-ms", type=float, default=100.0)
    parser.add_argument("--legacy", action="store_true", help="关闭阶段 F（A/B 对照）")
    parser.add_argument("--set", action="append", default=[], metavar="KEY=VALUE",
                        help="覆盖 BezierMotion 类常量做扫参，如 --set PACE_GAIN=6")
    parser.add_argument("--json", help="把结果写成 JSON")
    args = parser.parse_args()

    if args.legacy:
        # 完整退回阶段 D（D-019）行为：逐帧规划到冻结落点 + 2× 目标速度递送。
        BezierMotion.CONTINUOUS_FOLLOW = False
        BezierMotion.CONTINUOUS_PACE = False
        BezierMotion.PACE_SLEW_S = 0.0
        BezierMotion.HARD_STEP_CLAMP = False
        BezierMotion.FF_EXTRAPOLATE_AGE = False
    for item in args.set:
        key, _, raw = item.partition("=")
        key = key.strip()
        if not hasattr(BezierMotion, key):
            raise SystemExit(f"未知参数: {key}")
        current = getattr(BezierMotion, key)
        if isinstance(current, bool):
            setattr(BezierMotion, key, raw.strip().lower() in ("1", "true", "yes", "on"))
        elif isinstance(current, (int, float)):
            setattr(BezierMotion, key, type(current)(float(raw)))
        else:
            setattr(BezierMotion, key, raw)

    if args.synthetic:
        times, targets, info = make_scene(args.synthetic, fps=30.0)
        first = next((t for t in targets if t), None)
        start = (first[0] - 40.0, first[1]) if first else (0.0, 0.0)
    else:
        session_path = Path(args.session)
        times, targets, info = load_target_timeline(session_path)
        start = _first_cursor(session_path) or next((t for t in targets if t), (0.0, 0.0))

    ticks_t, ticks_cursor, ticks_target = replay_backend(
        args.backend, times, targets, start, args.speed,
        feedforward=True, feedforward_lead_s=args.lead_ms / 1000.0, coast_s=args.coast_ms / 1000.0,
    )
    smooth = smoothness_metrics(ticks_t, ticks_cursor, ticks_target)
    errs = error_bands(ticks_t, ticks_cursor, ticks_target)

    label = args.synthetic or Path(args.session).name
    print(f"== {label} | {args.backend} | {args.speed:g}x | {'legacy' if args.legacy else 'stage-F'}")
    print(f"   ticks={smooth['ticks']}  idle={smooth['idle_pct']:.1f}%  step p50={smooth['step_p50']:.2f} "
          f"p90={smooth['step_p90']:.2f} p99={smooth['step_p99']:.2f} max={smooth['step_max']:.2f} px")
    print(f"   速度 |Δv| p95={smooth['accel_p95']:.0f} px/s/tick  换向率={smooth['reversal_pct']:.1f}%  "
          f"帧内脉动={smooth['pulse_ratio']:.1f}×  50ms 转向 p90={smooth['dir50_p90']:.1f}° "
          f"(>45° {smooth['dir50_over45_pct']:.1f}%)")
    overall = errs["overall"]
    print(f"   误差 mean={overall['mean']:.2f} p50={overall['p50']:.2f} p90={overall['p90']:.2f} px (n={overall['n']})")
    for name, band in errs["bands"].items():
        if not band.get("n"):
            continue
        print(f"     {name:>8} px/s  n={band['n']:<5} mean={band['mean']:6.2f} p50={band['p50']:6.2f} p90={band['p90']:6.2f}")

    if args.json:
        Path(args.json).write_text(json.dumps(
            {"source": label, "backend": args.backend, "speed": args.speed,
             "legacy": args.legacy, "smoothness": smooth, "errors": errs,
             "info": info}, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"   已写入 {args.json}")


if __name__ == "__main__":
    main()
