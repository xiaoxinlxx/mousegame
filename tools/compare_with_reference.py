# -*- coding: utf-8 -*-
"""把「我方会话（JSONL，schema 4）」与「对方成品程序会话（JSON，schema 5）」放到同一把尺子上。

为什么需要这个脚本：
    `analyze_smoothness.py` 是对 120 Hz 重放 tick 做的内部体检，而对方日志只有
    识别帧粒度的光标落点，两者的采样率不同，直接比 `|Δv|`、帧内脉动没有意义。
    这里改用**两边都有的东西**：
      1) 每识别帧的「目标点 / 光标点 / 时间戳」，按**插值真值**算跟随误差；
      2) 同一帧率下的「目标这一步走了多少 / 光标这一步走了多少」；
      3) 50 ms 尺度的方向稳定性（对帧采样同样成立）；
      4) 目标速度分段（把慢/快两种工况放在同一速度段里比，避免工况差异冒充能力差异）。
    对方的光标序列是逐帧落点（HumanPursuitFilter 60 Hz × 2 子步），我方用日志里的
    `motion.cursor_point`，都是「识别帧时刻的光标位置」，因而可比。

用法：
    python tools/compare_with_reference.py outputs/sessions/a.jsonl D:/Downloads/b.json
    python tools/compare_with_reference.py --json outputs/reference_vs_ours.json <files...>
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

from tools.analyze_smoothness import direction_stability, error_bands, interpolated_truth


# ---------------------------------------------------------------- 载入

def load_ours(path: Path) -> dict:
    """我方会话：JSONL，逐帧 motion.target_point / motion.cursor_point。"""
    from tools.analyze_session_latency import load_session

    header, frames, _ = load_session(str(path))
    ts: list[float] = []
    targets: list[tuple[float, float] | None] = []
    cursors: list[tuple[float, float] | None] = []
    infer: list[float] = []
    c2r: list[float] = []
    backends: dict[str, int] = {}
    paced: list[int] = []
    frame_params: list[dict] = []
    for frame in frames:
        motion = frame.get("motion")
        if not motion or motion.get("capture_ts") is None:
            continue
        frame_params.append(motion.get("motion_params") or {})
        ts.append(float(motion["capture_ts"]))
        point = motion.get("target_point")
        targets.append((float(point[0]), float(point[1])) if point else None)
        cur = motion.get("cursor_point")
        cursors.append((float(cur[0]), float(cur[1])) if cur else None)
        if motion.get("infer_ms") is not None:
            infer.append(float(motion["infer_ms"]))
        if motion.get("capture_to_result_ms") is not None:
            c2r.append(float(motion["capture_to_result_ms"]))
        name = motion.get("motion_backend") or "?"
        backends[name] = backends.get(name, 0) + 1
        if motion.get("paced_substeps") is not None:
            paced.append(int(motion["paced_substeps"]))
    if len(ts) < 10:
        raise SystemExit(f"{path.name}: 可用帧不足")
    origin = ts[0]
    params = next((f["motion"]["motion_params"] for f in frames
                   if f.get("motion") and f["motion"].get("motion_params")), {}) or {}
    return {
        "name": path.stem,
        "kind": "ours",
        "ts": [t - origin for t in ts],
        "targets": targets,
        "cursors": cursors,
        "infer_ms": infer,
        "c2r_ms": c2r,
        "backends": backends,
        "params": params,
        "frame_params": frame_params,
        "paced": paced,
    }


def load_reference(path: Path) -> dict:
    """对方会话：JSON，frames[*].shape_track 与 input_control.last_follow.screen_point。"""
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    ts: list[float] = []
    targets: list[tuple[float, float] | None] = []
    cursors: list[tuple[float, float] | None] = []
    paced: list[int] = []
    c2r: list[float] = []
    proc: list[float] = []
    deliveries: dict[str, int] = {}
    moved_true = 0
    for frame in data.get("frames") or []:
        t = frame.get("source_time")
        if t is None:
            continue
        ts.append(float(t))
        track = frame.get("shape_track") or {}
        if track.get("initialized") and track.get("x") is not None and track.get("y") is not None:
            targets.append((float(track["x"]), float(track["y"])))
        else:
            targets.append(None)
        control = frame.get("input_control") or {}
        last = control.get("last_follow") or {}
        point = last.get("screen_point")
        if point and last.get("moved"):
            cursors.append((float(point[0]), float(point[1])))
            moved_true += 1
        else:
            cursors.append(None)
        if last.get("paced_substeps") is not None:
            paced.append(int(last["paced_substeps"]))
        name = last.get("delivery") or "none"
        deliveries[name] = deliveries.get(name, 0) + 1
        if frame.get("elapsed_capture_to_result_ms") is not None:
            c2r.append(float(frame["elapsed_capture_to_result_ms"]))
        if frame.get("processing_ms") is not None:
            proc.append(float(frame["processing_ms"]))
    if len(ts) < 10:
        raise SystemExit(f"{path.name}: 可用帧不足")
    origin = ts[0]
    return {
        "name": data.get("id") or Path(path).stem,
        "kind": "reference",
        "ts": [t - origin for t in ts],
        "targets": targets,
        "cursors": cursors,
        "infer_ms": proc,
        "c2r_ms": c2r,
        "backends": {},
        "params": {
            "algorithm_version": data.get("algorithm_version"),
            "deliveries": deliveries,
            "moved_frames": moved_true,
            "target_spec": (data.get("summary") or {}).get("outcome"),
        },
        "paced": paced,
    }


# ---------------------------------------------------------------- 分段

def split_by_param(session: dict, key: str, min_frames: int = 120) -> list[dict]:
    """按逐帧参数把一次会话切成若干段（同一份日志里跑了多个设置时用）。

    参数值只在「新测量帧」上带 `motion_params`，所以要向前填充；值发生变化即切段，
    短于 `min_frames` 的过渡段直接丢弃（切滑块时的零碎帧）。
    """
    seq = session.get("frame_params") or []
    if not seq:
        return [session]
    values: list[object] = []
    last = None
    for p in seq:
        if key in p and p[key] is not None:
            last = p[key]
        values.append(last)
    if all(v is None for v in values):
        return [session]

    runs: list[tuple[object, int, int]] = []
    start = 0
    for i in range(1, len(values) + 1):
        if i == len(values) or values[i] != values[start]:
            runs.append((values[start], start, i))
            start = i

    pieces: list[dict] = []
    for value, a, b in runs:
        if b - a < min_frames or value is None:
            continue
        piece = {}
        for k, v in session.items():
            if isinstance(v, list) and len(v) == len(values):
                piece[k] = v[a:b]
            else:
                piece[k] = v
        piece["ts"] = [t - session["ts"][a] for t in session["ts"][a:b]]
        piece["name"] = f"{session['name']} | {key}={value:g}" if isinstance(value, (int, float)) \
            else f"{session['name']} | {key}={value}"
        piece["params"] = {**session["params"], key: value}
        pieces.append(piece)
    return pieces or [session]


# ---------------------------------------------------------------- 指标

def _quant(values: list[float], q: float) -> float:
    if not values:
        return float("nan")
    ordered = sorted(values)
    idx = min(len(ordered) - 1, int(len(ordered) * q))
    return ordered[idx]


def frame_metrics(session: dict, offset_corrected: bool = False) -> dict:
    ts, targets, cursors = session["ts"], session["targets"], session["cursors"]
    truth = interpolated_truth(ts, targets)
    cursors_eval = cursors
    offset = None
    if offset_corrected:
        # 对方是「恒定瞄准偏移」（光标长期停在目标下方约 114 px），
        # 直接算误差会把 114 px 的固定偏移当成跟随失败；这里扣掉中位偏移，
        # 只比“围绕瞄准点的残差”，与我们的误差同义。
        dx = [c[0] - t[0] for c, t in zip(cursors, truth) if c and t]
        dy = [c[1] - t[1] for c, t in zip(cursors, truth) if c and t]
        if dx and dy:
            ox, oy = st.median(dx), st.median(dy)
            offset = (round(ox, 1), round(oy, 1))
            cursors_eval = [(c[0] - ox, c[1] - oy) if c else None for c in cursors]
    bands = error_bands(ts, cursors_eval, targets)

    # 目标实际速度（对插值真值），用来划分慢/快工况
    speeds: list[float] = []
    for i in range(1, len(ts)):
        if truth[i] is None or truth[i - 1] is None:
            continue
        dt = ts[i] - ts[i - 1]
        if dt <= 1e-6:
            continue
        speeds.append(math.hypot(truth[i][0] - truth[i - 1][0], truth[i][1] - truth[i - 1][1]) / dt)

    # 逐帧步长 / 死帧（目标在动而光标这一步没动）
    cursor_steps: list[float] = []
    target_steps: list[float] = []
    dead = alive = 0
    for i in range(1, len(ts)):
        a, b = cursors_eval[i - 1], cursors_eval[i]
        if a is None or b is None or truth[i] is None or truth[i - 1] is None:
            continue
        cstep = math.hypot(b[0] - a[0], b[1] - a[1])
        tstep = math.hypot(truth[i][0] - truth[i - 1][0], truth[i][1] - truth[i - 1][1])
        cursor_steps.append(cstep)
        target_steps.append(tstep)
        if tstep >= 2.0:
            alive += 1
            if cstep < 1e-6:
                dead += 1

    dts = [b - a for a, b in zip(ts, ts[1:]) if b > a]
    dirinfo = direction_stability(ts, cursors_eval, window_s=0.05)

    errs = [e for e in (
        math.hypot(c[0] - t[0], c[1] - t[1])
        for c, t in zip(cursors_eval, truth) if c is not None and t is not None
    )]
    overall = bands["overall"]
    return {
        "frames": len(ts),
        "duration_s": round(ts[-1], 2),
        "fps": round(1.0 / st.median(dts), 1) if dts else 0.0,
        "fps_p10": round(1.0 / _quant(dts, 0.9), 1) if dts else 0.0,
        "target_speed_p50": round(_quant(speeds, 0.5), 1),
        "target_speed_p90": round(_quant(speeds, 0.9), 1),
        "target_speed_max": round(max(speeds), 1) if speeds else 0.0,
        "err_mean": round(overall.get("mean", float("nan")), 2),
        "err_p50": round(overall.get("p50", float("nan")), 2),
        "err_p90": round(overall.get("p90", float("nan")), 2),
        "err_le8_pct": round(100.0 * sum(1 for e in errs if e <= 8.0) / len(errs), 1) if errs else 0.0,
        "err_le16_pct": round(100.0 * sum(1 for e in errs if e <= 16.0) / len(errs), 1) if errs else 0.0,
        "cursor_step_p50": round(_quant(cursor_steps, 0.5), 2),
        "cursor_step_p90": round(_quant(cursor_steps, 0.9), 2),
        "cursor_step_max": round(max(cursor_steps), 2) if cursor_steps else 0.0,
        "dead_frame_pct": round(100.0 * dead / alive, 1) if alive else 0.0,
        "dir50_p90": round(dirinfo["dir50_p90"], 1),
        "dir50_over45_pct": round(dirinfo["dir50_over45_pct"], 1),
        "infer_p50": round(st.median(session["infer_ms"]), 1) if session["infer_ms"] else None,
        "c2r_p50": round(st.median(session["c2r_ms"]), 1) if session["c2r_ms"] else None,
        "paced_substeps_p50": round(st.median(session["paced"]), 1) if session["paced"] else None,
        "offset": offset,
        "bands": {k: v for k, v in bands["bands"].items() if v.get("n")},
    }


def replay_on(session: dict, backend: str = "bezier", speed: float = 1.8,
              lead_ms: float = 20.0, coast_ms: float = 100.0,
              update_hz: float = 0.0, label: str | None = None) -> dict:
    """把我们的后端回放到**对方的真实目标时间线**上。

    用途：把「目标运动本身」和「我们的跟随算法」分离。同一段真实目标轨迹上
    (a) 用对方 30 fps 的更新率喂我们、(b) 降采样到我们的 19~20 fps 再喂我们，
    两者之差就是「识别帧率」的代价，剩下的差才是「跟随/交付算法」的差。
    """
    from tools.compare_motion_modes import replay_backend

    ts, targets = session["ts"], session["targets"]
    keep = [i for i, p in enumerate(targets) if p is not None]
    if len(keep) < 10:
        raise SystemExit(f"{session['name']}: 有效目标帧不足，无法回放")
    times = [ts[i] for i in keep]
    points = [targets[i] for i in keep]

    if update_hz > 0.0:
        # 按目标帧率取最近帧（而不是“下次采样至少间隔 1/f”）：30 fps 源降采样到
        # 19.5 fps 时，后者只能取 33/66 ms 交替，若用“至少间隔”写法实际得到 15 fps，
        # 会把帧率代价算大一倍。取最近帧的平均间隔才等于 1/update_hz。
        step = 1.0 / update_hz
        n = 0
        keep2 = [0]
        while True:
            n += 1
            want = times[0] + n * step
            if want > times[-1]:
                break
            # 二分找最近的帧
            lo, hi = 0, len(times) - 1
            while lo < hi:
                mid = (lo + hi) // 2
                if times[mid] < want:
                    lo = mid + 1
                else:
                    hi = mid
            cand = lo
            if cand > 0 and abs(times[cand - 1] - want) <= abs(times[cand] - want):
                cand -= 1
            if cand > keep2[-1]:
                keep2.append(cand)
        if keep2[-1] != len(times) - 1:
            keep2.append(len(times) - 1)
        times = [times[i] for i in keep2]
        points = [points[i] for i in keep2]

    start = (points[0][0] - 40.0, points[0][1])
    ticks_t, ticks_cursor, _ = replay_backend(
        backend, times, points, start, speed,
        feedforward=True, feedforward_lead_s=lead_ms / 1000.0, coast_s=coast_ms / 1000.0,
    )

    # 采样回原始帧时刻（与对方逐帧落点同一时间轴），否则帧率不同会让指标不可比
    eval_ts = [ts[i] for i in keep]
    sampled: list[tuple[float, float] | None] = []
    j = 0
    for t in eval_ts:
        while j + 1 < len(ticks_t) and ticks_t[j + 1] <= t:
            j += 1
        sampled.append(ticks_cursor[j])

    suffix = f" @{update_hz:g}Hz" if update_hz > 0 else " @原帧率"
    return {
        "name": label or f"我们({backend}) 跑对方轨迹{suffix}",
        "kind": "replay",
        "ts": eval_ts,
        "targets": [targets[i] for i in keep],
        "cursors": sampled,
        "infer_ms": [],
        "c2r_ms": [],
        "backends": {backend: len(ticks_t)},
        "params": {"speed": speed, "lead_ms": lead_ms, "coast_ms": coast_ms,
                   "update_hz": update_hz or None},
        "paced": [],
    }


def print_session(session: dict, m: dict) -> None:
    print(f"== {session['name']}  [{session['kind']}]")
    print(f"   {m['frames']} 帧 / {m['duration_s']}s / {m['fps']} fps (p10 {m['fps_p10']})"
          f"   推理 p50 {m['infer_p50']} ms   采集→结果 p50 {m['c2r_p50']} ms"
          f"   子步 p50 {m['paced_substeps_p50']}")
    print(f"   目标速度 p50={m['target_speed_p50']} p90={m['target_speed_p90']} max={m['target_speed_max']} px/s")
    print(f"   跟随误差 mean={m['err_mean']} p50={m['err_p50']} p90={m['err_p90']}"
          f"  ≤8px {m['err_le8_pct']}%  ≤16px {m['err_le16_pct']}%")
    print(f"   光标每帧位移 p50={m['cursor_step_p50']} p90={m['cursor_step_p90']} max={m['cursor_step_max']} px"
          f"   目标在动时死帧 {m['dead_frame_pct']}%")
    print(f"   50ms 转向 p90={m['dir50_p90']}° (>45° {m['dir50_over45_pct']}%)")
    for key, band in m["bands"].items():
        print(f"     {key:>8} px/s  n={band['n']:<5} mean={band['mean']:6.2f} p50={band['p50']:6.2f} p90={band['p90']:6.2f}")


def band_table(sessions: list[tuple[dict, dict]]) -> None:
    """同一速度段横向比较——工况不同不能直接比总均值。"""
    names = [s["name"][:28] for s, _ in sessions]
    keys = ["50-150", "150-300", "300-inf"]
    print("\n== 同速度段对照（误差 mean / p50 px）")
    header = f"{'速度段':>10} | " + " | ".join(f"{n:>28}" for n in names)
    print(header)
    print("-" * len(header))
    for key in keys:
        cells = []
        for _, m in sessions:
            band = m["bands"].get(key)
            cells.append(f"{band['mean']:8.2f} / {band['p50']:6.2f} (n={band['n']:<4})".rjust(28) if band
                         else "—".rjust(28))
        print(f"{key:>10} | " + " | ".join(cells))
    cells = [f"{m['err_mean']:8.2f} / {m['err_p50']:6.2f}".rjust(28) for _, m in sessions]
    print(f"{'总体':>10} | " + " | ".join(cells))


def main() -> None:
    parser = argparse.ArgumentParser(description="我方 vs 对方成品程序的同口径跟随对比")
    parser.add_argument("files", nargs="+", help="会话文件（.jsonl 我方 / .json 对方），可混排")
    parser.add_argument("--replay", action="store_true",
                        help="额外把我们的后端回放到对方的真实目标时间线上（分离帧率与算法差异）")
    parser.add_argument("--replay-fps", type=float, default=0.0,
                        help="回放时模拟的识别帧率（0 = 保持对方原帧率）")
    parser.add_argument("--backend", default="bezier", choices=["bezier", "damped"])
    parser.add_argument("--speed", type=float, default=1.8)
    parser.add_argument("--lead-ms", type=float, default=20.0)
    parser.add_argument("--coast-ms", type=float, default=100.0)
    parser.add_argument("--json", help="把结果写成 JSON")
    parser.add_argument("--split-param", default=None,
                        help="按逐帧 motion_params 里的某个键切段（如 target_smooth_ms）")
    parser.add_argument("--min-frames", type=int, default=120,
                        help="切段时丢弃短于该帧数的过渡段")
    args = parser.parse_args()

    sessions = []
    for raw in args.files:
        path = Path(raw)
        session = load_ours(path) if path.suffix.lower() == ".jsonl" else load_reference(path)
        pieces = split_by_param(session, args.split_param, args.min_frames) if (args.split_param and session["kind"] == "ours") else [session]
        for piece in pieces:
            if len(piece["ts"]) < 10:
                continue
            metrics = frame_metrics(piece, offset_corrected=piece["kind"] == "reference")
            sessions.append((piece, metrics))
            print_session(piece, metrics)
            print()
            if args.replay and piece["kind"] == "reference":
                replay = replay_on(piece, backend=args.backend, speed=args.speed,
                                   lead_ms=args.lead_ms, coast_ms=args.coast_ms,
                                   update_hz=args.replay_fps)
                replay_metrics = frame_metrics(replay)
                sessions.append((replay, replay_metrics))
                print_session(replay, replay_metrics)
                print()

    band_table(sessions)

    if args.json:
        payload = [{"name": s["name"], "kind": s["kind"], "params": s["params"], **m}
                   for s, m in sessions]
        Path(args.json).write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"\n已写入 {args.json}")


if __name__ == "__main__":
    main()
