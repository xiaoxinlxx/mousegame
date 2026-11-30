# -*- coding: utf-8 -*-
"""真人连续追踪的「停—动节奏」统计，以及模拟器在同一目标上的同条件对照。

为什么单独做这个（D-034）：
    两局新测谎录制各只有 4 次点击，且都是「开局 / 收尾」的 UI 点击，切不出瞄准
    Stroke，菲茨曲线用不上；但每局留下 2 分钟、250 Hz 的连续追踪样本。连续追踪段
    真正可量的签名不是距离-耗时，而是**节奏**：人手在跟目标时并不会匀速连着走，
    而是走 ~0.4 s 就完全停住 ~80 ms（眼睛追一下再走），一局 2 分钟停 200 次左右。

口径（和前面几份工具保持一致）：
    - 录制器只在光标位置变化时写样本，所以「≥50 ms 的时间空档」= 手真的停住不动。
    - 停顿率用 次/秒、静止占比用 秒/总时长，二者与采样率无关，可直接跨来源比。
    - 曲率 / 反向一律按 19.5 fps 重采样后再算（D-032 的口径），250 Hz 原生序列上
      每步只有 1–2 px，像素量化噪声会把曲率抬高一个数量级，不能混用。
    - 模拟器输出要先按「整数坐标 + 只在实际变化时才算一次事件」还原成事件流，否则
      拿 120 Hz 固定 tick 去和「变化才记」的真人录制比事件率，是在比两种记录方式。

本工具只读文件、只跑离线重放，不调用 Win32 输出、不移动真实鼠标。

用法：
    python tools/track_rhythm.py outputs/human/rec_20261130_123227.jsonl
    python tools/track_rhythm.py outputs/human/rec_2*.jsonl --json outputs/human/rhythm.json
    python tools/track_rhythm.py outputs/human/rec_20261130_123509.jsonl \\
        --sim outputs/human/human_profile.json --target-hz 15
"""

from __future__ import annotations

import argparse
import json
import math
import random
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

PAUSE_S = 0.05          # 超过该时长的空档算一次「完全停住」
LIVE_SPEED = 1.8        # 与 web_settings.json 的 mouse_motion_speed 一致
RESAMPLE_FPS = 19.5     # D-032：曲率/反向的统一帧率
SKIP_START_S = 3.0      # 两端口径都跳过开头（模拟器起步在远处，真人开局在点按钮）


# ---------------------------------------------------------------- 读取


def load_move_trace(path: str | Path) -> tuple[np.ndarray, np.ndarray]:
    """读 jsonl 录制，只保留 move 事件，去重时间并裁掉开头 skip。"""
    from tools.human_profile import load_events

    events, _hdr = load_events(path)
    ts, xs, ys = [], [], []
    for t, x, y, ev in events:
        if ev != "move":
            continue
        ts.append(t)
        xs.append(x)
        ys.append(y)
    t = np.asarray(ts, float)
    P = np.column_stack([np.asarray(xs, float), np.asarray(ys, float)]) if t.size else np.zeros((0, 2))
    keep = np.concatenate([[True], np.diff(t) > 1e-9]) if t.size else np.zeros(0, bool)
    return t[keep], P[keep]


def event_stream(t: np.ndarray, P: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """把等间隔 tick 序列还原成「位置真的变了才算一次事件」的流。

    真人录制本来就是这种流（录制器只在变化时写样本）；模拟器输出是 120 Hz 固定
    tick，必须做这一步才能和真人比事件率 / 停顿结构。
    """
    if t.size < 2:
        return t, P
    keep = np.zeros(t.size, bool)
    keep[0] = True
    keep[1:] = np.any(P[1:] != P[:-1], axis=1)
    return t[keep], P[keep]


# ---------------------------------------------------------------- 统计


def _pct(values, q: float) -> float:
    return float(np.percentile(values, q)) if len(values) else 0.0


def pause_structure(t: np.ndarray, gap_s: float = PAUSE_S) -> dict:
    """空档结构：只关心「手完全停住」的那些时间空档。"""
    if t.size < 10:
        return {}
    dt = np.diff(t)
    dur = float(t[-1] - t[0])
    gaps = dt[dt > gap_s]
    still = float(gaps.sum())
    idx = np.where(dt > gap_s)[0]
    onsets = t[idx + 1] - dt[idx]        # 每次停顿的起点
    ioi = np.diff(onsets) if onsets.size > 1 else np.zeros(0)
    buckets = {
        "50-80ms": int(np.sum((gaps >= 0.05) & (gaps < 0.08))),
        "80-150ms": int(np.sum((gaps >= 0.08) & (gaps < 0.15))),
        "150-300ms": int(np.sum((gaps >= 0.15) & (gaps < 0.30))),
        "300ms+": int(np.sum(gaps >= 0.30)),
    }
    return {
        "duration_s": round(dur, 2),
        "events": int(t.size),
        "event_hz": round(t.size / max(dur, 1e-9), 1),
        "gap_p50_ms": round(float(np.median(dt)) * 1000, 2),
        "gap_p90_ms": round(_pct(dt, 90) * 1000, 1),
        "gap_p99_ms": round(_pct(dt, 99) * 1000, 1),
        "gap_max_ms": round(float(dt.max()) * 1000, 1),
        "pause_n": int(gaps.size),
        "pause_rate_hz": round(gaps.size / max(dur, 1e-9), 2),
        "still_s": round(still, 2),
        "still_share": round(still / max(dur, 1e-9), 3),
        "pause_p50_ms": round(float(np.median(gaps)) * 1000, 1) if gaps.size else 0.0,
        "pause_p90_ms": round(_pct(gaps, 90) * 1000, 1),
        "pause_max_ms": round(float(gaps.max()) * 1000, 1) if gaps.size else 0.0,
        "pause_ioi_p50_ms": round(float(np.median(ioi)) * 1000, 1) if ioi.size else 0.0,
        "pause_buckets": buckets,
    }


def burst_structure(t: np.ndarray, P: np.ndarray, gap_s: float = PAUSE_S) -> dict:
    """停顿之间那几段「一口气走完」的行程：时长、路程、净位移、直度。"""
    if t.size < 10:
        return {}
    dt = np.diff(t)
    move = dt <= gap_s
    # 连续 moving 段
    segs = []
    start = None
    for i, m in enumerate(move):
        if m and start is None:
            start = i
        elif not m and start is not None:
            segs.append((start, i))
            start = None
    if start is not None:
        segs.append((start, len(move)))
    durs, lens, nets, spds, straight = [], [], [], [], []
    for a, b in segs:
        if b <= a:
            continue
        d = float(t[b] - t[a])
        if d <= 0:
            continue
        seg = P[a:b + 1]
        step = np.linalg.norm(np.diff(seg, axis=0), axis=1)
        ln = float(step.sum())
        net = float(np.linalg.norm(seg[-1] - seg[0]))
        durs.append(d)
        lens.append(ln)
        spds.append(ln / d)
        if net > 3.0:
            nets.append(net)
            straight.append(ln / net)
    if not durs:
        return {}
    return {
        "burst_n": len(durs),
        "burst_dur_p50_ms": round(float(np.median(durs)) * 1000, 1),
        "burst_dur_p90_ms": round(_pct(durs, 90) * 1000, 1),
        "burst_path_p50_px": round(float(np.median(lens)), 1),
        "burst_path_p90_px": round(_pct(lens, 90), 1),
        "burst_speed_p50_px_s": round(float(np.median(spds)), 0),
        "burst_straight_p50": round(float(np.median(straight)), 3) if straight else 0.0,
    }


def resampled_metrics(t: np.ndarray, P: np.ndarray, fps: float = RESAMPLE_FPS) -> dict:
    """19.5 fps 重采样后的曲率 / 反向（跨来源唯一可比的口径）。"""
    from tools.compare_session_paths import Track, metrics
    from tools.human_profile import _resample

    if t.size < 20:
        return {}
    tr_t, tr_P = _resample(t, P, fps)
    tr = Track(label="x")
    tr.t = list(tr_t)
    tr.tx = list(tr_P[:, 0])
    tr.ty = list(tr_P[:, 1])
    tr.cx = list(tr_P[:, 0])
    tr.cy = list(tr_P[:, 1])
    tr.backend = ["h"] * len(tr_t)
    tr.age = [0.0] * len(tr_t)
    m = metrics(tr)
    return {
        "fps": round(m["fps"], 1),
        "step_p50_px": round(m["step_p50"], 1),
        "speed_p50_px_s": round(m["cur_sp_p50"], 0),
        "speed_p90_px_s": round(m["cur_sp_p90"], 0),
        "rev_pct": round(m["rev_pct"], 2),
        "curv_p50": round(m["curv_p50"], 0),
        "curv_p90": round(m["curv_p90"], 0),
        "turn_p50_deg": round(m["turn_p50"], 1),
    }


def summarize(t: np.ndarray, P: np.ndarray) -> dict:
    out = {"pause": pause_structure(t)}
    out.update(burst_structure(t, P))
    out["resampled"] = resampled_metrics(t, P)
    return out


# ---------------------------------------------------------------- 模拟


def resample_targets(t: np.ndarray, P: np.ndarray, hz: float) -> tuple[list[float], list[tuple[float, float]]]:
    """把真人轨迹降采样成「检测器视角」的目标序列：hz 帧率、整数像素。

    真实链路是 YOLO 每帧出一个整数坐标，这里用同一个刷新率和量化方式喂给后端，
    否则拿 250 Hz、亚像素级的目标去评模拟器，等于给后端开了外挂。
    """
    if t.size < 2:
        return [], []
    grid = np.arange(t[0], t[-1] + 1e-9, 1.0 / hz)
    idx = np.searchsorted(t, grid, side="right") - 1
    idx = np.clip(idx, 0, t.size - 1)
    targets = [(float(round(P[i, 0])), float(round(P[i, 1]))) for i in idx]
    return [float(g) for g in grid], targets


class PauseSchedule:
    """按实测节奏生成「完全停住」的时刻表（D-034）。

    实测（3 局、两局 250 Hz）：到达间隔近似泊松——中位 466 ms、均值 667 ms
    （λ≈1.5/s，指数分布的中位正是 0.69×均值，对上了）；单次时长 lognormal，
    中位 80 ms、p90 205 ms（σ≈0.73），最长 448 ms。所以两个参数就够：
    λ 与 (中位时长, σ)，不要再去拟合更复杂的模型。
    """

    def __init__(self, rate_hz: float = 1.5, p50_s: float = 0.080, sigma: float = 0.73,
                 lo_s: float = 0.05, hi_s: float = 0.50, seed: int = 2026):
        self.rate = float(rate_hz)
        self.p50 = float(p50_s)
        self.sigma = float(sigma)
        self.lo, self.hi = float(lo_s), float(hi_s)
        self.rng = random.Random(seed)
        self._next_on = None
        self._until = 0.0
        self.count = 0
        self.total_s = 0.0
        self.intervals: list[tuple[float, float]] = []

    def __call__(self, t: float, cursor) -> bool:
        if self._next_on is None:
            self._next_on = t + self.rng.expovariate(self.rate)
            return False
        # 顺序很关键：先判「正在停」，否则刚触发的那次会立刻被 _next_on 判否，
        # 冻结只维持一个 tick（D-034 的实测 bug：计划 21 次 × 100 ms，实际只剩 8 ms）
        if t < self._until:
            return True
        if t < self._next_on:
            return False
        dur = min(self.hi, max(self.lo, self.rng.lognormvariate(math.log(self.p50), self.sigma)))
        self._until = t + dur
        self._next_on = self._until + self.rng.expovariate(self.rate)
        self.count += 1
        self.total_s += dur
        self.intervals.append((t, self._until))
        return True


def upsample_stream(t: np.ndarray, P: np.ndarray, hz: float) -> tuple[np.ndarray, np.ndarray]:
    """把 120 Hz tick 输出在时间上插值到 hz（默认 250），模拟「按显示/上报节拍发位移」。

    只做输出层重采样：控制律仍是 120 Hz，位置按相邻两 tick 线性插值。目的是让
    系统看到的事件流回到「每 ~4 ms 变一次」——真人 250 Hz 录制的中位空档就是
    4.1 ms，而 120 Hz 直发的中位空档必须 ≥8.3 ms，这是结构性的差别。
    """
    if t.size < 2 or hz <= 0:
        return t, P
    step = 1.0 / hz
    out_t, out_P = [], []
    for i in range(t.size - 1):
        t0, t1 = float(t[i]), float(t[i + 1])
        a, b = P[i], P[i + 1]
        k = 0
        while t0 + k * step < t1 - 1e-9:
            u = (k * step) / (t1 - t0) if t1 > t0 else 0.0
            out_t.append(t0 + k * step)
            out_P.append((a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u))
            k += 1
    out_t.append(float(t[-1]))
    out_P.append((P[-1][0], P[-1][1]))
    Q = np.array(out_P, float)
    return np.asarray(out_t, float), np.round(Q).astype(float)


def simulate(t: np.ndarray, P: np.ndarray, *, backend: str = "bezier", profile: dict | None = None,
             target_hz: float = 15.0, speed: float = LIVE_SPEED,
             arc_resample_s: float | None = 0.40, start_offset=(200.0, 120.0),
             pause: dict | None = None, out_hz: float | None = None,
             collect: bool = False) -> dict:
    """把真人轨迹当目标喂给后端，返回模拟出的游标事件流 + 跟随误差。

    `pause` 给定时按 PauseSchedule 冻结输出；`out_hz` 给定时把输出重采样到该频率。
    两个都是可选的「拟人化补丁」，默认关闭 = 现行实机行为。
    """
    from tools.compare_motion_modes import replay_backend

    times, targets = resample_targets(t, P, target_hz)
    if not times:
        return {}
    start = (targets[0][0] + start_offset[0], targets[0][1] + start_offset[1])
    plan = PauseSchedule(**pause) if pause else None
    tt, tc, tg = replay_backend(backend, times, targets, start, speed,
                                feedforward=True, feedforward_lead_s=0.060, coast_s=0.10,
                                profile=profile, arc_resample_s=arc_resample_s,
                                pause_model=plan)
    tt_all = np.asarray(tt, float)
    pts_all = np.array([[math.nan, math.nan] if c is None else c for c in tc], float)
    ok = ~np.isnan(pts_all[:, 0])
    errs = [math.hypot(pts_all[i, 0] - tg[i][0], pts_all[i, 1] - tg[i][1])
            for i in range(len(tt_all)) if ok[i] and tg[i] is not None]
    tv, pv = tt_all[ok], pts_all[ok]
    if out_hz:
        tv, pv = upsample_stream(tv, pv, out_hz)
    et, eP = event_stream(tv, pv)
    out = {"backend": backend, "target_hz": target_hz, "speed": speed,
           "profile": profile is not None, "arc_resample_s": arc_resample_s,
           "pause_model": bool(pause), "out_hz": out_hz}
    if plan is not None:
        out["pause_planned"] = {"rate_hz": plan.rate, "n": plan.count,
                                "mean_s": round(plan.total_s / max(1, plan.count), 3)}
    out.update(summarize(et, eP))
    out["follow_err_mean_px"] = round(float(np.mean(errs)), 2) if errs else None
    out["follow_err_p50_px"] = round(float(np.median(errs)), 2) if errs else None
    out["follow_err_p90_px"] = round(_pct(errs, 90), 2) if errs else None
    if collect:
        out["_stream"] = (et, eP)
    return out


# ---------------------------------------------------------------- 输出


def _row(name: str, s: dict) -> str:
    p = s.get("pause") or {}
    r = s.get("resampled") or {}
    err = s.get("follow_err_p50_px")
    err_s = f"{err:>8.1f}" if isinstance(err, (int, float)) else f"{'—':>8}"
    return (f"{name:<26}{p.get('event_hz', 0):>8.1f}{p.get('gap_p50_ms', 0):>9.1f}"
            f"{p.get('pause_rate_hz', 0):>8.2f}{p.get('pause_p50_ms', 0):>8.0f}"
            f"{p.get('still_share', 0) * 100:>8.1f}{r.get('speed_p50_px_s', 0):>8.0f}"
            f"{r.get('rev_pct', 0):>7.2f}{r.get('curv_p50', 0):>7.0f}{err_s}")


def _header() -> str:
    return (f"{'样本':<24}{'事件/s':>8}{'空档p50':>9}{'停/秒':>8}{'停p50ms':>8}"
            f"{'静止%':>8}{'速p50':>8}{'反向%':>7}{'曲率':>7}{'误差px':>8}")


def _print(rows: list[tuple[str, dict]]) -> None:
    print("\n" + _header())
    print("-" * 96)
    for name, s in rows:
        print(_row(name, s))
    print("\n  空档p50 / 速p50 / 误差 单位 ms / px/s / px；")
    print("  速p50 与曲率、反向都取自 19.5 fps 重采样（含停住帧，与 250 Hz 原生的「移动中位速」不是同一个量）。")
    print("  停/秒 = 每秒钟出现多少次「≥50 ms 完全静止」；静止% = 这些空档占总时长。")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="真人连续追踪的停顿节奏 + 模拟器同条件对照")
    ap.add_argument("inputs", nargs="+", help="record_human_mouse.py 的 jsonl 录制")
    ap.add_argument("--gap-ms", type=float, default=PAUSE_S * 1000, help="算「停住」的空档阈值")
    ap.add_argument("--skip-start", type=float, default=SKIP_START_S)
    ap.add_argument("--sim", default=None, help="人类画像 JSON；给定时对每个输入跑一次模拟对照")
    ap.add_argument("--no-profile-ab", action="store_true", help="额外跑一遍「不带画像」作对照")
    ap.add_argument("--fix", action="store_true",
                    help="额外跑三个拟人化补丁变体：250 Hz 输出 / 停顿 / 两者叠加")
    ap.add_argument("--pause-rate", type=float, default=1.5, help="停顿到达率（次/秒）")
    ap.add_argument("--pause-ms", type=float, default=80.0, help="停顿时长中位数（毫秒）")
    ap.add_argument("--pause-sigma", type=float, default=0.73, help="停顿时长对数正态 σ")
    ap.add_argument("--backend", default="bezier")
    ap.add_argument("--target-hz", type=float, default=15.0, help="喂给模拟器的目标刷新率")
    ap.add_argument("--speed", type=float, default=LIVE_SPEED)
    ap.add_argument("--json", default=None, help="把全部统计写到该 JSON")
    args = ap.parse_args(argv)

    profile = None
    if args.sim:
        profile = json.loads(Path(args.sim).read_text(encoding="utf-8"))
        if "generator" not in profile:
            raise SystemExit(f"{args.sim} 不是 human_profile.json（缺 generator 段）")

    report: dict = {"params": {"gap_ms": args.gap_ms, "skip_start": args.skip_start,
                               "backend": args.backend, "target_hz": args.target_hz,
                               "speed": args.speed, "sim_profile": args.sim},
                    "sessions": [], "sims": []}
    rows: list[tuple[str, dict]] = []

    for path in args.inputs:
        t, P = load_move_trace(path)
        if t.size < 20:
            print(f"{path}: 有效采样不足，跳过")
            continue
        m = t >= t[0] + args.skip_start
        t, P = t[m], P[m]
        h = summarize(t, P)
        h["source"] = Path(path).name
        report["sessions"].append(h)
        rows.append((Path(path).stem.replace("rec_2026", ""), h))

        if profile is not None:
            sim = simulate(t, P, backend=args.backend, profile=profile,
                           target_hz=args.target_hz, speed=args.speed)
            sim["source"] = Path(path).name
            report["sims"].append(sim)
            rows.append((f"  ↳ 模拟 {args.backend}+画像", sim))
            if args.no_profile_ab:
                sim2 = simulate(t, P, backend=args.backend, profile=None,
                                target_hz=args.target_hz, speed=args.speed)
                sim2["source"] = Path(path).name
                report["sims"].append(sim2)
                rows.append((f"  ↳ 模拟 {args.backend} 无画像", sim2))
            if args.fix:
                for label, pause, out_hz in (
                    ("+250Hz输出", None, 250.0),
                    ("+停顿", {"rate_hz": args.pause_rate, "p50_s": args.pause_ms / 1000.0,
                              "sigma": args.pause_sigma}, None),
                    ("+250Hz+停顿", {"rate_hz": args.pause_rate, "p50_s": args.pause_ms / 1000.0,
                                    "sigma": args.pause_sigma}, 250.0),
                ):
                    v = simulate(t, P, backend=args.backend, profile=profile,
                                 target_hz=args.target_hz, speed=args.speed,
                                 pause=pause, out_hz=out_hz)
                    v["source"] = Path(path).name
                    report["sims"].append(v)
                    rows.append((f"  ↳ 模拟 {label}", v))

    if not rows:
        return 1
    _print(rows)
    if args.json:
        Path(args.json).write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"\n已写入 {args.json}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
