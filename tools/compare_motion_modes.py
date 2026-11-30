# -*- coding: utf-8 -*-
"""三种轨迹测试模式（damped / bezier / abcurves）的同条件离线对比。

输入为 tools/track_video.py 导出的 *_session.json（含逐帧识别目标坐标），
按真实 MouseFollower 工作线程语义重放：120 Hz 固定步长、目标逐帧更新、
目标丢失即丢弃 motion、目标恢复后按 _create_motion 语义重建或 rebase。
本脚本不调用 Win32 输出，不移动真实鼠标。

用法：
    python tools/compare_motion_modes.py outputs/cycle_00065_session.json
"""

from __future__ import annotations

import argparse
import json
import math
import random
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.input_controller import HumanizedMotion
from tools.motion_backends import ABCurvesMotion, BezierMotion
from tools.analyze_session_latency import follow_metrics, speed_bucket, load_session
from tools.synthetic_scenes import make_scene, SCENES

TICK_HZ = 120.0
DT = 1.0 / TICK_HZ
SEED = 2026
STEP_PX = 12.0          # 相邻帧目标位移超过该值视为一次“跳变”
SETTLE_PX = 5.0         # 误差低于该值视为到达
SETTLE_HOLD_S = 0.15    # 到达后需保持该时长才判定收敛
APPROACH_MIN_PX = 20.0  # 段首初始误差超过该值才记为一次“接近事件”
ABCURVES_PIXELS_PER_COUNT = 4.0  # 与 web_settings 默认值一致（实验值，待实测标定）


# ---------------------------------------------------------------- 轨迹重放

def load_target_timeline(session_path: Path) -> tuple[list[float], list[tuple[float, float] | None], dict]:
    session_path = Path(session_path)
    if session_path.suffix.lower() == ".jsonl":
        return load_motion_session_timeline(session_path)
    data = json.loads(session_path.read_text(encoding="utf-8"))
    fps = float(data.get("fps") or 60.0)
    frames = data.get("frames") or []
    times: list[float] = []
    targets: list[tuple[float, float] | None] = []
    for idx, frame in enumerate(frames):
        times.append(idx / fps)
        if frame.get("initialized") and frame.get("global_target_x") is not None:
            targets.append((float(frame["global_target_x"]), float(frame["global_target_y"])))
        else:
            targets.append(None)
    info = {
        "video": data.get("video_name", session_path.stem),
        "fps": fps,
        "width": data.get("width"),
        "height": data.get("height"),
        "total_frames": data.get("total_frames"),
        "active_frames": data.get("active_frames"),
        "duration_s": round((len(times) - 1) / fps, 3) if len(times) > 1 else 0.0,
    }
    return times, targets, info


def load_motion_session_timeline(session_path: Path) -> tuple[list[float], list[tuple[float, float] | None], dict]:
    """读取阶段 A 的真实会话 JSONL：用 motion.capture_ts 与屏幕坐标目标点重放。"""
    session_path = Path(session_path)
    header, frames, _ = load_session(str(session_path))
    times: list[float] = []
    targets: list[tuple[float, float] | None] = []
    for frame in frames:
        motion = frame.get("motion")
        if not motion or motion.get("capture_ts") is None:
            continue
        times.append(float(motion["capture_ts"]))
        point = motion.get("target_point")
        targets.append((float(point[0]), float(point[1])) if point else None)
    if len(times) < 2:
        raise SystemExit("会话日志中可用帧不足（需要 schema>=4 且含 motion.capture_ts）。")
    origin = times[0]
    times = [t - origin for t in times]
    info = {
        "video": header.get("id", session_path.stem),
        "fps": round((len(times) - 1) / (times[-1] - times[0]), 2) if times[-1] > times[0] else 0.0,
        "width": None,
        "height": None,
        "total_frames": len(times),
        "active_frames": sum(1 for g in targets if g is not None),
        "duration_s": round(times[-1] - times[0], 3),
        "source": "real_session_jsonl",
        "description": "真实会话日志（物理屏幕坐标，含实际帧间隔）",
    }
    return times, targets, info


def _make_motion(backend: str, start: tuple[float, float], rng: random.Random, abc_cache: dict,
                 profile: dict | None = None, arc_resample_s: float | None = None):
    """镜像 MouseFollower._create_motion：abcurves 走缓存 + rebase，其余新建。"""
    if backend == "abcurves":
        cached = abc_cache.get("motion")
        if cached is not None:
            cached.rebase(start)
            return cached
        motion = ABCurvesMotion(
            start,
            terminal_factory=lambda p: HumanizedMotion(p, rng=rng),
            pixels_per_count=ABCURVES_PIXELS_PER_COUNT,
            seed=SEED,
        )
        abc_cache["motion"] = motion
        return motion
    if backend == "bezier":
        motion = BezierMotion(start, rng=rng)
        if arc_resample_s is not None:
            motion.ARC_RESAMPLE_S = float(arc_resample_s)
        if profile is not None:
            motion.apply_profile(profile)
        return motion
    return HumanizedMotion(start, rng=rng)


def replay_backend(backend: str, times: list[float], targets: list[tuple[float, float] | None],
                   start: tuple[float, float], speed: float,
                   feedforward: bool = True, feedforward_lead_s: float = 0.060,
                   coast_s: float = 0.08, error_tier: bool = False,
                   profile: dict | None = None, arc_resample_s: float | None = None,
                   pause_model=None, tick_hz: float = TICK_HZ):
    """按真实工作线程语义重放一种后端，返回逐 tick (t, cursor或None, target或None)。

    阶段 C/D 语义与 MouseFollower 保持一致：
    - 目标速度按“相邻两次目标提交”的位移/时间做 EMA(0.5) 估计，随后传给后端；
    - 目标停更（含丢失帧）在 coast 窗口内按速度外推，窗口与位移均受限。
    `feedforward=False` 时关闭前馈与分段增益，等价于旧版 damped 行为（A/B 对照用）。

    `pause_model(t, cursor) -> bool` 返回 True 时本 tick **冻结输出**（游标停在原地，
    目标继续走，误差自然累积，恢复后自行追上）——用来模拟人手「走一段停一下」的
    节奏（D-034）；默认 None 即现行连续伺服行为。

    `tick_hz` 是工作线程的输出节拍（默认 120，与实机历史行为一致）。D-035 把实机
    提到 250 Hz 后，离线验证「同一目标、同一后端、只改节拍」的影响就靠这个参数。
    """
    rng = random.Random(SEED)
    abc_cache: dict = {}
    motion = None
    cursor = start
    ticks_t: list[float] = []
    ticks_cursor: list[tuple[float, float] | None] = []
    ticks_target: list[tuple[float, float] | None] = []
    dt_tick = 1.0 / max(1.0, float(tick_hz))
    total_ticks = int(round((times[-1] - times[0]) / dt_tick)) + 1 if len(times) > 1 else 0
    frame_idx = 0
    prev_vel_point = None
    prev_vel_t = 0.0
    target_vel = (0.0, 0.0)
    last_submit_t = times[0] if times else 0.0
    last_raw = None
    for k in range(total_ticks):
        t = times[0] + k * dt_tick
        while frame_idx + 1 < len(times) and times[frame_idx + 1] <= t + 1e-9:
            frame_idx += 1
        raw = targets[frame_idx]
        if raw is not None and raw != last_raw:
            if prev_vel_point is not None:
                dtv = t - prev_vel_t
                if dtv > 1e-3:
                    vx = (raw[0] - prev_vel_point[0]) / dtv
                    vy = (raw[1] - prev_vel_point[1]) / dtv
                    target_vel = (target_vel[0] + (vx - target_vel[0]) * 0.5,
                                  target_vel[1] + (vy - target_vel[1]) * 0.5)
            prev_vel_point, prev_vel_t = raw, t
            last_submit_t = t
        last_raw = raw
        target = raw
        if coast_s > 0.0 and raw is None:
            age = t - last_submit_t
            vel_mag = math.hypot(*target_vel)
            if 0.0 < age <= coast_s and vel_mag > 40.0:
                decay = math.exp(-age / 0.06)
                ex, ey = target_vel[0] * age * decay, target_vel[1] * age * decay
                mag = math.hypot(ex, ey)
                if mag > 24.0:
                    ex, ey = ex * 24.0 / mag, ey * 24.0 / mag
                anchor = prev_vel_point or (0.0, 0.0)
                target = (anchor[0] + ex, anchor[1] + ey)
        if pause_model is not None and target is not None and pause_model(t, cursor):
            # 冻结：本 tick 不走 step，游标原地不动（目标继续走，误差累积后自愈）
            ticks_t.append(t)
            ticks_cursor.append(cursor)
            ticks_target.append(target)
            continue
        if target is None:
            motion = None
        else:
            if motion is None:
                motion = _make_motion(backend, cursor, rng, abc_cache, profile, arc_resample_s)
                if hasattr(motion, "configure_feedforward"):
                    motion.configure_feedforward(feedforward, feedforward_lead_s, error_tier)
            if hasattr(motion, "set_target_velocity"):
                motion.set_target_velocity(*target_vel)
            motion.set_target(target)
            motion.step(dt_tick, speed)
            cursor = (int(round(motion.x)), int(round(motion.y)))
        ticks_t.append(t)
        ticks_cursor.append(cursor if target is not None else None)
        ticks_target.append(target)
    return ticks_t, ticks_cursor, ticks_target


# ---------------------------------------------------------------- 指标计算

def _dist(a, b) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _analyze_window(ticks_t, ticks_cursor, ticks_target, start_idx: int, end_idx: int,
                    e0: float) -> dict:
    """分析 [start_idx, end_idx) 窗口的响应/收敛/回弹，参考目标为 start 处的目标。"""
    response_s = None
    settle_s = None
    rebound_max = 0.0
    first_reach_idx = None
    settle_idx = None
    hold_ticks = int(round(SETTLE_HOLD_S * TICK_HZ))
    for i in range(start_idx, end_idx):
        c, g = ticks_cursor[i], ticks_target[i]
        if c is None or g is None:
            continue
        e = _dist(c, g)
        dt = ticks_t[i] - ticks_t[start_idx]
        if response_s is None and e <= 0.37 * e0:
            response_s = dt
        if first_reach_idx is None and e <= SETTLE_PX:
            first_reach_idx = i
            # 从首次到达起，找到能连续保持 SETTLE_PX 内的最早时刻
            j = i
            while j + 1 < end_idx:
                c2, g2 = ticks_cursor[j + 1], ticks_target[j + 1]
                if c2 is None or g2 is None or _dist(c2, g2) > SETTLE_PX:
                    break
                j += 1
            if ticks_t[j] - ticks_t[i] >= SETTLE_HOLD_S or j == end_idx - 1:
                settle_idx = i
                settle_s = dt
    if first_reach_idx is not None:
        rebound_from = settle_idx if settle_idx is not None else first_reach_idx
        for i in range(rebound_from + 1, end_idx):
            c, g = ticks_cursor[i], ticks_target[i]
            if c is not None and g is not None:
                rebound_max = max(rebound_max, _dist(c, g))
    return {
        "response_63_s": round(response_s, 4) if response_s is not None else None,
        "settle_s": round(settle_s, 4) if settle_s is not None else None,
        "rebound_max_px": round(rebound_max, 2),
    }


def target_speed_series(ticks_t, ticks_target, window_s: float = 0.12) -> list[float]:
    """逐 tick 目标速度（px/s），用固定时间窗内的净位移估计。

    窗口法对“目标值逐 tick 微变”（外推合成目标、抖动）稳健，不会因为
    两次相邻 tick 的位移很小而把真实高速误判为低速。
    """
    speeds: list[float] = []
    window: list[tuple[float, tuple[float, float]]] = []
    last_speed = 0.0
    for t, g in zip(ticks_t, ticks_target):
        if g is None:
            window.clear()
            speeds.append(0.0)
            last_speed = 0.0
            continue
        window.append((t, g))
        while len(window) > 2 and t - window[0][0] > window_s:
            window.pop(0)
        t0, g0 = window[0]
        dt = t - t0
        if dt >= 0.02:
            last_speed = _dist(g, g0) / dt
        speeds.append(last_speed)
    return speeds


def follow_error_metrics(ticks_t, ticks_cursor, ticks_target) -> dict:
    """与 UnifiedMonitor 同口径：mean/p50/p90/≤8px/≤16px + 按目标速度分段。"""
    speeds = target_speed_series(ticks_t, ticks_target)
    errors: list[float] = []
    buckets: dict[str, list[float]] = {name: [] for name in ("0-50", "50-150", "150-300", "300-inf")}
    for i, (c, g) in enumerate(zip(ticks_cursor, ticks_target)):
        if c is None or g is None:
            continue
        err = _dist(c, g)
        errors.append(err)
        buckets[speed_bucket(speeds[i])].append(err)
    return {
        "overall": follow_metrics(errors),
        "by_target_speed": {name: follow_metrics(vals) for name, vals in buckets.items()},
    }


def compute_metrics(backend: str, ticks_t, ticks_cursor, ticks_target) -> dict:
    # 有效 tick：目标存在
    valid = [(t, c, g) for t, c, g in zip(ticks_t, ticks_cursor, ticks_target) if g is not None and c is not None]
    errors = [_dist(c, g) for _, c, g in valid]
    if not errors:
        return {"backend": backend, "valid_ticks": 0}

    # ---- 分段：连续有效区间
    segments: list[list[int]] = []
    current: list[int] = []
    for idx, g in enumerate(ticks_target):
        if g is not None:
            current.append(idx)
        elif current:
            segments.append(current)
            current = []
    if current:
        segments.append(current)

    # ---- 接近事件：段首误差足够大（模拟光标从别处进入目标）
    approach_records = []
    endpoint_errors = []
    hold_jitters = []
    for seg in segments:
        i0 = seg[0]
        c0, g0 = ticks_cursor[i0], ticks_target[i0]
        if c0 is None or g0 is None:
            continue
        e0 = _dist(c0, g0)
        if e0 >= APPROACH_MIN_PX:
            rec = _analyze_window(ticks_t, ticks_cursor, ticks_target, i0, seg[-1] + 1, e0)
            rec.update({"t_s": round(ticks_t[i0], 3), "initial_err_px": round(e0, 1), "run_len": len(seg)})
            approach_records.append(rec)
        # 段末终点误差
        ie = seg[-1]
        ce, ge = ticks_cursor[ie], ticks_target[ie]
        if ce is not None and ge is not None:
            endpoint_errors.append(_dist(ce, ge))
        # 段末保持抖动：最后 min(0.5s, 段长) 的平均误差
        tail = seg[max(0, len(seg) - int(0.5 * TICK_HZ)):]
        tail_errs = []
        for i in tail:
            c, g = ticks_cursor[i], ticks_target[i]
            if c is not None and g is not None:
                tail_errs.append(_dist(c, g))
        if tail_errs:
            hold_jitters.append(sum(tail_errs) / len(tail_errs))

    # ---- 跳变检测与逐步响应指标
    step_records = []
    for seg in segments:
        for j in range(1, len(seg)):
            g_prev = ticks_target[seg[j - 1]]
            g_new = ticks_target[seg[j]]
            if g_prev is None or g_new is None:
                continue
            if _dist(g_prev, g_new) >= STEP_PX:
                start_idx = seg[j]
                e0 = _dist(ticks_cursor[start_idx], g_new) if ticks_cursor[start_idx] is not None else 0.0
                if e0 < 1.0:
                    continue
                # 窗口：到下一个跳变/段结束
                end_idx = start_idx + 1
                while end_idx < len(ticks_t):
                    g = ticks_target[end_idx]
                    if g is None or _dist(g, g_new) >= STEP_PX:
                        break
                    end_idx += 1
                rec = _analyze_window(ticks_t, ticks_cursor, ticks_target, start_idx, end_idx, e0)
                rec.update({
                    "t_s": round(ticks_t[start_idx], 3),
                    "jump_px": round(_dist(g_prev, g_new), 1),
                    "initial_err_px": round(e0, 1),
                })
                step_records.append(rec)

    # ---- 路径长度比（光标实际行程 / 目标位移）
    cursor_len = 0.0
    target_len = 0.0
    prev_c = None
    prev_g = None
    for t, c, g in zip(ticks_t, ticks_cursor, ticks_target):
        if c is not None and prev_c is not None:
            cursor_len += _dist(c, prev_c)
        if g is not None and prev_g is not None:
            target_len += _dist(g, prev_g)
        if c is not None:
            prev_c = c
        if g is not None:
            prev_g = g

    # ---- 滞后估计：x/y 与目标做互相关（0..30 tick）；相关性太弱时判为不可靠
    lag_ticks = None
    if len(valid) > 60:
        tx = [g[0] for _, _, g in valid]
        ty = [g[1] for _, _, g in valid]
        cx = [c[0] for _, c, _ in valid]
        cy = [c[1] for _, c, _ in valid]
        best = -1.0
        best_lag = 0
        for lag in range(0, 31):
            n = len(tx) - lag
            if n < 30:
                break
            score = 0.0
            for xs, ys in ((tx, cx), (ty, cy)):
                mx = sum(xs[:n]) / n
                my = sum(ys[lag:lag + n]) / n
                cov = sum((xs[i] - mx) * (ys[lag + i] - my) for i in range(n))
                vx = sum((xs[i] - mx) ** 2 for i in range(n))
                vy = sum((ys[lag + i] - my) ** 2 for i in range(n))
                if vx > 0 and vy > 0:
                    score += cov / math.sqrt(vx * vy)
            if score > best:
                best = score
                best_lag = lag
        if best >= 0.5:
            lag_ticks = best_lag

    # ---- 平滑度：平均绝对加速度（速度差分），以及高速变向次数
    reversals = 0
    accel_sum = 0.0
    accel_n = 0
    v_prev = None
    for j in range(1, len(valid)):
        t_a, c_a, _ = valid[j - 1]
        t_b, c_b, _ = valid[j]
        v = ((c_b[0] - c_a[0]) / (t_b - t_a), (c_b[1] - c_a[1]) / (t_b - t_a))
        speed = math.hypot(*v)
        if v_prev is not None:
            a = (_dist(v, v_prev)) / (t_b - t_a)
            accel_sum += a
            accel_n += 1
            if speed > 50.0 and v_prev[0] * v[0] + v_prev[1] * v[1] < 0:
                reversals += 1
        v_prev = v

    def _mean(xs):
        return round(sum(xs) / len(xs), 4) if xs else None

    responses = [s["response_63_s"] for s in step_records if s["response_63_s"] is not None]
    settles = [s["settle_s"] for s in step_records if s["settle_s"] is not None]
    rebounds = [s["rebound_max_px"] for s in step_records if s["rebound_max_px"] > 0]
    appr_responses = [a["response_63_s"] for a in approach_records if a["response_63_s"] is not None]
    appr_settles = [a["settle_s"] for a in approach_records if a["settle_s"] is not None]

    return {
        "backend": backend,
        "valid_ticks": len(valid),
        "mean_err_px": round(sum(errors) / len(errors), 2),
        "rms_err_px": round(math.sqrt(sum(e * e for e in errors) / len(errors)), 2),
        "p95_err_px": round(sorted(errors)[int(0.95 * (len(errors) - 1))], 2),
        "max_err_px": round(max(errors), 2),
        "within_5px_pct": round(100.0 * sum(1 for e in errors if e <= 5.0) / len(errors), 1),
        "within_20px_pct": round(100.0 * sum(1 for e in errors if e <= 20.0) / len(errors), 1),
        "run_count": len(segments),
        "approach_count": len(approach_records),
        "approach_response_63_mean_s": _mean(appr_responses),
        "approach_settle_mean_s": _mean(appr_settles),
        "step_count": len(step_records),
        "step_response_63_mean_s": _mean(responses),
        "step_settle_mean_s": _mean(settles),
        "step_rebound_mean_px": _mean(rebounds),
        "hold_jitter_mean_px": _mean([round(e, 2) for e in hold_jitters]),
        "endpoint_err_mean_px": _mean([round(e, 2) for e in endpoint_errors]),
        "endpoint_err_max_px": round(max(endpoint_errors), 2) if endpoint_errors else None,
        "path_ratio": round(cursor_len / target_len, 3) if target_len > 0 else None,
        "lag_ms": round(lag_ticks * DT * 1000.0, 1) if lag_ticks is not None else None,
        "mean_abs_accel_px_s2": round(accel_sum / accel_n, 1) if accel_n else None,
        "reversals_over_50px_s": reversals,
        "follow_error_px": follow_error_metrics(ticks_t, ticks_cursor, ticks_target),
        "approach_records": approach_records,
        "step_records": step_records,
    }


# ---------------------------------------------------------------- SVG 图表

_COLORS = {"target": "#111827", "damped": "#2563eb", "bezier": "#16a34a", "abcurves": "#dc2626"}


def _polyline(points: list[tuple[float, float]], color: str, width: float, dash: str | None = None) -> str:
    pts = " ".join(f"{x:.1f},{y:.1f}" for x, y in points)
    dash_attr = f' stroke-dasharray="{dash}"' if dash else ""
    return f'<polyline fill="none" stroke="{color}" stroke-width="{width}"{dash_attr} points="{pts}"/>'


def _chart(w: int, h: int, title: str, x_label: str, y_label: str):
    ml, mr, mt, mb = 56, 16, 30, 40
    return {"w": w, "h": h, "ml": ml, "mr": mr, "mt": mt, "mb": mb,
            "title": title, "x_label": x_label, "y_label": y_label}


def _render_line_chart(chart: dict, series: list[tuple[str, list[tuple[float, float]], str, float]],
                       y_min: float | None = None, y_max: float | None = None) -> str:
    all_pts = [p for _, pts, _, _ in series for p in pts]
    xs = [p[0] for p in all_pts]
    ys = [p[1] for p in all_pts]
    x0, x1 = min(xs), max(xs)
    y0 = min(ys) if y_min is None else y_min
    y1 = max(ys) if y_max is None else y_max
    if x1 - x0 < 1e-9:
        x1 = x0 + 1.0
    if y1 - y0 < 1e-9:
        y1 = y0 + 1.0
    pad = (y1 - y0) * 0.06
    if y_min is None:
        y0 -= pad
    if y_max is None:
        y1 += pad
    w, h, ml, mr, mt, mb = chart["w"], chart["h"], chart["ml"], chart["mr"], chart["mt"], chart["mb"]
    pw, ph = w - ml - mr, h - mt - mb

    def sx(x):
        return ml + (x - x0) / (x1 - x0) * pw

    def sy(y):
        return mt + (1.0 - (y - y0) / (y1 - y0)) * ph

    parts = [f'<svg viewBox="0 0 {w} {h}" xmlns="http://www.w3.org/2000/svg" font-family="Segoe UI,Microsoft YaHei,sans-serif">']
    parts.append(f'<rect width="{w}" height="{h}" fill="#ffffff"/>')
    parts.append(f'<text x="{ml}" y="20" font-size="14" fill="#111827" font-weight="600">{chart["title"]}</text>')
    # 网格与坐标轴
    for i in range(6):
        gy = mt + ph * i / 5
        val = y1 - (y1 - y0) * i / 5
        parts.append(f'<line x1="{ml}" y1="{gy:.1f}" x2="{ml + pw}" y2="{gy:.1f}" stroke="#e5e7eb" stroke-width="1"/>')
        parts.append(f'<text x="{ml - 6}" y="{gy + 4:.1f}" font-size="11" fill="#6b7280" text-anchor="end">{val:.0f}</text>')
    for i in range(7):
        gx = ml + pw * i / 6
        val = x0 + (x1 - x0) * i / 6
        parts.append(f'<line x1="{gx:.1f}" y1="{mt}" x2="{gx:.1f}" y2="{mt + ph}" stroke="#f3f4f6" stroke-width="1"/>')
        parts.append(f'<text x="{gx:.1f}" y="{mt + ph + 16}" font-size="11" fill="#6b7280" text-anchor="middle">{val:.1f}</text>')
    parts.append(f'<text x="{ml + pw / 2:.0f}" y="{h - 4}" font-size="11" fill="#6b7280" text-anchor="middle">{chart["x_label"]}</text>')
    parts.append(f'<text x="14" y="{mt + ph / 2:.0f}" font-size="11" fill="#6b7280" text-anchor="middle" transform="rotate(-90 14 {mt + ph / 2:.0f})">{chart["y_label"]}</text>')
    for name, pts, color, width in series:
        parts.append(_polyline([(sx(x), sy(y)) for x, y in pts], color, width, dash="5 4" if name == "目标" else None))
    # 图例
    lx = ml + 8
    for name, _, color, width in series:
        parts.append(f'<line x1="{lx}" y1="{h - 14}" x2="{lx + 22}" y2="{h - 14}" stroke="{color}" stroke-width="{width}"/>')
        parts.append(f'<text x="{lx + 26}" y="{h - 10}" font-size="11" fill="#374151">{name}</text>')
        lx += 26 + 11 * len(name) + 18
    parts.append("</svg>")
    return "".join(parts)


def _render_xy_chart(w: int, h: int, title: str,
                     series: list[tuple[str, list[tuple[float, float]], str, float]]) -> str:
    all_pts = [p for _, pts, _, _ in series for p in pts]
    xs = [p[0] for p in all_pts]
    ys = [p[1] for p in all_pts]
    x0, x1 = min(xs), max(xs)
    y0, y1 = min(ys), max(ys)
    if x1 - x0 < 1e-9:
        x1 = x0 + 1.0
    if y1 - y0 < 1e-9:
        y1 = y0 + 1.0
    ml, mr, mt, mb = 56, 16, 30, 40
    pw, ph = w - ml - mr, h - mt - mb

    def sx(x):
        return ml + (x - x0) / (x1 - x0) * pw

    def sy(y):
        return mt + (1.0 - (y - y0) / (y1 - y0)) * ph

    parts = [f'<svg viewBox="0 0 {w} {h}" xmlns="http://www.w3.org/2000/svg" font-family="Segoe UI,Microsoft YaHei,sans-serif">']
    parts.append(f'<rect width="{w}" height="{h}" fill="#ffffff"/>')
    parts.append(f'<text x="{ml}" y="20" font-size="14" fill="#111827" font-weight="600">{title}（Y 轴向下，与屏幕坐标一致）</text>')
    for i in range(6):
        gy = mt + ph * i / 5
        val = y0 + (y1 - y0) * (1 - i / 5)
        parts.append(f'<line x1="{ml}" y1="{gy:.1f}" x2="{ml + pw}" y2="{gy:.1f}" stroke="#e5e7eb"/>')
        parts.append(f'<text x="{ml - 6}" y="{gy + 4:.1f}" font-size="11" fill="#6b7280" text-anchor="end">{val:.0f}</text>')
    for i in range(7):
        gx = ml + pw * i / 6
        val = x0 + (x1 - x0) * i / 6
        parts.append(f'<line x1="{gx:.1f}" y1="{mt}" x2="{gx:.1f}" y2="{mt + ph}" stroke="#f3f4f6"/>')
        parts.append(f'<text x="{gx:.1f}" y="{mt + ph + 16}" font-size="11" fill="#6b7280" text-anchor="middle">{val:.0f}</text>')
    for name, pts, color, width in series:
        parts.append(_polyline([(sx(x), sy(y)) for x, y in pts], color, width, dash="5 4" if name == "目标" else None))
    lx = ml + 8
    for name, _, color, width in series:
        parts.append(f'<line x1="{lx}" y1="{h - 14}" x2="{lx + 22}" y2="{h - 14}" stroke="{color}" stroke-width="{width}"/>')
        parts.append(f'<text x="{lx + 26}" y="{h - 10}" font-size="11" fill="#374151">{name}</text>')
        lx += 26 + 11 * len(name) + 18
    parts.append("</svg>")
    return "".join(parts)


def _downsample(pts: list[tuple[float, float]], max_n: int = 1500) -> list[tuple[float, float]]:
    if len(pts) <= max_n:
        return pts
    stride = int(math.ceil(len(pts) / max_n))
    return pts[::stride]


# ---------------------------------------------------------------- 报告生成

def build_report(results: dict, report_path: Path) -> None:
    info = results["info"]
    metrics = {m["backend"]: m for m in results["metrics"]}
    ticks_t = results["ticks_t"]
    target_series = [(t, g) for t, g in zip(ticks_t, results["target"]) if g is not None]
    tx = [(t, g[0]) for t, g in target_series]
    ty = [(t, g[1]) for t, g in target_series]

    w, h = 920, 320
    charts = []
    for axis_name, target_pts in (("X", tx), ("Y", ty)):
        series = [("目标", _downsample(target_pts), _COLORS["target"], 1.6)]
        for b in ("damped", "bezier", "abcurves"):
            pts = [(t, c[0 if axis_name == "X" else 1]) for t, c in zip(ticks_t, results["cursor"][b]) if c is not None]
            series.append((b, _downsample(pts), _COLORS[b], 1.1))
        charts.append(_render_line_chart(
            _chart(w, h, f"坐标轴 {axis_name}(t)：目标 vs 三种模式", "时间 (s)", f"{axis_name} (px)"), series))

    err_series = []
    for b in ("damped", "bezier", "abcurves"):
        pts = [(t, _dist(c, g)) for t, c, g in zip(ticks_t, results["cursor"][b], results["target"]) if c is not None and g is not None]
        err_series.append((b, _downsample(pts), _COLORS[b], 1.1))
    charts.append(_render_line_chart(
        _chart(w, h, "跟踪误差(t)：光标到当前目标的距离", "时间 (s)", "误差 (px)"), err_series))

    xy_series = [("目标", _downsample([g for _, g in target_series], 900), _COLORS["target"], 1.6)]
    for b in ("damped", "bezier", "abcurves"):
        pts = [c for c in results["cursor"][b] if c is not None]
        xy_series.append((b, _downsample(pts, 900), _COLORS[b], 1.0))
    charts.append(_render_xy_chart(w, 460, "平面轨迹：目标路径 vs 三种模式光标路径", xy_series))

    name_map = {"damped": "阻尼跟随（默认）", "bezier": "HumanCursor 贝塞尔", "abcurves": "ABCurves Continuous"}
    dims = f'{info["width"]}×{info["height"]}' if info.get("width") else "实机会话/合成轨迹"
    rows = []
    row_specs = [
        ("有效跟踪 tick 数", "valid_ticks", "{:.0f}"),
        ("平均误差 (px)", "mean_err_px", "{:.2f}"),
        ("RMS 误差 (px)", "rms_err_px", "{:.2f}"),
        ("P95 误差 (px)", "p95_err_px", "{:.2f}"),
        ("最大误差 (px)", "max_err_px", "{:.2f}"),
        ("误差≤5px 占比 (%)", "within_5px_pct", "{:.1f}"),
        ("误差≤20px 占比 (%)", "within_20px_pct", "{:.1f}"),
        ("连续跟踪段数", "run_count", "{:.0f}"),
        ("接近事件数 (初始误差≥20px)", "approach_count", "{:.0f}"),
        ("接近平均响应时间 63% (s)", "approach_response_63_mean_s", "{:.3f}"),
        ("接近平均收敛时间 (s)", "approach_settle_mean_s", "{:.3f}"),
        ("段末保持抖动均值 (px)", "hold_jitter_mean_px", "{:.2f}"),
        ("跳变次数 (≥12px/帧)", "step_count", "{:.0f}"),
        ("跳变平均响应时间 63% (s)", "step_response_63_mean_s", "{:.3f}"),
        ("跳变平均收敛时间 (s)", "step_settle_mean_s", "{:.3f}"),
        ("跳变后平均回弹峰值 (px)", "step_rebound_mean_px", "{:.2f}"),
        ("段末平均终点误差 (px)", "endpoint_err_mean_px", "{:.2f}"),
        ("段末最大终点误差 (px)", "endpoint_err_max_px", "{:.2f}"),
        ("光标/目标路径长度比", "path_ratio", "{:.3f}"),
        ("估计滞后 (ms)", "lag_ms", "{:.1f}"),
        ("平均绝对加速度 (px/s²)", "mean_abs_accel_px_s2", "{:.0f}"),
        ("高速变向次数 (>50px/s 反向)", "reversals_over_50px_s", "{:.0f}"),
    ]
    head = "".join(f"<th>{name_map[b]}</th>" for b in ("damped", "bezier", "abcurves"))
    for label, key, fmt in row_specs:
        cells = []
        for b in ("damped", "bezier", "abcurves"):
            v = metrics[b].get(key)
            cells.append(f"<td>{fmt.format(v) if v is not None else '—'}</td>")
        rows.append(f"<tr><td>{label}</td>{''.join(cells)}</tr>")

    def _fmt_opt(v, fmt, missing):
        return fmt.format(v) if v is not None else missing

    # 与 UnifiedMonitor 同口径的跟随误差表（平均 / 中位 / ≤8px 占比，括号内为样本数）
    um_baseline = {
        "overall": (5.5, 2.8, 93.4),
        "0-50": (7.5, 2.8, 98.1),
        "50-150": (3.6, 3.1, 94.5),
        "150-300": (3.8, 3.3, 93.4),
        "300-inf": (11.0, 9.0, 46.2),
    }
    bucket_labels = (("overall", "全部"), ("0-50", "0–50 px/s"), ("50-150", "50–150 px/s"),
                     ("150-300", "150–300 px/s"), ("300-inf", ">300 px/s"))
    follow_rows = []
    for key, label in bucket_labels:
        cells = []
        for b in ("damped", "bezier", "abcurves"):
            fe = metrics[b].get("follow_error_px") or {}
            stats = fe.get("overall") if key == "overall" else (fe.get("by_target_speed") or {}).get(key)
            if not stats or not stats.get("n"):
                cells.append("<td>—</td>")
                continue
            cells.append(
                f"<td>{stats['mean']} / {stats['p50']} / {stats['le8_pct']}%"
                f"<br><span class='note'>n={stats['n']}, p90={stats['p90']}, ≤16px={stats['le16_pct']}%</span></td>")
        base = um_baseline[key]
        cells.append(f"<td>{base[0]} / {base[1]} / {base[2]}%</td>")
        follow_rows.append(f"<tr><td>{label}</td>{''.join(cells)}</tr>")
    follow_head = "".join(f"<th>{name_map[b]}</th>" for b in ("damped", "bezier", "abcurves"))

    step_rows = []
    for b in ("damped", "bezier", "abcurves"):
        for rec in metrics[b].get("approach_records", []):
            step_rows.append(
                f"<tr><td>{name_map[b]}</td><td>接近</td><td>{rec['t_s']:.3f}</td>"
                f"<td>{rec['initial_err_px']:.0f}</td><td>{rec['run_len']}</td>"
                f"<td>{_fmt_opt(rec['response_63_s'], '{:.3f}', '未达')}</td>"
                f"<td>{_fmt_opt(rec['settle_s'], '{:.3f}', '未收敛')}</td>"
                f"<td>{rec['rebound_max_px']:.1f}</td></tr>")
        for rec in metrics[b].get("step_records", [])[:40]:
            step_rows.append(
                f"<tr><td>{name_map[b]}</td><td>跳变</td><td>{rec['t_s']:.3f}</td>"
                f"<td>{rec['jump_px']:.0f}</td><td>—</td>"
                f"<td>{_fmt_opt(rec['response_63_s'], '{:.3f}', '未达')}</td>"
                f"<td>{_fmt_opt(rec['settle_s'], '{:.3f}', '未收敛')}</td>"
                f"<td>{rec['rebound_max_px']:.1f}</td></tr>")

    html = f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8"/>
<title>三种轨迹模式对比 - {info["video"]}</title>
<style>
body {{ font-family: "Segoe UI", "Microsoft YaHei", sans-serif; margin: 24px; color: #111827; background: #ffffff; }}
h1 {{ font-size: 20px; }} h2 {{ font-size: 16px; margin-top: 28px; }}
table {{ border-collapse: collapse; margin: 12px 0; font-size: 13px; }}
th, td {{ border: 1px solid #d1d5db; padding: 5px 10px; text-align: right; }}
th {{ background: #f3f4f6; }} td:first-child, th:first-child {{ text-align: left; }}
.note {{ color: #6b7280; font-size: 12px; }}
svg {{ border: 1px solid #e5e7eb; margin: 8px 0; max-width: 100%; }}
</style>
</head>
<body>
<h1>三种鼠标轨迹测试模式对比：{info["video"]}</h1>
<p class="note">素材 {dims} @ {info["fps"]:.2f} fps，共 {info["total_frames"]} 帧（{info["duration_s"]} s），识别激活 {info["active_frames"]} 帧。
模拟条件：{TICK_HZ:.0f} Hz 固定步长、速度 {results.get("speed", 1.0)}×、随机种子 {SEED}、ABCurves {ABCURVES_PIXELS_PER_COUNT:.1f} px/计数（实验初值，待实测标定）。
{info.get("description", "")}
本报告为离线轨迹仿真，未移动真实鼠标；三种模式接收完全相同的识别目标序列，因此差异仅来自轨迹后端。
起始光标固定位于首个目标的右下方 260/150 px（人为制造“进入”工况），因此开头约 4 帧会拉高 0–50 px/s 段的均值。</p>
<h2>汇总指标（数值越优越靠前一行说明见表头）</h2>
<table><tr><th>指标</th>{head}</tr>{''.join(rows)}</table>
<h2>跟随误差（与 UnifiedMonitor 同口径：平均 / 中位 / ≤8px 占比）</h2>
<table><tr><th>目标速度段</th>{follow_head}<th>UnifiedMonitor 标杆（异场景，仅对照）</th></tr>{''.join(follow_rows)}</table>
<p class="note">口径为“光标到识别目标的距离”，按 tick 统计；目标速度由相邻目标变化位移 ÷ 变化间隔估计。
对方数据来自其“真假图形”整局会话（RTX 2060 + DirectML），场景不同，<b>不可直接对表</b>；对方记录另有约 113 px 恒定 Y 偏移已扣除，我方无此偏移。</p>
<h2>轨迹与误差曲线</h2>
{charts[0]}
<p class="note">X(t)：目标为黑色虚线。阻尼模式紧贴目标变化；贝塞尔按整条曲线时间推进，目标变化后有可见追赶段；ABCurves 由学习模型输出；目标仍在明显移动时保持动态追赶，目标基本停止且接近后才由阻尼校正精确接管。</p>
{charts[1]}
<p class="note">Y(t)：同上。</p>
{charts[2]}
<p class="note">误差(t)：突刺对应目标快速跳变；平稳段反映各模式收敛后的残余抖动。贝塞尔在目标持续移动时按固定时长路径推进，误差平台可能偏高。</p>
{charts[3]}
<p class="note">平面轨迹：可直观看到贝塞尔/ABCurves 的弧线形态与阻尼模式的直接路径差异。</p>
<h2>接近事件与跳变明细（接近：段首误差≥20px；跳变：目标位移≥12px/帧）</h2>
<table><tr><th>模式</th><th>类型</th><th>时刻 (s)</th><th>初始误差/跳变 (px)</th><th>段长(帧)</th><th>63% 响应 (s)</th><th>收敛 (s)</th><th>回弹峰值 (px)</th></tr>
{''.join(step_rows) if step_rows else '<tr><td colspan="8">无事件</td></tr>'}</table>
</body>
</html>"""
    report_path.parent.mkdir(parents=True, exist_ok=True)
    report_path.write_text(html, encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description="三种轨迹测试模式同条件对比")
    parser.add_argument("session", nargs="?", help="track_video.py 的 *_session.json 或阶段 A 的会话 *.jsonl")
    parser.add_argument("--synthetic", choices=SCENES, default=None,
                        help="使用合成目标轨迹（大位移/匀速/圆周/阶跃），此时不需 session 参数")
    parser.add_argument("--fps", type=float, default=30.0, help="合成场景的目标采样帧率")
    parser.add_argument("--speed", type=float, default=1.0)
    parser.add_argument("--disable-feedforward", action="store_true",
                        help="关闭速度前馈与误差分段增益（等价旧版 damped，用于 A/B 对照）")
    parser.add_argument("--feedforward-lead-ms", type=float, default=60.0,
                        help="前馈提前量（毫秒），默认与 web_settings 一致；建议按实测 capture→result 校准")
    parser.add_argument("--coast-ms", type=float, default=80.0, help="目标停更时的外推窗口（毫秒）")
    parser.add_argument("--report", default=None, help="HTML 报告输出路径")
    parser.add_argument("--json-out", default=None, help="指标 JSON 输出路径")
    args = parser.parse_args()

    if args.synthetic:
        times, targets, info = make_scene(args.synthetic, fps=args.fps)
    else:
        if not args.session:
            raise SystemExit("请提供 session 文件路径，或使用 --synthetic 指定合成场景。")
        session_path = Path(args.session)
        times, targets, info = load_target_timeline(session_path)
    first_target = next((g for g in targets if g is not None), None)
    if first_target is None:
        raise SystemExit("视频中没有任何识别目标，无法对比。")
    start = (first_target[0] + 260.0, first_target[1] + 150.0)
    print(f"目标序列: {sum(1 for g in targets if g is not None)}/{len(targets)} 帧有目标；起始光标=({start[0]:.0f},{start[1]:.0f})")

    results: dict = {"info": info, "ticks_t": [], "target": targets, "cursor": {}, "metrics": [], "speed": args.speed,
                     "feedforward": not args.disable_feedforward, "lead_ms": args.feedforward_lead_ms,
                     "coast_ms": args.coast_ms}
    for backend in ("damped", "bezier", "abcurves"):
        ticks_t, ticks_cursor, ticks_target = replay_backend(
            backend, times, targets, start, args.speed,
            feedforward=not args.disable_feedforward,
            feedforward_lead_s=args.feedforward_lead_ms / 1000.0,
            coast_s=args.coast_ms / 1000.0,
        )
        results["ticks_t"] = ticks_t
        results["cursor"][backend] = ticks_cursor
        m = compute_metrics(backend, ticks_t, ticks_cursor, ticks_target)
        results["metrics"].append(m)
        print(f"[{backend}] mean_err={m.get('mean_err_px')}px rms={m.get('rms_err_px')}px "
              f"steps={m.get('step_count')} lag={m.get('lag_ms')}ms path_ratio={m.get('path_ratio')}")
        fe = m.get("follow_error_px") or {}
        ov = fe.get("overall") or {}
        buckets = fe.get("by_target_speed") or {}
        seg = " ".join(f"{name}={stats.get('mean')}px(n={stats.get('n')})"
                       for name, stats in buckets.items() if stats.get("n"))
        print(f"    follow: mean={ov.get('mean')} p50={ov.get('p50')} ≤8px={ov.get('le8_pct')}% | {seg}")

    stem = Path(info["video"]).stem
    report_path = Path(args.report) if args.report else ROOT / "outputs" / f"motion_mode_comparison_{stem}.html"
    build_report(results, report_path)
    json_path = Path(args.json_out) if args.json_out else report_path.with_suffix(".metrics.json")
    slim = {b: {k: v for k, v in m.items() if k != "step_records"} for b, m in
            ((m["backend"], m) for m in results["metrics"])}
    json_path.write_text(json.dumps({"info": info, "metrics": slim}, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"报告: {report_path}")
    print(f"指标: {json_path}")


if __name__ == "__main__":
    main()
