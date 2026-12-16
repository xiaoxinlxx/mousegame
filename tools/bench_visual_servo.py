# -*- coding: utf-8 -*-
"""带延迟闭环视觉伺服基准评测脚本（tracking-only）。

用途：
1. 在确定性离散时间延迟植物（DelayedCursorPlant）上，对真实 ``RemoteOverrideController``
   的双环（100 Hz 微步内环 + 异步视觉 Smith 预估器外环 + 在线增益自适应）运行标准视觉伺服基准：
   - ``step``             阶跃响应（上升时间 / 调节时间 / 超调 / 稳态误差）
   - ``ramp``             匀速斜坡（稳态滞后 / 相位滞后 / 速度比）
   - ``sinusoid``         正弦跟随（互相关相位滞后 / 基频正交相位滞后 / 幅值比）
   - ``circle``           2D 圆周持续变向（切向相位滞后 / 径向切弯误差）
   - ``random``           带限随机运动 + 急折返（模拟不可预测 2D 目标）
   - ``gain_mismatch``    非对称增益失配 + 中途增益跳变（检验 gain_x / gain_y 收敛）
   - ``latency_mismatch`` 链路延迟失配（真实 130 ms vs 配置 100 ms，检验鲁棒性）
2. 统一输出：RMSE / p50 / p90 / max（px）、相位滞后 phase_lag_ms（ms）、
   去滞后残差 RMSE_aligned（px）、Smith 漂移 p50/p95、增益收敛误差与方向反转率。
3. 支持直接评测已有实机遥测日志（``--session``）或将实机目标轨迹回放到延迟植物（``--replay-session``）。

边界：仅做目标跟踪与位移闭环评测，不执行点击、按键、弹窗判定或本地鼠标合成。

用法：
    python tools/bench_visual_servo.py
    python tools/bench_visual_servo.py --no-human --latency-ms 100
    python tools/bench_visual_servo.py --scenarios step,ramp,sinusoid,gain_mismatch
    python tools/bench_visual_servo.py --session outputs/sessions/session_xxx.jsonl
    python tools/bench_visual_servo.py --replay-session outputs/sessions/session_xxx.jsonl
    python tools/bench_visual_servo.py --json outputs/visual_servo_baseline.json
"""

from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import random
import sys
from typing import Callable

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.human_profile import follow_signature
from tools.remote_override import RemoteOverrideController

DEFAULT_SCENARIOS = (
    "step",
    "ramp",
    "sinusoid",
    "circle",
    "random",
    "gain_mismatch",
    "latency_mismatch",
)


# ------------------------------------------------------------------ 统计与相位滞后工具
def percentile(values: list[float], q: float) -> float:
    if not values:
        return float("nan")
    arr = sorted(values)
    pos = (len(arr) - 1) * q
    lo = int(pos)
    hi = min(lo + 1, len(arr) - 1)
    return arr[lo] + (arr[hi] - arr[lo]) * (pos - lo)


def rmse(values: list[float]) -> float:
    if not values:
        return float("nan")
    return math.sqrt(sum(v * v for v in values) / len(values))


def estimate_phase_lag_ms(
    times: np.ndarray,
    targets: np.ndarray,
    cursors: np.ndarray,
    *,
    dt_s: float = 0.001,
    min_lag_ms: float = -150.0,
    max_lag_ms: float = 300.0,
) -> tuple[float, float]:
    """通过时域 L2 最小化估计光标相对目标的等效相位滞后 tau* (ms) 及去滞后残差 RMSE (px)。

    定义：tau > 0 表示光标滞后于目标，即 cursor(t) ≈ target(t - tau)。
    在最优离散滞后点附近做抛物线子采样插值，分辨率 < 0.2 ms。
    """
    n = len(times)
    if n < 20:
        return float("nan"), float("nan")

    step_ms = dt_s * 1000.0
    k_min = int(round(min_lag_ms / step_ms))
    k_max = int(round(max_lag_ms / step_ms))
    # 确保重叠窗口至少保留一半样本
    max_allowed = max(1, n // 3)
    k_min = max(-max_allowed, k_min)
    k_max = min(max_allowed, k_max)
    if k_min >= k_max:
        return float("nan"), float("nan")

    # 固定公共评估区间，避免窗口边缘效应造成偏差
    i0 = max(0, k_max)
    i1 = min(n, n + k_min)
    if i1 - i0 < 10:
        i0, i1 = 0, n

    ks = list(range(k_min, k_max + 1))
    mses: list[float] = []
    cur_seg = cursors[i0:i1]
    for k in ks:
        t_start = i0 - k
        t_end = i1 - k
        if t_start < 0 or t_end > n:
            mses.append(float("inf"))
            continue
        diff = cur_seg - targets[t_start:t_end]
        mses.append(float(np.mean(np.sum(diff * diff, axis=1))))

    best_idx = int(np.argmin(mses))
    best_mse = mses[best_idx]
    if not math.isfinite(best_mse):
        return float("nan"), float("nan")

    best_k = float(ks[best_idx])
    # 抛物线子采样精细插值
    if 0 < best_idx < len(mses) - 1:
        y0, y1, y2 = mses[best_idx - 1], mses[best_idx], mses[best_idx + 1]
        denom = y0 - 2.0 * y1 + y2
        if math.isfinite(denom) and denom > 1e-12:
            delta = 0.5 * (y0 - y2) / denom
            delta = max(-0.5, min(0.5, delta))
            best_k += delta
            best_mse = max(0.0, y1 - 0.25 * (y0 - y2) * delta)

    return best_k * step_ms, math.sqrt(max(0.0, best_mse))


def estimate_sinusoid_quadrature(
    times: np.ndarray,
    targets_1d: np.ndarray,
    cursors_1d: np.ndarray,
    freq_hz: float,
) -> tuple[float, float]:
    """对单频正弦信号做基频正交解调，返回 (phase_lag_ms, amp_ratio)。"""
    omega = 2.0 * math.pi * freq_hz
    t0 = times[0]
    c = np.cos(omega * (times - t0))
    s = np.sin(omega * (times - t0))
    r_dc = targets_1d - float(np.mean(targets_1d))
    y_dc = cursors_1d - float(np.mean(cursors_1d))

    r_re = float(np.mean(r_dc * c))
    r_im = float(np.mean(r_dc * s))
    y_re = float(np.mean(y_dc * c))
    y_im = float(np.mean(y_dc * s))

    r_mag = math.hypot(r_re, r_im)
    y_mag = math.hypot(y_re, y_im)
    if r_mag < 1e-6:
        return float("nan"), float("nan")

    # r(t) = A cos(wt - phi_r) => angle(r_re + j r_im) = phi_r
    # y(t) = B cos(wt - phi_y) => lag = (phi_y - phi_r) / omega
    phi_r = math.atan2(r_im, r_re)
    phi_y = math.atan2(y_im, y_re)
    dphi = math.atan2(math.sin(phi_y - phi_r), math.cos(phi_y - phi_r))
    lag_ms = (dphi / omega) * 1000.0
    return lag_ms, (y_mag / r_mag)


def compute_reversal_rate(cursors: np.ndarray, min_step_px: float = 1.5) -> float:
    """统计光标有效步长 (>= min_step_px) 中发生 >90° 方向反转的比例（%）。"""
    if len(cursors) < 3:
        return 0.0
    diffs = np.diff(cursors, axis=0)
    norms = np.linalg.norm(diffs, axis=1)
    valid = diffs[norms >= min_step_px]
    if len(valid) < 2:
        return 0.0
    dots = np.sum(valid[:-1] * valid[1:], axis=1)
    revs = int(np.sum(dots < 0.0))
    return 100.0 * revs / (len(valid) - 1)


def cursor_series_to_events(
    times: np.ndarray,
    cursors: np.ndarray,
    *,
    min_move_px: float = 0.5,
) -> list[tuple[float, float, float, str]]:
    """将等间隔光标序列还原为『位置确实变化才记一条』的事件流，与 human_profile.follow_signature 口径一致。"""
    n = len(times)
    if n == 0:
        return []
    t0 = float(times[0])
    lx = float(cursors[0, 0])
    ly = float(cursors[0, 1])
    events: list[tuple[float, float, float, str]] = [(0.0, lx, ly, "move")]
    thr2 = float(min_move_px) * float(min_move_px)
    for i in range(1, n):
        cx = float(cursors[i, 0])
        cy = float(cursors[i, 1])
        dx = cx - lx
        dy = cy - ly
        if (dx * dx + dy * dy) >= thr2:
            events.append((float(times[i]) - t0, cx, cy, "move"))
            lx, ly = cx, cy
    return events


def summarize_follow_signatures(
    results: list[dict],
    dynamic_scenarios: tuple[str, ...] = ("ramp", "sinusoid", "circle", "random"),
) -> dict:
    """汇总连续跟随场景的 human_profile 签名与 <=30px 命中率。"""
    chosen = [r for r in results if r.get("scenario") in dynamic_scenarios and r.get("follow_signature")]
    if not chosen:
        chosen = [r for r in results if r.get("follow_signature")]
    if not chosen:
        return {}

    def _mean(vals: list[float | None], digits: int = 2) -> float | None:
        clean = [float(v) for v in vals if v is not None and math.isfinite(float(v))]
        return round(sum(clean) / len(clean), digits) if clean else None

    sigs = [r["follow_signature"] for r in chosen]
    return {
        "scenarios": [r["scenario"] for r in chosen],
        "rmse_px_mean": _mean([r.get("rmse_px") for r in chosen], 2),
        "p90_px_mean": _mean([r.get("p90_px") for r in chosen], 2),
        "le30_pct_mean": _mean([r.get("le30_pct") for r in chosen], 1),
        "phase_lag_ms_mean": _mean([r.get("phase_lag_ms") for r in chosen], 1),
        "rev_rate_pct_mean": _mean([r.get("reversal_rate_pct") for r in chosen], 2),
        "rate_hz_mean": _mean([s.get("rate_hz") for s in sigs], 1),
        "gap_p50_ms_mean": _mean([(s.get("gap_ms") or {}).get("p50") for s in sigs], 1),
        "gap_p90_ms_mean": _mean([(s.get("gap_ms") or {}).get("p90") for s in sigs], 1),
        "gap_p99_ms_mean": _mean([(s.get("gap_ms") or {}).get("p99") for s in sigs], 1),
        "step_p50_px_mean": _mean([(s.get("step_px") or {}).get("p50") for s in sigs], 2),
        "step_p90_px_mean": _mean([(s.get("step_px") or {}).get("p90") for s in sigs], 2),
        "micro_pause_per_s_mean": _mean([(s.get("micro_pause") or {}).get("per_s") for s in sigs], 2),
        "micro_pause_p50_ms_mean": _mean([(s.get("micro_pause") or {}).get("p50_ms") for s in sigs], 1),
        "micro_pause_share_mean": _mean([(s.get("micro_pause") or {}).get("share") for s in sigs], 3),
        "dv_over_v_p50_mean": _mean([(s.get("scale_40ms") or {}).get("dv_over_v_p50") for s in sigs], 3),
        "turn_gt45_share_mean": _mean([(s.get("scale_40ms") or {}).get("turn_gt45_share") for s in sigs], 3),
        "jitter_px_mean": _mean([s.get("jitter_px") for s in sigs], 2),
    }


# ------------------------------------------------------------------ 确定性延迟植物与虚拟帧源
def _make_cursor_patch(size: int = 19) -> np.ndarray:
    """高区分度对称准心模板（无歧义、中心热点精确为 size/2）。"""
    patch = np.zeros((size, size, 3), dtype=np.uint8)
    c = size // 2
    patch[:, :, 0] = 20
    patch[:, :, 1] = 220
    patch[:, :, 2] = 40
    patch[2:-2, 2:-2] = (30, 30, 30)
    patch[c - 1 : c + 2, :] = (40, 240, 255)
    patch[:, c - 1 : c + 2] = (40, 240, 255)
    patch[c, c] = (255, 255, 255)
    return patch


class DelayedCursorPlant:
    """确定性离散时间延迟植物：精确模拟 HID 传输延迟 + 植物增益 + 视觉采集延迟。

    物理链路：
      t 发送 move_rel(dx, dy)
        --[act_delay_s]--> t + act_delay_s 真实屏幕光标移动 (dx * gx, dy * gy)
        --[sens_delay_s]--> t + act_delay_s + sens_delay_s 视觉帧观测到该位移
    总闭环延迟 L_loop = act_delay_s + sens_delay_s。
    """

    def __init__(
        self,
        *,
        width: int = 1366,
        height: int = 768,
        init_cursor: tuple[float, float] = (683.0, 384.0),
        act_delay_s: float = 0.050,
        sens_delay_s: float = 0.050,
        gain_fn: Callable[[float], tuple[float, float]] | None = None,
        obs_noise_px: float = 0.0,
        rng: random.Random | None = None,
    ) -> None:
        self.width = int(width)
        self.height = int(height)
        self.act_delay_s = max(0.0, float(act_delay_s))
        self.sens_delay_s = max(0.0, float(sens_delay_s))
        self.gain_fn = gain_fn or (lambda _t: (1.0, 1.0))
        self.obs_noise_px = max(0.0, float(obs_noise_px))
        self.rng = rng or random.Random(101)

        self.now: float = 0.0
        self.screen_cursor: list[float] = [float(init_cursor[0]), float(init_cursor[1])]
        # 在途 HID 命令队列：(apply_time, dx, dy)
        self._inflight: deque[tuple[float, int, int]] = deque()
        # 屏幕光标历史：(t, x, y)，供采集延迟 sens_delay_s 查表
        self._screen_hist: deque[tuple[float, float, float]] = deque(maxlen=2000)
        self._screen_hist.append((0.0, self.screen_cursor[0], self.screen_cursor[1]))

        self.sent_moves: list[tuple[float, int, int]] = []

        # 复用单张背景图 + 局部擦除/贴图，避免每帧 3MB 拷贝，100% 走真实 matchTemplate
        self.patch = _make_cursor_patch(19)
        bg_rng = np.random.RandomState(42)
        self._bg_clean = bg_rng.randint(15, 55, (self.height, self.width, 3), dtype=np.uint8)
        self._frame = self._bg_clean.copy()
        self._stamped_rect: tuple[int, int, int, int] | None = None
        self._frame_id = 0

    def clock(self) -> float:
        return self.now

    def advance_to(self, t: float) -> None:
        self.now = float(t)
        while self._inflight and self._inflight[0][0] <= self.now + 1e-9:
            t_app, dx, dy = self._inflight.popleft()
            gx, gy = self.gain_fn(t_app)
            self.screen_cursor[0] = max(0.0, min(self.width - 1.0, self.screen_cursor[0] + dx * gx))
            self.screen_cursor[1] = max(0.0, min(self.height - 1.0, self.screen_cursor[1] + dy * gy))
        self._screen_hist.append((self.now, self.screen_cursor[0], self.screen_cursor[1]))

    def observed_cursor_at(self, t_obs: float) -> tuple[float, float]:
        query_t = t_obs - self.sens_delay_s
        hist = self._screen_hist
        if query_t <= hist[0][0]:
            ox, oy = hist[0][1], hist[0][2]
        elif query_t >= hist[-1][0]:
            ox, oy = hist[-1][1], hist[-1][2]
        else:
            ox, oy = hist[-1][1], hist[-1][2]
            for i in range(len(hist) - 1, 0, -1):
                t1, x1, y1 = hist[i]
                t0, x0, y0 = hist[i - 1]
                if t0 <= query_t <= t1:
                    u = (query_t - t0) / max(1e-9, t1 - t0)
                    ox = x0 + u * (x1 - x0)
                    oy = y0 + u * (y1 - y0)
                    break
        if self.obs_noise_px > 0.0:
            ox += self.rng.gauss(0.0, self.obs_noise_px)
            oy += self.rng.gauss(0.0, self.obs_noise_px)
        return (
            max(0.0, min(self.width - 1.0, ox)),
            max(0.0, min(self.height - 1.0, oy)),
        )

    # ---- OverrideClient 接口 ----
    def start(self, **kwargs) -> None:
        return None

    def end(self, **kwargs) -> None:
        return None

    def move_rel(self, dx: int, dy: int) -> None:
        ix, iy = int(dx), int(dy)
        if ix == 0 and iy == 0:
            return
        self.sent_moves.append((self.now, ix, iy))
        self._inflight.append((self.now + self.act_delay_s, ix, iy))

    # ---- FrameProvider 接口 ----
    def _render_at(self, cx: float, cy: float) -> np.ndarray:
        if self._stamped_rect is not None:
            rx0, ry0, rx1, ry1 = self._stamped_rect
            self._frame[ry0:ry1, rx0:rx1] = self._bg_clean[ry0:ry1, rx0:rx1]
        ph, pw = self.patch.shape[:2]
        # 模板热点为 (pw/2, ph/2)，取整使 matchTemplate 还原误差 ≤ 0.5 px
        x0 = max(0, min(self.width - pw, int(round(cx - pw / 2.0))))
        y0 = max(0, min(self.height - ph, int(round(cy - ph / 2.0))))
        self._frame[y0 : y0 + ph, x0 : x0 + pw] = self.patch
        self._stamped_rect = (x0, y0, x0 + pw, y0 + ph)
        return self._frame

    def wait_new_frame(self, last_id: int, timeout: float = 0.05):
        ox, oy = self.observed_cursor_at(self.now)
        frame = self._render_at(ox, oy)
        self._frame_id += 1
        return frame, False, self._frame_id

    def read(self):
        return self.wait_new_frame(self._frame_id)


# ------------------------------------------------------------------ 基准场景定义
@dataclass
class ScenarioSpec:
    name: str
    description: str
    duration_s: float
    eval_start_s: float
    init_cursor: tuple[float, float]
    target_fn: Callable[[float], tuple[float, float]]
    gain_fn: Callable[[float], tuple[float, float]]
    plant_latency_s: float | None = None  # None = 使用全局 --latency-ms
    sinusoid_freq_hz: float | None = None
    circle_spec: tuple[float, float, float, float] | None = None  # (cx, cy, R, freq_hz)
    step_events: list[tuple[float, float]] | None = None  # [(t_step, step_amp_px), ...]


def build_scenario(name: str, default_latency_s: float) -> ScenarioSpec:
    cx, cy = 683.0, 384.0

    if name == "step":
        # 每 1.5 s 阶跃 +160 / -160 px，检验阶跃响应、超调与调节时间
        def target_fn(t: float) -> tuple[float, float]:
            if t < 0.5:
                return (cx - 80.0, cy)
            idx = int((t - 0.5) / 1.5)
            return (cx + 80.0, cy) if idx % 2 == 0 else (cx - 80.0, cy)

        return ScenarioSpec(
            name="step",
            description="±160 px 周期阶跃（1.5 s 间隔，考察上升/调节时间、超调与稳态误差）",
            duration_s=6.5,
            eval_start_s=0.5,
            init_cursor=(cx - 80.0, cy),
            target_fn=target_fn,
            gain_fn=lambda _t: (1.0, 1.0),
            step_events=[(0.5, 160.0), (2.0, -160.0), (3.5, 160.0), (5.0, -160.0)],
        )

    if name == "ramp":
        # 0.4 s 静止起步后以 220 px/s 匀速斜坡扫掠 4.0 s（避免边界碰撞与折返干扰）
        speed = 220.0
        x_start = 240.0

        def target_fn(t: float) -> tuple[float, float]:
            if t <= 0.4:
                return (x_start, cy)
            return (min(1260.0, x_start + speed * (t - 0.4)), cy)

        return ScenarioSpec(
            name="ramp",
            description="220 px/s 匀速水平斜坡（考察稳态速度滞后与前馈补偿）",
            duration_s=4.4,
            eval_start_s=1.2,
            init_cursor=(x_start, cy),
            target_fn=target_fn,
            gain_fn=lambda _t: (1.0, 1.0),
        )

    if name == "sinusoid":
        # 0.50 Hz 正弦波，幅值 160 px，峰值速度 502.7 px/s（整数周期 3 拍）
        amp = 160.0
        freq = 0.50
        omega = 2.0 * math.pi * freq

        def target_fn(t: float) -> tuple[float, float]:
            return (cx + amp * math.sin(omega * t), cy)

        return ScenarioSpec(
            name="sinusoid",
            description="0.50 Hz / ±160 px 正弦（峰值 503 px/s，精确度量相位滞后与幅值比）",
            duration_s=7.0,
            eval_start_s=1.0,  # 精确覆盖 3.0 个整周期 [1.0, 7.0]
            init_cursor=(cx, cy),
            target_fn=target_fn,
            gain_fn=lambda _t: (1.0, 1.0),
            sinusoid_freq_hz=freq,
        )

    if name == "circle":
        # 2D 匀速圆周（R=130 px, 0.40 Hz, v=326.7 px/s），持续变向检验切弯与画圈
        radius = 130.0
        freq = 0.40
        omega = 2.0 * math.pi * freq

        def target_fn(t: float) -> tuple[float, float]:
            return (cx + radius * math.cos(omega * t), cy + radius * math.sin(omega * t))

        return ScenarioSpec(
            name="circle",
            description="2D 匀速圆周（R=130 px, 0.40 Hz, 327 px/s，考察径向切弯与相位滞后）",
            duration_s=6.0,
            eval_start_s=1.0,  # 精确覆盖 2.0 个整周期 [1.0, 6.0]
            init_cursor=(cx + radius, cy),
            target_fn=target_fn,
            gain_fn=lambda _t: (1.0, 1.0),
            circle_spec=(cx, cy, radius, freq),
        )

    if name == "random":
        # 确定性分段平滑 + 急折返 2D 随机运动（模拟不可预测的客户端目标）
        def target_fn(t: float) -> tuple[float, float]:
            # 非公倍频多谐波叠加 + 1.8 s 处 150° 急折返分量，保持在石盘安全区内
            x = (
                cx
                + 135.0 * math.sin(2.0 * math.pi * 0.27 * t)
                + 65.0 * math.cos(2.0 * math.pi * 0.61 * t + 0.7)
            )
            y = (
                cy
                + 105.0 * math.sin(2.0 * math.pi * 0.34 * t + 1.1)
                + 50.0 * math.sin(2.0 * math.pi * 0.73 * t)
            )
            # 在 t∈[3.0, 4.2] 注入三角折返波，考验急转弯响应
            if 3.0 <= t <= 4.2:
                u = (t - 3.0) / 0.6
                tri = u if u <= 1.0 else (2.0 - u)
                x += 75.0 * (tri - 0.5)
                y -= 60.0 * (tri - 0.5)
            return (x, y)

        x0, y0 = target_fn(0.0)
        return ScenarioSpec(
            name="random",
            description="不可预测多频 2D 随机运动 + 急折返（模拟真实客户端目标）",
            duration_s=8.0,
            eval_start_s=1.0,
            init_cursor=(x0, y0),
            target_fn=target_fn,
            gain_fn=lambda _t: (1.0, 1.0),
        )

    if name == "gain_mismatch":
        # 2D 利萨如轨迹，植物真实增益初始 (1.80, 0.70)，t=4.0s 跳变为 (0.85, 1.60)
        def target_fn(t: float) -> tuple[float, float]:
            x = cx + 150.0 * math.sin(2.0 * math.pi * 0.35 * t)
            y = cy + 120.0 * math.sin(2.0 * math.pi * 0.45 * t + 0.5)
            return (x, y)

        def gain_fn(t: float) -> tuple[float, float]:
            return (1.80, 0.70) if t < 4.0 else (0.85, 1.60)

        x0, y0 = target_fn(0.0)
        return ScenarioSpec(
            name="gain_mismatch",
            description="非对称增益失配 (1.80, 0.70) → t=4s 跳变 (0.85, 1.60)（检验增益自适应）",
            duration_s=8.0,
            eval_start_s=1.0,
            init_cursor=(x0, y0),
            target_fn=target_fn,
            gain_fn=gain_fn,
        )

    if name == "latency_mismatch":
        # 控制器假定 default_latency_s（100 ms），真实植物为 +30 ms 失配（130 ms）
        radius = 130.0
        freq = 0.40
        omega = 2.0 * math.pi * freq

        def target_fn(t: float) -> tuple[float, float]:
            return (cx + radius * math.cos(omega * t), cy + radius * math.sin(omega * t))

        return ScenarioSpec(
            name="latency_mismatch",
            description="延迟失配（真实 +30 ms vs 控制器标称值，2D 圆周鲁棒性测试）",
            duration_s=6.0,
            eval_start_s=1.0,
            init_cursor=(cx + radius, cy),
            target_fn=target_fn,
            gain_fn=lambda _t: (1.0, 1.0),
            plant_latency_s=default_latency_s + 0.030,
            circle_spec=(cx, cy, radius, freq),
        )

    raise ValueError(f"未知场景: {name!r}，可选: {', '.join(DEFAULT_SCENARIOS)}")


# ------------------------------------------------------------------ 配置加载与控制器构造
def load_remote_params_from_settings(settings_path: Path | None = None) -> dict:
    """从 web_settings.json 读取当前激活的 remote_* 控制器参数。"""
    p = settings_path or (ROOT / "web_settings.json")
    if not p.exists():
        return {}
    with open(p, "r", encoding="utf-8") as fh:
        data = json.load(fh)
    mapping = {
        "remote_locate_conf": "locate_conf",
        "remote_damping": "damping",
        "remote_max_step_px": "max_step_px",
        "remote_settle_px": "settle_px",
        "remote_settle_delay_s": "settle_delay_s",
        "remote_initial_gain": "initial_gain",
        "remote_feedforward_lead_s": "feedforward_lead_s",
        "remote_output_hz": "output_hz",
        "remote_vision_period_s": "vision_period_s",
        "remote_hardware_latency_s": "hardware_latency_s",
        "remote_kp": "kp",
        "remote_vel_tau_s": "vel_tau_s",
        "remote_max_speed_px_s": "max_speed_px_s",
        "remote_max_micro_step_cnt": "max_micro_step_cnt",
        "remote_drift_corr_gain": "drift_corr_gain",
        "remote_hold_enter_px": "hold_enter_px",
        "remote_hold_exit_px": "hold_exit_px",
        "remote_target_smooth_s": "target_smooth_s",
        "remote_arc_max_ratio": "arc_max_ratio",
        "remote_one_euro_enabled": "one_euro_enabled",
        "remote_one_euro_min_cutoff": "one_euro_min_cutoff",
        "remote_one_euro_beta": "one_euro_beta",
        "remote_one_euro_d_cutoff": "one_euro_d_cutoff",
        "remote_hold_deadband_enabled": "hold_deadband_enabled",
        "remote_hold_deadband_enter_px": "hold_deadband_enter_px",
        "remote_hold_deadband_exit_px": "hold_deadband_exit_px",
        "remote_hold_deadband_reenter_px": "hold_deadband_reenter_px",
        "remote_hold_deadband_exit_ticks": "hold_deadband_exit_ticks",
        "remote_hold_deadband_max_speed_px_s": "hold_deadband_max_speed_px_s",
        "remote_hold_axis_deadband_max_speed_px_s": "hold_axis_deadband_max_speed_px_s",
        "remote_vision_jump_gating_enabled": "vision_jump_gating_enabled",
        "remote_vision_jump_max_px": "vision_jump_max_px",
        "remote_vision_max_obs_age_ms": "vision_max_obs_age_ms",
        "remote_vision_reanchor_frames": "vision_reanchor_frames",
        "remote_vision_suspicious_reanchor_frames": "vision_suspicious_reanchor_frames",
        "remote_human_pursuit_enabled": "human_pursuit_enabled",
        "remote_human_aim_drift_px": "human_aim_drift_px",
        "remote_human_reversal_lag_s": "human_reversal_lag_s",
        "remote_human_cadence_jitter": "human_cadence_jitter",
        "remote_human_pause_enabled": "human_pause_enabled",
        "remote_human_pause_rate_hz": "human_pause_rate_hz",
        "remote_human_pause_ms": "human_pause_ms",
        "remote_human_pause_max_err_px": "human_pause_max_err_px",
        "remote_human_startup_ramp_s": "human_startup_ramp_s",
        "remote_human_overshoot_px": "human_overshoot_px",
        "remote_human_tremor_ratio": "human_tremor_ratio",
    }
    params = {dst: data[src] for src, dst in mapping.items() if src in data}
    # 兼容仅配置了 mouse_pause_* 而未单独写 remote_human_pause_* 的旧 web_settings.json
    pause_fallback = {
        "mouse_pause_enabled": "human_pause_enabled",
        "mouse_pause_rate_hz": "human_pause_rate_hz",
        "mouse_pause_ms": "human_pause_ms",
        "mouse_pause_max_err_px": "human_pause_max_err_px",
    }
    for src, dst in pause_fallback.items():
        if dst not in params and src in data:
            params[dst] = data[src]
    return params


# ------------------------------------------------------------------ 核心仿真与指标计算
def _analyze_step_metrics(
    times: np.ndarray,
    cursors_x: np.ndarray,
    step_events: list[tuple[float, float]],
) -> dict:
    """分析每个阶跃事件的上升时间 (10%->90%)、调节时间 (≤5%)、超调 (%) 与稳态误差。"""
    rise_ms_list: list[float] = []
    settle_ms_list: list[float] = []
    overshoot_pct_list: list[float] = []
    ss_err_list: list[float] = []

    for i, (t_step, amp) in enumerate(step_events):
        t_next = step_events[i + 1][0] if i + 1 < len(step_events) else float(times[-1])
        mask = (times >= t_step) & (times < t_next)
        ts = times[mask]
        xs = cursors_x[mask]
        if len(ts) < 20:
            continue
        x_start = float(xs[0])
        x_target = x_start + amp
        sign = 1.0 if amp >= 0 else -1.0
        mag = abs(amp)
        prog = (xs - x_start) * sign  # 向目标推进的位移

        idx10 = np.where(prog >= 0.10 * mag)[0]
        idx90 = np.where(prog >= 0.90 * mag)[0]
        if len(idx10) > 0 and len(idx90) > 0:
            rise_ms_list.append(float((ts[idx90[0]] - ts[idx10[0]]) * 1000.0))

        # 超调：超过目标幅值的最大比例
        peak_over = float(np.max(prog) - mag)
        overshoot_pct_list.append(max(0.0, 100.0 * peak_over / mag))

        # 调节时间：最后一次偏离目标 > 5% 幅值的时刻
        err_abs = np.abs(xs - x_target)
        out_idx = np.where(err_abs > 0.05 * mag)[0]
        if len(out_idx) == 0:
            settle_ms_list.append(0.0)
        elif out_idx[-1] < len(ts) - 1:
            settle_ms_list.append(float((ts[out_idx[-1] + 1] - t_step) * 1000.0))
        else:
            settle_ms_list.append(float((t_next - t_step) * 1000.0))

        # 稳态误差：最后 0.35 s 均值
        ss_mask = ts >= (t_next - 0.35)
        if np.any(ss_mask):
            ss_err_list.append(float(np.mean(err_abs[ss_mask])))

    return {
        "rise_ms": round(float(np.mean(rise_ms_list)), 1) if rise_ms_list else None,
        "settle_5pct_ms": round(float(np.mean(settle_ms_list)), 1) if settle_ms_list else None,
        "overshoot_pct": round(float(np.mean(overshoot_pct_list)), 1) if overshoot_pct_list else None,
        "steady_state_err_px": round(float(np.mean(ss_err_list)), 2) if ss_err_list else None,
    }


def run_scenario(
    spec: ScenarioSpec,
    *,
    ctrl_kwargs: dict,
    default_latency_s: float = 0.100,
    infer_delay_s: float = 0.0,
    target_hz: float = 50.0,
    target_noise_px: float = 0.0,
    obs_noise_px: float = 0.0,
    seed: int = 2026,
) -> dict:
    """在确定性 1 ms 步长仿真器上运行单个基准场景，返回完整指标字典。"""
    plant_latency_s = default_latency_s if spec.plant_latency_s is None else spec.plant_latency_s
    # 将闭环总延迟均分为执行延迟 + 采集延迟（闭环总延迟精确等于 plant_latency_s）
    act_delay_s = plant_latency_s * 0.5
    sens_delay_s = plant_latency_s * 0.5

    plant_rng = random.Random(seed + 11)
    det_rng = random.Random(seed + 29)
    ctrl_rng = random.Random(seed + 47)

    plant = DelayedCursorPlant(
        init_cursor=spec.init_cursor,
        act_delay_s=act_delay_s,
        sens_delay_s=sens_delay_s,
        gain_fn=spec.gain_fn,
        obs_noise_px=obs_noise_px,
        rng=plant_rng,
    )

    kwargs = dict(ctrl_kwargs)
    kwargs.setdefault("hardware_latency_s", default_latency_s)
    kwargs.setdefault("settle_delay_s", default_latency_s)
    ctrl = RemoteOverrideController(
        plant,
        plant,
        template=plant.patch,
        rng=ctrl_rng,
        clock=plant.clock,
        sleeper=lambda _: None,
        **kwargs,
    )
    ctrl._active = True
    ctrl._reset_dual_loop_state(spec.init_cursor)
    ctrl.cursor = spec.init_cursor

    sim_dt = 0.001  # 1 kHz 物理步进
    motion_period = 1.0 / ctrl.output_hz
    vision_period = ctrl.vision_period_s
    target_period = 1.0 / max(5.0, float(target_hz))

    next_target_t = 0.0
    next_motion_t = motion_period
    next_vision_t = vision_period
    last_motion_t = 0.0

    # 采样缓冲（按 1 ms 记录真实屏幕目标与真实屏幕光标）
    n_steps = int(round(spec.duration_s / sim_dt)) + 1
    times_arr = np.empty(n_steps, dtype=np.float64)
    targets_arr = np.empty((n_steps, 2), dtype=np.float64)
    cursors_arr = np.empty((n_steps, 2), dtype=np.float64)

    drifts: list[float] = []
    gain_trace: list[tuple[float, float, float, float, float]] = []  # (t, gx_est, gy_est, gx_true, gy_true)
    sent_counts: list[int] = []

    for step_idx in range(n_steps):
        t = step_idx * sim_dt
        plant.advance_to(t)

        tx_true, ty_true = spec.target_fn(t)
        times_arr[step_idx] = t
        targets_arr[step_idx, 0] = tx_true
        targets_arr[step_idx, 1] = ty_true
        cursors_arr[step_idx, 0] = plant.screen_cursor[0]
        cursors_arr[step_idx, 1] = plant.screen_cursor[1]

        # 1) 视觉目标提交（模拟采集延迟 sens_delay_s + 推理延迟 infer_delay_s）
        if t + 1e-9 >= next_target_t:
            t_cap = max(0.0, t - sens_delay_s - infer_delay_s)
            det_x, det_y = spec.target_fn(t_cap)
            if target_noise_px > 0.0:
                det_x += det_rng.gauss(0.0, target_noise_px)
                det_y += det_rng.gauss(0.0, target_noise_px)
            ctrl.submit_target(det_x, det_y, confidence=0.95)
            next_target_t += target_period

        # 2) 外环异步视觉光标定位 + Smith 预估器 + 增益自适应
        if t + 1e-9 >= next_vision_t:
            ctrl._vision_step()
            if t >= spec.eval_start_s:
                d = ctrl.stats.get("last_drift_px")
                if d is not None:
                    drifts.append(float(d))
            gx_true, gy_true = spec.gain_fn(t)
            gain_trace.append((t, ctrl._gain_x, ctrl._gain_y, gx_true, gy_true))
            next_vision_t += vision_period

        # 3) 内环 100 Hz 连续微步运动律
        if t + 1e-9 >= next_motion_t:
            dt_m = max(0.002, min(0.04, t - last_motion_t))
            last_motion_t = t
            prev_n = len(plant.sent_moves)
            ctrl._motion_step(dt_m)
            if len(plant.sent_moves) > prev_n:
                _, ix, iy = plant.sent_moves[-1]
                sent_counts.append(max(abs(ix), abs(iy)))
            next_motion_t += ctrl._next_step_period(motion_period)

    # 截取稳态评测区间
    eval_mask = times_arr >= spec.eval_start_s - 1e-9
    et = times_arr[eval_mask]
    er = targets_arr[eval_mask]
    ey = cursors_arr[eval_mask]

    errs = np.linalg.norm(ey - er, axis=1).tolist()
    lag_ms, rmse_aligned = estimate_phase_lag_ms(et, er, ey, dt_s=sim_dt)

    # 100 Hz 下采样计算方向反转率（避免 1 ms 零步干扰）
    ey_100hz = ey[::10]
    rev_rate = compute_reversal_rate(ey_100hz, min_step_px=1.5)
    le30_pct = 100.0 * sum(1 for e in errs if e <= 30.0) / len(errs) if errs else 0.0
    sig = follow_signature(cursor_series_to_events(et, ey))

    out: dict = {
        "scenario": spec.name,
        "description": spec.description,
        "plant_latency_ms": round(plant_latency_s * 1000.0, 1),
        "controller_latency_ms": round(ctrl.hardware_latency_s * 1000.0, 1),
        "infer_delay_ms": round(infer_delay_s * 1000.0, 1),
        "samples": len(errs),
        "rmse_px": round(rmse(errs), 2),
        "mean_px": round(sum(errs) / len(errs), 2),
        "p50_px": round(percentile(errs, 0.50), 2),
        "p90_px": round(percentile(errs, 0.90), 2),
        "max_px": round(max(errs), 2),
        "le30_pct": round(le30_pct, 1),
        "phase_lag_ms": round(lag_ms, 1) if math.isfinite(lag_ms) else None,
        "rmse_aligned_px": round(rmse_aligned, 2) if math.isfinite(rmse_aligned) else None,
        "smith_drift_p50_px": round(percentile(drifts, 0.50), 2) if drifts else None,
        "smith_drift_p95_px": round(percentile(drifts, 0.95), 2) if drifts else None,
        "reversal_rate_pct": round(rev_rate, 2),
        "max_step_cnt": max(sent_counts) if sent_counts else 0,
        "human_pause_count": int(ctrl._pause_count),
        "final_gain": [round(ctrl._gain_x, 3), round(ctrl._gain_y, 3)],
        "final_est_latency_ms": round(ctrl._est_latency_s * 1000.0, 1),
        "follow_signature": sig,
    }

    # 场景专项指标
    if spec.step_events:
        out["step_metrics"] = _analyze_step_metrics(times_arr, cursors_arr[:, 0], spec.step_events)

    if spec.sinusoid_freq_hz is not None:
        q_lag_ms, amp_ratio = estimate_sinusoid_quadrature(
            et, er[:, 0], ey[:, 0], spec.sinusoid_freq_hz
        )
        out["sinusoid_metrics"] = {
            "quadrature_phase_lag_ms": round(q_lag_ms, 1) if math.isfinite(q_lag_ms) else None,
            "amplitude_ratio": round(amp_ratio, 3) if math.isfinite(amp_ratio) else None,
        }

    if spec.circle_spec is not None:
        ccx, ccy, rad, _freq = spec.circle_spec
        cur_r = np.hypot(ey[:, 0] - ccx, ey[:, 1] - ccy)
        radial_err = cur_r - rad
        out["circle_metrics"] = {
            "radial_bias_px": round(float(np.mean(radial_err)), 2),
            "radial_rmse_px": round(float(np.sqrt(np.mean(radial_err * radial_err))), 2),
        }

    if spec.name == "gain_mismatch" and gain_trace:
        # 分段评估 [0, 4s) 与 [4s, 8s] 增益收敛误差与收敛时间（进入 ±10% 真值）
        def _seg_gain(t_lo: float, t_hi: float) -> dict:
            seg = [g for g in gain_trace if t_lo <= g[0] < t_hi]
            if not seg:
                return {}
            t0_s = seg[0][0]
            conv_x = conv_y = None
            for gt, gx, gy, gxt, gyt in seg:
                if conv_x is None and abs(gx - gxt) / gxt <= 0.10:
                    conv_x = round(gt - t0_s, 2)
                if conv_y is None and abs(gy - gyt) / gyt <= 0.10:
                    conv_y = round(gt - t0_s, 2)
            last = seg[-1]
            return {
                "true_gain": [last[3], last[4]],
                "end_est_gain": [round(last[1], 3), round(last[2], 3)],
                "end_rel_err_pct": [
                    round(100.0 * abs(last[1] - last[3]) / last[3], 1),
                    round(100.0 * abs(last[2] - last[4]) / last[4], 1),
                ],
                "converge_10pct_s": [conv_x, conv_y],
            }

        out["gain_metrics"] = {
            "phase1_0_4s": _seg_gain(0.0, 4.0),
            "phase2_4_8s": _seg_gain(4.0, 8.1),
        }

    return out


# ------------------------------------------------------------------ 实机 session_*.jsonl 评测与回放
def evaluate_recorded_session(path: str, *, skip_initial_s: float = 1.2) -> dict:
    """直接从实机双机 session_*.jsonl 计算 RMSE / p90 / max / 相位滞后 (ms) / Smith 漂移 / 增益范围。

    说明：session 日志里 target_point 对应 capture_ts 帧，cursor_point 为外环最近一次视觉定位结果
    （观测时刻 t_obs ≈ capture_ts + (infer_ms - cursor_age_ms)/1000）。因此本函数同时报告：
    - 同记录原始误差（raw_rmse_px / p90 / max，与历史日志口径对齐）；
    - 按观测时刻对齐到同一屏幕时间轴后的真实相位滞后（phase_lag_ms）与屏幕对齐误差（screen_rmse_px）。
    """
    ts_list: list[float] = []
    obs_ts_list: list[float] = []
    tgt_list: list[tuple[float, float]] = []
    cur_list: list[tuple[float, float]] = []
    drifts: list[float] = []
    gxs: list[float] = []
    gys: list[float] = []
    infer_ms: list[float] = []
    obs_ages: list[float] = []

    t_first: float | None = None
    with open(path, "r", encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            rec = json.loads(line)
            if rec.get("record_type") in ("session_header", "session_footer"):
                continue
            m = rec.get("motion")
            if not m:
                continue
            inf = m.get("infer_ms")
            if inf is not None:
                infer_ms.append(float(inf))
            tp = m.get("target_point")
            cp = m.get("cursor_point")
            cts = m.get("capture_ts")
            if not tp or not cp or cts is None:
                continue
            # 跳过光标观测长期陈旧的片段（例如尚未锁定或已暂停）
            obs_age = m.get("cursor_age_ms")
            if obs_age is not None and float(obs_age) > 250.0:
                continue
            if t_first is None:
                t_first = float(cts)
            rel_t = float(cts) - t_first
            if rel_t < skip_initial_s:
                continue
            age_s = float(obs_age) / 1000.0 if obs_age is not None else 0.0
            inf_s = float(inf) / 1000.0 if inf is not None else 0.0
            if obs_age is not None:
                obs_ages.append(float(obs_age))
            ts_list.append(rel_t)
            obs_ts_list.append(rel_t + inf_s - age_s)
            tgt_list.append((float(tp[0]), float(tp[1])))
            cur_list.append((float(cp[0]), float(cp[1])))
            mp = m.get("motion_params") or {}
            if mp.get("drift_px") is not None:
                drifts.append(float(mp["drift_px"]))
            if mp.get("gain_x") is not None:
                gxs.append(float(mp["gain_x"]))
            if mp.get("gain_y") is not None:
                gys.append(float(mp["gain_y"]))

    if len(ts_list) < 20:
        raise ValueError(f"有效跟踪帧不足（n={len(ts_list)}）：{path}")

    ts_arr = np.asarray(ts_list, dtype=np.float64)
    obs_arr = np.asarray(obs_ts_list, dtype=np.float64)
    tgt_arr = np.asarray(tgt_list, dtype=np.float64)
    cur_arr = np.asarray(cur_list, dtype=np.float64)
    raw_errs = np.linalg.norm(cur_arr - tgt_arr, axis=1).tolist()

    # 将光标观测按真实观测时刻排序去重，与目标统一插值到 5 ms 公共屏幕时间轴
    order = np.argsort(obs_arr, kind="mergesort")
    obs_sorted_t = obs_arr[order]
    obs_sorted_p = cur_arr[order]

    grid_dt = 0.005
    t_lo = max(float(ts_arr[0]), float(obs_sorted_t[0]))
    t_hi = min(float(ts_arr[-1]), float(obs_sorted_t[-1]))
    grid_t = np.arange(t_lo, t_hi, grid_dt)
    tgt_u = np.column_stack(
        [np.interp(grid_t, ts_arr, tgt_arr[:, 0]), np.interp(grid_t, ts_arr, tgt_arr[:, 1])]
    )
    cur_u = np.column_stack(
        [
            np.interp(grid_t, obs_sorted_t, obs_sorted_p[:, 0]),
            np.interp(grid_t, obs_sorted_t, obs_sorted_p[:, 1]),
        ]
    )
    screen_errs = np.linalg.norm(cur_u - tgt_u, axis=1).tolist()
    lag_ms, rmse_aligned = estimate_phase_lag_ms(grid_t, tgt_u, cur_u, dt_s=grid_dt)

    return {
        "session": os.path.basename(path),
        "samples": len(raw_errs),
        "duration_s": round(float(ts_arr[-1] - ts_arr[0]), 2),
        "infer_p50_ms": round(percentile(infer_ms, 0.50), 2) if infer_ms else None,
        "cursor_age_p50_ms": round(percentile(obs_ages, 0.50), 1) if obs_ages else None,
        "rmse_px": round(rmse(screen_errs), 2),
        "raw_rmse_px": round(rmse(raw_errs), 2),
        "mean_px": round(sum(screen_errs) / len(screen_errs), 2),
        "p50_px": round(percentile(screen_errs, 0.50), 2),
        "p90_px": round(percentile(screen_errs, 0.90), 2),
        "max_px": round(max(screen_errs), 2),
        "le30_pct": round(100.0 * sum(1 for e in screen_errs if e <= 30.0) / len(screen_errs), 1),
        "phase_lag_ms": round(lag_ms, 1) if math.isfinite(lag_ms) else None,
        "rmse_aligned_px": round(rmse_aligned, 2) if math.isfinite(rmse_aligned) else None,
        "smith_drift_p50_px": round(percentile(drifts, 0.50), 2) if drifts else None,
        "smith_drift_p95_px": round(percentile(drifts, 0.95), 2) if drifts else None,
        "gain_x_range": [round(min(gxs), 3), round(max(gxs), 3)] if gxs else None,
        "gain_y_range": [round(min(gys), 3), round(max(gys), 3)] if gys else None,
    }


def replay_recorded_session(
    path: str,
    *,
    ctrl_kwargs: dict,
    default_latency_s: float = 0.100,
    plant_gain: tuple[float, float] = (1.0, 1.0),
    skip_initial_s: float = 1.2,
    seed: int = 2026,
) -> dict:
    """将实机 session_*.jsonl 中的目标轨迹喂入 DelayedCursorPlant 做闭环回放 A/B。"""
    records: list[tuple[float, float, float, float, tuple[float, float, float, float] | None]] = []
    t0: float | None = None
    with open(path, "r", encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            rec = json.loads(line)
            if rec.get("record_type") in ("session_header", "session_footer"):
                continue
            m = rec.get("motion")
            if not m or not m.get("target_point") or m.get("capture_ts") is None:
                continue
            cts = float(m["capture_ts"])
            if t0 is None:
                t0 = cts
            tp = m["target_point"]
            conf = float(rec.get("confidence", 0.95) or 0.95)
            roi = rec.get("dialog_roi")
            bounds = tuple(float(v) for v in roi) if roi and len(roi) == 4 else None
            records.append((cts - t0, float(tp[0]), float(tp[1]), conf, bounds))

    if len(records) < 30:
        raise ValueError(f"目标轨迹帧不足（n={len(records)}）：{path}")

    ts_rec = np.asarray([r[0] for r in records], dtype=np.float64)
    xs_rec = np.asarray([r[1] for r in records], dtype=np.float64)
    ys_rec = np.asarray([r[2] for r in records], dtype=np.float64)
    duration_s = float(ts_rec[-1])

    plant = DelayedCursorPlant(
        init_cursor=(float(xs_rec[0]), float(ys_rec[0])),
        act_delay_s=default_latency_s * 0.5,
        sens_delay_s=default_latency_s * 0.5,
        gain_fn=lambda _t: plant_gain,
        rng=random.Random(seed + 11),
    )
    kwargs = dict(ctrl_kwargs)
    kwargs.setdefault("hardware_latency_s", default_latency_s)
    kwargs.setdefault("settle_delay_s", default_latency_s)
    ctrl = RemoteOverrideController(
        plant,
        plant,
        template=plant.patch,
        rng=random.Random(seed + 47),
        clock=plant.clock,
        sleeper=lambda _: None,
        **kwargs,
    )
    ctrl._active = True
    ctrl._reset_dual_loop_state((float(xs_rec[0]), float(ys_rec[0])))
    ctrl.cursor = (float(xs_rec[0]), float(ys_rec[0]))

    sim_dt = 0.001
    motion_period = 1.0 / ctrl.output_hz
    vision_period = ctrl.vision_period_s
    next_motion_t = motion_period
    next_vision_t = vision_period
    last_motion_t = 0.0
    rec_idx = 0

    n_steps = int(round(duration_s / sim_dt)) + 1
    times_arr = np.empty(n_steps, dtype=np.float64)
    targets_arr = np.empty((n_steps, 2), dtype=np.float64)
    cursors_arr = np.empty((n_steps, 2), dtype=np.float64)
    drifts: list[float] = []

    for step_idx in range(n_steps):
        t = step_idx * sim_dt
        plant.advance_to(t)
        while rec_idx < len(records) and records[rec_idx][0] <= t + 1e-9:
            _, rx, ry, rconf, rbounds = records[rec_idx]
            ctrl.submit_target(rx, ry, confidence=rconf, bounds=rbounds)
            rec_idx += 1

        times_arr[step_idx] = t
        targets_arr[step_idx, 0] = float(np.interp(t, ts_rec, xs_rec))
        targets_arr[step_idx, 1] = float(np.interp(t, ts_rec, ys_rec))
        cursors_arr[step_idx, 0] = plant.screen_cursor[0]
        cursors_arr[step_idx, 1] = plant.screen_cursor[1]

        if t + 1e-9 >= next_vision_t:
            ctrl._vision_step()
            if t >= skip_initial_s:
                d = ctrl.stats.get("last_drift_px")
                if d is not None:
                    drifts.append(float(d))
            next_vision_t += vision_period

        if t + 1e-9 >= next_motion_t:
            dt_m = max(0.002, min(0.04, t - last_motion_t))
            last_motion_t = t
            ctrl._motion_step(dt_m)
            next_motion_t += ctrl._next_step_period(motion_period)

    eval_mask = times_arr >= skip_initial_s - 1e-9
    et, er, ey = times_arr[eval_mask], targets_arr[eval_mask], cursors_arr[eval_mask]
    errs = np.linalg.norm(ey - er, axis=1).tolist()
    lag_ms, rmse_aligned = estimate_phase_lag_ms(et, er, ey, dt_s=sim_dt)
    rev_rate = compute_reversal_rate(ey[::10], min_step_px=1.5)
    sig = follow_signature(cursor_series_to_events(et, ey))

    return {
        "session_replay": os.path.basename(path),
        "duration_s": round(duration_s, 2),
        "plant_latency_ms": round(default_latency_s * 1000.0, 1),
        "plant_gain": list(plant_gain),
        "rmse_px": round(rmse(errs), 2),
        "mean_px": round(sum(errs) / len(errs), 2),
        "p50_px": round(percentile(errs, 0.50), 2),
        "p90_px": round(percentile(errs, 0.90), 2),
        "max_px": round(max(errs), 2),
        "le30_pct": round(100.0 * sum(1 for e in errs if e <= 30.0) / len(errs), 1),
        "phase_lag_ms": round(lag_ms, 1) if math.isfinite(lag_ms) else None,
        "rmse_aligned_px": round(rmse_aligned, 2) if math.isfinite(rmse_aligned) else None,
        "smith_drift_p50_px": round(percentile(drifts, 0.50), 2) if drifts else None,
        "smith_drift_p95_px": round(percentile(drifts, 0.95), 2) if drifts else None,
        "reversal_rate_pct": round(rev_rate, 2),
        "human_pause_count": int(ctrl._pause_count),
        "final_gain": [round(ctrl._gain_x, 3), round(ctrl._gain_y, 3)],
        "follow_signature": sig,
    }


# ------------------------------------------------------------------ CLI 报告输出
def format_table(results: list[dict], title: str) -> str:
    lines = [
        f"=== {title} ===",
        f"{'Scenario':18s} {'RMSE':>7s} {'p90':>7s} {'Max':>7s} {'<=30%':>6s} {'Lag(ms)':>8s} {'Aligned':>8s} {'Drift95':>8s} {'Rev%':>6s} {'Gain(x,y)':>13s}",
        "-" * 95,
    ]
    for r in results:
        lag_s = f"{r['phase_lag_ms']:+.1f}" if r.get("phase_lag_ms") is not None else "N/A"
        ali_s = f"{r['rmse_aligned_px']:.2f}" if r.get("rmse_aligned_px") is not None else "N/A"
        drf_s = f"{r['smith_drift_p95_px']:.2f}" if r.get("smith_drift_p95_px") is not None else "N/A"
        le30_s = f"{r['le30_pct']:5.1f}%" if r.get("le30_pct") is not None else "  N/A"
        g = r.get("final_gain") or [0.0, 0.0]
        g_s = f"({g[0]:.2f},{g[1]:.2f})"
        lines.append(
            f"{r['scenario']:18s} {r['rmse_px']:7.2f} {r['p90_px']:7.2f} {r['max_px']:7.2f} {le30_s:>6s} "
            f"{lag_s:>8s} {ali_s:>8s} {drf_s:>8s} {r['reversal_rate_pct']:6.2f} {g_s:>13s}"
        )
        if "step_metrics" in r:
            sm = r["step_metrics"]
            lines.append(
                f"   └─ step: rise={sm['rise_ms']}ms  settle(5%)={sm['settle_5pct_ms']}ms  "
                f"overshoot={sm['overshoot_pct']}%  ss_err={sm['steady_state_err_px']}px"
            )
        if "sinusoid_metrics" in r:
            qm = r["sinusoid_metrics"]
            lines.append(
                f"   └─ sinusoid: quad_lag={qm['quadrature_phase_lag_ms']}ms  amp_ratio={qm['amplitude_ratio']}"
            )
        if "circle_metrics" in r:
            cm = r["circle_metrics"]
            lines.append(
                f"   └─ circle: radial_bias={cm['radial_bias_px']:+.2f}px  radial_rmse={cm['radial_rmse_px']:.2f}px"
            )
        if "gain_metrics" in r:
            gm = r["gain_metrics"]
            p1, p2 = gm.get("phase1_0_4s", {}), gm.get("phase2_4_8s", {})
            lines.append(
                f"   └─ gain p1(0-4s): true={p1.get('true_gain')} est={p1.get('end_est_gain')} "
                f"err%={p1.get('end_rel_err_pct')} conv10%={p1.get('converge_10pct_s')}s"
            )
            lines.append(
                f"   └─ gain p2(4-8s): true={p2.get('true_gain')} est={p2.get('end_est_gain')} "
                f"err%={p2.get('end_rel_err_pct')} conv10%={p2.get('converge_10pct_s')}s"
            )
    return "\n".join(lines)


def format_follow_signature_table(results: list[dict], title: str) -> str:
    """格式化 human_profile.follow_signature 连续跟随签名表（含动态场景均值）。"""
    lines = [
        f"\n=== {title} ===",
        f"{'Scenario':18s} {'RateHz':>7s} {'Gap50/90/99(ms)':>17s} {'Step50/90':>11s} {'Pause(/s,ms,%)':>18s} {'40ms dv/v':>10s} {'Jit(px)':>8s}",
        "-" * 95,
    ]
    for r in results:
        sig = r.get("follow_signature") or {}
        if not sig:
            continue
        gap = sig.get("gap_ms") or {}
        stp = sig.get("step_px") or {}
        mp = sig.get("micro_pause") or {}
        s40 = sig.get("scale_40ms") or {}
        gap_s = f"{gap.get('p50', 0):.1f}/{gap.get('p90', 0):.1f}/{gap.get('p99', 0):.1f}"
        stp_s = f"{stp.get('p50', 0):.2f}/{stp.get('p90', 0):.2f}"
        mp_s = f"{mp.get('per_s', 0):.2f}, {mp.get('p50_ms', 0):.0f}, {100.0 * (mp.get('share') or 0.0):.1f}%"
        dvv = s40.get("dv_over_v_p50")
        dvv_s = f"{dvv:.3f}" if dvv is not None else "N/A"
        jit = sig.get("jitter_px")
        jit_s = f"{jit:.2f}" if jit is not None else "N/A"
        lines.append(
            f"{r['scenario']:18s} {sig.get('rate_hz', 0):7.1f} {gap_s:>17s} {stp_s:>11s} {mp_s:>18s} {dvv_s:>10s} {jit_s:>8s}"
        )
    summary = summarize_follow_signatures(results)
    if summary:
        lines.append("-" * 95)
        gap_s = f"{summary.get('gap_p50_ms_mean')}/{summary.get('gap_p90_ms_mean')}/{summary.get('gap_p99_ms_mean')}"
        stp_s = f"{summary.get('step_p50_px_mean')}/{summary.get('step_p90_px_mean')}"
        mp_sh = 100.0 * (summary.get("micro_pause_share_mean") or 0.0)
        mp_s = f"{summary.get('micro_pause_per_s_mean')}, {summary.get('micro_pause_p50_ms_mean')}, {mp_sh:.1f}%"
        dvv_s = str(summary.get("dv_over_v_p50_mean")) if summary.get("dv_over_v_p50_mean") is not None else "N/A"
        jit_s = str(summary.get("jitter_px_mean")) if summary.get("jitter_px_mean") is not None else "N/A"
        lines.append(
            f"{'DYNAMIC_MEAN':18s} {summary.get('rate_hz_mean', 0):7.1f} {gap_s:>17s} {stp_s:>11s} {mp_s:>18s} {dvv_s:>10s} {jit_s:>8s}"
        )
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description="闭环视觉伺服基准评测（跟踪误差 RMSE/p90/max + 相位滞后 ms + 连续跟随签名）")
    parser.add_argument(
        "--scenarios",
        default=",".join(DEFAULT_SCENARIOS),
        help=f"逗号分隔的场景列表（默认: {','.join(DEFAULT_SCENARIOS)}）",
    )
    parser.add_argument("--latency-ms", type=float, default=100.0, help="标称闭环硬件延迟 (ms)")
    parser.add_argument("--infer-delay-ms", type=float, default=0.0, help="额外视觉推理延迟 (ms)")
    parser.add_argument("--target-hz", type=float, default=50.0, help="目标提交频率 (Hz)")
    parser.add_argument("--target-noise-px", type=float, default=0.0, help="目标检测高斯噪声 σ (px)")
    parser.add_argument("--obs-noise-px", type=float, default=0.0, help="光标观测高斯噪声 σ (px)")
    parser.add_argument("--no-human", action="store_true", help="关闭拟人调制（纯伺服控制环评测）")
    parser.add_argument("--compare-human", action="store_true", help="同条件并排对比纯伺服 (--no-human) 与拟人模式")
    parser.add_argument("--settings", default=None, help="自定义 web_settings.json 路径")
    parser.add_argument("--session", action="append", default=[], help="直接评测已有实机 session_*.jsonl")
    parser.add_argument("--replay-session", action="append", default=[], help="用实机目标轨迹做闭环延迟回放")
    parser.add_argument("--seed", type=int, default=2026, help="随机种子")
    parser.add_argument("--json", dest="json_out", default=None, help="导出完整 JSON 报告路径")
    args = parser.parse_args()

    ctrl_kwargs = load_remote_params_from_settings(Path(args.settings) if args.settings else None)
    latency_s = args.latency_ms / 1000.0
    ctrl_kwargs["hardware_latency_s"] = latency_s
    ctrl_kwargs["settle_delay_s"] = latency_s
    if args.no_human and not args.compare_human:
        ctrl_kwargs["human_pursuit_enabled"] = False
        ctrl_kwargs["arc_max_ratio"] = 0.0

    report: dict = {
        "config": {
            "latency_ms": args.latency_ms,
            "infer_delay_ms": args.infer_delay_ms,
            "target_hz": args.target_hz,
            "target_noise_px": args.target_noise_px,
            "obs_noise_px": args.obs_noise_px,
            "no_human": args.no_human,
            "compare_human": args.compare_human,
            "controller_params": ctrl_kwargs,
        },
        "benchmarks": [],
        "follow_signature_summary": {},
        "sessions": [],
        "session_replays": [],
    }

    def _run_suite(names: list[str], kw: dict) -> list[dict]:
        out_list: list[dict] = []
        for name in names:
            spec = build_scenario(name, latency_s)
            out_list.append(
                run_scenario(
                    spec,
                    ctrl_kwargs=kw,
                    default_latency_s=latency_s,
                    infer_delay_s=args.infer_delay_ms / 1000.0,
                    target_hz=args.target_hz,
                    target_noise_px=args.target_noise_px,
                    obs_noise_px=args.obs_noise_px,
                    seed=args.seed,
                )
            )
        return out_list

    if args.scenarios.strip() and args.scenarios.strip().lower() != "none":
        names = [s.strip() for s in args.scenarios.split(",") if s.strip()]
        if args.compare_human:
            pure_kw = dict(ctrl_kwargs)
            pure_kw["human_pursuit_enabled"] = False
            pure_kw["arc_max_ratio"] = 0.0
            human_kw = dict(ctrl_kwargs)
            human_kw["human_pursuit_enabled"] = True

            pure_res = _run_suite(names, pure_kw)
            human_res = _run_suite(names, human_kw)
            report["benchmarks"] = human_res
            report["benchmarks_pure"] = pure_res
            report["follow_signature_summary"] = {
                "pure_servo": summarize_follow_signatures(pure_res),
                "human_pursuit": summarize_follow_signatures(human_res),
            }
            print(
                format_table(
                    pure_res,
                    f"Visual Servo | Pure Servo (--no-human) | L={args.latency_ms:.0f}ms + infer={args.infer_delay_ms:.0f}ms",
                )
            )
            print(format_follow_signature_table(pure_res, "Follow Signature | Pure Servo (--no-human)"))
            print()
            print(
                format_table(
                    human_res,
                    f"Visual Servo | D-066 Human Pursuit | L={args.latency_ms:.0f}ms + infer={args.infer_delay_ms:.0f}ms",
                )
            )
            print(format_follow_signature_table(human_res, "Follow Signature | D-066 Human Pursuit"))
        else:
            report["benchmarks"] = _run_suite(names, ctrl_kwargs)
            report["follow_signature_summary"] = summarize_follow_signatures(report["benchmarks"])
            mode_tag = "Pure Servo (no-human)" if args.no_human else "Default D-066 (with human pursuit)"
            print(
                format_table(
                    report["benchmarks"],
                    f"Visual Servo Baseline | {mode_tag} | L={args.latency_ms:.0f}ms + infer={args.infer_delay_ms:.0f}ms",
                )
            )
            print(format_follow_signature_table(report["benchmarks"], f"Follow Signature | {mode_tag}"))

    for sp in args.session:
        sres = evaluate_recorded_session(sp)
        report["sessions"].append(sres)
        print(
            f"\n[Recorded Session] {sres['session']} (n={sres['samples']}, {sres['duration_s']}s, "
            f"infer_p50={sres['infer_p50_ms']}ms, obs_age_p50={sres['cursor_age_p50_ms']}ms)\n"
            f"  screen RMSE={sres['rmse_px']}px (raw={sres['raw_rmse_px']}px)  p50={sres['p50_px']}px  "
            f"p90={sres['p90_px']}px  max={sres['max_px']}px  <=30px={sres['le30_pct']}%\n"
            f"  phase_lag={sres['phase_lag_ms']}ms  rmse_aligned={sres['rmse_aligned_px']}px  "
            f"drift_p50/p95={sres['smith_drift_p50_px']}/{sres['smith_drift_p95_px']}px  "
            f"gain_x={sres['gain_x_range']} gain_y={sres['gain_y_range']}"
        )

    for rp in args.replay_session:
        rres = replay_recorded_session(
            rp,
            ctrl_kwargs=ctrl_kwargs,
            default_latency_s=latency_s,
            seed=args.seed,
        )
        report["session_replays"].append(rres)
        sig = rres.get("follow_signature") or {}
        gap = sig.get("gap_ms") or {}
        mp = sig.get("micro_pause") or {}
        s40 = sig.get("scale_40ms") or {}
        print(
            f"\n[Session Replay] {rres['session_replay']} (L={rres['plant_latency_ms']}ms, {rres['duration_s']}s)\n"
            f"  RMSE={rres['rmse_px']}px  p50={rres['p50_px']}px  p90={rres['p90_px']}px  max={rres['max_px']}px  <=30px={rres['le30_pct']}%\n"
            f"  phase_lag={rres['phase_lag_ms']}ms  rmse_aligned={rres['rmse_aligned_px']}px  "
            f"drift_p50/p95={rres['smith_drift_p50_px']}/{rres['smith_drift_p95_px']}px  "
            f"rev={rres.get('reversal_rate_pct')}%  pauses={rres.get('human_pause_count')}  final_gain={rres['final_gain']}\n"
            f"  follow_sig: rate={sig.get('rate_hz')}Hz  gap50/90/99={gap.get('p50')}/{gap.get('p90')}/{gap.get('p99')}ms  "
            f"pause={mp.get('per_s')}/s({mp.get('p50_ms')}ms,{round(100.0 * (mp.get('share') or 0.0), 1)}%)  "
            f"dv/v={s40.get('dv_over_v_p50')}  jit={sig.get('jitter_px')}px"
        )

    if args.json_out:
        out_path = Path(args.json_out)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        with open(out_path, "w", encoding="utf-8") as fh:
            json.dump(report, fh, ensure_ascii=False, indent=2)
        print(f"\n报告已保存至: {out_path}")


if __name__ == "__main__":
    main()
