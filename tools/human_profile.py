# -*- coding: utf-8 -*-
"""真人鼠标轨迹画像：把「自己打的一局」变成可复现的参数（学习 + 复现）。

三段式，本模块负责后两段：

1. **录制** —— `tools/record_human_mouse.py`，250 Hz 采 (t, x, y, ev)。
2. **学习** —— `build`：按「静止 → 移动 → 按下 → 抬起」切 Stroke，统计 5 个核心参数
   （菲茨定律 a/b/σ_T、弧度偏移、速度曲线时间占比、过冲、按住时长），
   **按 8 个方向分别统计**（左手/右手甩不同方向的弧度本来就不一样），
   某方向样本不足时自动回退到全局，JSON 里保留 `n` 与 `fallback` 供审查。
3. **复现** —— `sample_move()` 按画像采样出一条拟人轨迹；`BezierMotion.apply_profile()`
   把同一份画像接到实机跟随链路上（时长 = 菲茨拟合、弧度 = 方向统计、速度曲线 = 实测占比）。

口径约定（改之前先看这里）：
- 时间一律用**秒**，距离用**屏幕像素**（录制端已声明 DPI 感知，见 recorder）。
- 轨迹起点取「开始移动前的静止点」，终点取**按下那一帧的位置**——所以 D 是真实
  移动距离，不是「到目标中心的距离」。这是菲茨实验的标准做法。
- 弧度偏移 = 路径上**偏离起点→终点弦的最大垂直距离 / D**，带符号
  （正 = 行进方向的右手侧；屏幕 y 向下时即顺时针侧）。取最大而不是中点，
  因为真人的弧顶明显偏向末段，中点采样会系统性低估。
- 过冲只能看到「冲过头又拉回来」的那部分：如果冲到哪就点在哪，终点本身就是过冲点，
  这段会算成 0。**这是用点击点当目标的固有盲区**，不要拿它当绝对过冲率。
"""

from __future__ import annotations

import json
import math
import random
import sys
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Iterable, Sequence

import numpy as np

# 允许 `python tools/human_profile.py ...` 直接跑：此时 sys.path[0] 是 tools/，
# 后面 `from tools.analyze_target_point import jitter` 会失败，抖动会静默变成 0
# （踩过一次，报表上显示「抖动=0.00px」而不是报错）。
if __package__ in (None, ""):
    _ROOT = str(Path(__file__).resolve().parents[1])
    if _ROOT not in sys.path:
        sys.path.insert(0, _ROOT)

SCHEMA_VERSION = 1

# 8 个方向（屏幕坐标 y 向下：+y = 下）。用于「左移/右移/斜向手感不同」的分桶。
DIRECTIONS = ("E", "SE", "S", "SW", "W", "NW", "N", "NE")
DIRECTION_LABELS = {
    "E": "右", "SE": "右下", "S": "下", "SW": "左下",
    "W": "左", "NW": "左上", "N": "上", "NE": "右上",
}
# 粗分组：水平 / 垂直 / 对角。分桶样本不够时先退到这里，再退到全局。
GROUP_OF = {
    "E": "水平", "W": "水平",
    "N": "垂直", "S": "垂直",
    "NE": "对角", "NW": "对角", "SE": "对角", "SW": "对角",
}

# 连续跟随签名的口径（D-051）。这些值一旦改动，跨局/跨版本的数字就不可比，
# 历史记录里的绝对值也会失效——改之前先想清楚要不要兼容。
FOLLOW_SCALE_S = 0.040          # 「40 ms 尺度」：重采样步长，不是帧率
FOLLOW_SPEED_LO = 100.0         # 只在这段速度上比加速度/转向（px/s）
FOLLOW_SPEED_HI = 250.0
FOLLOW_MICRO_LO_S = 0.032       # 微停顿下界：小于它算正常采样间隔
FOLLOW_MICRO_HI_S = 0.600       # 微停顿上界：超过它是真的离开（看下一帧/走神）
FOLLOW_MIN_EVENTS = 10          # 少于这个采样量算不出任何统计

# 切段默认参数。idle_gap 取 150 ms：真人瞄准途中的自然停顿通常 < 80 ms，
# 而「到了在等下一帧/等按钮亮」通常 > 200 ms，150 ms 分得开。
DEFAULT_PARAMS = {
    "idle_gap_s": 0.15,
    "min_distance_px": 8.0,
    "max_duration_s": 3.0,
    "min_duration_s": 0.03,
    "overshoot_px": 8.0,
    "min_bin_n": 12,
    # 段内停顿超过这个值就切开：一次点击里的「甩 → 停 → 微调」是两个动作。
    # 真人停顿的中位数约 80–120 ms，取 100 ms 正好落在分布中间。
    "submove_gap_s": 0.10,
    "min_submove_px": 5.0,
}

# 生成器缺项时的兜底（数值取两局点击录制的量级，**待更多真人数据**）。
DEFAULT_GENERATOR = {
    "a": 0.10, "b": 0.055, "t_std_s": 0.030,
    "curve": [],                       # [[D, T], ...] 单调折线；空 = 用 a/b
    "arc_mean": 0.0, "arc_std": 0.020,
    "head": 0.30, "mid": 0.45, "tail": 0.25,
    "hold_mean_s": 0.090, "hold_std_s": 0.020,
    "press_delay_mean_s": 0.100, "press_delay_std_s": 0.040,
    "ov_prob": 0.0, "ov_px": 0.0,
    "jitter_px": 0.0,
}

# 三次贝塞尔（c1 侧偏 off、c2 侧偏 0.6·off）在中点处的法向位移系数。
# 推导：u=0.5 时 c1、c2 的权重都是 0.375，故 max_dev = 0.375·(off + 0.6·off) = 0.6·off。
# 要得到「最大偏移 = arc·D」，控制点的偏移量就得是 arc·D / 0.6。
BEZIER_ARC_GAIN = 0.6


# ---------------------------------------------------------------- 事件读取


def _normalize_event(raw: dict) -> tuple[float, float, float, str] | None:
    """把各种录制格式归一到 (t, x, y, ev)；ev ∈ {move, down, up}。"""
    try:
        t = float(raw.get("t", raw.get("time", raw.get("timestamp"))))
        x = float(raw.get("x"))
        y = float(raw.get("y"))
    except (TypeError, ValueError):
        return None
    ev = str(raw.get("ev", raw.get("event", "move"))).lower()
    if "move" in ev:
        kind = "move"
    elif ev.endswith("_down") or ev in ("down", "press", "pressed", "click"):
        # "click" 在 Playwright 语义里是「按下即抬起」，这里按按下处理
        kind = "down" if ev != "click" else "down"
    elif ev.endswith("_up") or ev in ("up", "release", "released"):
        kind = "up"
    else:
        return None
    if not all(math.isfinite(v) for v in (t, x, y)):
        return None
    return t, x, y, kind


def load_events(path: str | Path) -> tuple[list[tuple[float, float, float, str]], dict]:
    """读 recorder 写出的 .jsonl（流式，首选）或 .json（一次性）。

    返回 (events, header)。events 已按时间稳定排序、时间归零。
    """
    p = Path(path)
    if not p.is_file():
        raise FileNotFoundError(p)
    header: dict = {}
    raw_events: list[dict] = []
    if p.suffix.lower() == ".jsonl":
        with p.open("r", encoding="utf-8") as fh:
            for line in fh:
                line = line.strip()
                if not line:
                    continue
                try:
                    obj = json.loads(line)
                except json.JSONDecodeError:
                    continue  # 录制中途被杀，最后一行可能截断
                if isinstance(obj, dict) and obj.get("type") == "header":
                    header = obj
                elif isinstance(obj, dict) and obj.get("type") == "summary":
                    # recorder 收尾时追加的汇总：时长/采样率只在这里，合进 header
                    header = {**header, **{k: v for k, v in obj.items() if k != "type"}}
                elif isinstance(obj, dict):
                    raw_events.append(obj)
    else:
        data = json.loads(p.read_text(encoding="utf-8"))
        if isinstance(data, dict):
            header = {k: v for k, v in data.items() if k not in ("records", "events")}
            raw_events = list(data.get("records") or data.get("events") or [])
        elif isinstance(data, list):
            raw_events = data
    events = []
    for raw in raw_events:
        if not isinstance(raw, dict):
            continue
        norm = _normalize_event(raw)
        if norm is not None:
            events.append(norm)
    events.sort(key=lambda e: e[0])
    if events:
        t0 = events[0][0]
        events = [(t - t0, x, y, ev) for t, x, y, ev in events]
    header = dict(header)
    header.setdefault("source_file", p.name)
    return events, header


# ---------------------------------------------------------------- 切段


@dataclass
class Stroke:
    """一次「静止 → 移动 → 按下 → 抬起」。"""

    t0: float
    start: np.ndarray            # (2,) 移动前的静止点
    points: np.ndarray           # (N,2) 移动段采样（不含静止点）
    times: np.ndarray            # (N,) 相对 t0
    down_t: float
    up_t: float | None
    end: np.ndarray              # (2,) 按下位置
    drag: bool = False           # 按下后还动过

    @property
    def duration(self) -> float:
        """从开始移动到按下的总时长。

        **不要拿它当菲茨定律里的 T**：它含了「手已经停住、等按钮反应」的那段
        （实测 p50 88–124 ms，占 T 的 20–30%）。那段时间全落在时间占比的末段里，
        会把 tail 从 0.4 抬到 0.65。用 `move_duration`。
        """
        return self.down_t - self.t0

    @property
    def move_duration(self) -> float:
        """移动耗时：开始移动 → **最后一个位移采样**。菲茨定律的 T 就是这个。"""
        if len(self.times) == 0:
            return 0.0
        return float(self.times[-1])

    @property
    def press_delay(self) -> float:
        """光标停住到按下之间的停留（秒）。可以很大（在等目标/等按钮），不是移动时间。"""
        return max(0.0, self.down_t - self.t0 - self.move_duration)

    @property
    def hold(self) -> float | None:
        return None if self.up_t is None else self.up_t - self.down_t

    @property
    def path(self) -> np.ndarray:
        """含起点的完整路径。"""
        return np.vstack([self.start[None, :], self.points])

    @property
    def chord(self) -> float:
        return float(np.hypot(*(self.end - self.start)))

    @property
    def length(self) -> float:
        p = self.path
        return float(np.sum(np.hypot(*np.diff(p, axis=0).T))) if len(p) > 1 else 0.0


@dataclass
class SegmentResult:
    strokes: list[Stroke] = field(default_factory=list)
    reasons: dict = field(default_factory=dict)

    def drop(self, reason: str) -> None:
        self.reasons[reason] = self.reasons.get(reason, 0) + 1


def segment_strokes(events: Sequence[tuple[float, float, float, str]],
                    params: dict | None = None) -> SegmentResult:
    """把事件流切成 Stroke，并统计被丢弃的原因。"""
    p = dict(DEFAULT_PARAMS)
    p.update(params or {})
    idle_gap = float(p["idle_gap_s"])
    result = SegmentResult()
    points: list[tuple[float, float, float]] = []   # (t, x, y) 移动段
    start_pt: np.ndarray | None = None
    t_start = 0.0
    last_event_t = None
    last_pt: tuple[float, float] | None = None
    pending_down: tuple[float, np.ndarray] | None = None
    dragging = False

    def flush(up_t: float | None, reason: str | None = None) -> None:
        nonlocal points, start_pt, pending_down, dragging
        if start_pt is not None and pending_down is not None:
            arr = np.array([[x, y] for _, x, y in points], float) if points else np.zeros((0, 2))
            times = np.array([t - t_start for t, _, _ in points], float) if points else np.zeros(0)
            # 传送门守卫：录制期间换窗口/重锁/多屏跳转会让「上一个静止点」离新轨迹很远。
            # 差得离谱时以第一个采样为起点，否则弦长和弧偏全错（实测能把 20 px 的
            # 过冲算成 300 px）。
            if len(arr) and math.hypot(*(arr[0] - start_pt)) > 60.0:
                start_pt = arr[0].copy()
                times = times - times[0] if len(times) else times
            stroke = Stroke(
                t0=t_start, start=start_pt, points=arr, times=times,
                down_t=pending_down[0], up_t=up_t, end=np.array(pending_down[1], float),
                drag=dragging,
            )
            if reason is None:
                result.strokes.append(stroke)
            else:
                result.drop(reason)
        elif pending_down is not None and start_pt is None:
            result.drop("无移动直接点击")
        points = []
        start_pt = None
        pending_down = None
        dragging = False

    for t, x, y, ev in events:
        pt = (x, y)
        if ev == "move":
            if pending_down is not None:
                # 按下后仍在动 = 拖拽；记录但不并入瞄准段
                dragging = True
                points.append((t, x, y))
                last_pt = pt
                last_event_t = t
                continue
            if start_pt is None:
                if last_pt is None:
                    last_pt = pt
                    last_event_t = t
                    continue
                # 起点是「开始动之前的那个静止点」，**计时从第一个动起来的采样算起**。
                # 用 last_event_t 会把上一段之后的空闲时间算进 T（实测 0.25–0.7 s 的
                # 局间停顿让菲茨拟合的截距从 0.12 涨到 0.57，R² 掉到 0.09）。
                start_pt = np.array(last_pt, float)
                t_start = t
            points.append((t, x, y))
            last_pt = pt
            last_event_t = t
        elif ev == "down":
            if pending_down is not None:
                flush(None, "重复按下")
            if start_pt is None:
                # 上一个 down 没有 up（连击），或者根本没动：都不构成瞄准段
                if last_pt is not None and math.hypot(x - last_pt[0], y - last_pt[1]) >= 1.0:
                    start_pt = np.array(last_pt, float)
                    t_start = last_event_t if last_event_t is not None else t
                else:
                    result.drop("无移动直接点击")
                    last_pt = pt
                    last_event_t = t
                    continue
            pending_down = (t, np.array(pt, float))
            last_pt = pt
            last_event_t = t
        elif ev == "up":
            if pending_down is None:
                result.drop("孤立的抬起")
                last_pt = pt
                last_event_t = t
                continue
            flush(t)
            last_pt = pt
            last_event_t = t

    if pending_down is not None:
        flush(None, "录制结束时仍按着")

    # 二次过滤：太短/太久/没位移的不算一次瞄准动作
    kept: list[Stroke] = []
    for s in result.strokes:
        if s.chord < float(p["min_distance_px"]):
            result.drop("位移过小")
        elif s.duration > float(p["max_duration_s"]):
            result.drop("耗时过长（不是一次瞄准）")
        elif s.duration < float(p["min_duration_s"]):
            result.drop("耗时过短（疑似瞬移/丢帧）")
        elif s.drag:
            result.drop("按下后拖拽")
        else:
            kept.append(s)
    result.strokes = kept
    return result


# ---------------------------------------------------------------- 单段度量


@dataclass
class SubMove:
    """一次瞄准动作里的一个子动作（手指连续发力的一段）。"""

    start: np.ndarray
    points: np.ndarray
    times: np.ndarray        # 相对整段起点

    @property
    def path(self) -> np.ndarray:
        return np.vstack([self.start[None, :], self.points])

    @property
    def duration(self) -> float:
        return float(self.times[-1] - self.times[0])

    @property
    def chord(self) -> float:
        p = self.path
        return float(np.hypot(*(p[-1] - p[0])))

    @property
    def length(self) -> float:
        p = self.path
        return float(np.sum(np.hypot(*np.diff(p, axis=0).T))) if len(p) > 1 else 0.0


def split_submovements(stroke: Stroke, gap_s: float = 0.10) -> list[SubMove]:
    """在「光标停住 ≥ gap_s」处把一次点击切成若干子动作。

    为什么必须切：轮询只在光标**动**的时候记点，所以「手停了一下」在数据里只表现为
    一个时间空档。不切开的话，一个「甩过去 → 停 200 ms → 微调 → 按下」的点击会被
    当成一次 0.7 s 的长移动，D=28 px 配 T=0.73 s，菲茨拟合直接被这类点压歪
    （实测 a 被压成 −0.33、R² 只有 0.40）。
    """
    times = np.asarray(stroke.times, float)
    if len(times) < 3:
        return []
    cut = [0] + [i + 1 for i in range(len(times) - 1) if times[i + 1] - times[i] > gap_s]
    cut.append(len(times))
    pts = stroke.path  # 含起点，长度 = len(times)+1
    out: list[SubMove] = []
    for a, b in zip(cut[:-1], cut[1:]):
        if b - a < 3:
            continue
        # pts 比 times 多一个（pts[0] 是起跑前的位置），所以切到 b+1 才是「含末点」
        seg_pts = pts[a:b + 1]
        seg_t = times[a:b]
        out.append(SubMove(start=seg_pts[0].copy(), points=seg_pts[1:].copy(), times=seg_t.copy()))
    return out


def _submove_metrics(sm: SubMove, radius: float) -> dict | None:
    path = sm.path
    if len(path) < 3 or sm.duration <= 0:
        return None
    seg = np.hypot(*np.diff(path, axis=0).T)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    total = cum[-1]
    if total < 1e-6:
        return None
    t_axis = np.concatenate([[0.0], sm.times - sm.times[0]])  # 与 path 等长（首点是起跑位置）
    t20 = float(np.interp(0.2 * total, cum, t_axis))
    t70 = float(np.interp(0.7 * total, cum, t_axis))
    dur = sm.duration
    head = min(1.0, max(0.0, t20 / dur))
    tail = min(1.0, max(0.0, (dur - t70) / dur))
    mid = max(0.0, 1.0 - head - tail)
    step = np.diff(t_axis)
    spd = np.where(step > 1e-9, seg / np.maximum(step, 1e-9), 0.0)
    if len(spd) >= 3:
        spd = np.array([np.median(spd[max(0, i - 1):i + 2]) for i in range(len(spd))])
    peak_frac = float(cum[int(np.argmax(spd))] / total)
    dev = _deviation(path, path[0], path[-1])
    d = float(np.hypot(*(path[-1] - path[0])))
    return {
        "D": d, "T": dur,
        "arc": dev[0], "arc_mid": dev[1],
        "head": head, "mid": mid, "tail": tail, "peak_pos": peak_frac,
        "over": _overshoot_path(path, d, radius),
        "hold": None, "press_delay": None,
        "speed": d / max(dur, 1e-6),
        "path_len": total,
        "straightness": d / max(total, 1e-6),
    }


def _deviation(path: np.ndarray, start: np.ndarray, end: np.ndarray) -> tuple[float, float]:
    """返回 (带符号弧偏比, 中点弧偏比)。比例均为 偏移/弦长。

    峰值取**平滑后**的绝对偏移，不直接取逐点最大值：随机抖动在 ~100 个采样点上
    产生的极值会系统性抬高弧偏（σ=0.7 px、D=60 px 时能虚高 0.02–0.03，相当于
    真值 0.05 被量成 0.08）。平滑窗按点数 5% 取，短轨迹退化为不平滑。
    """
    if len(path) < 2:
        return 0.0, 0.0
    d = np.asarray(end, float) - np.asarray(start, float)
    dist = float(np.hypot(*d))
    if dist < 1e-6:
        return 0.0, 0.0
    u = d / dist
    n = np.array([-u[1], u[0]])
    dev = (path - np.asarray(start, float)) @ n
    win = max(3, len(dev) // 20)
    if len(dev) >= win:
        kern = np.ones(win) / win
        pad = win // 2
        smooth = np.convolve(np.pad(dev, (pad, pad), mode="edge"), kern, mode="valid")[:len(dev)]
    else:
        smooth = dev
    arc_max = float(smooth[int(np.argmax(np.abs(smooth)))] / dist)
    # 中点：按弧长找 50% 处（用未平滑的 dev，中点处噪声影响小）
    seg = np.hypot(*np.diff(path, axis=0).T)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    mid_dev = float(np.interp(cum[-1] * 0.5, cum, dev) / dist)
    return arc_max, mid_dev


def _time_fractions(stroke: Stroke) -> tuple[float, float, float, float] | None:
    """(达到 20% 路程的时间占比, 中段耗时占比, 末段耗时占比, 峰值速度处的路程占比)。

    分母是**移动耗时**（最后一个位移采样），不是「到按下」——否则末段会吸进
    按下前的停留，tail 会从 0.4 被抬到 0.65。
    """
    path = stroke.path
    dur = stroke.move_duration
    if len(path) < 3 or dur <= 0:
        return None
    seg = np.hypot(*np.diff(path, axis=0).T)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    total = cum[-1]
    if total < 1e-6:
        return None
    t_axis = np.concatenate([[0.0], stroke.times])
    if len(t_axis) != len(cum):
        return None
    t20 = float(np.interp(0.2 * total, cum, t_axis))
    t70 = float(np.interp(0.7 * total, cum, t_axis))
    head = min(1.0, max(0.0, t20 / dur))
    tail = min(1.0, max(0.0, (dur - t70) / dur))
    mid = max(0.0, 1.0 - head - tail)
    step = np.diff(t_axis)
    spd = np.where(step > 1e-9, seg / np.maximum(step, 1e-9), 0.0)
    if len(spd) >= 3:  # 3 点中值，压掉单点毛刺再找峰值
        spd = np.array([np.median(spd[max(0, i - 1):i + 2]) for i in range(len(spd))])
    peak_frac = float(cum[int(np.argmax(spd))] / total)
    return head, mid, tail, peak_frac


def _overshoot_path(path: np.ndarray, dist: float, radius: float) -> float:
    """沿弦方向冲过终点的最大值（px，<=0 表示没过冲）。"""
    if len(path) < 2 or dist < 1e-6:
        return 0.0
    u = (path[-1] - path[0]) / dist
    proj = (path - path[0]) @ u
    return float(np.max(proj) - dist)


def stroke_metrics(stroke: Stroke, radius: float = 8.0) -> dict | None:
    """整段（一次点击）的度量。D/T 都取**移动**口径，不含按下前的停留。"""
    tf = _time_fractions(stroke)
    if tf is None:
        return None
    path = stroke.path
    arc_max, arc_mid = _deviation(path, path[0], path[-1])
    dist = stroke.chord
    over = _overshoot_path(path, dist, radius)
    hold = stroke.hold
    dur = stroke.move_duration
    return {
        "D": dist,
        "T": dur,
        "arc": arc_max,
        "arc_mid": arc_mid,
        "head": tf[0],
        "mid": tf[1],
        "tail": tf[2],
        "peak_pos": tf[3],
        "over": over,
        "overshot": 1.0 if over > radius else 0.0,
        "hold": hold,
        "press_delay": stroke.press_delay,
        "speed": dist / max(dur, 1e-6),
        "path_len": stroke.length,
        "straightness": dist / max(stroke.length, 1e-6),
    }


# ---------------------------------------------------------------- 聚合


def _fit_fitts(d: np.ndarray, t: np.ndarray) -> dict:
    """T ≈ a + b·log2(D+1) 的最小二乘；附 R² 与残差 σ_T。"""
    if len(d) < 3:
        return {}
    x = np.log2(d + 1.0)
    A = np.column_stack([np.ones(len(x)), x])
    coef, *_ = np.linalg.lstsq(A, t, rcond=None)
    pred = A @ coef
    resid = t - pred
    ss_tot = float(np.sum((t - t.mean()) ** 2))
    r2 = 1.0 - float(np.sum(resid ** 2)) / ss_tot if ss_tot > 1e-12 else 0.0
    dof = max(1, len(t) - 2)
    sigma = float(np.sqrt(np.sum(resid ** 2) / dof))
    return {"a_s": float(coef[0]), "b_s_per_bit": float(coef[1]), "r2": r2, "t_std_s": sigma}


def _stats(values: Iterable[float]) -> dict:
    v = np.array([x for x in values if x is not None and math.isfinite(x)], float)
    if len(v) == 0:
        return {}
    return {
        "mean": float(v.mean()), "std": float(v.std(ddof=1)) if len(v) > 1 else 0.0,
        "p50": float(np.percentile(v, 50)), "p90": float(np.percentile(v, 90)),
    }


def _fit_duration_curve(d: np.ndarray, t: np.ndarray, min_n: int = 30) -> dict:
    """把「距离 → 耗时」拟成**单调饱和曲线**：T = T0 + (Tinf−T0)·(1−e^(−D/D0))。

    为什么不用菲茨：T = a + b·log2(D+1) 隐含「目标宽度不变」，而录制里不知道真人点
    的是什么（大按钮 vs 小图标），同距离耗时可差 2 倍。自由拟合出来 a 是负数
    （实测 −0.33 s），既不可解释也不能外推。

    为什么不用「分箱中位数 + PAVA 单调化」：PAVA 会把连续几箱的违序值并成同一个数，
    中段被整段压平——实测 E 方向在 114–310 px 上都被并成 0.264 s，200 px 直接
    少算 40%。饱和曲线只有 3 个参数，单调是构造保证的，不会出平台。

    求解：D0 与 T0 走网格，Tinf 对给定 (D0,T0) 是线性的，直接最小二乘。
    """
    d = np.asarray(d, float)
    t = np.asarray(t, float)
    ok = np.isfinite(d) & np.isfinite(t) & (d > 0)
    d, t = d[ok], t[ok]
    if len(d) < max(20, min_n):
        return {}
    if float(d.max()) / max(float(d.min()), 1e-9) < 3.0:
        return {}
    best = None
    for d0 in np.geomspace(25.0, 1500.0, 48):
        e = np.exp(-d / d0)
        w = 1.0 - e
        denom = float((w * w).sum())
        if denom < 1e-9:
            continue
        for t0 in (0.02, 0.05, 0.08, 0.11, 0.15, 0.20):
            target = t - t0 * e
            tinf = float((w * target).sum() / denom)
            if tinf <= t0:
                continue
            pred = t0 + (tinf - t0) * w
            sse = float(((t - pred) ** 2).sum())
            if best is None or sse < best[0]:
                best = (sse, t0, tinf, float(d0), pred)
    if best is None:
        return {}
    sse, t0, tinf, d0, pred = best
    ss_tot = float(((t - t.mean()) ** 2).sum())
    r2 = 1.0 - sse / ss_tot if ss_tot > 1e-12 else 0.0
    sigma = float(np.sqrt(np.mean(
        (np.log(np.maximum(t, 1e-3)) - np.log(np.maximum(pred, 1e-3))) ** 2)))
    return {
        "t0_s": round(t0, 4),
        "t_inf_s": round(tinf, 4),
        "d0_px": round(d0, 1),
        "r2": round(r2, 4),
        "sigma_log": round(sigma, 4),
        "n": int(len(d)),
    }


def _curve_lookup(knots: Sequence[Sequence[float]], dist: float) -> float:
    """在折线上取值；超出两端按端段斜率外推，但夹在合理范围内。"""
    xs = [float(k[0]) for k in knots]
    ys = [float(k[1]) for k in knots]
    if dist <= xs[0]:
        return ys[0]
    if dist >= xs[-1]:
        # 外推：用最后两点的「对数斜率」，避免大位移时恒定值
        if len(xs) >= 2 and xs[-1] > xs[-2] * 1.01:
            slope = (ys[-1] - ys[-2]) / (math.log(xs[-1]) - math.log(xs[-2]))
            return min(ys[-1] * 1.6, ys[-1] + slope * (math.log(dist) - math.log(xs[-1])))
        return ys[-1]
    return float(np.interp(dist, xs, ys))


def duration_for(gen: dict, dist: float, rng: random.Random | None = None,
                 clamp: tuple[float, float] = (0.04, 1.30), jitter_scale: float = 1.0) -> float:
    """按画像给这次移动采样一个耗时。折线优先，没有折线才退回菲茨。

    抖动是**乘性**的（对数正态），不是加性高斯：真人耗时的离散度本来就随距离
    放大（σ_log≈0.5，即同距离下 0.13–0.31 s 都正常）。用加性 σ=0.3 s 去抖
    0.19 s 的均值，会抖成一堆负数再被 clamp 到下限。

    `jitter_scale` 给**跟随链路**用：那里的「一次移动」是每帧重建出来的几十像素，
    每秒发生 19.5 次。把人「不同次点击」之间的离散度原样套上去，会得到每帧换一个
    速度档的抽风效果（实测 D=600 抽到 1.12 s，是曲线值的 2.4 倍）。离散度本身是
    真实存在的，只是它属于「一次次独立瞄准」，不属于「连续跟随」。
    """
    model = gen.get("duration_model") or {}
    curve = gen.get("curve") or []
    if model:
        t0 = float(model["t0_s"])
        tinf = float(model["t_inf_s"])
        d0 = max(1.0, float(model["d0_px"]))
        base = t0 + (tinf - t0) * (1.0 - math.exp(-max(1.0, dist) / d0))
        sigma = max(0.0, float(gen.get("t_log_sigma", 0.0))) * max(0.0, jitter_scale)
        if rng is not None and sigma > 0:
            base *= math.exp(rng.gauss(0.0, min(1.0, sigma)))
    elif curve:
        base = _curve_lookup(curve, max(1.0, dist))
        sigma = max(0.0, float(gen.get("t_log_sigma", 0.0))) * max(0.0, jitter_scale)
        if rng is not None and sigma > 0:
            base *= math.exp(rng.gauss(0.0, min(1.0, sigma)))
    else:
        base = float(gen.get("a", DEFAULT_GENERATOR["a"])) + \
            float(gen.get("b", DEFAULT_GENERATOR["b"])) * math.log2(max(1.0, dist) + 1.0)
        if rng is not None:
            base = rng.gauss(base, max(0.0, float(gen.get("t_std_s", 0.0))) * max(0.0, jitter_scale))
    return min(clamp[1], max(clamp[0], base))


def aggregate(metrics: list[dict], radius: float) -> dict:
    if not metrics:
        return {}
    d = np.array([m["D"] for m in metrics])
    t = np.array([m["T"] for m in metrics])
    hold = np.array([m["hold"] for m in metrics if m["hold"] is not None])
    press = np.array([m["press_delay"] for m in metrics if m.get("press_delay") is not None])
    arc = np.array([m["arc"] for m in metrics])
    head = np.array([m["head"] for m in metrics])
    mid = np.array([m["mid"] for m in metrics])
    tail = np.array([m["tail"] for m in metrics])
    last_rows = [m for m in metrics if m.get("is_last", True)]
    over = np.array([m["over"] for m in last_rows]) if last_rows else np.zeros(0)
    over_pos = over[over > radius]
    n = len(metrics)
    n_last = len(last_rows)
    out = {
        "n": n,
        "n_aims": n_last,
        "fitts": _fit_fitts(d, t),
        "duration_curve": _fit_duration_curve(d, t),
        "duration_ms": {k: v * 1000.0 for k, v in _stats(t).items()},
        "distance_px": _stats(d),
        "speed_px_s": _stats([m["speed"] for m in metrics]),
        "arc": _stats(arc),
        "arc_abs": _stats(np.abs(arc)),
        "arc_mid": _stats([m["arc_mid"] for m in metrics]),
        "time_fraction": {
            "head": float(head.mean()), "mid": float(mid.mean()), "tail": float(tail.mean()),
            "head_std": float(head.std(ddof=1)) if n > 1 else 0.0,
            "tail_std": float(tail.std(ddof=1)) if n > 1 else 0.0,
        },
        "peak_pos": _stats([m["peak_pos"] for m in metrics]),
        "straightness": _stats([m["straightness"] for m in metrics]),
        "hold_ms": {k: v * 1000.0 for k, v in _stats(hold).items()} if len(hold) else {},
        "press_delay_ms": {k: v * 1000.0 for k, v in _stats(press).items()} if len(press) else {},
        "overshoot": {
            "radius_px": radius,
            "prob": float(np.mean(over > radius)) if n_last else 0.0,
            "px_p50": float(np.percentile(over_pos, 50)) if len(over_pos) else 0.0,
            "px_p90": float(np.percentile(over_pos, 90)) if len(over_pos) else 0.0,
        },
    }
    out["generator"] = generator_from_aggregate(out)
    return out


def generator_from_aggregate(agg: dict) -> dict:
    """把统计量压成生成器要的 5 组参数（缺项用 DEFAULT_GENERATOR 兜底）。"""
    f = agg.get("fitts") or {}
    gen = dict(DEFAULT_GENERATOR)
    if "a_s" in f:
        # 自由拟合的截距常为负（同距离耗时散布太大）。折线在时不用它，
        # 没有折线时必须夹到 ≥0，否则小位移会算出负时长。
        gen["a"] = max(0.0, f["a_s"])
        gen["b"] = max(0.0, f["b_s_per_bit"])
        gen["t_std_s"] = f["t_std_s"]
    model = agg.get("duration_curve") or {}
    if model.get("t_inf_s"):
        gen["duration_model"] = {k: model[k] for k in ("t0_s", "t_inf_s", "d0_px", "r2", "n")}
        gen["t_log_sigma"] = float(model.get("sigma_log", 0.0))
    arc = agg.get("arc") or {}
    if "mean" in arc:
        gen["arc_mean"] = arc["mean"]
        gen["arc_std"] = arc["std"]
    tf = agg.get("time_fraction") or {}
    if "head" in tf:
        gen["head"] = tf["head"]
        gen["mid"] = tf["mid"]
        gen["tail"] = tf["tail"]
    hold = agg.get("hold_ms") or {}
    if "mean" in hold:
        gen["hold_mean_s"] = hold["mean"] / 1000.0
        gen["hold_std_s"] = hold["std"] / 1000.0
    press = agg.get("press_delay_ms") or {}
    if "mean" in press:
        gen["press_delay_mean_s"] = press["mean"] / 1000.0
        gen["press_delay_std_s"] = press["std"] / 1000.0
    ov = agg.get("overshoot") or {}
    if "prob" in ov:
        gen["ov_prob"] = ov["prob"]
        gen["ov_px"] = ov["px_p50"]
    if "jitter_px" in agg:
        gen["jitter_px"] = agg["jitter_px"]
    return gen


def direction_of(dx: float, dy: float) -> str:
    ang = math.degrees(math.atan2(dy, dx))
    if -22.5 <= ang < 22.5:
        return "E"
    if 22.5 <= ang < 67.5:
        return "SE"
    if 67.5 <= ang < 112.5:
        return "S"
    if 112.5 <= ang < 157.5:
        return "SW"
    if ang >= 157.5 or ang < -157.5:
        return "W"
    if -157.5 <= ang < -112.5:
        return "NW"
    if -112.5 <= ang < -67.5:
        return "N"
    return "NE"


def _stationary_jitter(stroke: Stroke) -> float | None:
    """在 30 Hz 重采样后用项目既有口径量抖动（与 D-031 的目标点抖动可直接比）。

    直接用 250 Hz 原始采样量会把「鼠标传感器噪声 + 桌面微振动」也算进来，
    那个量级（0.1–0.2 px）和跟随链路上的抖动不是一回事。
    """
    try:
        from tools.analyze_target_point import jitter  # 复用已标定增益的口径
    except Exception:  # pragma: no cover - 独立运行时的兜底
        return None
    path = stroke.path
    if len(path) < 8:
        return None
    seg = np.hypot(*np.diff(path, axis=0).T)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    times = np.concatenate([[0.0], stroke.times])
    total = cum[-1]
    if total < 1e-6:
        return None
    # 按弧长均匀取 N 点，等价于「按固定控制帧间隔采样」
    n = max(8, int(stroke.duration * 30.0))
    target = np.linspace(0.0, total, n)
    xs = np.interp(target, cum, np.concatenate([[stroke.start[0]], stroke.points[:, 0]]))
    ys = np.interp(target, cum, np.concatenate([[stroke.start[1]], stroke.points[:, 1]]))
    del times
    return jitter(np.column_stack([xs, ys]))


def build_follow_profile(events: Sequence[tuple[float, float, float, str]],
                         params: dict | None = None, header: dict | None = None,
                         reasons: dict | None = None) -> dict:
    """连续跟随录制的画像：只有签名，没有生成器（D-051）。

    `generator` 故意留空——`BezierMotion.apply_profile()` 见到空生成器会自己卸下画像
    （`if not self._profile_pooled: self._profile = None`）。所以就算有人把这份 JSON
    配到 `mouse_bezier_profile` 上，也不会悄悄拿兜底参数去动鼠标。
    """
    p = dict(DEFAULT_PARAMS)
    p.update(params or {})
    sig = follow_signature(events, scale_s=float(p.get("follow_scale_s", FOLLOW_SCALE_S)))
    counts = {
        "events": len(events),
        "clicks_used": 0,
        "strokes_used": 0,
        "submoves_used": 0,
        "strokes_discarded": sum((reasons or {}).values()),
        "reasons": dict(sorted((reasons or {}).items(), key=lambda kv: -kv[1])),
        "fallback": "follow",
    }
    return {
        "schema_version": SCHEMA_VERSION,
        "mode": "follow",
        "created_at": datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds"),
        "source": dict(header or {}),
        "params": p,
        "counts": counts,
        "signature": sig,
        "pooled": {},
        "by_direction": {},
        "by_group": {},
        "generator": {},
        "note": "连续跟随签名（本局没有点击，菲茨前提不成立）。只用于对照/A-B，"
                "不含可喂给 BezierMotion 的生成器参数。",
    }


def build_from_strokes(strokes: Sequence[Stroke], params: dict | None = None,
                       header: dict | None = None, reasons: dict | None = None,
                       event_count: int = 0,
                       events: Sequence[tuple[float, float, float, str]] | None = None) -> dict:
    """切段之后的全部统计。

    统计单元是**子动作**（`split_submovements`），不是点击：一次「甩过去→停一下→
    微调→点下去」在数据里是一个 Stroke，但它是两个动作。混在一起算，同距离的
    耗时会散到 2 倍以上，菲茨截距被压成负数。

    `events` 是可选的原始事件流：一个子动作都切不出来时（真人打这个游戏**从不点击**），
    自动改出连续跟随签名（D-051）。不传 events 时行为与以前完全一致。
    """
    p = dict(DEFAULT_PARAMS)
    p.update(params or {})
    radius = float(p["overshoot_px"])
    gap = float(p.get("submove_gap_s", 0.10))
    min_sub = float(p.get("min_submove_px", 5.0))
    rows: list[dict] = []
    dropped = 0
    clicks_used = 0
    for stroke in strokes:
        parts = split_submovements(stroke, gap)
        if not parts:
            dropped += 1
            continue
        clicks_used += 1
        last = len(parts) - 1
        any_row = False
        for i, sm in enumerate(parts):
            m = _submove_metrics(sm, radius)
            if m is None or m["D"] < min_sub:
                continue
            any_row = True
            # 方向按**整次点击**的方向分桶：左右甩的手感差异是「整体往哪边去」决定的，
            # 不是末段那几个像素的修正方向。
            m["dir"] = direction_of(*(stroke.end - stroke.start))
            # 过冲只在「最后一次瞄准」上量：前序子动作的终点是中途点，
            # 拿它当目标算「冲过头」没有意义。
            m["is_last"] = i == last
            if i == last:
                # 按住时长与按下前停顿每次点击只算一次，挂在最后一个子动作上
                m["hold"] = stroke.hold
                m["press_delay"] = stroke.press_delay
                j = _stationary_jitter(stroke)
                if j is not None:
                    m["jitter"] = j
            rows.append(m)
        if not any_row:
            dropped += 1
            clicks_used -= 1
    reasons = dict(reasons or {})
    if dropped:
        reasons["子动作不足"] = reasons.get("子动作不足", 0) + dropped

    if not rows and events:
        # 一整个子动作都没有：不是录坏了，是这个游戏不点击。改出连续跟随签名，
        # 而不是交一份空画像回去让调用方自己猜。
        return build_follow_profile(events, p, header, reasons)

    pooled = aggregate(rows, radius)
    if rows:
        jit = [m["jitter"] for m in rows if "jitter" in m]
        if jit:
            pooled["jitter_px"] = float(np.median(jit))
            pooled["generator"]["jitter_px"] = float(np.median(jit))

    by_dir: dict[str, dict] = {}
    by_group: dict[str, dict] = {}
    min_bin = int(p["min_bin_n"])
    for key in DIRECTIONS:
        sub = [m for m in rows if m["dir"] == key]
        if not sub:
            continue
        agg = aggregate(sub, radius)
        agg["label"] = DIRECTION_LABELS[key]
        agg["fallback"] = len(sub) < min_bin
        by_dir[key] = agg
    for gname in ("水平", "垂直", "对角"):
        sub = [m for m in rows if GROUP_OF[m["dir"]] == gname]
        if not sub:
            continue
        agg = aggregate(sub, radius)
        agg["fallback"] = len(sub) < min_bin
        by_group[gname] = agg

    profile = {
        "schema_version": SCHEMA_VERSION,
        "created_at": datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds"),
        "source": dict(header or {}),
        "params": p,
        "counts": {
            "events": event_count,
            "clicks_used": clicks_used,
            "strokes_used": len(rows),
            "submoves_used": len(rows),
            "strokes_discarded": sum(reasons.values()),
            "reasons": dict(sorted(reasons.items(), key=lambda kv: -kv[1])),
        },
        "pooled": pooled,
        "by_direction": by_dir,
        "by_group": by_group,
        "generator": pooled.get("generator", dict(DEFAULT_GENERATOR)),
    }
    return profile


def build_profile(events: Sequence[tuple[float, float, float, str]],
                  params: dict | None = None,
                  header: dict | None = None) -> dict:
    """单文件：切段 → 统计。切不出段落时自动转连续跟随签名（D-051）。"""
    p = dict(DEFAULT_PARAMS)
    p.update(params or {})
    seg = segment_strokes(events, p)
    return build_from_strokes(seg.strokes, p, header, seg.reasons, len(events),
                              events=events)


# ---------------------------------------------------------------- 生成


def _resolve(profile: dict, dx: float, dy: float) -> tuple[dict, str]:
    """按目标方向挑参数：方向桶 → 粗分组 → 全局，逐级回退。

    只做**部分汇总**：方向桶提供弧偏与时间曲线（人手往哪边甩，弯法和加减速确实不同），
    但耗时模型要求样本量足够，样本不足的桶沿用全局的饱和曲线——否则 10 个样本拟合
    出来的 T0/Tinf 能把 200 px 的估计差出 40%。
    """
    key = direction_of(dx, dy)
    group = GROUP_OF[key]
    min_bin = int((profile.get("params") or {}).get("min_bin_n", 12))
    pooled = profile.get("generator") or dict(DEFAULT_GENERATOR)
    for table, k, tag in (
        (profile.get("by_direction") or {}, key, f"dir:{key}"),
        (profile.get("by_group") or {}, group, f"group:{group}"),
    ):
        node = table.get(k)
        if node and int(node.get("n", 0)) >= min_bin and "generator" in node:
            gen = dict(node["generator"])
            if not gen.get("duration_model") and not gen.get("curve"):
                for field_name in ("duration_model", "curve", "t_log_sigma"):
                    if pooled.get(field_name):
                        gen[field_name] = pooled[field_name]
            return gen, tag
    return pooled, "pooled"


def _progress_curve(head: float, mid: float, tail: float) -> "callable":
    """时间占比 → 路程占比的单调曲线（真人两头慢中间快）。

    锚点直接用实测：(0,0) → (head, 0.2) → (head+mid, 0.7) → (1,1)。
    head 越大说明起步越磨蹭，曲线在开头越平。用 PCHIP（scipy）保证单调、
    无过冲；没有 scipy 时退回 smoothstep。
    """
    total = head + mid + tail
    if total <= 1e-6:
        head, mid, tail = 0.30, 0.45, 0.25
        total = 1.0
    head, mid = head / total, mid / total
    xs = np.array([0.0, max(1e-3, head), min(1.0 - 1e-3, head + mid), 1.0])
    ys = np.array([0.0, 0.2, 0.7, 1.0])
    try:
        from scipy.interpolate import PchipInterpolator

        f = PchipInterpolator(xs, ys, extrapolate=True)
        return lambda t: float(np.clip(f(np.clip(t, 0.0, 1.0)), 0.0, 1.0))
    except Exception:  # pragma: no cover
        def smoothstep_warp(t: float) -> float:
            t = min(1.0, max(0.0, t))
            return t * t * (3.0 - 2.0 * t)
        return smoothstep_warp


def _bezier_point(p0, c1, c2, p1, u: float) -> tuple[float, float]:
    v = 1.0 - u
    return (
        v ** 3 * p0[0] + 3 * v * v * u * c1[0] + 3 * v * u * u * c2[0] + u ** 3 * p1[0],
        v ** 3 * p0[1] + 3 * v * v * u * c1[1] + 3 * v * u * u * c2[1] + u ** 3 * p1[1],
    )


def sample_move(x0: float, y0: float, x1: float, y1: float, profile: dict,
                rng: random.Random | None = None, sample_dt: float = 0.008,
                allow_overshoot: bool = True, clamp: tuple[float, float] = (0.04, 1.30)
                ) -> list[tuple[float, float, float]]:
    """按画像采样一条拟人轨迹，返回 [(x, y, dt), ...]，末点严格等于 (x1, y1)。

    与参考实现的三处差异（都有理由）：
    - 时长用**方向桶**的菲茨参数，不是全局 —— 真人左右甩和斜向甩的速度本来不同；
    - 进度曲线用实测的 head/mid/tail 占比，不是对称 smoothstep ——
      真人末端减速比起步加速更拖，对称缓动会显得“太利落”；
    - 侧偏量按 `BEZIER_ARC_GAIN` 反算，保证生成轨迹的**实测弧偏比**等于画像里的值，
      否则控制点偏移和统计指标不是同一个量纲（参考实现直接拿比例当偏移，会欠 0.6 倍）。
    """
    rng = rng or random.Random()
    prof, _ = _resolve(profile, x1 - x0, y1 - y0)
    dx, dy = x1 - x0, y1 - y0
    dist = math.hypot(dx, dy)
    if dist < 2.0:
        return [(float(x1), float(y1), 0.01)]

    # 时长统一走 duration_for（折线优先、菲茨兜底），避免「离线生成」和「在线跟随」
    # 两处各算一套口径。
    duration = duration_for(prof, dist, rng, clamp)

    ux, uy = dx / dist, dy / dist
    nx, ny = -uy, ux  # 行进方向右手侧

    arc = rng.gauss(float(prof.get("arc_mean", 0.0)), max(1e-6, float(prof.get("arc_std", 0.0))))
    arc = max(-0.45, min(0.45, arc))
    offset = dist * arc / BEZIER_ARC_GAIN

    over = 0.0
    if allow_overshoot and float(prof.get("ov_prob", 0.0)) > 0.0:
        if rng.random() < float(prof.get("ov_prob", 0.0)):
            base = float(prof.get("ov_px", 0.0)) or 6.0
            over = max(1.0, rng.gauss(base, base * 0.35))

    wobble = max(0.0, float(prof.get("jitter_px", 0.0)))
    warp = _progress_curve(float(prof.get("head", 0.30)),
                           float(prof.get("mid", 0.45)),
                           float(prof.get("tail", 0.25)))

    aim = (x1 + ux * over, y1 + uy * over)
    c1 = (x0 + dx * 0.3 + nx * offset, y0 + dy * 0.3 + ny * offset)
    c2 = (x0 + dx * 0.7 + nx * offset * 0.6, y0 + dy * 0.7 + ny * offset * 0.6)

    n = max(12, int(duration / max(0.002, sample_dt)))
    dt = duration / n
    main_n = n if over <= 0.0 else max(4, int(round(n * 0.86)))
    pts: list[tuple[float, float, float]] = []
    for i in range(1, main_n + 1):
        s = i / main_n
        u = warp(s)
        bx, by = _bezier_point((x0, y0), c1, c2, aim, u)
        if wobble > 0.0 and i < main_n:
            bx += rng.gauss(0.0, wobble)
            by += rng.gauss(0.0, wobble)
        if i == main_n and over > 0.0:
            bx, by = aim
        pts.append((bx, by, dt))
    if over > 0.0:
        # 回拉段：从过冲点平滑收回到真实终点，占剩余 14% 时长
        back_n = max(3, n - main_n)
        back_dt = duration * 0.14 / back_n
        side = rng.uniform(-0.15, 0.15) * over
        for i in range(1, back_n + 1):
            s = i / back_n
            ease = 1.0 - (1.0 - s) ** 3
            bx = aim[0] + (x1 - aim[0]) * ease + nx * side * math.sin(math.pi * s)
            by = aim[1] + (y1 - aim[1]) * ease + ny * side * math.sin(math.pi * s)
            if i == back_n:
                bx, by = float(x1), float(y1)
            pts.append((bx, by, back_dt))
    else:
        pts[-1] = (float(x1), float(y1), dt)
    return pts


def sample_hold(profile: dict, rng: random.Random | None = None, direction: str | None = None) -> float:
    """按住时长（秒）。direction 给定时优先用该方向桶。"""
    rng = rng or random.Random()
    node = None
    if direction:
        node = (profile.get("by_direction") or {}).get(direction)
    gen = (node or {}).get("generator") if node else profile.get("generator")
    gen = gen or dict(DEFAULT_GENERATOR)
    mean = float(gen.get("hold_mean_s", DEFAULT_GENERATOR["hold_mean_s"]))
    std = max(1e-4, float(gen.get("hold_std_s", DEFAULT_GENERATOR["hold_std_s"])))
    return max(0.02, rng.gauss(mean, std))


# ---------------------------------------------------------------- CLI


def _fmt(v, digits: int = 2) -> str:
    return "—" if v is None else f"{v:.{digits}f}"


def _pct(v, digits: int = 1) -> str:
    return "—" if v is None else f"{v * 100:.{digits}f}%"


def _print_follow_report(profile: dict) -> None:
    """连续跟随签名的报表（D-051）。刻意不用菲茨那一套词，免得看着像瞄准画像。"""
    src = profile.get("source") or {}
    counts = profile.get("counts") or {}
    sig = profile.get("signature") or {}
    print(f"来源: {src.get('source_file', '?')}  事件 {counts.get('events', 0)}  "
          f"时长 {_fmt(sig.get('duration_s') or src.get('duration_s'), 1)} s")
    print("类型: 连续跟随签名（本局没有点击 → 菲茨前提不成立，不出瞄准参数）")
    if not sig:
        print("\n有效采样不足，算不出签名——录制是不是太短，或者鼠标一直没动？")
        return
    gap = sig.get("gap_ms") or {}
    step = sig.get("step_px") or {}
    mp = sig.get("micro_pause") or {}
    aw = sig.get("away") or {}
    sc = sig.get("scale_40ms") or {}
    print(f"事件率 {_fmt(sig.get('rate_hz'), 1)} /s   "
          f"采样间隔 p50={_fmt(gap.get('p50'), 1)} p90={_fmt(gap.get('p90'), 1)} "
          f"p99={_fmt(gap.get('p99'), 1)} ms")
    print(f"步长   p50={_fmt(step.get('p50'))} px  p90={_fmt(step.get('p90'))} px  "
          f"1px {_pct(step.get('frac_eq_1'))} / 2px {_pct(step.get('frac_eq_2'))} / "
          f"3px {_pct(step.get('frac_eq_3'))}")
    print(f"微停顿 32–600 ms：{_fmt(mp.get('per_s'))} 次/s（共 {mp.get('n', 0)} 次），"
          f"中位 {_fmt(mp.get('p50_ms'), 1)} ms，占时长 {_pct(mp.get('share'))}")
    print(f"真离开 >600 ms：{aw.get('n', 0)} 次（{_fmt(aw.get('per_s'))} 次/s）")
    if sc.get("n"):
        lo, hi = sc.get("speed_range") or (0, 0)
        print(f"40 ms 尺度（{lo:.0f}–{hi:.0f} px/s 匹配，n={sc['n']}）"
              f"  dv/v={_fmt(sc.get('dv_over_v_mean'), 3)}"
              f"（中位 {_fmt(sc.get('dv_over_v_p50'), 3)}）"
              f"  >45° 急转={_pct(sc.get('turn_gt45_share'))}")
    else:
        print("40 ms 尺度：匹配速度的样本不足（匀速段太短或录制太短）")
    if sig.get("jitter_px") is not None:
        print(f"抖动   {_fmt(sig.get('jitter_px'))} px（250 Hz 原始）")
    print("\n注意：这份 JSON 的 generator 是空的，不能当 human_profile.json 用；"
          "\n  用途是拿同一套口径去比机器人，不是给 bezier 后端喂参数。")


def print_report(profile: dict) -> None:
    if (profile.get("mode") or "").lower() == "follow":
        _print_follow_report(profile)
        return
    src = profile.get("source") or {}
    counts = profile.get("counts") or {}
    print(f"来源: {src.get('source_file', '?')}  事件 {counts.get('events', 0)}  "
          f"时长 {_fmt(src.get('duration_s'), 1)} s")
    print(f"切段: 点击 {counts.get('clicks_used', counts.get('strokes_used', 0))} 次 → "
          f"子动作 {counts.get('submoves_used', counts.get('strokes_used', 0))} 个，"
          f"丢弃 {counts.get('strokes_discarded', 0)} 段")
    if counts.get("reasons"):
        detail = "  ".join(f"{k}={v}" for k, v in counts["reasons"].items())
        print(f"      丢弃原因: {detail}")

    def line(name: str, node: dict, indent: str = "") -> None:
        if not node or not node.get("n"):
            return
        f = node.get("fitts") or {}
        g = node.get("generator") or {}
        dur = node.get("duration_ms") or {}
        hold = node.get("hold_ms") or {}
        press = node.get("press_delay_ms") or {}
        ov = node.get("overshoot") or {}
        model = node.get("duration_curve") or {}
        fallback = "  ←样本不足，已回退" if node.get("fallback") else ""
        print(f"{indent}{name:<10s} n={node['n']:<4d}"
              f" T={_fmt(dur.get('p50'), 0):>5s}ms"
              f"  a={_fmt(f.get('a_s'))} b={_fmt(f.get('b_s_per_bit'), 3)}"
              f" R²={_fmt(f.get('r2'), 2)}"
              f"{'' if model.get('t_inf_s') else '  (样本不足，用全局耗时曲线)'}")
        print(f"{indent}{'':<10s} 弧偏={_fmt(g.get('arc_mean'), 3)}±{_fmt(g.get('arc_std'), 3)}"
              f"  时间占比={_fmt(g.get('head'), 2)}/{_fmt(g.get('mid'), 2)}/{_fmt(g.get('tail'), 2)}"
              f"  按住={_fmt(hold.get('mean'), 0)}±{_fmt(hold.get('std'), 0)}ms"
              f"  点前停={_fmt(press.get('mean'), 0)}±{_fmt(press.get('std'), 0)}ms"
              f"  过冲率={_fmt(ov.get('prob'), 2)}"
              f"{fallback}")

    used = (profile.get("counts") or {}).get("submoves_used",
                                            (profile.get("counts") or {}).get("strokes_used", 0))
    if used < 50:
        print(f"⚠ 只切出 {used} 个子动作，分方向统计还不稳（建议 ≥100 次点击）。")
    pooled = profile.get("pooled") or {}
    if not pooled:
        print("\n没有任何可用段落——检查录制里是否真的点了鼠标。")
        return
    print("\n全局")
    line("全部方向", pooled, "  ")
    model = pooled.get("duration_curve") or {}
    if model.get("t_inf_s"):
        pts = []
        for d in (30, 60, 120, 250, 500, 1000):
            tt = model["t0_s"] + (model["t_inf_s"] - model["t0_s"]) * (
                1.0 - math.exp(-d / max(1.0, model["d0_px"])))
            pts.append(f"{d}px→{tt * 1000:.0f}ms")
        print(f"  距离→耗时（饱和曲线 T0={model['t0_s']:.3f}s Tinf={model['t_inf_s']:.3f}s "
              f"D0={model['d0_px']:.0f}px R²={model['r2']:.2f}）: " + "  ".join(pts))
    print("\n分方向")
    by_dir = profile.get("by_direction") or {}
    if not by_dir:
        print("  （没有分方向数据）")
    for key in DIRECTIONS:
        node = by_dir.get(key)
        if node:
            line(f"{DIRECTION_LABELS[key]}({key})", node, "  ")
    print("\n粗分组")
    for gname, node in (profile.get("by_group") or {}).items():
        line(gname, node, "  ")
    f = pooled.get("fitts") or {}
    if f and f.get("r2", 1.0) < 0.55:
        print(f"\n⚠ 菲茨拟合 R²={f['r2']:.2f}：同距离的耗时可差 2 倍。这不是录坏了——"
              "\n  真人点不同大小的目标，耗时本来就不同，而我们只记了距离没记目标宽度。"
              "\n  所以时长走「距离→耗时」饱和曲线，不要用 a/b 外推"
              + ("（本次 a 已为负，外推到小位移会得出负时长）。" if f.get("a_s", 0) < 0 else "。"))
    gen = profile.get("generator") or {}
    if gen.get("duration_model"):
        dm = gen["duration_model"]
        dur_txt = f"饱和曲线 T0={dm['t0_s']:.3f}s Tinf={dm['t_inf_s']:.3f}s D0={dm['d0_px']:.0f}px"
    else:
        dur_txt = "a=" + _fmt(gen.get("a")) + "s b=" + _fmt(gen.get("b"), 3) + "s/bit"
    print(f"\n生成器参数: {dur_txt}"
          f" σT={_fmt(gen.get('t_std_s'), 3)}s 弧={_fmt(gen.get('arc_mean'), 3)}±{_fmt(gen.get('arc_std'), 3)} "
          f"按住={_fmt(gen.get('hold_mean_s'), 3)}s 点前停={_fmt(gen.get('press_delay_mean_s'), 3)}s "
          f"过冲率={_fmt(gen.get('ov_prob'), 2)} 抖动={_fmt(gen.get('jitter_px'))}px")


def _resample(t: np.ndarray, P: np.ndarray, fps: float) -> tuple[np.ndarray, np.ndarray]:
    """按时间线性插值到固定帧率：等价于「同一帧率下看到的光标」。"""
    grid = np.arange(t[0], t[-1], 1.0 / fps)
    x = np.interp(grid, t, P[:, 0])
    y = np.interp(grid, t, P[:, 1])
    return grid - grid[0], np.column_stack([x, y])


def _clean_series(events: Sequence[tuple[float, float, float, str]]
                  ) -> tuple[np.ndarray, np.ndarray]:
    """取 (t, P) 并去掉非严格递增的采样（同一毫秒的重复事件会让 dt=0）。"""
    t = np.array([e[0] for e in events], float)
    P = np.array([[e[1], e[2]] for e in events], float)
    keep = np.concatenate([[True], np.diff(t) > 0])
    return t[keep], P[keep]


def analyze_trace(events: Sequence[tuple[float, float, float, str]], fps: float = 19.5) -> dict:
    """连续拖拽 / 追踪录制的运动统计（不做菲茨——这不是「一次瞄准」）。

    两套口径都给：
    - **原生**（250 Hz）：速度分布、停顿结构、抖动。这些与采样率无关，直接可用。
    - **重采样**（默认 19.5 fps）：曲率 / 反向 / 转角。这些指标对采样率极敏感——
      250 Hz 下每步只有 2 px，像素量化的方向噪声会淹没真实曲率（同一段轨迹在
      250 Hz 上量出 1090°/100px，在 19.5 fps 上只有 59）。跨来源比必须统一帧率。
    """
    t, P = _clean_series(events)
    if len(t) < FOLLOW_MIN_EVENTS:
        return {}
    dt = np.diff(t)
    step = np.linalg.norm(np.diff(P, axis=0), axis=1)
    good = dt > 1e-6
    speed = step[good] / dt[good]
    path_len = float(step.sum())
    dur = float(t[-1] - t[0])
    pauses = dt[dt > 0.05]
    out = {
        "duration_s": round(dur, 2),
        "path_px": round(path_len, 1),
        "speed_px_s": {
            "mean": round(path_len / max(dur, 1e-9), 1),
            "p10": round(float(np.percentile(speed, 10)), 1),
            "p50": round(float(np.median(speed)), 1),
            "p90": round(float(np.percentile(speed, 90)), 1),
            "p99": round(float(np.percentile(speed, 99)), 1),
            "max": round(float(speed.max()), 1),
        },
        "step_px": {
            "p50": round(float(np.median(step)), 2),
            "p90": round(float(np.percentile(step, 90)), 2),
            "max": round(float(step.max()), 1),
        },
        "sample_gap_ms": {
            "p50": round(float(np.median(dt)) * 1000, 1),
            "p90": round(float(np.percentile(dt, 90)) * 1000, 1),
        },
        "pause": {
            "gt50ms_n": int(len(pauses)),
            "gt50ms_total_s": round(float(pauses.sum()), 2),
            "gt50ms_share": round(float(pauses.sum()) / max(dur, 1e-9), 3),
            "gt50ms_p50_ms": round(float(np.median(pauses)) * 1000, 1) if len(pauses) else 0.0,
            "idle_gt30ms_share": round(float(np.mean(dt > 0.03)), 3),
        },
        "jitter_px": round(_jitter_native(P), 2),
        "resampled": {},
    }
    tr_t, tr_P = _resample(t, P, fps)
    try:
        from tools.compare_session_paths import Track, metrics

        tr = Track(label="trace")
        tr.t = list(tr_t)
        tr.tx = list(tr_P[:, 0])
        tr.ty = list(tr_P[:, 1])
        tr.cx = list(tr_P[:, 0])
        tr.cy = list(tr_P[:, 1])
        tr.backend = ["h"] * len(tr_t)
        tr.age = [0.0] * len(tr_t)
        m = metrics(tr)
        out["resampled"] = {
            "fps": round(m["fps"], 1),
            "step_p50": round(m["step_p50"], 1),
            "speed_p50": round(m["cur_sp_p50"], 0),
            "speed_p90": round(m["cur_sp_p90"], 0),
            "rev_pct": round(m["rev_pct"], 2),
            "curv_p50": round(m["curv_p50"], 0),
            "curv_p90": round(m["curv_p90"], 0),
            "turn_p50": round(m["turn_p50"], 1),
        }
    except Exception as exc:  # pragma: no cover
        out["resampled"] = {"error": str(exc)}
    return out


def _jitter_native(P: np.ndarray) -> float:
    """250 Hz 原始序列的高频抖动（复用 D-031 已标定增益的口径）。"""
    try:
        from tools.analyze_target_point import jitter

        return float(jitter(P))
    except Exception:  # pragma: no cover
        return float("nan")


def _num(v, digits: int = 3):
    """转成 JSON 可写的数：NaN/inf 一律 None（json.dumps 会把它们写成非法字面量）。"""
    try:
        f = float(v)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(f):
        return None
    return round(f, digits)


def follow_signature(events: Sequence[tuple[float, float, float, str]], *,
                     fps: float = 19.5, scale_s: float = FOLLOW_SCALE_S,
                     speed_lo: float = FOLLOW_SPEED_LO,
                     speed_hi: float = FOLLOW_SPEED_HI) -> dict:
    """连续跟随的「签名」：一组能跨来源比、且不依赖目标标注的标量（D-051）。

    为什么单独一套口径：本游戏全程不点击，`segment_strokes` 切不出 Stroke，
    菲茨那套（时长 / 弧偏 / 过冲 / 按住）**根本没有输入**——不是数据坏，是工具
    假设不成立。但「像不像人」仍然可测：真人跟随时有稳定的采样节律、像素级
    步长量化、频繁的几十毫秒微停顿，这些在 250 Hz 原始流上直接可比。

    **40 ms 尺度的两项必须做速度匹配**（相邻两拍速度都落在 [speed_lo, speed_hi]）：
    机器人跟的目标通常比人跟的更快，不匹配就把「目标速度不同」误读成「轨迹不同」
    —— 这个坑 D-050 踩过一次，全体样本比 dv/v 得出过相反结论。

    口径固定在这里，改常数会让历史绝对值失效；要比就得用同一份代码重算。
    """
    base = analyze_trace(events, fps=fps)
    if not base:
        return {}
    t, P = _clean_series(events)
    if len(t) < FOLLOW_MIN_EVENTS:
        return {}
    dt = np.diff(t)
    step = np.linalg.norm(np.diff(P, axis=0), axis=1)
    dur = float(t[-1] - t[0])
    gap_ms = dt * 1000.0

    micro = dt[(dt >= FOLLOW_MICRO_LO_S) & (dt <= FOLLOW_MICRO_HI_S)]
    away = dt[dt > FOLLOW_MICRO_HI_S]
    step_int = np.rint(step).astype(int)

    scale = {
        "step_s": scale_s,
        "speed_range": [speed_lo, speed_hi],
        "n": 0,
        "dv_over_v_mean": None,
        "dv_over_v_p50": None,
        "turn_gt45_share": None,
        "turn_p90_deg": None,
    }
    if dur > scale_s * 3:
        grid = np.arange(t[0], t[-1], scale_s)
        Q = np.column_stack([np.interp(grid, t, P[:, 0]),
                             np.interp(grid, t, P[:, 1])])
        v = np.diff(Q, axis=0) / scale_s
        sp = np.linalg.norm(v, axis=1)
        keep = ((sp[:-1] >= speed_lo) & (sp[:-1] <= speed_hi)
                & (sp[1:] >= speed_lo) & (sp[1:] <= speed_hi))
        a, b = v[:-1][keep], v[1:][keep]
        sa, sb = sp[:-1][keep], sp[1:][keep]
        if len(a):
            dvv = np.linalg.norm(b - a, axis=1) / np.maximum(sa, 1e-6)
            cos = np.clip(np.sum(a * b, axis=1) / np.maximum(sa * sb, 1e-6), -1.0, 1.0)
            turn = np.degrees(np.arccos(cos))
            scale.update({
                "n": int(len(a)),
                "dv_over_v_mean": _num(dvv.mean(), 3),
                "dv_over_v_p50": _num(np.median(dvv), 3),
                "turn_gt45_share": _num(np.mean(turn > 45.0), 3),
                "turn_p90_deg": _num(np.percentile(turn, 90), 1),
            })

    return {
        "duration_s": round(dur, 2),
        "path_px": round(float(step.sum()), 1),
        "events": int(len(t)),
        "rate_hz": _num(len(t) / max(dur, 1e-9), 1),
        "gap_ms": {
            "p50": _num(np.percentile(gap_ms, 50), 1),
            "p90": _num(np.percentile(gap_ms, 90), 1),
            "p99": _num(np.percentile(gap_ms, 99), 1),
        },
        "step_px": {
            "p50": _num(np.median(step), 2),
            "p90": _num(np.percentile(step, 90), 2),
            "max": _num(float(step.max()), 1),
            "frac_eq_1": _num(np.mean(step_int == 1), 3),
            "frac_eq_2": _num(np.mean(step_int == 2), 3),
            "frac_eq_3": _num(np.mean(step_int == 3), 3),
        },
        "micro_pause": {
            "n": int(len(micro)),
            "per_s": _num(len(micro) / max(dur, 1e-9), 2),
            "p50_ms": _num(np.median(micro) * 1000.0, 1) if len(micro) else 0.0,
            "share": _num(float(micro.sum()) / max(dur, 1e-9), 3),
        },
        "away": {
            "n": int(len(away)),
            "per_s": _num(len(away) / max(dur, 1e-9), 2),
        },
        "scale_40ms": scale,
        "jitter_px": base.get("jitter_px"),
        "resampled": base.get("resampled") or {},
    }


def _cmd_trace(args) -> int:
    rows = []
    for path in args.inputs:
        ev, hdr = load_events(path)
        st = analyze_trace(ev, fps=args.fps)
        if not st:
            print(f"{path}: 有效采样不足，跳过")
            continue
        st["source"] = Path(path).name
        st["events"] = len(ev)
        rows.append(st)
    if not rows:
        return 1
    if not args.quiet:
        for st in rows:
            sp, pa, rs = st["speed_px_s"], st["pause"], st["resampled"]
            print(f"\n{st['source']}  {st['duration_s']} s  {st['path_px']:.0f} px  "
                  f"{st['events']} 事件")
            print(f"  速度 px/s   p10={sp['p10']:.0f} p50={sp['p50']:.0f} "
                  f"p90={sp['p90']:.0f} p99={sp['p99']:.0f} 均值={sp['mean']:.0f}")
            print(f"  步长 px     p50={st['step_px']['p50']}  p90={st['step_px']['p90']}  "
                  f"采样间隔 p50={st['sample_gap_ms']['p50']} ms")
            print(f"  停顿        >50ms {pa['gt50ms_n']} 次，共 {pa['gt50ms_total_s']} s "
                  f"（占 {pa['gt50ms_share'] * 100:.0f}%），中位 {pa['gt50ms_p50_ms']:.0f} ms；"
                  f">30ms 帧占比 {pa['idle_gt30ms_share'] * 100:.1f}%")
            print(f"  抖动        {st['jitter_px']} px（250 Hz 原始）")
            if rs and "rev_pct" in rs:
                print(f"  重采样 {rs['fps']} fps  步长 p50={rs['step_p50']} px  "
                      f"速度 p50={rs['speed_p50']:.0f} 反向={rs['rev_pct']}%  "
                      f"曲率 p50={rs['curv_p50']:.0f}/100px  转角 p50={rs['turn_p50']}°")
            print("  注意：这是连续追踪，不是「一次瞄准」——菲茨拟合不适用，"
                  "不要用它生成 human_profile.json。")
    if args.json:
        Path(args.json).write_text(json.dumps(rows, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"\n已写入 {args.json}")
    return 0


def main(argv: list[str] | None = None) -> int:
    import argparse
    import sys

    ap = argparse.ArgumentParser(description="真人鼠标轨迹画像：学习 / 报告 / 模拟")
    sub = ap.add_subparsers(dest="cmd", required=True)

    b = sub.add_parser("build", help="从录制文件学习画像")
    b.add_argument("inputs", nargs="+", help=".jsonl 或 .json 录制文件")
    b.add_argument("--out", default="human_profile.json")
    b.add_argument("--idle-gap-ms", type=float, default=DEFAULT_PARAMS["idle_gap_s"] * 1000)
    b.add_argument("--min-distance-px", type=float, default=DEFAULT_PARAMS["min_distance_px"])
    b.add_argument("--max-duration-s", type=float, default=DEFAULT_PARAMS["max_duration_s"])
    b.add_argument("--overshoot-px", type=float, default=DEFAULT_PARAMS["overshoot_px"])
    b.add_argument("--min-bin-n", type=int, default=DEFAULT_PARAMS["min_bin_n"])
    b.add_argument("--quiet", action="store_true")

    r = sub.add_parser("report", help="打印已有画像")
    r.add_argument("profile", nargs="?", default="human_profile.json")

    s = sub.add_parser("sim", help="按画像生成一条轨迹并输出 JSON")
    s.add_argument("--profile", default="human_profile.json")
    s.add_argument("--from", dest="src", required=True, help="起点 x,y")
    s.add_argument("--to", dest="dst", required=True, help="终点 x,y")
    s.add_argument("--seed", type=int, default=None)
    s.add_argument("--out", default="")
    s.add_argument("--no-overshoot", action="store_true")

    t = sub.add_parser("trace", help="连续拖拽/追踪录制（如真机测谎）：不做菲茨，只出运动统计")
    t.add_argument("inputs", nargs="+", help=".jsonl 或 .json 录制文件")
    t.add_argument("--fps", type=float, default=19.5,
                   help="重采样帧率；跨来源比较时必须统一（默认 19.5 = 本机跟随帧率）")
    t.add_argument("--json", default="")
    t.add_argument("--quiet", action="store_true")

    args = ap.parse_args(argv)

    if args.cmd == "build":
        params = {
            "idle_gap_s": args.idle_gap_ms / 1000.0,
            "min_distance_px": args.min_distance_px,
            "max_duration_s": args.max_duration_s,
            "overshoot_px": args.overshoot_px,
            "min_bin_n": args.min_bin_n,
        }
        # 多个文件必须**逐文件切段**：合并成一条事件流会在文件边界处粘出一个假段落。
        strokes: list[Stroke] = []
        reasons: dict[str, int] = {}
        headers: list[dict] = []
        files_events: list[list[tuple[float, float, float, str]]] = []
        total_events = 0
        total_duration = 0.0
        for path in args.inputs:
            events, header = load_events(path)
            seg = segment_strokes(events, params)
            strokes.extend(seg.strokes)
            for k, v in seg.reasons.items():
                reasons[k] = reasons.get(k, 0) + v
            headers.append(header)
            files_events.append(events)
            total_events += len(events)
            total_duration += float(header.get("duration_s") or 0.0)
            if not args.quiet:
                print(f"读入 {path}: {len(events)} 个事件，采用 {len(seg.strokes)} 段")
        if not strokes and len(files_events) > 1:
            print(f"这 {len(files_events)} 份录制都没有点击，只能用连续跟随签名；"
                  "签名不跨文件合并（拼接处会造出假的长停顿），请逐个跑 "
                  "`human_profile.py build <单个文件>` 或改用 `trace`。", file=sys.stderr)
            return 2
        profile = build_from_strokes(
            strokes, params,
            header={
                "source_file": ", ".join(h.get("source_file", "?") for h in headers),
                "files": [h.get("source_file", "?") for h in headers],
                "duration_s": round(total_duration, 2),
                "sample_hz": headers[0].get("sample_hz") if headers else None,
                "backend": headers[0].get("backend") if headers else None,
            },
            reasons=reasons, event_count=total_events,
            events=files_events[0] if len(files_events) == 1 else None,
        )
        if profile.get("mode") == "follow" and args.out == "human_profile.json":
            # 别让一份没有瞄准参数的签名顶掉真正的瞄准画像。
            out = Path("follow_signature.json")
            if not args.quiet:
                print("这份录制没有点击，产出的是连续跟随签名；"
                      "为免覆盖瞄准画像，改写 follow_signature.json（可用 --out 指定）。")
        else:
            out = Path(args.out)
        out.write_text(json.dumps(profile, ensure_ascii=False, indent=2), encoding="utf-8")
        if not args.quiet:
            print()
            print_report(profile)
        print(f"\n已写入 {out}")
        return 0

    if args.cmd == "trace":
        return _cmd_trace(args)

    if args.cmd == "report":
        profile = json.loads(Path(args.profile).read_text(encoding="utf-8"))
        print_report(profile)
        return 0

    if args.cmd == "sim":
        profile = json.loads(Path(args.profile).read_text(encoding="utf-8"))

        def _pair(text: str) -> tuple[float, float]:
            x, y = text.split(",")
            return float(x), float(y)

        x0, y0 = _pair(args.src)
        x1, y1 = _pair(args.dst)
        rng = random.Random(args.seed)
        pts = sample_move(x0, y0, x1, y1, profile, rng=rng,
                          allow_overshoot=not args.no_overshoot)
        _, tag = _resolve(profile, x1 - x0, y1 - y0)
        hold = sample_hold(profile, rng, direction_of(x1 - x0, y1 - y0))
        total = sum(p[2] for p in pts)
        payload = {
            "from": [x0, y0], "to": [x1, y1], "bin": tag,
            "duration_s": total, "hold_s": hold,
            "points": [[round(x, 3), round(y, 3), round(dt, 6)] for x, y, dt in pts],
        }
        if args.out:
            Path(args.out).write_text(json.dumps(payload, ensure_ascii=False), encoding="utf-8")
            print(f"已写入 {args.out}（{len(pts)} 点，{total * 1000:.0f} ms，bin={tag}）")
        else:
            print(json.dumps(payload, ensure_ascii=False))
        return 0
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
