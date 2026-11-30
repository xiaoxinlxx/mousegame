"""两局真实会话的「行为路径」对照：只读录制数据，不重放、不动鼠标。

用途：比较两种运动后端（bezier / abcurves）在实际游戏里留下的游标轨迹，
判断二者行为是否一致、哪一个更接近人类手部运动。

口径说明（重要）：
- 数据只有约 20 Hz 的采样（帧级），没有逐 tick 写入记录，所以无法测微抖动频谱。
- `cursor_point` 是从系统指针读回的，带 `cursor_age_ms` 抖动；高速运动时这会
  给位置序列注入噪声，解释路径长度时要把这一点算进去（本工具同时给出 age 统计）。
- 沿项目既有口径（D-023）：方向反向用「单步 ≥2 px 且夹角 >120°」统计，
  不要用高频偏离 / |Δv| / 加速度——整数输出下它们被量化噪声淹没。

用法：
    python tools/compare_session_paths.py A.json B.json --skip-start 3.0
"""

from __future__ import annotations

import argparse
import json
import math
import statistics as st
from dataclasses import dataclass, field
from pathlib import Path


@dataclass
class Track:
    label: str
    t: list[float] = field(default_factory=list)
    tx: list[float] = field(default_factory=list)
    ty: list[float] = field(default_factory=list)
    cx: list[float] = field(default_factory=list)
    cy: list[float] = field(default_factory=list)
    age: list[float] = field(default_factory=list)
    backend: list[str] = field(default_factory=list)
    kind: str = "ours"

    def __len__(self) -> int:
        return len(self.t)


def load(path: Path, skip_start: float, label: str | None = None) -> Track:
    """自动识别两种格式：

    - 本机会话：`frames[*].motion.{cursor_point,target_point}`（同一坐标系）
    - 参照会话：`frames[*].shape_track.{x,y}` + `input_control.last_follow.screen_point`
      （两者差一个固定窗口偏移，形状类指标不受影响，绝对误差不可跨来源比）
    """
    data = json.loads(path.read_text(encoding="utf-8"))
    tr = Track(label=label or path.stem)
    rows = []
    for f in data.get("frames", []):
        if "motion" in f:
            m = f.get("motion") or {}
            cur = m.get("cursor_point")
            tp = m.get("target_point")
            t = float(f.get("time_offset_sec", 0.0))
            backend = str(m.get("motion_backend"))
            age = float(m.get("cursor_age_ms") or 0.0)
            kind = "ours"
        else:
            stk = f.get("shape_track") or {}
            lf = (f.get("input_control") or {}).get("last_follow") or {}
            cur = lf.get("screen_point") if lf.get("moved") else None
            tp = (stk.get("x"), stk.get("y")) if (stk.get("initialized") and stk.get("x") is not None) else None
            t = float(f.get("source_time") or 0.0)
            backend = "ref"
            age = 0.0
            kind = "ref"
        if cur is None or tp is None:
            continue
        rows.append((t, float(tp[0]), float(tp[1]), float(cur[0]), float(cur[1]), backend, age))
    if not rows:
        return tr
    origin = rows[0][0]
    tr.kind = kind
    for t, tx, ty, cx, cy, bk, age in rows:
        t -= origin
        if t < skip_start:
            continue
        tr.t.append(t)
        tr.tx.append(tx)
        tr.ty.append(ty)
        tr.cx.append(cx)
        tr.cy.append(cy)
        tr.backend.append(bk)
        tr.age.append(age)
    if kind == "ref" and tr.cx:
        # 参照会话里 screen_point 与 shape_track 差一个固定窗口偏移，
        # 用中位数消掉它——注意这会把「恒定滞后」也算进偏移里，看误差要打折。
        ox = st.median([c - x for c, x in zip(tr.cx, tr.tx)])
        oy = st.median([c - y for c, y in zip(tr.cy, tr.ty)])
        tr.cx = [c - ox for c in tr.cx]
        tr.cy = [c - oy for c in tr.cy]
    return tr


def _pct(xs: list[float], q: float) -> float:
    if not xs:
        return float("nan")
    s = sorted(xs)
    i = min(len(s) - 1, max(0, int(round(q * (len(s) - 1)))))
    return s[i]


def _steps(tr: Track) -> list[tuple[float, float, float, float]]:
    """返回 (dx, dy, 长度, dt)。"""
    out = []
    for i in range(1, len(tr)):
        dt = tr.t[i] - tr.t[i - 1]
        if dt <= 0:
            continue
        dx = tr.cx[i] - tr.cx[i - 1]
        dy = tr.cy[i] - tr.cy[i - 1]
        out.append((dx, dy, math.hypot(dx, dy), dt))
    return out


def metrics(tr: Track) -> dict:
    steps = _steps(tr)
    if not steps:
        return {"label": tr.label, "n": len(tr)}

    cursor_path = sum(s[2] for s in steps)
    target_path = sum(
        math.hypot(tr.tx[i] - tr.tx[i - 1], tr.ty[i] - tr.ty[i - 1]) for i in range(1, len(tr))
    )
    mags = [s[2] for s in steps]
    cur_sp = [s[2] / s[3] for s in steps]
    tgt_sp = [
        math.hypot(tr.tx[i] - tr.tx[i - 1], tr.ty[i] - tr.ty[i - 1]) / (tr.t[i] - tr.t[i - 1])
        for i in range(1, len(tr))
        if tr.t[i] > tr.t[i - 1]
    ]
    errs = [math.hypot(tr.tx[i] - tr.cx[i], tr.ty[i] - tr.cy[i]) for i in range(len(tr))]

    # 方向反向（≥2 px）
    rev = cnt = 0
    prev = None
    for dx, dy, m, _ in steps:
        if m < 2.0:
            continue
        if prev is not None:
            dot = (dx * prev[0] + dy * prev[1]) / (m * prev[2])
            cnt += 1
            if dot < -0.5:      # >120°
                rev += 1
        prev = (dx, dy, m)

    # 50 ms 尺度转向：相邻两步方向变化角（只统计两步都 ≥3 px）
    turns = []
    curv = []          # 每 100 px 位移的转角（帧率无关）
    prev = None
    for dx, dy, m, _ in steps:
        if m < 3.0:
            prev = None
            continue
        if prev is not None:
            dot = (dx * prev[0] + dy * prev[1]) / (m * prev[2])
            ang = math.degrees(math.acos(max(-1.0, min(1.0, dot))))
            turns.append(ang)
            curv.append(ang / max(1e-6, (m + prev[2]) / 2.0) * 100.0)
        prev = (dx, dy, m)

    # 曲率/绕行：每 6 步（≈0.3 s）路径长 / 首尾净位移
    tort = []
    W = 6
    for i in range(0, len(steps) - W, W):
        seg = steps[i : i + W]
        pl = sum(s[2] for s in seg)
        net = math.hypot(tr.cx[i + W] - tr.cx[i], tr.cy[i + W] - tr.cy[i])
        if net > 5.0 and pl > 0:
            tort.append(pl / net)

    return {
        "label": tr.label,
        "n": len(tr),
        "dur": tr.t[-1] - tr.t[0],
        "fps": (len(tr) - 1) / max(1e-6, tr.t[-1] - tr.t[0]),
        "cursor_path": cursor_path,
        "target_path": target_path,
        "path_ratio": cursor_path / target_path if target_path > 0 else float("nan"),
        "step_p50": st.median(mags),
        "step_p90": _pct(mags, 0.90),
        "step_p99": _pct(mags, 0.99),
        "step_max": max(mags),
        "step_gt50": sum(1 for m in mags if m > 50.0),
        "idle_pct": 100.0 * sum(1 for m in mags if m < 0.5) / len(mags),
        "cur_sp_p50": st.median(cur_sp),
        "cur_sp_p90": _pct(cur_sp, 0.90),
        "cur_sp_max": max(cur_sp),
        "tgt_sp_p50": st.median(tgt_sp) if tgt_sp else float("nan"),
        "tgt_sp_p90": _pct(tgt_sp, 0.90) if tgt_sp else float("nan"),
        "rev_pct": 100.0 * rev / max(1, cnt),
        "rev_n": cnt,
        "turn_p50": st.median(turns) if turns else float("nan"),
        "turn_p90": _pct(turns, 0.90) if turns else float("nan"),
        "curv_p50": st.median(curv) if curv else float("nan"),
        "curv_p90": _pct(curv, 0.90) if curv else float("nan"),
        "rev_per_kpx": 1000.0 * rev / cursor_path if cursor_path > 0 else float("nan"),
        "tort_p50": st.median(tort) if tort else float("nan"),
        "tort_p90": _pct(tort, 0.90) if tort else float("nan"),
        "err_p50": st.median(errs),
        "err_p90": _pct(errs, 0.90),
        "err_mean": st.mean(errs),
        "err_le8_pct": 100.0 * sum(1 for e in errs if e <= 8.0) / len(errs),
        "age_p50": st.median(tr.age) if tr.age else float("nan"),
        "age_p90": _pct(tr.age, 0.90) if tr.age else float("nan"),
        "backend_top": max(set(tr.backend), key=tr.backend.count) if tr.backend else "?",
    }


ROWS = [
    ("帧数 / 时长", "n", "{:.0f}", lambda m: f"{m['n']:.0f} 帧 / {m['dur']:.1f} s"),
    ("实际帧率", "fps", "{:.1f}", lambda m: f"{m['fps']:.1f} fps"),
    ("主用后端", "backend_top", "{}", lambda m: m["backend_top"]),
    ("目标路径", "target_path", "{:.0f}", lambda m: f"{m['target_path']:.0f} px"),
    ("游标路径", "cursor_path", "{:.0f}", lambda m: f"{m['cursor_path']:.0f} px"),
    ("游标/目标倍数", "path_ratio", "{:.2f}", lambda m: f"{m['path_ratio']:.2f}×"),
    ("步长 p50/p90", "step_p50", "{:.2f}", lambda m: f"{m['step_p50']:.2f} / {m['step_p90']:.2f} px"),
    ("步长 p99/max", "step_p99", "{:.1f}", lambda m: f"{m['step_p99']:.1f} / {m['step_max']:.1f} px"),
    (">50px 步数", "step_gt50", "{:.0f}", lambda m: f"{m['step_gt50']:.0f}"),
    ("静止帧占比", "idle_pct", "{:.1f}", lambda m: f"{m['idle_pct']:.1f}%"),
    ("游标速度 p50/p90", "cur_sp_p50", "{:.0f}", lambda m: f"{m['cur_sp_p50']:.0f} / {m['cur_sp_p90']:.0f} px/s"),
    ("游标速度 max", "cur_sp_max", "{:.0f}", lambda m: f"{m['cur_sp_max']:.0f} px/s"),
    ("目标速度 p50/p90", "tgt_sp_p50", "{:.0f}", lambda m: f"{m['tgt_sp_p50']:.0f} / {m['tgt_sp_p90']:.0f} px/s"),
    ("方向反向率(≥2px,>120°)", "rev_pct", "{:.1f}", lambda m: f"{m['rev_pct']:.1f}%  (n={m['rev_n']})"),
    ("转向角 p50/p90", "turn_p50", "{:.1f}", lambda m: f"{m['turn_p50']:.1f}° / {m['turn_p90']:.1f}°"),
    ("曲率 °/100px p50/p90", "curv_p50", "{:.1f}", lambda m: f"{m['curv_p50']:.1f}° / {m['curv_p90']:.1f}°"),
    ("反向次数/千像素", "rev_per_kpx", "{:.1f}", lambda m: f"{m['rev_per_kpx']:.1f}"),
    ("绕行比(0.3s窗) p50/p90", "tort_p50", "{:.2f}", lambda m: f"{m['tort_p50']:.2f} / {m['tort_p90']:.2f}"),
    ("跟随误差 p50/p90", "err_p50", "{:.2f}", lambda m: f"{m['err_p50']:.2f} / {m['err_p90']:.2f} px"),
    ("误差均值 / ≤8px 占比", "err_mean", "{:.2f}", lambda m: f"{m['err_mean']:.2f} px / {m['err_le8_pct']:.0f}%"),
    ("cursor_age p50/p90", "age_p50", "{:.1f}", lambda m: f"{m['age_p50']:.1f} / {m['age_p90']:.1f} ms"),
]


def report(ms: list[dict]) -> None:
    w = 26
    head = f"{'指标':<{w}}" + "".join(f"{m['label']:>24}" for m in ms)
    print(head)
    print("-" * len(head))
    for name, _key, _fmt, fn in ROWS:
        line = f"{name:<{w}}" + "".join(f"{fn(m):>24}" for m in ms)
        print(line)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("sessions", nargs="+", help="会话 JSON（2 个或更多）")
    ap.add_argument("--skip-start", type=float, default=0.0, help="丢弃开头若干秒（跳过冷启动）")
    ap.add_argument("--labels", default="", help="逗号分隔的显示名")
    args = ap.parse_args()

    labels = [v.strip() for v in args.labels.split(",") if v.strip()]
    ms = []
    for i, p in enumerate(args.sessions):
        label = labels[i] if i < len(labels) else None
        tr = load(Path(p), args.skip_start, label)
        ms.append(metrics(tr))
    report(ms)


if __name__ == "__main__":
    main()
