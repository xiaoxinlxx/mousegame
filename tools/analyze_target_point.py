"""目标点噪声预算：一次算清「检测框中心 → 选中测量 → 输出目标」三级各自带多少抖动。

用途：D-030 把瓶颈指到「目标点质量」之后，需要回答三个问题，本工具就是那把尺子。
1. 检测框中心本身有多抖？（并给出静止诱饵框的抖动作为检测器地板）
2. 跟踪器输出相对测量削掉了多少？
3. 还能不能靠「更重的滤波」换更低抖动？——用单极点 τ 扫描给出噪声-滞后前沿，
   再看跟踪器实际输出落在曲线哪一处，等价 τ 是多少。

口径（重要，别和别的工具混用）：
- 抖动 = 「居中二次拟合残差」的 RMS ÷ 已知增益 0.505。
  二次拟合对匀速、匀加速趋势都能整段吃掉，剩下的只有帧间噪声；而中心点在
  5 点拟合里杠杆 ≈0.5，会把 σ=3 px 的白噪声量成 1.5 px，所以必须除这个增益
  才能得到可直接比较的绝对量（增益由 `tests/test_analyze_target_point.py` 锁定）。
  早先也试过三点二阶差分：它只对线性趋势归零、对二次趋势恒为 2a，
  在急转弯的真实轨迹上会把加速度算成抖动，已弃用。
- 慢漂移与系统性滞后不在「抖动」里，由 `输出与测量差` 一行单独给出。
- 全部使用 `global_*` 字段（完整帧像素），避免 ROI 原点变化污染差分。
- 框中心来自会话里的候选快照（整数像素），自带 ≤0.29 px 量化——远小于被测抖动，
  不影响结论，但不要用它去比 0.1 px 量级的东西。

用法：
    python tools/analyze_target_point.py SESSION.json [SESSION2.json ...] [--json OUT]
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

if sys.platform == "win32":
    try:
        sys.stdout.reconfigure(encoding="utf-8")
        sys.stderr.reconfigure(encoding="utf-8")
    except Exception:
        pass

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

# 输出与测量配对时允许的最大距离：输出必然滞后测量几像素，超过这个值说明
# 最近邻配错了候选框（例如把静态诱饵当成目标）。
MATCH_RADIUS_PX = 45.0


# 居中二次拟合残差对白噪声的响应系数（半窗 2、二次多项式、双轴平均）。
# 由 300 次 σ=3 px 白噪声仿真标定：0.5053 ± 0.0180，见 tests/test_analyze_target_point.py。
JITTER_GAIN = 0.5053


def jitter(series: np.ndarray, half: int = 2, poly: int = 2) -> float:
    """帧间抖动的绝对量（px，每轴 RMS）：二次去趋势残差 ÷ 已知增益。"""
    series = np.asarray(series, float)
    if len(series) < poly + 3 or series.ndim != 2:
        return float("nan")
    residual = np.zeros_like(series)
    n = len(series)
    for i in range(n):
        a, b = max(0, i - half), min(n, i + half + 1)
        if b - a < poly + 2:
            continue
        x = np.arange(a, b) - i
        for axis in (0, 1):
            coef = np.polyfit(x, series[a:b, axis], poly)
            residual[i, axis] = series[i, axis] - np.polyval(coef, 0.0)
    return float(np.sqrt((residual**2).mean() / 2.0) / JITTER_GAIN)


def single_pole(series: np.ndarray, t: np.ndarray, tau: float) -> np.ndarray:
    """一阶低通（时间常数 tau 秒），dt 取自真实时间戳，输出与输入同形。"""
    series = np.asarray(series, float)
    out = np.zeros_like(series)
    out[0] = series[0]
    for i in range(1, len(series)):
        dt = max(1e-3, float(t[i] - t[i - 1]))
        a = 1.0 - math.exp(-dt / max(1e-3, tau))
        out[i] = out[i - 1] + a * (series[i] - out[i - 1])
    return out


def frontier(box_centers: np.ndarray, t: np.ndarray, taus=(0.01, 0.02, 0.028, 0.04, 0.06, 0.08, 0.12, 0.18)):
    """每个 τ 对应的抖动，返回 [(tau, jitter), ...]。"""
    return [(float(tau), jitter(single_pole(box_centers, t, tau))) for tau in taus]


def equivalent_tau(curve, target_jitter: float) -> float:
    """曲线上抖动等于 target 的 τ（线性插值；超出范围返回端点）。"""
    pts = [(tau, j) for tau, j in curve if math.isfinite(j)]
    if not pts:
        return float("nan")
    lo, hi = pts[0], pts[-1]
    if not (hi[1] <= target_jitter <= lo[1]):
        return hi[0] if target_jitter < hi[1] else lo[0]
    for (t0, j0), (t1, j1) in zip(pts, pts[1:]):
        if j1 <= target_jitter <= j0:
            if abs(j1 - j0) < 1e-9:
                return t1
            frac = (j0 - target_jitter) / (j0 - j1)
            return t0 + frac * (t1 - t0)
    return lo[0]


def _box_center(box) -> np.ndarray:
    return np.array([(box[0] + box[2]) * 0.5, (box[1] + box[3]) * 0.5], float)


def load(path: Path, skip_start: float = 1.0) -> dict:
    """取出逐帧的「框中心 / 实际测量 / 输出 / 静止诱饵框中心」。"""
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    frames = data.get("frames", [])
    rows = []
    t0 = None
    for f in frames:
        if not f.get("initialized"):
            continue
        if f.get("global_target_x") is None or f.get("global_diff_x") is None:
            continue
        t = float(f.get("time_offset_sec") or 0.0)
        t0 = t if t0 is None else t0
        if t - t0 < skip_start:
            continue
        out_pt = np.array([f["global_target_x"], f["global_target_y"]], float)
        meas_pt = np.array([f["global_diff_x"], f["global_diff_y"]], float)
        diag = f.get("tracking_diagnostics") or {}
        candidates = diag.get("candidates") or []
        if not candidates:
            continue
        centers = np.array([_box_center(c["box"]) for c in candidates])
        dist = np.linalg.norm(centers - out_pt, axis=1)
        k = int(np.argmin(dist))
        if dist[k] > MATCH_RADIUS_PX:
            continue
        probe = (diag.get("identity_info") or {}).get("center_probe") or {}
        rows.append(dict(t=t - t0, box=centers[k], meas=meas_pt, out=out_pt,
                         mode=diag.get("mode"), conf=float(f.get("confidence") or 0.0),
                         box_wh=[float(candidates[k]["box"][2] - candidates[k]["box"][0]),
                                 float(candidates[k]["box"][3] - candidates[k]["box"][1])],
                         probe=probe))
    out = dict(label=Path(path).stem, rows=rows, n_frames=len(frames))
    for key in ("t", "box", "meas", "out"):
        vals = [r[key] for r in rows]
        out[key] = np.array(vals, float) if vals else np.zeros((0, 2))
    return out


def summarize(sess: dict) -> dict:
    t, box, meas, out = sess["t"], sess["box"], sess["meas"], sess["out"]
    if len(t) < 6:
        return dict(label=sess["label"], n=len(t), error="有效帧不足")
    dt = float(np.median(np.diff(t)))
    j_box, j_meas, j_out = jitter(box), jitter(meas), jitter(out)
    curve = frontier(box, t)
    eq_tau = equivalent_tau(curve, j_out)
    # 输出相对测量的跟随误差（含系统性滞后）
    err = np.linalg.norm(out - meas, axis=1)
    split = {}
    if sess["rows"] and sess["rows"][0].get("probe"):
        used = [int((r["probe"] or {}).get("used", -1)) for r in sess["rows"]]
        for k in (0, 1, 2, -1):
            n = sum(1 for u in used if u == k)
            if n:
                split[{-1: "unknown", 0: "box", 1: "residual", 2: "white"}[k]] = n
    return dict(
        label=sess["label"], n=len(t), dt_ms=dt * 1000.0,
        jitter_box=j_box, jitter_meas=j_meas, jitter_out=j_out,
        box_w_p50=float(np.median([r["box_wh"][0] for r in sess["rows"]])),
        err_meas_p50=float(np.median(err)), err_meas_p90=float(np.percentile(err, 90)),
        attenuation=j_out / j_box if j_box > 0 else float("nan"),
        frontier=curve, equivalent_tau_ms=eq_tau * 1000.0,
        chosen_split=split,
    )


def report(summaries: list[dict]) -> None:
    for s in summaries:
        if "error" in s:
            print(f"{s['label']}: {s['error']}")
            continue
        print("=" * 74)
        print(f"{s['label']}  有效帧 {s['n']}  dt {s['dt_ms']:.0f} ms  目标框宽中位 {s['box_w_p50']:.0f} px")
        print(f"  抖动 · 检测框中心 {s['jitter_box']:.2f} px  （二次去趋势，已按 0.505 增益校正）")
        print(f"  抖动 · 实际测量   {s['jitter_meas']:.2f} px   （=网络实际喂给解码器的点）")
        print(f"  抖动 · 输出目标   {s['jitter_out']:.2f} px   衰减 {s['attenuation']:.2f}×")
        print(f"  输出与测量差 p50 {s['err_meas_p50']:.2f} px / p90 {s['err_meas_p90']:.2f} px")
        print(f"  滤波前沿（单极点作用在框中心上）：")
        for tau, j in s["frontier"]:
            print(f"      τ={tau * 1000:4.0f} ms → {j:5.2f} px")
        print(f"  输出等价比：需要 τ≈{s['equivalent_tau_ms']:.0f} ms 的一阶滤波才能达到同样的抖动")
        if s["chosen_split"]:
            print(f"  选中点来源：{s['chosen_split']}")


def main() -> None:
    ap = argparse.ArgumentParser(description="目标点噪声预算")
    ap.add_argument("sessions", nargs="+")
    ap.add_argument("--skip-start", type=float, default=1.0)
    ap.add_argument("--json", help="把汇总写到该路径")
    args = ap.parse_args()
    summaries = [summarize(load(Path(p), args.skip_start)) for p in args.sessions]
    report(summaries)
    if args.json:
        Path(args.json).write_text(json.dumps(summaries, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"\n已写出: {args.json}")


if __name__ == "__main__":
    main()
