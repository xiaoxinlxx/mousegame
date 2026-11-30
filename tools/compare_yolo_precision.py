"""离线精度验证：整条追踪链在 fp32 与 fp16（`LIE_YOLO_HALF=1`）下是不是同一个答案。

**不改主链路**，只跑离线回放。为什么要跑「整条链」而不是只比检测框：fp16 的差异不只是
框位那 ~1 px，框位一动，`_box_mean` 采到的残差能量就变，`ratios` 跟着变，束解码的
`support` 跟着变——**身份判别是有可能翻的**。只比框会漏掉这一类。

为什么必须两个独立进程：ultralytics 的 `predict(half=True)` 会改模型内部状态，
同进程里先 fp32 后 fp16，第二次的「fp32 参照」就不可信了（D-038 已记录这个坑）。

三段测量，覆盖面各自说清楚：

  run      真实视频（`cycle_00065.avi`）整条链回放。这段素材只覆盖**倒计时阶段**
           （实心白目标、132 帧），所以它验的是：检测框、白色占比（真身判据）、
           残差比值（诱饵判据）、选中框、目标点。**束解码 / DecoyConstellation 在
           这段里根本不会 step**，不能拿它冒充身份层的完整验证——见 decoy 重放。
  decoy    在 compare 里对两份框序列各跑一遍真实的 `DecoyConstellation`，比较诱饵
           星座的 offset 与 id 分配。这是「诱饵身份」这一层的模块级验证（真实框、真模块）。
  survey   在 `分类/photo1`（12,752 张真实游戏帧，352 局）上抽样做**只比检测框**的普查，
           拿到「框数会不会变、框位差多少、是系统偏移还是随机抖动、是否随坐标成比例」
           的强统计。抽样帧不连续，只能做框层，不做时序。

用法：

    python tools/compare_yolo_precision.py run --json outputs/yolo_precision_fp32.json
    python tools/compare_yolo_precision.py run --half --json outputs/yolo_precision_fp16.json
    python tools/compare_yolo_precision.py compare \\
        outputs/yolo_precision_fp32.json outputs/yolo_precision_fp16.json \\
        --json outputs/yolo_precision_compare.json

    python tools/compare_yolo_precision.py survey --count 320 --json outputs/yolo_box_fp32.json
    python tools/compare_yolo_precision.py survey --count 320 --half --json outputs/yolo_box_fp16.json
    python tools/compare_yolo_precision.py compare-survey \\
        outputs/yolo_box_fp32.json outputs/yolo_box_fp16.json

判据（先定好再看数）：框数完全一致、身份判定（选中框 / 诱饵 id / 证据 argmax）一致、
可用性一致、目标点 p90 ≤1 px 且 max ≤2 px。
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

DEFAULT_VIDEO = ROOT / "cycle_00065.avi"
DEFAULT_FRAMES_DIR = ROOT / "分类" / "photo1"

# 同一个物件在两次运行里的框中心最多差这么多，才算「同一个框」
MATCH_GATE_PX = 6.0
# 选中框（真身判定）/ 证据 argmax 在两次运行里允许的位置差；超过就算身份分歧
SELECT_TOL_PX = 2.0
# D-031 实测的目标点输出抖动（二次去趋势残差），作为「可接受」的分母
BUDGET_PX = (2.69, 3.05)


# ------------------------------------------------------------------ 统计小工具


def pct(values: list[float], q: float) -> float:
    """线性插值分位数；空列表返回 0。"""
    if not values:
        return 0.0
    s = sorted(values)
    if len(s) == 1:
        return float(s[0])
    pos = q * (len(s) - 1)
    lo = int(math.floor(pos))
    hi = min(lo + 1, len(s) - 1)
    return float(s[lo] + (s[hi] - s[lo]) * (pos - lo))


def delta_stats(values: list[float]) -> dict:
    if not values:
        return {"n": 0, "mean": 0.0, "p50": 0.0, "p90": 0.0, "max": 0.0}
    return {
        "n": len(values),
        "mean": round(float(np.mean(values)), 3),
        "p50": round(pct(values, 0.50), 3),
        "p90": round(pct(values, 0.90), 3),
        "max": round(float(max(values)), 3),
    }


def decompose(dx: list[float], dy: list[float]) -> dict:
    """把偏差拆成「系统偏移」和「随机抖动」。

    系统偏移 = 有符号均值的模长（固定方向的那一份，跟随器会整段平移过去，不影响判靶）；
    随机抖动 = 总 RMS 里扣掉均值后的部分（这一份才会和 2.7 px 的噪声叠加）。
    """
    if not dx:
        return {"systematic_px": 0.0, "random_px": 0.0, "rms_px": 0.0,
                "mean_dx": 0.0, "mean_dy": 0.0}
    mx, my = float(np.mean(dx)), float(np.mean(dy))
    rms = float(np.sqrt(np.mean(np.square(dx) + np.square(dy))))
    return {
        "systematic_px": round(math.hypot(mx, my), 3),
        "random_px": round(math.sqrt(max(0.0, rms * rms - mx * mx - my * my)), 3),
        "rms_px": round(rms, 3),
        "mean_dx": round(mx, 3),
        "mean_dy": round(my, 3),
    }


def fit_slope(x: list[float], d: list[float]) -> dict:
    """Δ = k·x + b 的最小二乘。k 明显不为 0 说明偏差跟坐标成比例（尺度误差），
    那不是「整体偏 1 px」而是「越靠边偏得越多」，性质完全不同。"""
    if len(x) < 3:
        return {"slope": 0.0, "intercept": 0.0, "r": 0.0}
    xs = np.asarray(x, np.float64)
    ds = np.asarray(d, np.float64)
    # 有一侧完全没变化时（比如确定性重跑，Δ 恒为 0）不给相关系数，免得报 nan 警告
    if float(xs.std()) < 1e-6 or float(ds.std()) < 1e-9:
        return {"slope": 0.0, "intercept": round(float(ds.mean()), 4), "r": 0.0}
    k, b = np.polyfit(xs, ds, 1)
    r = float(np.corrcoef(xs, ds)[0, 1])
    return {"slope": round(float(k), 6), "intercept": round(float(b), 4), "r": round(r, 3)}


# ------------------------------------------------------------------ 框与身份


def match_boxes(a: np.ndarray, b: np.ndarray, gate: float = MATCH_GATE_PX) -> list[tuple[int, int, float]]:
    """按框中心一对一匹配（Hungarian，代价 = 中心距离，超过 gate 的配对丢弃）。

    不做逐坐标匹配：fp16 让同一个框的四条边各自动零点几像素，逐坐标最近邻会在框重叠时
    配错（D-038 的「逐位 Δxy 503 px」就是这么来的假象）。
    """
    if len(a) == 0 or len(b) == 0:
        return []
    from scipy.optimize import linear_sum_assignment

    ca = (a[:, :2] + a[:, 2:4]) * 0.5
    cb = (b[:, :2] + b[:, 2:4]) * 0.5
    cost = np.linalg.norm(ca[:, None, :] - cb[None, :, :], axis=2)
    rows, cols = linear_sum_assignment(cost)
    return [(int(r), int(c), float(cost[r, c])) for r, c in zip(rows, cols) if cost[r, c] <= gate]


def id_map_consistent(pairs: list[tuple[object, object]]) -> dict:
    """诱饵 id 的双射一致性。

    两次运行里 `DecoyConstellation` 的 id 是按「新锚点出现顺序」递增的，框集稍有不同就可能
    整体错位。所以不能直接比 id 相等，要比「映射是否还是个函数/单射」：
    同一对 (a_id, b_id) 反复出现（一致），且没有 a_id 映到两个 b_id。
    """
    fwd: dict[object, object] = {}
    bad = 0
    for a_id, b_id in pairs:
        seen = fwd.get(a_id)
        if seen is None:
            fwd[a_id] = b_id
        elif seen != b_id:
            bad += 1
    injective = len(set(fwd.values())) == len(fwd)
    return {"pairs": len(pairs), "ids": len(fwd), "conflicts": bad, "injective": bool(injective)}


def _boxes(rec: dict) -> np.ndarray:
    """取框的左上/右下四列；survey 的记录多带一列 conf，这里一并兼容。"""
    rows = rec.get("boxes") or []
    if not rows:
        return np.zeros((0, 4), np.float32)
    arr = np.asarray(rows, np.float32)
    if arr.ndim != 2 or arr.shape[1] < 4:
        return np.zeros((0, 4), np.float32)
    return arr[:, :4]


def _center(rec: dict, j: int | None) -> np.ndarray | None:
    boxes = rec.get("boxes") or []
    if j is None or not (0 <= j < len(boxes)):
        return None
    b = boxes[j]
    return np.array([(b[0] + b[2]) * 0.5, (b[1] + b[3]) * 0.5], np.float64)


def _selected_center(rec: dict) -> np.ndarray | None:
    return _center(rec, rec.get("sel"))


def _selected_decoy(rec: dict) -> object:
    sel = rec.get("sel")
    ids = rec.get("decoy") or []
    if sel is None or not (0 <= sel < len(ids)):
        return None
    return ids[sel]


def _argmax_center(rec: dict, key: str) -> np.ndarray | None:
    """某个逐框证据（ratios / white）最大的那个框——诱饵判别的「结论」就落在它身上。"""
    vals = rec.get(key) or []
    usable = [(float(v), j) for j, v in enumerate(vals) if v is not None]
    if not usable:
        return None
    return _center(rec, max(usable)[1])


def _pareto_delta(ra: dict, rb: dict, key: str) -> tuple[list[float], list[float]]:
    """同一帧里逐框比较某个证据量，返回 (逐框绝对差, 两侧 argmax 框的中心距离)。"""
    diffs: list[float] = []
    ba, bb = _boxes(ra), _boxes(rb)
    va, vb = ra.get(key) or [], rb.get(key) or []
    for ia, ib, _ in match_boxes(ba, bb):
        if ia < len(va) and ib < len(vb) and va[ia] is not None and vb[ib] is not None:
            diffs.append(abs(float(va[ia]) - float(vb[ib])))
    ca, cb = _argmax_center(ra, key), _argmax_center(rb, key)
    top: list[float] = []
    if ca is not None and cb is not None:
        top.append(float(np.linalg.norm(ca - cb)))
    return diffs, top


# ------------------------------------------------------------------ 对比主逻辑


def compare_runs(a: dict, b: dict) -> dict:
    """两份 `run` 产物逐帧对比。a = 参照（fp32），b = 待验（fp16）。"""
    fa = {r["i"]: r for r in a.get("frames", [])}
    fb = {r["i"]: r for r in b.get("frames", [])}
    common = sorted(set(fa) & set(fb))

    count_mismatch: list[dict] = []
    box_deltas: list[float] = []
    frame_max_delta: list[float] = []
    unmatched_a = unmatched_b = matched_total = 0
    sel_deltas: list[float] = []
    sel_disagree: list[dict] = []
    mode_mismatch: list[dict] = []
    init_mismatch: list[dict] = []
    decoy_pairs: list[tuple[object, object]] = []
    decoy_sel_a = decoy_sel_b = 0
    anchor_counts_a: list[int] = []
    anchor_counts_b: list[int] = []
    tp_dx: list[float] = []
    tp_dy: list[float] = []
    tp_x: list[float] = []
    tp_by_mode: dict[str, list[float]] = {}
    both_init = only_a = only_b = 0
    ratio_diffs: list[float] = []
    white_diffs: list[float] = []
    ratio_top: list[float] = []
    white_top: list[float] = []

    for i in common:
        ra, rb = fa[i], fb[i]
        ba, bb = _boxes(ra), _boxes(rb)

        if len(ba) != len(bb):
            count_mismatch.append({"frame": i, "a": int(len(ba)), "b": int(len(bb))})
        pairs = match_boxes(ba, bb)
        matched_total += len(pairs)
        unmatched_a += len(ba) - len(pairs)
        unmatched_b += len(bb) - len(pairs)
        frame_d: list[float] = []
        for ia, ib, _ in pairs:
            ca = (ba[ia, :2] + ba[ia, 2:4]) * 0.5
            cb = (bb[ib, :2] + bb[ib, 2:4]) * 0.5
            d = float(np.linalg.norm(ca - cb))
            box_deltas.append(d)
            frame_d.append(d)
            ida = (ra.get("decoy") or [None] * len(ba))[ia] if ra.get("decoy") else None
            idb = (rb.get("decoy") or [None] * len(bb))[ib] if rb.get("decoy") else None
            if ida is not None and idb is not None:
                decoy_pairs.append((ida, idb))
        if frame_d:
            frame_max_delta.append(max(frame_d))

        rd, rt = _pareto_delta(ra, rb, "ratios")
        ratio_diffs += rd
        ratio_top += rt
        wd, wt = _pareto_delta(ra, rb, "white")
        white_diffs += wd
        white_top += wt

        pa, pb = _selected_center(ra), _selected_center(rb)
        if pa is not None and pb is not None:
            d = float(np.linalg.norm(pa - pb))
            sel_deltas.append(d)
            if d > SELECT_TOL_PX:
                sel_disagree.append({"frame": i, "dist_px": round(d, 2), "mode_a": ra.get("mode"),
                                     "mode_b": rb.get("mode")})
        elif (pa is None) != (pb is None):
            sel_disagree.append({"frame": i, "dist_px": None, "mode_a": ra.get("mode"),
                                 "mode_b": rb.get("mode"), "note": "只在一侧选中"})

        if _selected_decoy(ra) is not None:
            decoy_sel_a += 1
        if _selected_decoy(rb) is not None:
            decoy_sel_b += 1

        if ra.get("mode") != rb.get("mode"):
            mode_mismatch.append({"frame": i, "a": ra.get("mode"), "b": rb.get("mode")})

        anchor_counts_a.append(len({x for x in (ra.get("decoy") or []) if x is not None}))
        anchor_counts_b.append(len({x for x in (rb.get("decoy") or []) if x is not None}))

        ia, ib = bool(ra.get("init")), bool(rb.get("init"))
        if ia and ib:
            both_init += 1
            dx = float(rb["x"]) - float(ra["x"])
            dy = float(rb["y"]) - float(ra["y"])
            tp_dx.append(dx)
            tp_dy.append(dy)
            tp_x.append(0.5 * (float(ra["x"]) + float(rb["x"])))
            tp_by_mode.setdefault(str(ra.get("mode")), []).append(math.hypot(dx, dy))
        elif ia:
            only_a += 1
        elif ib:
            only_b += 1
        if ia != ib:
            init_mismatch.append({"frame": i, "a": ia, "b": ib,
                                  "state_a": ra.get("state"), "state_b": rb.get("state")})

    tp_all = [math.hypot(x, y) for x, y in zip(tp_dx, tp_dy)]
    dec = decompose(tp_dx, tp_dy)
    # 目标点偏差 vs 噪声预算：随机分量按平方和叠加，系统分量不改噪声
    budget_lo = BUDGET_PX[0]
    added = dec["random_px"]
    combined = math.sqrt(budget_lo ** 2 + added ** 2)

    report = {
        "frames_compared": len(common),
        "frames_a": len(fa),
        "frames_b": len(fb),
        "boxes": {
            "count_mismatch_frames": len(count_mismatch),
            "count_mismatch_examples": count_mismatch[:10],
            "matched": matched_total,
            "unmatched_a": unmatched_a,
            "unmatched_b": unmatched_b,
            "center_delta": delta_stats(box_deltas),
            "per_frame_max": delta_stats(frame_max_delta),
        },
        "identity": {
            "selected_frames": len(sel_deltas),
            "selected_delta": delta_stats(sel_deltas),
            "selected_disagreements": len(sel_disagree),
            "selected_disagreement_examples": sel_disagree[:10],
            "selected_is_decoy_a": decoy_sel_a,
            "selected_is_decoy_b": decoy_sel_b,
            "mode_mismatch_frames": len(mode_mismatch),
            "mode_mismatch_examples": mode_mismatch[:10],
            "decoy_id_map": id_map_consistent(decoy_pairs),
            "anchor_count_a": delta_stats([float(v) for v in anchor_counts_a]),
            "anchor_count_b": delta_stats([float(v) for v in anchor_counts_b]),
            "evidence": {
                "ratio_abs_delta": delta_stats(ratio_diffs),
                "ratio_argmax_delta": delta_stats(ratio_top),
                "ratio_argmax_disagreements": sum(1 for d in ratio_top if d > SELECT_TOL_PX),
                "white_abs_delta": delta_stats(white_diffs),
                "white_argmax_delta": delta_stats(white_top),
                "white_argmax_disagreements": sum(1 for d in white_top if d > SELECT_TOL_PX),
            },
        },
        "target_point": {
            "both_initialized": both_init,
            "only_a": only_a,
            "only_b": only_b,
            "init_mismatch_frames": len(init_mismatch),
            "init_mismatch_examples": init_mismatch[:10],
            "delta": delta_stats(tp_all),
            "by_mode": {k: delta_stats(v) for k, v in sorted(tp_by_mode.items())},
            "decomposition": dec,
            "scale_fit_x": fit_slope(tp_x, tp_dx),
            "scale_fit_y": fit_slope(tp_x, tp_dy),
            "budget_px": list(BUDGET_PX),
            "noise_if_added_px": round(combined, 3),
            "noise_increase_pct": round((combined / budget_lo - 1.0) * 100.0, 1),
        },
    }
    report["decoy_replay"] = decoy_replay_compare(a, b)
    report["verdict"] = judge(report)
    return report


def decoy_replay_compare(a: dict, b: dict) -> dict:
    """用两份框序列各跑一遍真实的 `DecoyConstellation`，比较诱饵星座的 offset / 锚点数。

    为什么要单独做：`run` 的真实素材只到倒计时，tracker 在那一支里**不会**走到诱饵星座。
    但 `DecoyConstellation.update` 是纯函数（框 + 时间），可以直接拿真实框喂它。

    **必读的边界**：这段素材里的「诱饵」是岩石浮雕纹理上的检出框，不是游戏真正画出来的
    刚性诱饵星座——相邻帧框集合虽有 98% 的持续率，但长跨度上会缓慢换血，星座的前提
    （刚性平移）并不成立。所以这里同时跑一组**对照**：把 fp32 的框随手抖 0.1 px
    （与 fp16 的实测偏差同量级）再重放。如果对照也漂到同样的量级，说明这个漂移是
    「模块 + 素材」的混沌，不是 fp16 特有的风险。
    """
    from tracker.background_identity import DecoyConstellation

    radius = float(a.get("target_radius") or 48.0)
    fps = float(a.get("fps") or 60.0)
    reach = radius * 2.6

    def replay(run: dict, jitter_px: float = 0.0, seed: int = 20261130):
        rng = np.random.default_rng(seed)
        dc = DecoyConstellation()
        out = []
        for rec in run.get("frames", []):
            if not rec.get("init") and not rec.get("boxes"):
                out.append(None)
                continue
            boxes = _boxes(rec)
            if jitter_px and len(boxes):
                boxes = boxes + rng.normal(0.0, jitter_px, boxes.shape).astype(np.float32)
            white = rec.get("white") or []
            exclude = {j for j, w in enumerate(white) if w is not None and w > 0.2}
            if len(boxes):
                dc.update(boxes, rec["i"] / fps, exclude, reach)
            out.append({"offset": [round(float(v), 4) for v in dc.offset],
                        "anchors": sum(1 for x in dc.anchors if x["seconds"] >= 0.4)})
        return out

    def diff(ra, rb) -> tuple[dict, int, int]:
        off: list[float] = []
        anchor_mismatch = 0
        n = 0
        for x, y in zip(ra, rb):
            if x is None or y is None:
                continue
            n += 1
            off.append(float(np.linalg.norm(np.subtract(x["offset"], y["offset"]))))
            if x["anchors"] != y["anchors"]:
                anchor_mismatch += 1
        return delta_stats(off), anchor_mismatch, n

    ra = replay(a)
    rb = replay(b)
    rc = replay(a, jitter_px=0.1)  # 对照：同等量级的人工抖动
    stats_ab, mismatch_ab, n_ab = diff(ra, rb)
    stats_ac, mismatch_ac, n_ac = diff(ra, rc)
    return {
        "frames": n_ab,
        "offset_delta_px": stats_ab,
        "anchor_count_mismatch_frames": mismatch_ab,
        "control_offset_delta_px": stats_ac,
        "control_anchor_count_mismatch_frames": mismatch_ac,
        "control_jitter_px": 0.1,
        "control_frames": n_ac,
    }


def judge(report: dict) -> dict:
    """把报告压成「能不能上」的判据。阈值是**先定好再看数**的，避免事后挑标准。"""
    bx = report["boxes"]
    idn = report["identity"]
    tp = report["target_point"]
    ev = idn["evidence"]
    fps_total = max(1, report["frames_compared"])

    count_ok = bx["count_mismatch_frames"] == 0
    boxes_ok = (bx["unmatched_a"] + bx["unmatched_b"]) <= max(1, int(0.005 * fps_total * 10))
    identity_ok = (idn["selected_disagreements"] == 0 and idn["mode_mismatch_frames"] == 0
                   and idn["selected_is_decoy_a"] == 0 and idn["selected_is_decoy_b"] == 0
                   and idn["decoy_id_map"]["conflicts"] == 0 and idn["decoy_id_map"]["injective"]
                   and ev["ratio_argmax_disagreements"] == 0 and ev["white_argmax_disagreements"] == 0)
    availability_ok = tp["init_mismatch_frames"] == 0
    accuracy_ok = tp["delta"]["p90"] <= 1.0 and tp["delta"]["max"] <= 2.0
    return {
        "box_counts_identical": bool(count_ok),
        "boxes_matched": bool(boxes_ok),
        "identity_identical": bool(identity_ok),
        "availability_identical": bool(availability_ok),
        "target_point_within_1px_p90": bool(accuracy_ok),
        "all_pass": bool(count_ok and boxes_ok and identity_ok and availability_ok and accuracy_ok),
    }


def format_report(report: dict) -> str:
    bx, idn, tp = report["boxes"], report["identity"], report["target_point"]
    ev, dr = idn["evidence"], report["decoy_replay"]
    v = report["verdict"]
    lines = []
    lines.append(f"对比帧数 {report['frames_compared']}（A {report['frames_a']} / B {report['frames_b']}）")
    lines.append("")
    lines.append("== 框层 ==")
    lines.append(f"  框数不一致帧: {bx['count_mismatch_frames']}"
                 + (f"  例: {bx['count_mismatch_examples'][:3]}" if bx['count_mismatch_frames'] else ""))
    lines.append(f"  匹配 {bx['matched']} 对；未匹配 A {bx['unmatched_a']} / B {bx['unmatched_b']}")
    d = bx["center_delta"]
    lines.append(f"  框中心 Δ: p50 {d['p50']:.3f} / p90 {d['p90']:.3f} / max {d['max']:.3f} px"
                 f"（mean {d['mean']:.3f}）")
    dm = bx["per_frame_max"]
    lines.append(f"  每帧最大框 Δ: p50 {dm['p50']:.3f} / p90 {dm['p90']:.3f} / max {dm['max']:.3f} px")
    lines.append("")
    lines.append("== 身份层 ==")
    sd = idn["selected_delta"]
    lines.append(f"  选中框（真身）{idn['selected_frames']} 帧：Δ p50 {sd['p50']:.3f} / p90 {sd['p90']:.3f} "
                 f"/ max {sd['max']:.3f} px；分歧 {idn['selected_disagreements']} 帧")
    for e in idn["selected_disagreement_examples"][:3]:
        lines.append(f"    {e}")
    lines.append(f"  锁到已知诱饵的帧: A {idn['selected_is_decoy_a']} / B {idn['selected_is_decoy_b']}")
    lines.append(f"  模式不一致: {idn['mode_mismatch_frames']} 帧"
                 + (f"  例: {idn['mode_mismatch_examples'][:3]}" if idn['mode_mismatch_frames'] else ""))
    m = idn["decoy_id_map"]
    lines.append(f"  诱饵 id 双射: {m['ids']} 个 id / {m['pairs']} 对，冲突 {m['conflicts']}，单射 {m['injective']}")
    lines.append(f"  诱饵锚点数（tracker 内）: A {idn['anchor_count_a']['mean']:.2f} / "
                 f"B {idn['anchor_count_b']['mean']:.2f}")
    lines.append(f"  残差比值 ratios: 逐框 |Δ| p50 {ev['ratio_abs_delta']['p50']:.4f} / "
                 f"p90 {ev['ratio_abs_delta']['p90']:.4f}；argmax 分歧 {ev['ratio_argmax_disagreements']} 帧"
                 f"（argmax 位置 Δ max {ev['ratio_argmax_delta']['max']:.3f} px）")
    lines.append(f"  白色占比 white: 逐框 |Δ| p50 {ev['white_abs_delta']['p50']:.4f} / "
                 f"p90 {ev['white_abs_delta']['p90']:.4f}；argmax 分歧 {ev['white_argmax_disagreements']} 帧")
    lines.append("  诱饵星座重放（DecoyConstellation，真实框直喂；本段素材不满足刚性前提，仅作敏感性参考）:")
    lines.append(f"    fp32 vs fp16: offset Δ p50 {dr['offset_delta_px']['p50']:.3f} / "
                 f"p90 {dr['offset_delta_px']['p90']:.3f} / max {dr['offset_delta_px']['max']:.3f} px；"
                 f"锚点数不一致 {dr['anchor_count_mismatch_frames']}/{dr['frames']} 帧")
    lines.append(f"    对照（fp32 框随手抖 {dr['control_jitter_px']:.1f} px）: offset Δ p50 "
                 f"{dr['control_offset_delta_px']['p50']:.3f} / p90 {dr['control_offset_delta_px']['p90']:.3f} / "
                 f"max {dr['control_offset_delta_px']['max']:.3f} px；锚点数不一致 "
                 f"{dr['control_anchor_count_mismatch_frames']}/{dr['control_frames']} 帧")
    lines.append("")
    lines.append("== 目标点 ==")
    lines.append(f"  双侧可用 {tp['both_initialized']} 帧；仅 A {tp['only_a']}、仅 B {tp['only_b']}"
                 f"（可用性不一致 {tp['init_mismatch_frames']}）")
    t = tp["delta"]
    lines.append(f"  逐帧偏差: p50 {t['p50']:.3f} / p90 {t['p90']:.3f} / max {t['max']:.3f} px"
                 f"（mean {t['mean']:.3f}, n {t['n']}）")
    for k, s in tp["by_mode"].items():
        lines.append(f"    {k:<10} n {s['n']:<4} p50 {s['p50']:.3f} / p90 {s['p90']:.3f} / max {s['max']:.3f}")
    dec = tp["decomposition"]
    lines.append(f"  分解: 系统偏移 {dec['systematic_px']:.3f} px（Δx̄ {dec['mean_dx']:+.3f}, "
                 f"Δȳ {dec['mean_dy']:+.3f}）/ 随机抖动 {dec['random_px']:.3f} px / 总 RMS {dec['rms_px']:.3f}")
    sx, sy = tp["scale_fit_x"], tp["scale_fit_y"]
    lines.append(f"  尺度拟合: Δx = {sx['slope'] * 1000:+.4f}‰·x {sx['intercept']:+.3f} (r {sx['r']:.2f})；"
                 f"Δy = {sy['slope'] * 1000:+.4f}‰·x {sy['intercept']:+.3f} (r {sy['r']:.2f})")
    lines.append(f"  噪声预算参照 {tp['budget_px'][0]:.2f}–{tp['budget_px'][1]:.2f} px → "
                 f"叠加后 {tp['noise_if_added_px']:.3f} px（{tp['noise_increase_pct']:+.1f}%）")
    lines.append("")
    lines.append("== 判定 ==")
    for k in ("box_counts_identical", "boxes_matched", "identity_identical",
              "availability_identical", "target_point_within_1px_p90"):
        lines.append(f"  {k}: {'✅' if v[k] else '❌'}")
    lines.append(f"  all_pass: {'✅' if v['all_pass'] else '❌'}")
    return "\n".join(lines)


# ------------------------------------------------------------------ 跑一遍整条链


def apply_inference_env(half: bool, graph: bool) -> None:
    """把 --half/--graph 收敛成唯一的两档：都不给=fp32，给了任一=combo。"""
    if half or graph:
        os.environ["LIE_YOLO_GRAPH"] = "1"
        os.environ.pop("LIE_YOLO_HALF", None)
    else:
        os.environ.pop("LIE_YOLO_GRAPH", None)
        os.environ.pop("LIE_YOLO_HALF", None)


def run_video(video: Path, half: bool, label: str, max_frames: int = 0, graph: bool = False) -> dict:
    """用生产的追踪器（YoloMotionTracker + 状态机）把整段视频跑一遍，逐帧落记录。"""
    import cv2

    from tracker.motion_ranker import MotionRanker
    from tracker.state_machine import LieDetectorStateMachine
    from tracker.yolo_motion_tracker import YoloMotionTracker
    from tracker.yolo_tracker import YoloShapeDetector

    apply_inference_env(half, graph)

    class RecordingTracker(YoloMotionTracker):
        """把每帧的 TrackResult 与逐框白色占比存下来。

        状态机在未初始化时会把 track_result 置 None，但精度对比要的正是「这一帧的原始输出」；
        白色占比是 `_associate` 里的局部变量，不存下来就没法比「真身判据」差多少。
        """

        last_result = None
        last_white = None

        def _associate(self, dets, ratios, residual, solid, dt, t):
            try:
                self.last_white = [round(float(self._box_mean(solid, b, 0.6)), 4) for b in dets]
            except Exception:  # pragma: no cover - 纯诊断，不能影响主流程
                self.last_white = None
            return super()._associate(dets, ratios, residual, solid, dt, t)

        def _track(self, frame, t):
            self.last_white = None
            res = super()._track(frame, t)
            self.last_result = res
            return res

    detector = YoloShapeDetector()
    identity = MotionRanker.load()
    sm = LieDetectorStateMachine(
        enable_dialog_sentinel=True,
        tracker_factory=lambda config=None: RecordingTracker(config, detector=detector, identity_model=identity),
    )

    cap = cv2.VideoCapture(str(video))
    if not cap.isOpened():
        raise SystemExit(f"打不开视频: {video}")
    fps = float(cap.get(cv2.CAP_PROP_FPS) or 30.0)
    frames_total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))

    records: list[dict] = []
    idx = 0
    radius = None
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        t = idx / fps
        state = sm.update(frame, timestamp=t)
        tr = sm.tracker
        lr = getattr(tr, "last_result", None)
        idn = getattr(tr, "identity_diagnostics", {}) or {}
        cands = getattr(tr, "candidates", []) or []
        probe = idn.get("center_probe") or {}
        if radius is None and getattr(tr, "target_radius", None):
            radius = float(tr.target_radius)
        rec = {
            "i": idx,
            "state": state.state.value,
            "mode": getattr(tr, "mode", None),
            "init": bool(lr.initialized) if lr is not None else False,
            "x": round(float(lr.x), 3) if lr is not None else None,
            "y": round(float(lr.y), 3) if lr is not None else None,
            "meas": [round(float(lr.diff_x), 3), round(float(lr.diff_y), 3)]
            if (lr is not None and lr.diff_x > 0) else None,
            "conf": round(float(lr.confidence), 3) if lr is not None else None,
            "boxes": [[round(float(v), 3) for v in c["box"]] for c in cands],
            "confs": [round(float(c["conf"]), 4) for c in cands],
            "sups": [None if c.get("motion_support") is None else round(float(c["motion_support"]), 4)
                     for c in cands],
            "ratios": [None if c.get("ratio") is None else round(float(c["ratio"]), 4) for c in cands],
            "white": getattr(tr, "last_white", None),
            "sel": next((j for j, c in enumerate(cands) if c.get("selected")), None),
            "decoy": idn.get("decoy_ids"),
            "probe": probe.get("used"),
            "recovery": (idn.get("recovery_confirmation") or {}).get("reason"),
        }
        records.append(rec)
        idx += 1
        if max_frames and idx >= max_frames:
            break
        if idx % 100 == 0:
            sys.stdout.write(f"\r{label}: {idx}/{frames_total or '?'} 帧")
            sys.stdout.flush()
    cap.release()
    if idx:
        print(f"\r{label}: {idx} 帧跑完" + " " * 20)

    active = sum(1 for r in records if r["init"])
    modes: dict[str, int] = {}
    for r in records:
        modes[str(r["mode"])] = modes.get(str(r["mode"]), 0) + 1
    return {
        "label": label,
        "video": video.name,
        "half": bool(detector.half),
        "device": detector.device,
        "imgsz": detector.imgsz,
        "inference": detector.inference_status(),
        "fps": fps,
        "frames_total": frames_total,
        "frames_run": idx,
        "frames_initialized": active,
        "target_radius": radius,
        "mode_histogram": modes,
        "frames": records,
    }


# ------------------------------------------------------------------ 框级普查（不连续帧）


def sample_frames(frames_dir: Path, count: int) -> list[Path]:
    """在 分类 数据集里确定性地抽样：先按局等间隔取局，再在局内等间隔取帧。"""
    cycles = sorted(p for p in frames_dir.iterdir() if p.is_dir())
    if not cycles:
        raise SystemExit(f"目录里没有分局子目录: {frames_dir}")
    per_cycle = 8
    want_cycles = max(1, min(len(cycles), math.ceil(count / per_cycle)))
    step = max(1, len(cycles) // want_cycles)
    picked: list[Path] = []
    for ci in range(0, len(cycles), step):
        imgs = sorted(cycles[ci].glob("*.bmp"))
        if not imgs:
            continue
        k = min(per_cycle, len(imgs))
        idxs = sorted({int(round(i * (len(imgs) - 1) / max(1, k - 1))) for i in range(k)})
        picked += [imgs[i] for i in idxs]
        if len(picked) >= count:
            break
    return picked[:count]


def survey_frames(frames_dir: Path, count: int, half: bool, label: str,
                  graph: bool = False) -> dict:
    """只跑检测器：真实游戏帧上 fp32/fp16 的框数、框位统计。抽样帧不连续，只做框层。"""
    import cv2

    from tracker.yolo_tracker import YoloShapeDetector

    apply_inference_env(half, graph)

    detector = YoloShapeDetector()
    files = sample_frames(frames_dir, count)
    records = []
    for i, f in enumerate(files):
        buf = np.fromfile(str(f), dtype=np.uint8)  # 中文路径 cv2.imread 读不了
        img = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        if img is None:
            continue
        dets = detector.detect(img)
        records.append({"i": i, "file": f.name, "shape": list(img.shape[:2]),
                        "boxes": [[round(float(v), 3) for v in row] for row in dets]})
        if (i + 1) % 40 == 0:
            sys.stdout.write(f"\r{label}: {i + 1}/{len(files)} 帧")
            sys.stdout.flush()
    print(f"\r{label}: {len(records)} 帧跑完" + " " * 20)
    return {"label": label, "half": bool(detector.half), "device": detector.device,
            "imgsz": detector.imgsz, "inference": detector.inference_status(),
            "dir": str(frames_dir), "frames": records}


def compare_survey(a: dict, b: dict) -> dict:
    """框级普查对比：框数一致率、框位 Δ 分布、系统/随机分解、位置相关斜率。"""
    fa = {r["i"]: r for r in a["frames"]}
    fb = {r["i"]: r for r in b["frames"]}
    common = sorted(set(fa) & set(fb))
    count_mismatch = []
    deltas = []
    frame_max = []
    dxs, dys, xs = [], [], []
    unmatched_a = unmatched_b = 0
    per_frame_count_a = []
    for i in common:
        ba, bb = _boxes(fa[i]), _boxes(fb[i])
        per_frame_count_a.append(len(ba))
        if len(ba) != len(bb):
            count_mismatch.append({"frame": i, "file": fa[i].get("file"), "a": len(ba), "b": len(bb)})
        pairs = match_boxes(ba, bb)
        unmatched_a += len(ba) - len(pairs)
        unmatched_b += len(bb) - len(pairs)
        fd = []
        for ia, ib, _ in pairs:
            ca = (ba[ia, :2] + ba[ia, 2:4]) * 0.5
            cb = (bb[ib, :2] + bb[ib, 2:4]) * 0.5
            dv = cb - ca
            deltas.append(float(np.linalg.norm(dv)))
            fd.append(float(np.linalg.norm(dv)))
            dxs.append(float(dv[0]))
            dys.append(float(dv[1]))
            xs.append(float(0.5 * (ca[0] + cb[0])))
        if fd:
            frame_max.append(max(fd))
    dec = decompose(dxs, dys)
    return {
        "frames_compared": len(common),
        "boxes_per_frame_mean": round(float(np.mean(per_frame_count_a)), 2) if per_frame_count_a else 0.0,
        "count_mismatch_frames": len(count_mismatch),
        "count_mismatch_examples": count_mismatch[:10],
        "matched": len(deltas),
        "unmatched_a": unmatched_a,
        "unmatched_b": unmatched_b,
        "center_delta": delta_stats(deltas),
        "per_frame_max": delta_stats(frame_max),
        "decomposition": dec,
        "scale_fit_x": fit_slope(xs, dxs),
        "scale_fit_y": fit_slope(xs, dys),
    }


def format_survey(r: dict) -> str:
    d = r["center_delta"]
    dec = r["decomposition"]
    sx, sy = r["scale_fit_x"], r["scale_fit_y"]
    lines = [
        f"对比帧数 {r['frames_compared']}（每帧平均 {r['boxes_per_frame_mean']:.2f} 个框）",
        f"框数不一致帧: {r['count_mismatch_frames']}"
        + (f"  例: {r['count_mismatch_examples'][:3]}" if r['count_mismatch_frames'] else ""),
        f"匹配 {r['matched']} 对；未匹配 A {r['unmatched_a']} / B {r['unmatched_b']}",
        f"框中心 Δ: p50 {d['p50']:.3f} / p90 {d['p90']:.3f} / max {d['max']:.3f} px（mean {d['mean']:.3f}）",
        f"每帧最大框 Δ: p50 {r['per_frame_max']['p50']:.3f} / p90 {r['per_frame_max']['p90']:.3f}"
        f" / max {r['per_frame_max']['max']:.3f} px",
        f"分解: 系统偏移 {dec['systematic_px']:.3f} px（Δx̄ {dec['mean_dx']:+.3f}, Δȳ {dec['mean_dy']:+.3f}）"
        f" / 随机抖动 {dec['random_px']:.3f} px / 总 RMS {dec['rms_px']:.3f}",
        f"尺度拟合: Δx = {sx['slope'] * 1000:+.4f}‰·x {sx['intercept']:+.3f} (r {sx['r']:.2f})；"
        f"Δy = {sy['slope'] * 1000:+.4f}‰·x {sy['intercept']:+.3f} (r {sy['r']:.2f})",
    ]
    return "\n".join(lines)


# ------------------------------------------------------------------ CLI


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="fp32 vs fp16 的离线精度对比（不改主链路）")
    sub = ap.add_subparsers(dest="cmd", required=True)

    r = sub.add_parser("run", help="跑一遍整条追踪链并落逐帧记录")
    r.add_argument("--video", default=str(DEFAULT_VIDEO))
    r.add_argument("--half", action="store_true", help="等价于 LIE_YOLO_GRAPH=1（fp16+Graph 组合）")
    r.add_argument("--label", default="")
    r.add_argument("--frames", type=int, default=0, help="只跑前 N 帧（0 = 全部）")
    r.add_argument("--graph", action="store_true", help="fp16+Graph 组合（与 --half 同义）")
    r.add_argument("--json", default="", help="记录写到这个路径")

    c = sub.add_parser("compare", help="对比两份 run 产物")
    c.add_argument("a", help="参照（fp32）")
    c.add_argument("b", help="待验（fp16）")
    c.add_argument("--json", default="")

    s = sub.add_parser("survey", help="真实游戏帧上的只比检测框普查")
    s.add_argument("--dir", default=str(DEFAULT_FRAMES_DIR))
    s.add_argument("--count", type=int, default=320)
    s.add_argument("--half", action="store_true")
    s.add_argument("--graph", action="store_true")
    s.add_argument("--label", default="")
    s.add_argument("--json", default="")

    cs = sub.add_parser("compare-survey", help="对比两份 survey 产物")
    cs.add_argument("a")
    cs.add_argument("b")
    cs.add_argument("--json", default="")

    args = ap.parse_args(argv)

    if args.cmd == "run":
        label = args.label or ("fp16+graph" if (args.half or args.graph) else "fp32")
        report = run_video(Path(args.video), args.half, label, args.frames, graph=args.graph)
        if args.json:
            out = Path(args.json)
            out.parent.mkdir(parents=True, exist_ok=True)
            out.write_text(json.dumps(report, ensure_ascii=False, separators=(",", ":")), encoding="utf-8")
            print(f"记录已写入 {out}（{report['frames_run']} 帧，其中初始化 {report['frames_initialized']} 帧，"
                  f"half={report['half']}）")
        return 0

    if args.cmd == "survey":
        label = args.label or ("fp16+graph" if (args.half or args.graph) else "fp32")
        report = survey_frames(Path(args.dir), args.count, args.half, label, graph=args.graph)
        if args.json:
            out = Path(args.json)
            out.parent.mkdir(parents=True, exist_ok=True)
            out.write_text(json.dumps(report, ensure_ascii=False, separators=(",", ":")), encoding="utf-8")
            print(f"记录已写入 {out}（{len(report['frames'])} 帧，half={report['half']}）")
        return 0

    if args.cmd == "compare-survey":
        a = json.loads(Path(args.a).read_text(encoding="utf-8"))
        b = json.loads(Path(args.b).read_text(encoding="utf-8"))
        rep = compare_survey(a, b)
        rep["meta"] = {"a": a.get("label"), "b": b.get("label"), "imgsz": a.get("imgsz")}
        print(format_survey(rep))
        if args.json:
            out = Path(args.json)
            out.parent.mkdir(parents=True, exist_ok=True)
            out.write_text(json.dumps(rep, ensure_ascii=False, indent=2), encoding="utf-8")
            print(f"\n报告已写入 {out}")
        return 0 if rep["count_mismatch_frames"] == 0 else 1

    a = json.loads(Path(args.a).read_text(encoding="utf-8"))
    b = json.loads(Path(args.b).read_text(encoding="utf-8"))
    report = compare_runs(a, b)
    report["meta"] = {"a": a.get("label"), "b": b.get("label"),
                      "a_half": a.get("half"), "b_half": b.get("half"),
                      "video": a.get("video"), "imgsz": a.get("imgsz")}
    print(format_report(report))
    if args.json:
        out = Path(args.json)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"\n报告已写入 {out}")
    return 0 if report["verdict"]["all_pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
