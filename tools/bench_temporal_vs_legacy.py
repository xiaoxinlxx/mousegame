"""端到端头对头基准对比：现役 YoloMotionTracker (lie_yolo11s) vs 新方案 TemporalYoloTracker (lie_yolo11n_temporal)。

全部在训练未见过的真实录屏上对比：
1. 单帧推理耗时与逐阶段拆解（guard / reg / yolo / assoc / total，含 FPS 提升幅度）；
2. 跟踪连续性（TRACK / COAST / MERGED / LOST 占比）；
3. 目标点抖动（采用项目 D-031 标准的二次去趋势残差 ÷ 0.505 口径）；
4. 与现役追踪器在清晰帧上的坐标一致度（验证两者锁定同一真目标），以及无准心视频（cycle_00065.avi）反捷径验收。
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def _quadratic_jitter(points: np.ndarray) -> float:
    """D-031 标准目标点抖动口径：7 点二次多项式去趋势残差 ÷ 0.505。"""
    if len(points) < 9:
        return float("nan")
    xs = np.arange(-3, 4, dtype=np.float64)
    A = np.vstack([np.ones_like(xs), xs, xs ** 2]).T
    pinv = np.linalg.pinv(A)
    res = []
    for i in range(3, len(points) - 3):
        win = points[i - 3:i + 4].astype(np.float64)
        coef = pinv @ win
        pred = coef[0]
        err = float(np.linalg.norm(win[3] - pred))
        res.append(err)
    return float(np.median(res) / 0.505) if res else float("nan")


def run_tracker_on_video(
    video_path: Path,
    mode: str,
    *,
    step_frames: int = 2,
    max_frames: int = 360,
    weights: str | Path | None = None,
) -> dict:
    os.environ["LIE_TRACK_PROFILE"] = "1"
    os.environ["LIE_YOLO_GRAPH"] = "1"
    from tracker.state_machine import DetectorState, LieDetectorStateMachine
    from tracker.temporal_yolo_tracker import TemporalYoloTracker
    from tracker.yolo_motion_tracker import YoloMotionTracker

    if mode == "temporal":
        sm = LieDetectorStateMachine(
            enable_dialog_sentinel=True,
            tracker_factory=lambda config=None: TemporalYoloTracker(config, weights=weights),
        )
    else:
        sm = LieDetectorStateMachine(
            enable_dialog_sentinel=True,
            tracker_factory=lambda config=None: YoloMotionTracker(config),
        )

    cap = cv2.VideoCapture(str(video_path))
    if not cap.isOpened():
        raise RuntimeError(f"无法打开视频: {video_path}")
    fps = float(cap.get(cv2.CAP_PROP_FPS) or 60.0)

    # 针对直接裁好石盘的 cycle_00065.avi（750x500 无标题栏）走专用入口检测
    w0 = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h0 = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    arena_only = (w0 <= 800 and h0 <= 560)

    modes: dict[str, int] = {}
    stage_totals = []
    stage_yolos = []
    stage_regs = []
    stage_assocs = []
    track_pts = []
    traj: dict[int, tuple[float, float, str, float]] = {}

    frame_idx = 0
    processed = 0
    try:
        while processed < max_frames:
            ok, frame = cap.read()
            if not ok:
                break
            if frame_idx % step_frames != 0:
                frame_idx += 1
                continue
            t = frame_idx / fps
            if arena_only:
                # 裸石盘视频：包一圈固定边框让 tracker 直接在全盘跑
                pad = 40
                full = np.full((h0 + pad * 2, w0 + pad * 2, 3), 64, dtype=np.uint8)
                full[pad:pad + h0, pad:pad + w0] = frame
                tr = sm.tracker
                if not tr.acquired:
                    from tracker.baseline_tracker import TrackResult
                    tr._acquirer.dialog_roi = (pad, pad, w0, h0)
                    tr._acquirer.target_radius = 45.0
                    init_r = TrackResult(pad + w0 * 0.5, pad + h0 * 0.5, 0.9, True, dialog_roi=(pad, pad, w0, h0))
                    tr._start(full, init_r, t)
                    tr._white_finished = True
                res_t = tr._track(full, t)
                active = tr.acquired
                tx, ty = res_t.x - pad, res_t.y - pad
                tmode = tr.mode
                tconf = tr.confidence
                st = tr.stage_ms
            else:
                sm_res = sm.update(frame, timestamp=t)
                tr = sm.tracker
                active = (sm_res.state == DetectorState.ACTIVE and tr.acquired and sm_res.track_result is not None)
                if active:
                    tx, ty = sm_res.track_result.x, sm_res.track_result.y
                    tmode = tr.mode
                    tconf = tr.confidence
                    st = tr.stage_ms
                else:
                    tx = ty = 0.0
                    tmode = sm_res.state.name
                    tconf = 0.0
                    st = None

            if active:
                modes[tmode] = modes.get(tmode, 0) + 1
                traj[frame_idx] = (float(tx), float(ty), tmode, float(tconf))
                if tmode == "TRACK":
                    track_pts.append([tx, ty])
                if st and "total" in st and tmode in ("TRACK", "COAST", "MERGED"):
                    stage_totals.append(st["total"])
                    stage_yolos.append(st.get("yolo", 0.0))
                    stage_regs.append(st.get("reg", 0.0))
                    stage_assocs.append(st.get("assoc", 0.0))
            processed += 1
            frame_idx += 1
    finally:
        cap.release()

    # 跳过前 5 帧图捕获预热再算稳态耗时
    def _stats(vals):
        v = np.array(vals[5:] if len(vals) > 8 else vals, dtype=np.float64)
        if not len(v):
            return {"mean": 0.0, "p50": 0.0, "p95": 0.0}
        return {
            "mean": round(float(v.mean()), 2),
            "p50": round(float(np.median(v)), 2),
            "p95": round(float(np.percentile(v, 95)), 2),
        }

    pts_arr = np.array(track_pts, dtype=np.float64)
    n_active = sum(modes.values())
    n_non_cd = sum(v for k, v in modes.items() if k != "COUNTDOWN")
    n_track = modes.get("TRACK", 0)
    tot_st = _stats(stage_totals)
    return {
        "video": video_path.name,
        "mode": mode,
        "active_frames": n_active,
        "motion_frames": n_non_cd,
        "track_ratio": round(n_track / max(1, n_non_cd), 3),
        "modes": modes,
        "total_ms": tot_st,
        "yolo_ms": _stats(stage_yolos),
        "reg_ms": _stats(stage_regs),
        "assoc_ms": _stats(stage_assocs),
        "est_fps": round(1000.0 / max(0.1, tot_st["mean"]), 1) if tot_st["mean"] > 0 else 0.0,
        "jitter_px": round(_quadratic_jitter(pts_arr), 2),
        "traj": traj,
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--videos", nargs="*", default=[])
    parser.add_argument("--step", type=int, default=2)
    parser.add_argument("--max-frames", type=int, default=360)
    parser.add_argument("--weights", type=str, default="", help="指定单个时序权重（默认 models/lie_yolo11n_temporal.pt）")
    parser.add_argument("--compare-weights", nargs="+", default=[], help="对比多个时序权重（格式 label=path 或纯 path，与 legacy 同台盲测）")
    parser.add_argument("--skip-legacy", action="store_true", help="跳过 legacy 仅对比时序权重")
    parser.add_argument("--out", type=str, default=str(ROOT / "outputs" / "temporal_vs_legacy_bench.json"))
    args = parser.parse_args()

    if args.videos:
        vids = [Path(v) for v in args.videos]
    else:
        all_mp4 = sorted((ROOT / "分类" / "实际视频").glob("*.mp4"))
        # 严格使用前 65 段(#0~#64)训练集完全未见过的 #65~#73 共 9 段真实视频 + 无准心 cycle_00065.avi
        vids = list(all_mp4[65:]) + [ROOT / "cycle_00065.avi"]

    # 解析时序候选权重列表
    temporal_specs: list[tuple[str, Path | None]] = []
    if args.compare_weights:
        for idx, item in enumerate(args.compare_weights):
            if "=" in item:
                lbl, wp = item.split("=", 1)
                temporal_specs.append((lbl.strip(), Path(wp.strip())))
            else:
                p = Path(item.strip())
                temporal_specs.append((p.stem or f"m{idx}", p))
    else:
        wp = Path(args.weights) if args.weights else None
        temporal_specs.append(("temporal", wp))

    def _calc_agreement(traj_a: dict, traj_b: dict) -> dict:
        common_dists = []
        for fidx, (x1, y1, m1, _c1) in traj_a.items():
            if m1 == "TRACK" and fidx in traj_b:
                x2, y2, m2, _c2 = traj_b[fidx]
                if m2 == "TRACK":
                    common_dists.append(float(np.hypot(x1 - x2, y1 - y2)))
        dist_arr = np.array(common_dists, dtype=np.float64)
        if not len(dist_arr):
            return {"n": 0}
        return {
            "n": len(dist_arr),
            "p50_px": round(float(np.median(dist_arr)), 2),
            "p90_px": round(float(np.percentile(dist_arr, 90)), 2),
            "within_25px": round(float(np.mean(dist_arr <= 25.0) * 100.0), 1),
        }

    summary = []
    for vp in vids:
        if not vp.exists():
            continue
        rec: dict = {"video": vp.name}
        print(f"\n=== {vp.name} ===", flush=True)
        r_old = None
        traj_old = None
        if not args.skip_legacy:
            r_old = run_tracker_on_video(vp, "legacy", step_frames=args.step, max_frames=args.max_frames)
            traj_old = r_old.pop("traj", {})
            rec["legacy"] = r_old
            print(
                f"  LEGACY  (lie_yolo11s @768): total={r_old['total_ms']['mean']}ms "
                f"(yolo={r_old['yolo_ms']['mean']} reg={r_old['reg_ms']['mean']} assoc={r_old['assoc_ms']['mean']}) "
                f"FPS={r_old['est_fps']} | TRACK={r_old['track_ratio']*100:.1f}% {r_old['modes']} | jitter={r_old['jitter_px']}px",
                flush=True,
            )

        trajs: dict[str, dict] = {}
        for lbl, wp in temporal_specs:
            r_t = run_tracker_on_video(vp, "temporal", step_frames=args.step, max_frames=args.max_frames, weights=wp)
            trajs[lbl] = r_t.pop("traj", {})
            rec[lbl] = r_t
            print(
                f"  {lbl:8s}(yolo11n_tmp @640): total={r_t['total_ms']['mean']}ms "
                f"(yolo={r_t['yolo_ms']['mean']} reg={r_t['reg_ms']['mean']} assoc={r_t['assoc_ms']['mean']}) "
                f"FPS={r_t['est_fps']} | TRACK={r_t['track_ratio']*100:.1f}% {r_t['modes']} | jitter={r_t['jitter_px']}px",
                flush=True,
            )
            if traj_old is not None:
                ag = _calc_agreement(traj_old, trajs[lbl])
                rec[f"agreement_legacy_{lbl}"] = ag
                if len(temporal_specs) == 1:
                    rec["agreement"] = ag
                    print(f"  AGREEMENT: {ag}", flush=True)

        if len(temporal_specs) >= 2:
            l0, l1 = temporal_specs[0][0], temporal_specs[1][0]
            ag_pair = _calc_agreement(trajs[l0], trajs[l1])
            rec[f"agreement_{l0}_{l1}"] = ag_pair
            print(f"  AGREEMENT({l0} vs {l1}): {ag_pair}", flush=True)
        summary.append(rec)

    # 汇总盲测均值表
    print("\n================ BLIND TEST SUMMARY ================", flush=True)
    keys_to_agg = (["legacy"] if not args.skip_legacy else []) + [lbl for lbl, _ in temporal_specs]
    agg_summary = {}
    for k in keys_to_agg:
        rows = [s[k] for s in summary if k in s]
        if not rows:
            continue
        tr_mean = float(np.mean([r["track_ratio"] for r in rows])) * 100.0
        j_vals = [r["jitter_px"] for r in rows if np.isfinite(r["jitter_px"])]
        j_mean = float(np.mean(j_vals)) if j_vals else float("nan")
        ms_mean = float(np.mean([r["total_ms"]["mean"] for r in rows]))
        fps_mean = 1000.0 / max(0.1, ms_mean)
        agg_summary[k] = {
            "n_videos": len(rows),
            "track_pct_mean": round(tr_mean, 2),
            "jitter_px_mean": round(j_mean, 2),
            "total_ms_mean": round(ms_mean, 2),
            "est_fps_mean": round(fps_mean, 1),
        }
        print(
            f"  {k:10s} (n={len(rows)}): TRACK_mean={tr_mean:.2f}% | jitter_mean={j_mean:.2f}px | "
            f"total_mean={ms_mean:.2f}ms ({fps_mean:.1f} FPS)",
            flush=True,
        )

    out_json = Path(args.out)
    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_json.write_text(
        json.dumps({"aggregate": agg_summary, "videos": summary}, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    print(f"\nSaved benchmark report: {out_json}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
