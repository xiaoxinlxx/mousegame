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


def run_tracker_on_video(video_path: Path, mode: str, *, step_frames: int = 2, max_frames: int = 360) -> dict:
    os.environ["LIE_TRACK_PROFILE"] = "1"
    os.environ["LIE_YOLO_GRAPH"] = "1"
    from tracker.state_machine import DetectorState, LieDetectorStateMachine
    from tracker.temporal_yolo_tracker import TemporalYoloTracker
    from tracker.yolo_motion_tracker import YoloMotionTracker

    if mode == "temporal":
        sm = LieDetectorStateMachine(
            enable_dialog_sentinel=True,
            tracker_factory=lambda config=None: TemporalYoloTracker(config),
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
    args = parser.parse_args()

    if args.videos:
        vids = [Path(v) for v in args.videos]
    else:
        all_mp4 = sorted((ROOT / "分类" / "实际视频").glob("*.mp4"))
        # 挑选训练集(前30)完全未见过的 3 段真实视频 + 无准心视频 cycle_00065.avi
        vids = [all_mp4[40], all_mp4[50], all_mp4[60], ROOT / "cycle_00065.avi"]

    summary = []
    for vp in vids:
        if not vp.exists():
            continue
        r_old = run_tracker_on_video(vp, "legacy", step_frames=args.step)
        r_new = run_tracker_on_video(vp, "temporal", step_frames=args.step)

        # 计算两者同在 TRACK 帧上的位置一致度
        common_dists = []
        for fidx, (x1, y1, m1, c1) in r_old["traj"].items():
            if m1 == "TRACK" and fidx in r_new["traj"]:
                x2, y2, m2, c2 = r_new["traj"][fidx]
                if m2 == "TRACK":
                    common_dists.append(float(np.hypot(x1 - x2, y1 - y2)))
        dist_arr = np.array(common_dists, dtype=np.float64)
        agree = (
            {
                "n": len(dist_arr),
                "p50_px": round(float(np.median(dist_arr)), 2),
                "p90_px": round(float(np.percentile(dist_arr, 90)), 2),
                "within_25px": round(float(np.mean(dist_arr <= 25.0) * 100.0), 1),
            }
            if len(dist_arr)
            else {"n": 0}
        )
        r_old.pop("traj", None)
        r_new.pop("traj", None)
        rec = {"video": vp.name, "legacy": r_old, "temporal": r_new, "agreement": agree}
        summary.append(rec)
        print(f"\n=== {vp.name} ===")
        print(
            f"  LEGACY  (lie_yolo11s @768): total={r_old['total_ms']['mean']}ms "
            f"(yolo={r_old['yolo_ms']['mean']} reg={r_old['reg_ms']['mean']} assoc={r_old['assoc_ms']['mean']}) "
            f"FPS={r_old['est_fps']} | TRACK={r_old['track_ratio']*100:.1f}% {r_old['modes']} | jitter={r_old['jitter_px']}px"
        )
        print(
            f"  TEMPORAL(yolo11n_tmp @640): total={r_new['total_ms']['mean']}ms "
            f"(yolo={r_new['yolo_ms']['mean']} reg={r_new['reg_ms']['mean']} assoc={r_new['assoc_ms']['mean']}) "
            f"FPS={r_new['est_fps']} | TRACK={r_new['track_ratio']*100:.1f}% {r_new['modes']} | jitter={r_new['jitter_px']}px"
        )
        print(f"  AGREEMENT: {agree}")

    out_json = ROOT / "outputs" / "temporal_vs_legacy_bench.json"
    out_json.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"\nSaved benchmark report: {out_json}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
