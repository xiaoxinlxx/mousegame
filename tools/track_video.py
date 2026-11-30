"""CLI tool to process an input video with the real-time tracker and export the tracked video."""

from __future__ import annotations

import argparse
import copy
import json
import sys
import time
from pathlib import Path

import cv2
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

from tracker.realtime_tracker import TrackResult
from tracker.state_machine import LieDetectorStateMachine
from tools.runtime_identity import runtime_identity


def process_video(input_path: Path, output_dir: Path | None = None) -> Path:
    if not input_path.exists():
        raise FileNotFoundError(f"找不到视频文件: {input_path}")

    out_dir = output_dir or (ROOT / "outputs")
    out_dir.mkdir(parents=True, exist_ok=True)
    output_file = out_dir / f"{input_path.stem}_tracked.mp4"

    cap = cv2.VideoCapture(str(input_path))
    if not cap.isOpened():
        raise RuntimeError(f"无法读取视频文件: {input_path}")

    total_frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    fps = float(cap.get(cv2.CAP_PROP_FPS) or 30.0)
    width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))

    writer = cv2.VideoWriter(
        str(output_file),
        cv2.VideoWriter_fourcc(*"mp4v"),
        fps,
        (width, height),
    )
    if not writer.isOpened():
        raise RuntimeError(f"无法创建视频输出文件: {output_file}")

    # 检查是否有匹配的真值标定文件 (calibration_data/*.json)
    calib_dir = ROOT / "calibration_data"
    calib_files = sorted(calib_dir.glob(f"{input_path.stem}*.json"))
    samples: list[dict] | None = None
    if calib_files:
        calib_file = calib_files[-1]
        try:
            calib_data = json.loads(calib_file.read_text(encoding="utf-8"))
            samples = calib_data.get("samples")
            print(f"找到真值标定文件: {calib_file.name} (共 {len(samples)} 帧真值)")
        except Exception as e:
            print(f"读取标定数据失败: {e}")

    state_machine = LieDetectorStateMachine(enable_dialog_sentinel=True)
    tracker = state_machine.tracker
    runtime = runtime_identity(tracker)
    print(f"==========================================================")
    print(f"正在处理视频: {input_path.name}")
    print(f"分辨率: {width}x{height} | 帧率: {fps:.1f} FPS | 总帧数: {total_frames}")
    print(f"输出目标: {output_file}")
    print(f"==========================================================")

    start_time = time.perf_counter()
    algo_time = 0.0
    frame_idx = 0
    active_count = 0
    errors: list[float] = []
    detected_shape_name: str | None = None

    json_frames: list[dict] = []
    initial_target_coverage = None
    scale_to_1080 = 1080.0 / float(height)

    while True:
        ret, frame = cap.read()
        if not ret:
            break

        t_algo_start = time.perf_counter()
        t_cur = frame_idx / fps
        state_result = state_machine.update(frame, timestamp=t_cur)
        tracker = state_machine.tracker
        coverage = getattr(tracker,'startup_info',{}).get('initial_target_coverage')
        if coverage and coverage.get('white_observations',0):
            initial_target_coverage = copy.deepcopy(coverage)
        res = state_result.track_result or TrackResult(0., 0., 0., False)
        algo_time += (time.perf_counter() - t_algo_start)

        overlay = frame.copy()

        truth_x = None
        truth_y = None
        err = None
        err_1080 = None
        if samples and frame_idx < len(samples):
            truth_x = samples[frame_idx].get("video_x")
            truth_y = samples[frame_idx].get("video_y")

        if res.initialized:
            active_count += 1
            if detected_shape_name is None:
                detected_shape_name = "Circle" if tracker.is_circle else "Special/Square/Leaf"
            rx, ry = int(round(res.x)), int(round(res.y))

            if truth_x is not None and truth_y is not None:
                tx, ty = int(round(truth_x)), int(round(truth_y))
                err = float(np.hypot(res.x - truth_x, res.y - truth_y))
                err_1080 = err * scale_to_1080
                errors.append(err_1080)

                # 绘制真值鼠标点 (蓝色) 与 误差连线 (黄色)
                cv2.circle(overlay, (tx, ty), 6, (255, 120, 0), -1)
                cv2.line(overlay, (rx, ry), (tx, ty), (0, 255, 255), 1)

            # 1. 绘制帧间差分原始中心 (橙色虚线/十字，予以保留对比)
            if res.diff_x > 0 and res.diff_y > 0:
                dx_p, dy_p = int(round(res.diff_x)), int(round(res.diff_y))
                cv2.circle(overlay, (dx_p, dy_p), 18, (0, 140, 255), 1)
                cv2.line(overlay, (dx_p - 10, dy_p), (dx_p + 10, dy_p), (0, 140, 255), 1)
                cv2.line(overlay, (dx_p, dy_p - 10), (dx_p, dy_p + 10), (0, 140, 255), 1)

            # YOLO 候选框：选中的真目标为黄色粗框，其余为灰色细框，数字为背景运动残差比
            for cand in getattr(tracker, "candidates", []):
                x1, y1, x2, y2 = (int(round(v)) for v in cand["box"])
                color = (0, 255, 255) if cand["selected"] else (170, 170, 170)
                cv2.rectangle(overlay, (x1, y1), (x2, y2), color, 2 if cand["selected"] else 1)
                if cand.get("motion_support") is not None:
                    cv2.putText(overlay, f"M{cand['motion_support']:.2f}", (x1 + 3, y1 + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)
                elif cand["ratio"] is not None:
                    cv2.putText(overlay, f"{cand['ratio']:.1f}", (x1 + 3, y1 + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)

            # 2. 绘制运动边缘质心识别中心 (红色准星与目标红圈，最终判定以质心为准)
            cv2.circle(overlay, (rx, ry), 28, (0, 0, 255), 2)
            cv2.circle(overlay, (rx, ry), 4, (0, 0, 255), -1)
            cv2.line(overlay, (rx - 15, ry), (rx + 15, ry), (0, 0, 255), 2)
            cv2.line(overlay, (rx, ry - 15), (rx, ry + 15), (0, 0, 255), 2)

            # 3. 绘制测谎检测 ROI 范围蓝框 (用户可直观核查 ROI 是否精准对齐)
            if res.dialog_roi is not None:
                bx, by, bw, bh = res.dialog_roi
                cv2.rectangle(overlay, (bx, by), (bx + bw, by + bh), (255, 140, 0), 2)  # BGR 格式，(255, 140, 0) 为亮蓝色
                cv2.putText(overlay, f"ROI: [{bx},{by} {bw}x{bh}]", (bx + 8, by + 50), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 140, 0), 2)

            if err_1080 is not None:
                color = (0, 255, 0) if err_1080 <= 50 else ((0, 200, 255) if err_1080 <= 80 else (0, 0, 255))
                if abs(scale_to_1080 - 1.0) > 0.02:
                    info_text = f"TRACKING ACTIVE | 1080p Error: {err_1080:.1f}px (Target <=50px) [Orig: {err:.1f}px] | Pos: ({rx}, {ry})"
                else:
                    info_text = f"TRACKING ACTIVE | Error: {err_1080:.1f}px (Target <=50px) | Pos: ({rx}, {ry})"
            else:
                color = (0, 255, 0)
                info_text = f"TRACKING ACTIVE | Pos: ({rx}, {ry}) | Target: {'Circle' if tracker.is_circle else 'Special/Square'} | {getattr(tracker, 'mode', '')}"

            header_bg = overlay[:52, :]
            cv2.addWeighted(np.zeros_like(header_bg), 0.65, header_bg, 0.35, 0, header_bg)
            cv2.putText(overlay, info_text, (20, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.75, color, 2)
        else:
            header_bg = overlay[:52, :]
            cv2.addWeighted(np.zeros_like(header_bg), 0.65, header_bg, 0.35, 0, header_bg)
            cv2.putText(
                overlay,
                "[STANDBY] WAITING FOR MINI-GAME SPAWN / GAME OVER",
                (20, 36),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.75,
                (200, 200, 200),
                2,
            )

        # 收集该帧详细识别结果数据 (与网页端 session JSON 格式完全对齐)
        bx, by, bw, bh = res.dialog_roi if res.dialog_roi is not None else (None, None, None, None)
        json_frames.append({
            "identity_info": copy.deepcopy(getattr(tracker, "identity_diagnostics", {})),
            "startup_info": copy.deepcopy(getattr(tracker, "startup_info", {})),
            "frame_idx": frame_idx,
            "time_offset_sec": round(float(t_cur), 3),
            "dialog_roi": list(res.dialog_roi) if res.dialog_roi is not None else None,
            "dialog_roi_corners": {
                "bottom_left": [bx, by + bh],
                "top_left": [bx, by],
                "top_right": [bx + bw, by],
                "bottom_right": [bx + bw, by + bh],
            } if res.dialog_roi is not None else None,
            "target_x": round(float(res.x - bx), 2) if (res.initialized and bx is not None) else None,
            "target_y": round(float((by + bh) - res.y), 2) if (res.initialized and by is not None and bh is not None) else None,
            "global_target_x": round(float(res.x), 2) if res.initialized else None,
            "global_target_y": round(float(res.y), 2) if res.initialized else None,
            "diff_x": round(float(res.diff_x - bx), 2) if (res.diff_x > 0 and bx is not None) else None,
            "diff_y": round(float((by + bh) - res.diff_y), 2) if (res.diff_y > 0 and by is not None and bh is not None) else None,
            "global_diff_x": round(float(res.diff_x), 2) if res.diff_x > 0 else None,
            "global_diff_y": round(float(res.diff_y), 2) if res.diff_y > 0 else None,
            "confidence": round(float(res.confidence), 3) if res.initialized else 0.0,
            "initialized": bool(res.initialized),
            "tracker_mode": getattr(tracker, "mode", None),
            "truth_x": round(float(truth_x), 2) if truth_x is not None else None,
            "truth_y": round(float(truth_y), 2) if truth_y is not None else None,
            "error_px": round(float(err), 2) if err is not None else None,
            "error_1080p": round(float(err_1080), 2) if err_1080 is not None else None,
        })

        writer.write(overlay)
        frame_idx += 1

        if total_frames > 0 and (frame_idx % 15 == 0 or frame_idx == total_frames):
            percent = (frame_idx / total_frames) * 100.0
            elapsed = max(time.perf_counter() - start_time, 1e-6)
            current_fps = frame_idx / elapsed
            algo_fps_current = frame_idx / max(algo_time, 1e-6)
            eta = (total_frames - frame_idx) / max(current_fps, 1e-6)
            bar_len = 25
            filled = int(bar_len * frame_idx // total_frames)
            bar = "=" * filled + "-" * (bar_len - filled)
            sys.stdout.write(f"\r进度: [{bar}] {percent:5.1f}% ({frame_idx}/{total_frames}) | 算法净速度: {algo_fps_current:5.1f} FPS (含写盘总速: {current_fps:4.1f} FPS) | 剩余: {eta:3.1f}s")
            sys.stdout.flush()

    cap.release()
    writer.release()
    total_time = time.perf_counter() - start_time
    avg_total_fps = frame_idx / max(total_time, 1e-6)
    avg_algo_fps = frame_idx / max(algo_time, 1e-6)
    io_time = max(0.0, total_time - algo_time)

    print("\n----------------------------------------------------------")
    print(f"处理完成！总耗时: {total_time:.2f}s")
    print(f"  ★ 核心识别算法净速度: {avg_algo_fps:.1f} FPS (耗时 {algo_time:.2f}s, 实战屏幕采集真实帧率)")
    print(f"  ☆ 包含视频编码写盘速度: {avg_total_fps:.1f} FPS (硬盘写盘与视频解码耗时 {io_time:.2f}s)")
    print(f"激活跟踪帧数: {active_count}/{frame_idx}")
    if errors:
        err_arr = np.array(errors)
        print(f"标定误差统计 (统一归一化至 1080p 标准空间):")
        print(f"  等效平均误差: {err_arr.mean():.2f}px | 等效中位数误差: {np.median(err_arr):.2f}px")
        print(f"  等效最大误差: {err_arr.max():.2f}px | <=50px 达标率: {(err_arr <= 50).mean() * 100:.1f}% | <=80px 达标率: {(err_arr <= 80).mean() * 100:.1f}%")
    # 导出包含逐帧识别坐标与误差详情的 JSON 文件 (与网页端 session JSON 格式完全对齐)
    output_json = out_dir / f"{input_path.stem}_session.json"
    session_data = {
        "runtime": runtime,
        "initial_target_coverage": initial_target_coverage,
        "model_missing_target_suspected": bool(initial_target_coverage and initial_target_coverage.get('model_missing_target_suspected')),
        "id": f"session_{input_path.stem}_{int(time.time())}",
        "video_name": input_path.name,
        "width": width,
        "height": height,
        "fps": fps,
        "total_frames": total_frames,
        "active_frames": active_count,
        "scale_to_1080": scale_to_1080,
        "target_shape": detected_shape_name or ("Circle" if tracker.is_circle else "Special/Square/Leaf"),
        "mean_error_1080p": round(float(np.mean(errors)), 2) if errors else None,
        "median_error_1080p": round(float(np.median(errors)), 2) if errors else None,
        "p95_error_1080p": round(float(np.percentile(errors, 95)), 2) if errors else None,
        "max_error_1080p": round(float(np.max(errors)), 2) if errors else None,
        "within_50px_percent": round(float(np.mean(np.array(errors) <= 50) * 100), 1) if errors else None,
        "within_80px_percent": round(float(np.mean(np.array(errors) <= 80) * 100), 1) if errors else None,
        "within_100px_percent": round(float(np.mean(np.array(errors) <= 100) * 100), 1) if errors else None,
        "frames": json_frames,
    }
    output_json.write_text(json.dumps(session_data, ensure_ascii=False, indent=2), encoding="utf-8")

    print(f"输出视频文件: {output_file}")
    print(f"输出识别数据: {output_json}")
    print("----------------------------------------------------------\n")
    return output_file


def main() -> None:
    parser = argparse.ArgumentParser(description="一键图形跟踪视频处理工具")
    parser.add_argument("video", nargs="?", help="待处理的视频文件完整路径或文件名（可直接拖动到控制台）")
    parser.add_argument("--output-dir", help="输出视频保存目录（默认保存到 outputs/）")
    args = parser.parse_args()

    target_video = args.video
    if not target_video:
        print("提示：你可以直接将视频文件拖拽到此窗口中，然后按回车运行！")
        raw_input = input("请输入或拖拽视频文件路径: ").strip()
        if (raw_input.startswith('"') and raw_input.endswith('"')) or (raw_input.startswith("'") and raw_input.endswith("'")):
            raw_input = raw_input[1:-1]
        target_video = raw_input

    if not target_video:
        print("未指定视频文件，程序退出。")
        return

    video_path = Path(target_video)
    if not video_path.is_absolute():
        if (ROOT / "testVideo" / target_video).exists():
            video_path = ROOT / "testVideo" / target_video
        elif (ROOT / target_video).exists():
            video_path = ROOT / target_video

    out_dir = Path(args.output_dir) if args.output_dir else None
    process_video(video_path, out_dir)


if __name__ == "__main__":
    main()
