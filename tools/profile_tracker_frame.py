# -*- coding: utf-8 -*-
"""单帧跟踪耗材在哪：对 `YoloShapeTracker._track` 做离线逐阶段计时。

为什么要这个：
    `infer_ms p50 ≈ 47 ms` 是「采集可用 → 跟踪结果返回」的整段耗时，
    里面既有 GPU 推理，也有全分辨率 ROI 上的 CPU 后处理（灰度/HSV 阈值、
    相位配准 FFT、warpAffine、dilate、GaussianBlur）。要提速必须先知道
    钱花在谁身上，否则容易去优化 12 ms 的模型、放过 15 ms 的 FFT。

做法：
    合成一块与真实石盘同尺寸的 ROI（岩石纹理 + 白色圆形目标 + 绿色准心），
    直接把 tracker 置成 ACTIVE 状态（跳过开机捕获），重复跑 `_track`。
    默认用桩检测器（固定框），把 YOLO 从计时里摘出去；`--yolo` 才带上真模型。
    输出 cProfile 的 tottime 前 20 名 + 单帧平均耗时。

用法：
    .venv\\Scripts\\python.exe tools/profile_tracker_frame.py
    .venv\\Scripts\\python.exe tools/profile_tracker_frame.py --yolo --frames 20
"""

from __future__ import annotations

import argparse
import cProfile
import io
import pstats
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tracker.baseline_tracker import TrackResult
from tracker.yolo_motion_tracker import YoloMotionTracker


class StubDetector:
    """固定框检测器：只占位，让 _track 走到候选/关联分支，不计 YOLO 时间。

    `count` 用来观察**候选数量**对耗时的影响——真实石盘一帧常有 3–10 个
    白色图形/干扰物，候选越多，质心/特征/束搜索的代价越高。
    """

    def __init__(self, box, count: int = 1, size=(751, 501)):
        w, h = size
        self.box = np.array([[*box, 0.9]], np.float32)
        if count > 1:
            rows = []
            cols = int(np.ceil(np.sqrt(count)))
            for i in range(count):
                cx = w * (0.2 + 0.6 * ((i % cols) / max(1, cols - 1)))
                cy = h * (0.2 + 0.6 * ((i // cols) / max(1, cols - 1)))
                rows.append([cx - 30, cy - 30, cx + 30, cy + 30, 0.9])
            self.box = np.array(rows, np.float32)

    def detect(self, image):
        return self.box.copy()


def make_window(w: int, h: int, roi, seed: int = 7) -> np.ndarray:
    """整窗画面（ROI 之外是岩石/UI），尺寸比 ROI 大一圈，含标题栏与说明栏。"""
    W, H = int(roi[0] + w + 65), int(roi[1] + h + 59)
    rng = np.random.default_rng(seed)
    frame = rng.normal(90, 12, (H, W, 3)).clip(0, 255).astype(np.uint8)
    frame = cv2.GaussianBlur(frame, (0, 0), 3)
    x, y = roi[0], roi[1]
    patch = frame[y:y + h, x:x + w].astype(np.int16)
    yy, xx = np.mgrid[0:h, 0:w]
    arena_mask = ((xx - w / 2) ** 2 / (w * 0.5) ** 2 + (yy - h / 2) ** 2 / (h * 0.5) ** 2) < 1.0
    patch[arena_mask] = (patch[arena_mask] + 40).clip(0, 255)
    frame[y:y + h, x:x + w] = patch.astype(np.uint8)
    return frame


def draw_target(frame: np.ndarray, center, radius: float = 48.0) -> np.ndarray:
    out = frame.copy()
    cv2.circle(out, (int(center[0]), int(center[1])), int(radius), (255, 255, 255), -1)
    # 准心：绿色十字，位于石盘中心偏上，模拟玩家指针
    cx, cy = frame.shape[1] // 2, frame.shape[0] // 2
    cv2.line(out, (cx - 18, cy), (cx + 18, cy), (60, 220, 60), 3)
    cv2.line(out, (cx, cy - 18), (cx, cy + 18), (60, 220, 60), 3)
    return out


def activate(tracker: YoloMotionTracker, frame: np.ndarray, roi) -> None:
    """把 tracker 直接置成 ACTIVE，跳过开机捕获（这一步与计时无关）。"""
    x, y, w, h = roi
    fake = SimpleNamespace(is_circle=False, target_radius=48.0, dialog_roi=roi, x=0.0, y=0.0)
    tracker._acquirer = fake
    res = TrackResult(x + w * 0.5, y + h * 0.5, 0.95, True, dialog_roi=roi)
    tracker._start(frame, res, 0.0)


def sweep_detector(crop: np.ndarray, configs) -> None:
    """只量 YOLO 本身：不同 imgsz / 精度下的单帧耗时与检出数。"""
    from tracker.yolo_tracker import YoloConfig, YoloShapeDetector

    print(f"检测器扫描（输入 {crop.shape[1]}x{crop.shape[0]}）")
    print(f"{'imgsz':>6} {'graph':>6} {'mean ms':>8} {'p50 ms':>7} {'fps':>6} {'框数':>4}")
    print("-" * 48)
    for imgsz, half, graph in configs:
        # half 现在只在组合里出现（fp16 单独开是负优化，D-038）
        det = YoloShapeDetector(YoloConfig(device="cuda:0", imgsz=imgsz, half=half, graph=graph))
        for _ in range(5):
            det.detect(crop)
        ts, counts = [], []
        for _ in range(30):
            t0 = time.perf_counter()
            boxes = det.detect(crop)
            ts.append((time.perf_counter() - t0) * 1000.0)
            counts.append(len(boxes))
        ts.sort()
        mean = sum(ts) / len(ts)
        print(f"{imgsz:>6} {str(det.inference_status()['mode']):>6} {mean:>8.2f} {ts[len(ts) // 2]:>7.2f}"
              f" {1000.0 / mean:>6.1f} {int(np.median(counts)):>4}")


def main() -> None:
    parser = argparse.ArgumentParser(description="单帧跟踪耗时分解")
    parser.add_argument("--size", default="751x501", help="ROI 尺寸 WxH（默认取实测石盘）")
    parser.add_argument("--frames", type=int, default=40)
    parser.add_argument("--yolo", action="store_true", help="带上真实 YOLO（默认用桩检测器）")
    parser.add_argument("--boxes", type=int, default=1, help="桩检测器返回的候选框数量")
    parser.add_argument("--sweep", action="store_true", help="只扫检测器 imgsz/精度，不跑整条 _track")
    parser.add_argument("--image", help="真实画面（取中心 ROI）用于 --sweep；缺省用合成图")
    args = parser.parse_args()

    w, h = (int(v) for v in args.size.lower().split("x"))
    roi = (584, 400, w, h)
    base = make_window(w, h, roi)

    if args.sweep:
        crop = base[roi[1]:roi[1] + h, roi[0]:roi[0] + w]
        if args.image:
            img = cv2.imread(args.image)
            if img is None:
                raise SystemExit(f"读不到图片: {args.image}")
            ih, iw = img.shape[:2]
            x0 = max(0, (iw - w) // 2)
            y0 = max(0, (ih - h) // 2)
            crop = img[y0:y0 + h, x0:x0 + w]
        sweep_detector(crop, [(768, False, False), (768, True, True), (640, False, False),
                             (640, True, True), (512, True, True)])
        return

    tracker = YoloMotionTracker()
    if not args.yolo:
        tracker.detector = StubDetector([w * 0.45, h * 0.45, w * 0.55, h * 0.55],
                                        count=args.boxes, size=(w, h))
    activate(tracker, base, roi)

    # 预热：第一帧要建 history、分配缓冲
    frames = []
    for i in range(args.frames + 5):
        cx = roi[0] + w * 0.5 + 60 * np.sin(i * 0.15)
        cy = roi[1] + h * 0.5 + 40 * np.sin(i * 0.11)
        frames.append(draw_target(base, (cx, cy)))

    for i in range(5):
        tracker._track(frames[i], i / 30.0)

    pr = cProfile.Profile()
    pr.enable()
    t0 = time.perf_counter()
    for i in range(5, 5 + args.frames):
        tracker._track(frames[i], i / 30.0)
    elapsed = time.perf_counter() - t0
    pr.disable()

    print(f"ROI {w}x{h}，{args.frames} 帧，单帧 {elapsed / args.frames * 1000:.2f} ms"
          f"（{'含 YOLO' if args.yolo else '不含 YOLO'}）")
    print(f"理论帧率上限 {args.frames / elapsed:.1f} fps\n")

    stream = io.StringIO()
    stats = pstats.Stats(pr, stream=stream).sort_stats("tottime")
    stats.print_stats(20)
    for line in stream.getvalue().splitlines():
        if "ncalls" in line or "function calls" in line or "{" in line or "tracker/" in line or "cv2" in line:
            print(line)


if __name__ == "__main__":
    main()
