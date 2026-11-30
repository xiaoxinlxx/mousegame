"""检测输入尺寸验证：缩小输入能省多少、会不会丢目标。

基线 = 现役配置（imgsz=768，ultralytics auto-letterbox 实际喂 512x768）。
候选 = 保持 750:500 长宽比的更小尺寸，避免灰边浪费。

用法：
    python tools/bench_input_size.py --frames 150
输出每个尺寸的耗时、框数、与基线最近框的中心偏差。
"""

from __future__ import annotations

import argparse
import statistics as st
from pathlib import Path

import cv2
import numpy as np
from ultralytics import YOLO

ROOT = Path(__file__).resolve().parent.parent
PHOTO = ROOT / "分类" / "photo1"
DEFAULT_PT = ROOT / "models" / "lie_yolo11s.pt"


def imread_u(p: Path):
    data = np.fromfile(str(p), dtype=np.uint8)
    return cv2.imdecode(data, cv2.IMREAD_COLOR)


def sample_frames(limit: int) -> list[np.ndarray]:
    """每个 cycle 取一帧，保证工况分散。"""
    cycles = sorted(p for p in PHOTO.iterdir() if p.is_dir())
    rng = np.random.default_rng(0)
    if len(cycles) > limit:
        cycles = [cycles[i] for i in sorted(rng.choice(len(cycles), limit, replace=False))]
    frames = []
    for c in cycles:
        bmps = sorted(c.glob("*.bmp"))
        if not bmps:
            continue
        img = imread_u(bmps[len(bmps) // 2])
        if img is not None:
            frames.append(img)
    return frames


def top_box(res, conf_min: float):
    b = res.boxes
    if b is None or len(b) == 0:
        return None, 0
    data = b.data.cpu().numpy()
    keep = data[data[:, 4] >= conf_min]
    if len(keep) == 0:
        return None, len(data)
    return keep, len(data)


def centers(data):
    return np.stack([(data[:, 0] + data[:, 2]) / 2.0, (data[:, 1] + data[:, 3]) / 2.0], 1)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--pt", default=str(DEFAULT_PT))
    ap.add_argument("--frames", type=int, default=150)
    ap.add_argument("--sizes", default="768,256x384,192x288")
    args = ap.parse_args()

    frames = sample_frames(args.frames)
    print(f"frames: {len(frames)}")
    model = YOLO(args.pt)
    model.predict(frames[0], imgsz=768, device=0, verbose=False)

    sizes = []
    for s in args.sizes.split(","):
        sizes.append(768 if s == "768" else tuple(int(v) for v in s.split("x")))

    base_centers = []
    results = {}

    for idx, img in enumerate(frames):
        per_size = {}
        for sz in sizes:
            r = model.predict(img, imgsz=sz, conf=0.15, iou=0.5, device=0, verbose=False)[0]
            keep, n_all = top_box(r, 0.15)
            per_size[sz] = (keep, n_all)
        base, _ = per_size[sizes[0]]
        per_size["_base"] = None if base is None else centers(base)[0]
        results[idx] = per_size
        if per_size["_base"] is not None:
            base_centers.append(per_size["_base"])
        del per_size["_base"]

    # 统计
    print("\n" + "=" * 78)
    hdr = f"{'size':>10} {'耗时p50':>9} {'p90':>8} {'框中位':>7} {'命中':>7} {'偏差p50':>8} {'偏差p90':>8}"
    print(hdr)
    print("-" * 78)
    for sz in sizes:
        hits = 0
        devs = []
        counts = []
        for idx in range(len(frames)):
            keep, n_all = results[idx][sz]
            counts.append(n_all)
            base_pt = None
            # 基线中心
            bkeep, _ = results[idx][sizes[0]]
            if bkeep is not None:
                base_pt = centers(bkeep)[0]
            if keep is None or base_pt is None:
                continue
            dev = float(np.min(np.linalg.norm(centers(keep) - base_pt, axis=1)))
            if dev <= 15.0:
                hits += 1
            devs.append(dev)
        rate = 100.0 * hits / max(1, len(devs)) if devs else 0.0
        d50 = st.median(devs) if devs else float("nan")
        d90 = float(np.percentile(devs, 90)) if devs else float("nan")
        # 单独计时
        img = frames[0]
        for _ in range(5):
            model.predict(img, imgsz=sz, conf=0.15, iou=0.5, device=0, verbose=False)
        ts = []
        for _ in range(20):
            import time

            t = time.perf_counter()
            model.predict(img, imgsz=sz, conf=0.15, iou=0.5, device=0, verbose=False)
            ts.append((time.perf_counter() - t) * 1000.0)
        label = "768" if sz == 768 else f"{sz[1]}x{sz[0]}"
        print(
            f"{label:>10} {st.median(ts):8.2f}ms {np.percentile(ts,90):7.2f} "
            f"{st.median(counts):7.1f} {rate:6.1f}% {d50:7.2f} {d90:7.2f}"
        )


if __name__ == "__main__":
    main()
