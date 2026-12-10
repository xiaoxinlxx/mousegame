"""训练单类「3 通道时序灰度图」YOLO11n 测谎目标定位模型（models/lie_yolo11n_temporal.pt）。

注意：
- 关闭 HSV 色彩扰动（hsv_h=0, hsv_s=0, hsv_v=0）！因为 3 个通道不是普通 RGB 颜色，而是
  [t-100ms, t-50ms, t] 的严格时间编码，随机旋转色相会破坏“当前帧在 R 通道”的因果方向！
- 保留水平/垂直翻转、小幅平移与尺度增强、mosaic（早期），同时禁用随机通道打乱。
"""

from __future__ import annotations

import argparse
import os
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
_ENV_BASE = os.environ.get("TRAIN_BASE_WEIGHTS", "")
DEFAULT_BASE = (Path(_ENV_BASE) if _ENV_BASE else (ROOT / "weights" / "yolo11n.pt"))


def main() -> int:
    parser = argparse.ArgumentParser(description="Train single-class temporal YOLO11n model")
    parser.add_argument("--data", type=str, default=str(ROOT / "train" / "temporal_dataset" / "dataset.yaml"))
    parser.add_argument("--base", type=str, default=str(DEFAULT_BASE))
    parser.add_argument("--epochs", type=int, default=35)
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--batch", type=int, default=16)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--name", type=str, default="temporal_yolo11n")
    parser.add_argument("--patience", type=int, default=20)
    parser.add_argument("--close-mosaic", type=int, default=12)
    parser.add_argument("--out", type=str, default=str(ROOT / "models" / "lie_yolo11n_temporal.pt"))
    args = parser.parse_args()

    from ultralytics import YOLO

    base = Path(args.base)
    model_src = str(base) if base.exists() else "yolo11n.yaml"
    print(f"[train] base={model_src} data={args.data} epochs={args.epochs} imgsz={args.imgsz} batch={args.batch} name={args.name}", flush=True)

    model = YOLO(model_src)
    results = model.train(
        data=args.data,
        epochs=args.epochs,
        imgsz=args.imgsz,
        batch=args.batch,
        device=0,
        workers=args.workers,
        project=str(ROOT / "train" / "runs"),
        name=args.name,
        exist_ok=True,
        # 严格禁止色相/饱和度扰动：BGR 通道编码的是 [t-100ms, t-50ms, t] 时间序！
        hsv_h=0.0,
        hsv_s=0.0,
        hsv_v=0.18,
        degrees=0.0,
        translate=0.10,
        scale=0.35,
        fliplr=0.5,
        flipud=0.5,
        mosaic=0.5,
        close_mosaic=args.close_mosaic,
        cos_lr=True,
        patience=args.patience,
        verbose=True,
    )
    best_pt = Path(results.save_dir) / "weights" / "best.pt"
    out_pt = Path(args.out)
    out_pt.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(best_pt, out_pt)
    print(f"\n[train] Saved best temporal model to: {out_pt} ({out_pt.stat().st_size} bytes)", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
