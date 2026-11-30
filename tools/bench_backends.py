"""推理后端对照：PyTorch-CUDA vs ONNX Runtime DirectML vs ONNX Runtime CPU。

每个后端必须在独立进程里量（D-024：同进程多模型会互相污染计时）。
用法：
    python tools/bench_backends.py --backend torch --imgsz 512x768
    python tools/bench_backends.py --backend dml   --imgsz 512x768
    python tools/bench_backends.py --backend cpu   --imgsz 512x768
输出单行 JSON（前缀 RESULT），便于外部拼表。
"""

from __future__ import annotations

import argparse
import json
import statistics as st
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_PT = ROOT / "models" / "lie_yolo11s.pt"
DEFAULT_ONNX = ROOT / "models" / "lie_yolo11s.onnx"


def _pct(xs, q):
    return float(np.percentile(xs, q))


def _make_input(h: int, w: int, seed: int = 0) -> np.ndarray:
    """构造确定性的输入：用真实画面缩放到目标尺寸，保证三后端喂同一份数据。"""
    import cv2

    frame = None
    for cand in sorted((ROOT / "outputs").glob("*_tracked.mp4")):
        cap = cv2.VideoCapture(str(cand))
        ok, img = cap.read()
        cap.release()
        if ok and img is not None:
            frame = img
            break
    if frame is None:
        rng = np.random.default_rng(seed)
        frame = rng.integers(0, 255, (h, w, 3), dtype=np.uint8)
    img = cv2.resize(frame, (w, h), interpolation=cv2.INTER_LINEAR)
    rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
    x = rgb.transpose(2, 0, 1)[None].astype(np.float32) / 255.0
    return np.ascontiguousarray(x)


def bench_torch(model_path: Path, h: int, w: int, warm: int, runs: int):
    import torch
    from ultralytics import YOLO

    yolo = YOLO(str(model_path))
    net = yolo.model.float().eval()
    dev = "cuda" if torch.cuda.is_available() else "cpu"
    net = net.to(dev)
    x = torch.from_numpy(_make_input(h, w)).to(dev)

    with torch.no_grad():
        for _ in range(warm):
            net(x)
        if dev == "cuda":
            torch.cuda.synchronize()
        ts = []
        for _ in range(runs):
            if dev == "cuda":
                torch.cuda.synchronize()
            t = time.perf_counter()
            net(x)
            if dev == "cuda":
                torch.cuda.synchronize()
            ts.append((time.perf_counter() - t) * 1000.0)

    out = {"backend": f"torch-{dev}", "device": dev}
    return out, ts


def bench_ort(onnx_path: Path, h: int, w: int, warm: int, runs: int, provider: str):
    import onnxruntime as ort

    so = ort.SessionOptions()
    so.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
    providers = {
        "dml": ["DmlExecutionProvider"],
        "cpu": ["CPUExecutionProvider"],
    }[provider]
    sess = ort.InferenceSession(str(onnx_path), sess_options=so, providers=providers)
    in_name = sess.get_inputs()[0].name
    x = _make_input(h, w)

    for _ in range(warm):
        sess.run(None, {in_name: x})
    ts = []
    for _ in range(runs):
        t = time.perf_counter()
        sess.run(None, {in_name: x})
        ts.append((time.perf_counter() - t) * 1000.0)

    used = sess.get_providers()
    return {"backend": f"ort-{provider}", "providers": used}, ts


def bench_ort_iobinding(onnx_path: Path, h: int, w: int, warm: int, runs: int):
    """DML 的零拷贝路径：输入输出都绑到 DML 的 GPU buffer，省掉 CPU<->GPU 往返。"""
    import onnxruntime as ort

    so = ort.SessionOptions()
    so.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
    so.enable_mem_pattern = False
    sess = ort.InferenceSession(
        str(onnx_path), sess_options=so, providers=["DmlExecutionProvider"]
    )
    x = _make_input(h, w)
    io = sess.io_binding()
    io.bind_cpu_input(sess.get_inputs()[0].name, x)
    for o in sess.get_outputs():
        io.bind_output(o.name, "dml")

    # 关键：run_with_iobinding 返回 ≠ 算完。DirectML 是排队执行，必须把输出
    # 拷回 CPU 才能强制同步拿真实耗时（否则会量出 1.5 ms 的假数）。
    for _ in range(warm):
        sess.run_with_iobinding(io)
        io.copy_outputs_to_cpu()
    ts = []
    for _ in range(runs):
        t = time.perf_counter()
        sess.run_with_iobinding(io)
        outs = io.copy_outputs_to_cpu()
        ts.append((time.perf_counter() - t) * 1000.0)
    return {
        "backend": "ort-dml-iobinding",
        "providers": sess.get_providers(),
        "out_shape": list(outs[0].shape),
    }, ts


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--backend", required=True, choices=["torch", "dml", "cpu", "dml-io"])
    ap.add_argument("--imgsz", default="512x768", help="高x宽，如 512x768")
    ap.add_argument("--pt", default=str(DEFAULT_PT))
    ap.add_argument("--onnx", default=str(DEFAULT_ONNX))
    ap.add_argument("--warm", type=int, default=10)
    ap.add_argument("--runs", type=int, default=30)
    args = ap.parse_args()

    h, w = (int(v) for v in args.imgsz.lower().split("x"))
    if args.backend == "torch":
        meta, ts = bench_torch(Path(args.pt), h, w, args.warm, args.runs)
    elif args.backend in ("dml", "cpu"):
        meta, ts = bench_ort(Path(args.onnx), h, w, args.warm, args.runs, args.backend)
    else:
        meta, ts = bench_ort_iobinding(Path(args.onnx), h, w, args.warm, args.runs)

    meta.update(
        {
            "imgsz": f"{h}x{w}",
            "p50": round(st.median(ts), 3),
            "p90": round(_pct(ts, 90), 3),
            "min": round(min(ts), 3),
            "runs": len(ts),
        }
    )
    print("RESULT " + json.dumps(meta, ensure_ascii=False))


if __name__ == "__main__":
    main()
