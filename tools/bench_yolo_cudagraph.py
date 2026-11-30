"""独立测量：把 YOLO 的 forward 接入 CUDA Graph 能省多少，以及输出是否逐框一致。

**不改主链路**。这个脚本只读 `models/` 下的权重和一段真实视频，跑三条路径对比：

  A. predict        —— 完全等价于 `YoloShapeDetector.detect()`（letterbox + forward + NMS + Results）
  B. eager_forward  —— 自己 preprocess，只调 `model.model(x)`，NMS 照旧 eager
  C. graph_forward  —— 同 B，但 forward 换成 CUDA Graph（NMS 仍在图外）

为什么要拆 B/C：D-036 说 eager 有约 8 ms 的 dispatch 地板，但那是「forward 段」的账。
`predict` 里还有 letterbox、NMS、Results 组装这些纯 CPU 活，Graph 一分钱都削不到。
所以必须同时给「forward 耗时」和「端到端耗时」两个数，否则会把 Python 开销误算进 Graph 的收益。

一致性判据（用户要求）：框数完全相同、逐框坐标偏差 ≤ 0.1 px。
如果图里捕获到了数据相关的分支（比如 anchor 按输入内容生成），偏差会立刻暴露。
"""
from __future__ import annotations

import argparse
import json
import math
import statistics as st
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_VIDEO = ROOT / "cycle_00065.avi"
DEFAULT_WEIGHTS = ROOT / "models" / "lie_yolo11s.pt"

IMGSZ = 768
CONF = 0.15
IOU = 0.6
MAX_DET = 300
STRIDE = 32


# ---------------------------------------------------------------- 帧与预处理


def load_frames(path: Path, count: int) -> list[np.ndarray]:
    cap = cv2.VideoCapture(str(path))
    if not cap.isOpened():
        raise SystemExit(f"打不开视频: {path}")
    frames = []
    while len(frames) < count:
        ok, frame = cap.read()
        if not ok:
            break
        frames.append(frame)
    cap.release()
    if not frames:
        raise SystemExit(f"视频里没有可读帧: {path}")
    return frames


class LetterBoxer:
    """复刻 ultralytics `BasePredictor.pre_transform` 的 LetterBox 参数。

    `auto=True` 的前提是 `args.rect and format == 'pt'`，主链路两样都满足。
    注意 `auto=True` 是**最小矩形**填充——不会 pad 成正方形：750×500 得到 512×768，
    646×432 得到 544×768。所以「imgsz=768」实际是「宽恒为 768、高按比例对齐 32」。
    """

    def __init__(self, imgsz: int = IMGSZ, stride: int = STRIDE) -> None:
        from ultralytics.data.augment import LetterBox

        self.lb = LetterBox((imgsz, imgsz), auto=True, scale_fill=False, stride=stride)

    def __call__(self, image: np.ndarray):
        """返回 (padded, ratio, (left, top))；ratio/pad 用于把框精确映射回原图。"""
        labels = {"img": image}
        params = self.lb.get_params(labels)
        padded = self.lb.apply_image(labels, params)["img"]
        return padded, params["ratio"], (params["left"], params["top"])


def to_tensor(padded: np.ndarray, device: str, half: bool):
    """BGR uint8 HWC -> (1,3,H,W) float，和 `BasePredictor.preprocess` 同序。"""
    import torch

    im = torch.from_numpy(np.ascontiguousarray(padded)).unsqueeze(0)
    im = im.to(device)
    im = im.permute(0, 3, 1, 2).contiguous()
    if im.shape[1] == 3:
        im = im.flip(1)  # BGR -> RGB
    im = (im.half() if half else im.float()).div_(255)
    return im


def _first_tensor(pred):
    if isinstance(pred, (list, tuple)):
        return pred[0]
    return pred


def postprocess(pred, ratio: tuple, pad: tuple, orig_shape, conf: float, iou: float) -> np.ndarray:
    """推理张量 -> (N,5) [x1,y1,x2,y2,conf]（原图像素）。NMS 与 predict 同参。"""
    # ultralytics 8.4 把 non_max_suppression 从 utils.ops 挪到了 utils.nms，
    # 旧版本仍在 ops 里；两个都试，免得换环境就报 ImportError。
    try:
        from ultralytics.utils.nms import non_max_suppression
    except ImportError:  # pragma: no cover - 旧版 ultralytics
        from ultralytics.utils.ops import non_max_suppression
    from ultralytics.utils.ops import scale_boxes

    det = non_max_suppression(_first_tensor(pred), conf_thres=conf, iou_thres=iou, max_det=MAX_DET)[0]
    if det is None or len(det) == 0:
        return np.zeros((0, 5), np.float32)
    # 不取整：predict 的 Results.boxes 也是未取整的浮点，取整会凭空造出 0.5 px 差异
    det[:, :4] = scale_boxes((IMGSZ, IMGSZ), det[:, :4], orig_shape, ratio_pad=(ratio, pad))
    out = np.hstack([det[:, :4].cpu().numpy(), det[:, 4:5].cpu().numpy()]).astype(np.float32)
    return out[out[:, 4].argsort()[::-1]]


# ---------------------------------------------------------------- 一致性


def compare_boxes(ref: np.ndarray, got: np.ndarray) -> dict:
    """框数 + 逐框偏差。按 conf 降序配对，同时给最近邻距离（顺序变了也不冤）。

    除了角点偏差，另给**框中心**偏差——目标点用的是框中心（D-031），
    角点差 1 px 时中心往往只差半个像素，用角点判据会低估或高估实际影响。
    """
    info = {"ref_n": int(len(ref)), "got_n": int(len(got)), "same_count": len(ref) == len(got)}
    if len(ref) == 0 or len(got) == 0:
        info.update(max_xy=0.0 if len(ref) == len(got) else None, max_conf=0.0, max_center=None)
        return info
    n = min(len(ref), len(got))
    d = np.abs(ref[:n, :4] - got[:n, :4])
    dc = np.abs(ref[:n, 4] - got[:n, 4])
    c_ref = np.stack([(ref[:n, 0] + ref[:n, 2]) / 2, (ref[:n, 1] + ref[:n, 3]) / 2], axis=1)
    c_got = np.stack([(got[:n, 0] + got[:n, 2]) / 2, (got[:n, 1] + got[:n, 3]) / 2], axis=1)
    dd = np.linalg.norm(c_ref - c_got, axis=1)
    # 最近邻：每个 ref 框到 got 框的最小角点距离（配对被排序打乱时更可信）
    nn = []
    for r in ref[:n]:
        nn.append(float(np.min(np.abs(got[:, :4] - r[:4]).max(axis=1))))
    info.update(max_xy=float(d.max()), mean_xy=float(d.mean()),
                max_conf=float(dc.max()), max_center=float(dd.max()), nn_max=float(max(nn)))
    return info


# ---------------------------------------------------------------- 三条路径


class Paths:
    def __init__(self, weights: Path, device: str, half: bool = False) -> None:
        import torch
        from ultralytics import YOLO

        self.torch = torch
        self.device = device
        self.half = half and device.startswith("cuda")
        self.model = YOLO(str(weights))
        self.net = self.model.model
        self.net.eval()
        self.net.to(device)
        if self.half:
            self.net.half()
            # ultralytics 的 predictor 读的是 model.fp16 这个属性来决定预处理用不用 half；
            # 只 half() 权重不设它，predict 仍会喂 float32 进来，每帧多一次 cast。
            try:
                self.net.fp16 = True
            except Exception:  # pragma: no cover - 老版本没有这个属性
                pass
        self.fp16 = next(self.net.parameters()).dtype == torch.float16
        self.ev0 = torch.cuda.Event(enable_timing=True) if device.startswith("cuda") else None
        self.ev1 = torch.cuda.Event(enable_timing=True) if device.startswith("cuda") else None
        self.lb = LetterBoxer()
        # 预热：首次推理含权重融合与 cuDNN autotune
        warm = np.zeros((480, 720, 3), np.uint8)
        self.model.predict(warm, imgsz=IMGSZ, device=device, verbose=False)
        x = to_tensor(self.lb(warm)[0], device, self.fp16)
        with torch.inference_mode():
            self.net(x)
        torch.cuda.synchronize() if device.startswith("cuda") else None

    # A：主链路实况
    def predict(self, image: np.ndarray) -> tuple[np.ndarray, float]:
        t0 = time.perf_counter()
        res = self.model.predict(image, imgsz=IMGSZ, conf=CONF, iou=IOU,
                                 device=self.device, verbose=False)[0]
        torch = self.torch
        if self.device.startswith("cuda"):
            torch.cuda.synchronize()
        dt = (time.perf_counter() - t0) * 1000.0
        b = res.boxes
        if b is None or len(b) == 0:
            return np.zeros((0, 5), np.float32), dt
        out = np.hstack([b.xyxy.cpu().numpy(), b.conf.cpu().numpy()[:, None]]).astype(np.float32)
        return out, dt

    def _pre(self, image: np.ndarray):
        padded, ratio, pad = self.lb(image)
        return to_tensor(padded, self.device, self.fp16), ratio, pad

    def eager_forward(self, image: np.ndarray) -> dict:
        """返回端到端墙钟、forward 墙钟、forward 的 GPU 独占时间。

        口径对齐 graph 路径：`fwd_wall` 只从「预处理结束」算到「forward 结束」，
        不含 letterbox/tensor 转换——否则两条路径的 forward 时间不可比
        （graph 路径的 pre 被单独记在 `copy` 里）。
        """
        torch = self.torch
        t0 = time.perf_counter()
        x, ratio, pad = self._pre(image)
        t1 = time.perf_counter()
        with torch.inference_mode():
            if self.device.startswith("cuda"):
                self.ev0.record()
            pred = self.net(x)
            t_launch = time.perf_counter()   # CPU 把所有 kernel 提交完的时刻（未 sync）
            if self.device.startswith("cuda"):
                self.ev1.record()
                torch.cuda.synchronize()
                fwd_gpu = self.ev0.elapsed_time(self.ev1)
            else:
                fwd_gpu = 0.0
        t2 = time.perf_counter()
        boxes = postprocess(pred, ratio, pad, image.shape[:2], CONF, IOU)
        t3 = time.perf_counter()
        return {"boxes": boxes, "full": (t3 - t0) * 1000.0,
                "fwd_wall": (t2 - t1) * 1000.0, "fwd_gpu": fwd_gpu,
                "launch": (t_launch - t1) * 1000.0, "copy": (t1 - t0) * 1000.0}

    def build_graph(self, shape_hw: tuple[int, int]):
        """按实际 letterbox 形状捕获 forward；NMS 绝不进图。

        `shape_hw` 是 **padding 之后**的 (H, W)。auto=True 是「最小矩形」，
        750×500 的帧给它就是 512×768，不是 768×768——形状取错图会捕获失败或者
        悄悄地跑错数据。
        """
        torch = self.torch
        if not self.device.startswith("cuda"):
            raise SystemExit("CUDA Graph 需要 cuda 设备")
        h, w = shape_hw
        self.graph_shape = (h, w)
        self.static_in = torch.zeros(1, 3, h, w, device=self.device,
                                     dtype=torch.float16 if self.fp16 else torch.float32)
        side = torch.cuda.Stream()
        side.wait_stream(torch.cuda.current_stream())
        with torch.cuda.stream(side), torch.inference_mode():
            for _ in range(3):
                self.net(self.static_in)
        torch.cuda.current_stream().wait_stream(side)
        torch.cuda.synchronize()
        t0 = time.perf_counter()
        self.graph = torch.cuda.CUDAGraph()
        with torch.inference_mode():
            with torch.cuda.graph(self.graph):
                self.static_out = self.net(self.static_in)
        torch.cuda.synchronize()
        self.capture_ms = (time.perf_counter() - t0) * 1000.0
        self.graph_out_is_tuple = isinstance(self.static_out, (list, tuple))
        return self

    def graph_forward(self, image: np.ndarray) -> dict:
        torch = self.torch
        t0 = time.perf_counter()
        x, ratio, pad = self._pre(image)
        if tuple(x.shape[2:]) != self.graph_shape:
            raise RuntimeError(f"帧形状 {tuple(x.shape[2:])} 与图的 {self.graph_shape} 不一致，"
                               "CUDA Graph 绑定形状，换 arena 必须重捕")
        self.static_in.copy_(x)
        t2 = time.perf_counter()          # copy 并入「非 forward」开销
        self.ev0.record()
        self.graph.replay()
        t_launch = time.perf_counter()
        self.ev1.record()
        torch.cuda.synchronize()
        fwd_gpu = self.ev0.elapsed_time(self.ev1)
        t3 = time.perf_counter()
        boxes = postprocess(self.static_out, ratio, pad, image.shape[:2], CONF, IOU)
        t4 = time.perf_counter()
        return {"boxes": boxes, "full": (t4 - t0) * 1000.0,
                "fwd_wall": (t3 - t2) * 1000.0, "fwd_gpu": fwd_gpu,
                "launch": (t_launch - t2) * 1000.0, "copy": (t2 - t0) * 1000.0}


# ---------------------------------------------------------------- 模拟游戏占 GPU


class GpuLoad:
    """在后台持续吃 SM 与显存，近似「游戏在跑」时我们抢不到 GPU 的样子。

    用大矩阵乘而不是 sleep 轮询：游戏的代价主要来自 SM 占用与显存带宽，
    单纯 sleep 不会让 kernel 排队，也就测不出真实的争用。
    """

    def __init__(self, mem_mb: int = 320, size: int = 2048, duty: float = 0.85) -> None:
        self.mem_mb = mem_mb
        self.size = size
        self.duty = duty
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._keep: list = []

    def _run(self) -> None:
        import torch

        a = torch.randn(self.size, self.size, device="cuda", dtype=torch.float16)
        b = torch.randn(self.size, self.size, device="cuda", dtype=torch.float16)
        while not self._stop.is_set():
            torch.matmul(a, b)
            if self.duty < 1.0:
                time.sleep(0.0015 * (1.0 / max(0.05, self.duty) - 1.0))
        del a, b

    def start(self) -> "GpuLoad":
        import torch

        if self.mem_mb > 0:
            blocks = max(1, self.mem_mb // 64)
            self._keep = [torch.empty(64 * 1024 * 1024, device="cuda", dtype=torch.uint8)
                          for _ in range(blocks)]
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        time.sleep(0.3)
        return self

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=3.0)
        self._keep = []


# ---------------------------------------------------------------- 统计


def summarise(ts: list[float]) -> dict:
    if not ts:
        return {}
    s = sorted(ts)
    return {"n": len(s), "mean": round(st.fmean(s), 2), "p50": round(st.median(s), 2),
            "p10": round(s[int(0.10 * (len(s) - 1))], 2),
            "p90": round(s[int(0.90 * (len(s) - 1))], 2)}


def run_block(paths: Paths, frames: list[np.ndarray], warm: int = 5) -> dict:
    """在一个「GPU 状态」下跑完三条路径，返回耗时与一致性。"""
    for f in frames[:warm]:
        paths.predict(f)
        paths.eager_forward(f)
        paths.graph_forward(f)

    t_pred = []
    t_eager_full, t_eager_wall, t_eager_gpu, t_eager_launch = [], [], [], []
    t_graph_full, t_graph_wall, t_graph_gpu, t_graph_launch, t_copy = [], [], [], [], []
    ref_boxes, eager_boxes, graph_boxes = [], [], []
    for f in frames:
        b, dt = paths.predict(f)
        ref_boxes.append(b)
        t_pred.append(dt)

        r = paths.eager_forward(f)
        eager_boxes.append(r["boxes"])
        t_eager_full.append(r["full"])
        t_eager_wall.append(r["fwd_wall"])
        t_eager_gpu.append(r["fwd_gpu"])
        t_eager_launch.append(r["launch"])

        r = paths.graph_forward(f)
        graph_boxes.append(r["boxes"])
        t_graph_full.append(r["full"])
        t_graph_wall.append(r["fwd_wall"])
        t_graph_gpu.append(r["fwd_gpu"])
        t_graph_launch.append(r["launch"])
        t_copy.append(r["copy"])

    return {
        "predict_full": summarise(t_pred),
        "eager_full": summarise(t_eager_full),
        "eager_fwd_wall": summarise(t_eager_wall),
        "eager_fwd_gpu": summarise(t_eager_gpu),
        "eager_launch": summarise(t_eager_launch),
        "graph_full": summarise(t_graph_full),
        "graph_fwd_wall": summarise(t_graph_wall),
        "graph_fwd_gpu": summarise(t_graph_gpu),
        "graph_launch": summarise(t_graph_launch),
        "graph_copy": summarise(t_copy),
        "consistency": {
            "eager_vs_predict": [compare_boxes(r, g) for r, g in zip(ref_boxes, eager_boxes)],
            "graph_vs_eager": [compare_boxes(r, g) for r, g in zip(eager_boxes, graph_boxes)],
        },
    }


def judge(block: dict) -> dict:
    """把一批一致性结果压成「是否满足 ≥4 ms 且一致」的判据。"""
    cons = block["consistency"]
    out = {}
    for name, rows in cons.items():
        ok_count = all(r["same_count"] for r in rows)
        xy = [r["max_xy"] for r in rows if r.get("max_xy") is not None]
        nn = [r["nn_max"] for r in rows if r.get("nn_max") is not None]
        ce = [r["max_center"] for r in rows if r.get("max_center") is not None]
        out[name] = {
            "frames": len(rows),
            "same_count_frames": sum(1 for r in rows if r["same_count"]),
            "max_xy_px": round(max(xy), 4) if xy else 0.0,
            "max_nn_px": round(max(nn), 4) if nn else 0.0,
            "max_center_px": round(max(ce), 4) if ce else 0.0,
            "all_same_count": ok_count,
        }
    save_full = block["eager_full"]["p50"] - block["graph_full"]["p50"]
    save_wall = block["eager_fwd_wall"]["p50"] - block["graph_fwd_wall"]["p50"]
    save_gpu = block["eager_fwd_gpu"]["p50"] - block["graph_fwd_gpu"]["p50"]
    out["saving_p50_ms"] = {"full": round(save_full, 2), "forward_wall": round(save_wall, 2),
                            "forward_gpu": round(save_gpu, 2)}
    out["meets_4ms"] = bool(save_full >= 4.0)
    out["consistent"] = bool(out["graph_vs_eager"]["all_same_count"]
                            and out["graph_vs_eager"]["max_xy_px"] <= 0.1)
    return out


# ---------------------------------------------------------------- main


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="YOLO forward 的 CUDA Graph 收益与一致性测量（不改主链路）")
    ap.add_argument("--video", default=str(DEFAULT_VIDEO), help="帧源视频")
    ap.add_argument("--weights", default=str(DEFAULT_WEIGHTS))
    ap.add_argument("--frames", type=int, default=40, help="用多少帧")
    ap.add_argument("--device", default="cuda:0")
    ap.add_argument("--half", action="store_true", help="模型转 fp16（与 LIE_YOLO_HALF=1 同义）")
    ap.add_argument("--load", action="store_true", help="加一段 GPU 负载，模拟游戏在跑")
    ap.add_argument("--load-mem-mb", type=int, default=320)
    ap.add_argument("--load-size", type=int, default=1024, help="负载矩阵边长（越大越猛）")
    ap.add_argument("--load-duty", type=float, default=0.45, help="负载占空比 0~1")
    ap.add_argument("--json", default="", help="把结果写到这个路径")
    args = ap.parse_args(argv)

    import torch

    if not torch.cuda.is_available():
        print("没有可用的 CUDA 设备，CUDA Graph 测不了。")
        return 2
    print(f"GPU: {torch.cuda.get_device_name(0)}  torch {torch.__version__}")
    frames = load_frames(Path(args.video), args.frames)
    print(f"帧源: {Path(args.video).name}  取 {len(frames)} 帧  尺寸 {frames[0].shape[1]}x{frames[0].shape[0]}")

    paths = Paths(Path(args.weights), args.device, half=args.half)
    print(f"权重: {Path(args.weights).name}  fp16={paths.fp16}  imgsz={IMGSZ}")

    # auto=True 是最小矩形填充：先量准真实输入形状，再按它建静态张量。
    shapes = {tuple(paths.lb(f)[0].shape[:2]) for f in frames}
    if len(shapes) > 1:
        keep = tuple(paths.lb(frames[0])[0].shape[:2])
        dropped = sum(1 for f in frames if tuple(paths.lb(f)[0].shape[:2]) != keep)
        print(f"⚠ 帧形状不一致 {sorted(shapes)}，只用 {keep[1]}×{keep[0]} 的帧（丢弃 {dropped} 帧）")
        frames = [f for f in frames if tuple(paths.lb(f)[0].shape[:2]) == keep]
    pad_hw = tuple(paths.lb(frames[0])[0].shape[:2])
    paths.build_graph(pad_hw)
    print(f"模型输入: 1×3×{pad_hw[0]}×{pad_hw[1]}（letterbox 后，最小矩形）"
          f"  捕获耗时 {paths.capture_ms:.0f} ms  图输出 tuple={paths.graph_out_is_tuple}")

    report: dict = {"gpu": torch.cuda.get_device_name(0), "torch": torch.__version__,
                    "video": Path(args.video).name, "frames": len(frames),
                    "frame_shape": list(frames[0].shape), "input_shape": list(pad_hw),
                    "imgsz": IMGSZ, "capture_ms": round(paths.capture_ms, 1),
                    "fp16": bool(paths.fp16), "vram_mb": round(
                        torch.cuda.max_memory_allocated() / 2 ** 20, 1)}

    print("\n== 空载 ==")
    idle = run_block(paths, frames)
    report["idle"] = idle
    report["idle_judge"] = judge(idle)
    _print_block("空载", idle, report["idle_judge"])

    if args.load:
        print(f"\n== 加 GPU 负载（{args.load_mem_mb} MB 常驻 + {args.load_size}² fp16 矩阵乘"
              f"、占空比 {args.load_duty:.2f}）==")
        load = GpuLoad(mem_mb=args.load_mem_mb, size=args.load_size, duty=args.load_duty).start()
        try:
            loaded = run_block(paths, frames)
        finally:
            load.stop()
            torch.cuda.empty_cache()
        report["loaded"] = loaded
        report["loaded_judge"] = judge(loaded)
        _print_block("负载", loaded, report["loaded_judge"])

    if args.json:
        out = Path(args.json)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"\n结果已写入 {out}")

    j = report["idle_judge"]
    print("\n== 结论 ==")
    print(f"  forward（GPU 独占）：eager {idle['eager_fwd_gpu']['p50']:.2f} → "
          f"graph {idle['graph_fwd_gpu']['p50']:.2f} ms（省 {j['saving_p50_ms']['forward_gpu']:.2f}）")
    print(f"  forward（墙钟含 launch）：eager {idle['eager_fwd_wall']['p50']:.2f} → "
          f"graph {idle['graph_fwd_wall']['p50']:.2f} ms（省 {j['saving_p50_ms']['forward_wall']:.2f}）")
    print(f"  端到端：             eager {idle['eager_full']['p50']:.2f} → "
          f"graph {idle['graph_full']['p50']:.2f} ms（省 {j['saving_p50_ms']['full']:.2f}）")
    print(f"  一致性：   框数全同={j['graph_vs_eager']['all_same_count']}"
          f"  最大坐标偏差 {j['graph_vs_eager']['max_xy_px']:.4f} px")
    print(f"  是否达到「真省 ≥4 ms」：{'是' if j['meets_4ms'] else '否'}")
    return 0


def _print_block(name: str, block: dict, j: dict) -> None:
    rows = [("predict（主链路）", block["predict_full"]),
            ("eager 端到端", block["eager_full"]),
            ("eager forward 墙钟", block["eager_fwd_wall"]),
            ("eager forward GPU", block["eager_fwd_gpu"]),
            ("eager CPU launch", block["eager_launch"]),
            ("graph 端到端", block["graph_full"]),
            ("graph forward 墙钟", block["graph_fwd_wall"]),
            ("graph forward GPU", block["graph_fwd_gpu"]),
            ("graph CPU launch", block["graph_launch"]),
            ("graph 预处理+拷贝", block["graph_copy"])]
    print(f"{'路径':<22}{'mean':>9}{'p50':>9}{'p10':>9}{'p90':>9}")
    for label, s in rows:
        if not s:
            continue
        print(f"{label:<22}{s['mean']:>9.2f}{s['p50']:>9.2f}{s['p10']:>9.2f}{s['p90']:>9.2f}")
    for k, v in j.items():
        if k in ("saving_p50_ms", "meets_4ms", "consistent"):
            continue
        print(f"  {k}: 框数全同 {v['same_count_frames']}/{v['frames']}  "
              f"max|Δxy| {v['max_xy_px']:.4f} px  max|Δ中心| {v['max_center_px']:.4f} px  "
              f"max 最近邻 {v['max_nn_px']:.4f} px")


if __name__ == "__main__":
    sys.path.insert(0, str(ROOT))
    raise SystemExit(main())
