"""FP16 + CUDA Graph 组合加速：只把 YOLO 的 ``forward`` 放进图，letterbox 与 NMS 留在图外。

为什么只有「off / combo」两档（D-038 实测）：
- fp32 下 Graph 只省 0.5–0.9 ms——launch 9.1 ms 与 GPU 10.6 ms 几乎完全重叠，没有可省的部分；
- fp16 单独开是**负优化**（launch 13.3 ms > GPU 5.6 ms，CPU 成瓶颈，比 fp32 还慢约 2.9 ms）；
- 只有 fp16 + Graph 把 forward 从 14.4 ms 压到 10.8 ms，端到端省 6.5–7.0 ms。
所以本模块不提供「fp16 eager」这一档：`LIE_YOLO_HALF=1` 会直接升级成 combo。

为什么不用 `model.predict`：`BasePredictor.setup_model` 每帧 `deepcopy(model)`，
图绑定的权重指针无法跨帧复用（会读到已释放的内存）。因此 combo 路径自己复刻
`predict` 的预处理/后处理——与 `tools/bench_yolo_cudagraph.py` 同一实现口径，
D-038 实测 eager vs predict 的框位差 0.0001 px、框数 40/40 相同。

精度（D-039）：框中心典型 0.09 px、无系统偏移、无尺度误差、框数 320/320 相同，
对 2.7 px 的目标点噪声预算只加 0.2%。
"""
from __future__ import annotations

import time
from dataclasses import dataclass

import numpy as np

MODE_OFF = "fp32-eager"
MODE_COMBO = "fp16-graph"

# `imgsz` 是「长边目标尺寸」，rect=True 下 auto LetterBox 只做最小矩形填充：
# 750×500 → 512×768、646×432 → 544×768。图必须按实际形状绑定。
STRIDE = 32
MAX_DET = 300


# ------------------------------------------------------------------ 开关解析


def parse_flag(value) -> bool | None:
    """环境变量三态：None=没写 / True=开 / False=显式关。"""
    if value is None:
        return None
    text = str(value).strip().lower()
    if text in ("1", "true", "yes", "on"):
        return True
    if text in ("0", "false", "no", "off"):
        return False
    return None


@dataclass(frozen=True)
class InferenceMode:
    mode: str
    half: bool
    graph: bool
    source: str
    note: str = ""

    @property
    def combo(self) -> bool:
        return self.mode == MODE_COMBO


def resolve_mode(env) -> InferenceMode:
    """把两个环境变量收敛成唯一的两种可用状态。

    - `LIE_YOLO_GRAPH=1` → combo（同时强制半精度）；
    - `LIE_YOLO_HALF=1` 且没写 GRAPH → 同样升到 combo（单独半精度是负优化）；
    - `LIE_YOLO_GRAPH=0` → 显式回 fp32，即使写了 HALF=1 也不再跑半精度；
    - 两个都没写 → fp32（默认，与历史行为完全一致）。
    """
    graph = parse_flag(env.get("LIE_YOLO_GRAPH"))
    half = parse_flag(env.get("LIE_YOLO_HALF")) is True
    if graph is True:
        return InferenceMode(MODE_COMBO, True, True, "LIE_YOLO_GRAPH=1")
    if graph is False:
        note = "LIE_YOLO_GRAPH=0 显式回 fp32，已忽略 LIE_YOLO_HALF=1" if half else ""
        return InferenceMode(MODE_OFF, False, False, "LIE_YOLO_GRAPH=0", note)
    if half:
        return InferenceMode(MODE_COMBO, True, True, "LIE_YOLO_HALF=1",
                             "单独半精度是负优化（D-038），已自动升级为 fp16+Graph 组合")
    return InferenceMode(MODE_OFF, False, False, "default")


# ------------------------------------------------------------------ 形状绑定策略


class GraphPolicy:
    """决定「这个形状要不要捕图 / 什么时候放弃」。纯计数逻辑，不依赖 torch。

    `stable_hits=2`：形状要连续出现两次才捕。`local_model` 校验会先拿 96×96 的
    合成图跑一次 `detect`，那会得到 768×768 的绑定；只出现一次就不捕，省一次
    15 ms 的构图和一份显存池。
    `max_captures=4`：切窗口/换分辨率可能反复变形状，超过预算就放弃（回 fp32），
    避免每帧都在构图。
    """

    def __init__(self, stable_hits: int = 2, max_captures: int = 4) -> None:
        self.stable_hits = max(1, int(stable_hits))
        self.max_captures = max(1, int(max_captures))
        self._last: tuple | None = None
        self._hits = 0
        self.attempts = 0
        self.exhausted = False

    def offer(self, shape, dtype) -> bool:
        key = (tuple(int(v) for v in shape), str(dtype))
        if key == self._last:
            self._hits += 1
        else:
            self._last, self._hits = key, 1
        if self._hits < self.stable_hits:
            return False
        if self.attempts >= self.max_captures:
            self.exhausted = True
            return False
        self.attempts += 1
        return True

    def reset(self) -> None:
        self._last, self._hits = None, 0


# ------------------------------------------------------------------ CUDA Graph


class _TorchGraphRunner:
    """一次捕获的产物：静态输入、静态输出、图对象。"""

    def __init__(self, graph, static_in, static_out, torch) -> None:
        self.graph = graph
        self.static_in = static_in
        self.static_out = static_out
        self.torch = torch

    def run(self, x):
        if tuple(x.shape) != tuple(self.static_in.shape) or x.dtype != self.static_in.dtype:
            raise RuntimeError(f"输入 {tuple(x.shape)}/{x.dtype} 与图的 "
                               f"{tuple(self.static_in.shape)}/{self.static_in.dtype} 不一致")
        self.static_in.copy_(x)
        self.graph.replay()
        return self.static_out


class TorchGraphBackend:
    """真实后端：warmup 3 次 → 侧流捕获 → replay。"""

    def __init__(self, net, device: str, warmup: int = 3) -> None:
        import torch

        self.torch = torch
        self.net = net
        self.device = device
        self.warmup = max(0, int(warmup))
        self._orig_forward = net.forward

    def accepts(self, x) -> bool:
        torch = self.torch
        if not isinstance(x, torch.Tensor):
            return False
        if getattr(getattr(x, "device", None), "type", "") != "cuda":
            return False
        if x.dim() != 4 or x.shape[0] != 1 or x.shape[1] != 3:
            return False
        return not torch.is_grad_enabled()

    def capture(self, shape, dtype):
        torch = self.torch
        h, w = int(shape[0]), int(shape[1])
        static_in = torch.zeros((1, 3, h, w), device=self.device, dtype=dtype)
        side = torch.cuda.Stream()
        side.wait_stream(torch.cuda.current_stream())
        with torch.cuda.stream(side), torch.inference_mode():
            for _ in range(self.warmup):
                self._orig_forward(static_in)
        torch.cuda.current_stream().wait_stream(side)
        torch.cuda.synchronize()
        graph = torch.cuda.CUDAGraph()
        with torch.inference_mode(), torch.cuda.graph(graph):
            static_out = self._orig_forward(static_in)
        torch.cuda.synchronize()
        return _TorchGraphRunner(graph, static_in, static_out, torch)


class CudaGraphForward:
    """可调用对象：形状命中就 replay，其余情况一律退回 eager。

    构造后不会自己捕图——第一帧先走 eager，同形状第二帧才捕（见 `GraphPolicy`）。
    任何异常都只影响当前帧（这一帧仍用 eager 出正确结果），并通过 `on_fail`
    让检测器在下一帧重建 fp32 模型。
    """

    def __init__(self, net, device: str, *, backend=None, policy: GraphPolicy | None = None,
                 on_fail=None) -> None:
        self.net = net
        self.device = device
        self._backend = backend if backend is not None else TorchGraphBackend(net, device)
        self._policy = policy or GraphPolicy()
        self._on_fail = on_fail
        self._runner = None
        self._shape: tuple | None = None
        self._dtype = None
        self._armed = True
        self.captures = 0
        self.fallbacks = 0
        self.capture_ms = 0.0
        self.error = ""

    # --- 对外
    @property
    def armed(self) -> bool:
        return self._armed

    @property
    def bound_shape(self) -> tuple | None:
        return self._shape

    def __call__(self, x):
        if not self._armed or not self._backend.accepts(x):
            return self._eager(x)
        shape = tuple(int(v) for v in x.shape[2:])
        dtype = x.dtype
        if self._runner is not None and shape == self._shape and dtype == self._dtype:
            return self._replay(x)
        if not self._policy.offer(shape, dtype):
            # 只出现一次的异形**不能**拆掉已绑定的图：`local_model` 的 96×96 校验探针
            # 就是这种「路过」的形状。以前无条件释放，等于把预热捕好的图白扔，
            # 真实形状还得重新攒 2 帧（第二帧又要 50 ms 构图）。
            if self._policy.exhausted:
                self._disarm(f"捕图次数超过预算（形状反复变化），bound={self._shape}")
            return self._eager(x)
        if self._runner is not None:
            # 确认要改绑了才释放旧图（换 arena）
            self._release()
        try:
            started = time.perf_counter()
            runner = self._backend.capture(shape, dtype)
            self.capture_ms = (time.perf_counter() - started) * 1000.0
        except Exception as exc:  # 构图/预热失败：本帧仍用 eager
            self._disarm(f"构图失败: {type(exc).__name__}: {exc}")
            return self._eager(x)
        self._runner, self._shape, self._dtype = runner, shape, dtype
        self.captures += 1
        return self._replay(x)

    def status(self) -> dict:
        return {
            "mode": MODE_COMBO if self._armed else "fp32-eager(fallback)",
            "armed": bool(self._armed),
            "shape": list(self._shape) if self._shape else None,
            "captures": int(self.captures),
            "capture_ms": round(float(self.capture_ms), 2),
            "fallbacks": int(self.fallbacks),
            "error": self.error or None,
        }

    # --- 内部
    def _eager(self, x):
        """eager 前向，但**不许它改掉 head 的 anchors**（D-048）。

        `Detect.forward` 里 `if self.shape != shape: self.anchors, self.strides =
        make_anchors(...)` —— anchors 是普通属性，形状一变就换地址，旧 tensor 被
        allocator 回收。而 CUDA Graph 把「读旧 anchors 地址」捕获成了固定 kernel，
        于是 replay 读到的是被复用/清零的内存，`dist2bbox` 输出**精确为 0**：
        框全塌到 (0,0)，类别分支不受影响（它不用 anchors）。

        触发者就是 `tools/local_model.py` 的 96×96 校验探针：它和主跟踪器共享同一份
        半精度模型实例，跑完一次异形 eager 就把图上锚定的 anchors 地址废掉了。现场
        表现为「开局第 1 帧好、第 2 帧起 `n≈130 usable=0 box_absmax=0`」，且离线重放
        同一张图永远正常（离线没有异形 forward）。
        """
        head = None
        layers = getattr(self.net, "model", None)
        if layers is not None and hasattr(layers, "__getitem__"):
            try:
                candidate = layers[-1]
            except Exception:
                candidate = None
            if candidate is not None and hasattr(candidate, "anchors"):
                head = candidate
        if head is None:
            return self.net.forward(x)
        saved = (head.anchors, getattr(head, "strides", None), getattr(head, "shape", None))
        try:
            return self.net.forward(x)
        finally:
            head.anchors, head.strides, head.shape = saved

    def _replay(self, x):
        try:
            return self._runner.run(x)
        except Exception as exc:
            self._disarm(f"replay 失败: {type(exc).__name__}: {exc}")
            return self._eager(x)

    def _release(self) -> None:
        self._runner = None
        self._shape = None
        self._dtype = None
        self._policy.reset()

    def _disarm(self, reason: str) -> None:
        if not self._armed:
            return
        self._armed = False
        self.fallbacks += 1
        self.error = reason
        self._release()
        if self._on_fail is not None:
            try:
                self._on_fail(reason)
            except Exception:  # 回调失败不能影响出框
                pass


# ------------------------------------------------------------------ 预处理/后处理


class LetterBoxer:
    """复刻 `BasePredictor.pre_transform` 的 LetterBox（rect=True + auto=True）。"""

    def __init__(self, imgsz: int = 768, stride: int = STRIDE) -> None:
        from ultralytics.data.augment import LetterBox

        self.imgsz = int(imgsz)
        self.lb = LetterBox((self.imgsz, self.imgsz), auto=True, scale_fill=False, stride=stride)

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
    return (im.half() if half else im.float()).div_(255)


def first_tensor(pred):
    if isinstance(pred, (list, tuple)):
        return pred[0]
    return pred


def postprocess(pred, ratio, pad, orig_shape, conf: float, iou: float,
                imgsz: int = 768, max_det: int = MAX_DET) -> np.ndarray:
    """推理张量 -> (N,5) [x1,y1,x2,y2,conf]（原图像素），NMS 与 predict 同参。"""
    try:
        from ultralytics.utils.nms import non_max_suppression
    except ImportError:  # pragma: no cover - 旧版 ultralytics
        from ultralytics.utils.ops import non_max_suppression
    from ultralytics.utils.ops import scale_boxes

    det = non_max_suppression(first_tensor(pred), conf_thres=conf, iou_thres=iou, max_det=max_det)[0]
    if det is None or len(det) == 0:
        return np.zeros((0, 5), np.float32)
    # 不取整：predict 的 Results.boxes 也是未取整的浮点，取整会凭空造出 0.5 px 差异
    det[:, :4] = scale_boxes((imgsz, imgsz), det[:, :4], orig_shape, ratio_pad=(ratio, pad))
    out = np.hstack([det[:, :4].cpu().numpy(), det[:, 4:5].cpu().numpy()]).astype(np.float32)
    return out[out[:, 4].argsort()[::-1]]
