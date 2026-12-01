"""YOLO 候选框 + 背景运动残差的测谎仪目标跟踪器。

YOLO 检出石盘内所有图形（真目标和背景上的浮雕诱饵）。诱饵画在背景纹理上，随背景整体平移；
真目标独立运动。相位相关配准相邻两帧后，诱饵框内几乎没有残差，真目标框内残差显著，
再结合目标轨迹的连续性完成选择。闪白帧、无图形的空白帧和背景跳切期间按速度外推。

接口与 CausalShapeTracker 一致：update(frame, timestamp) -> TrackResult。
初始的石盘区域与白色目标位置沿用 baseline 的 Stage 1 捕获逻辑。
"""

from __future__ import annotations

import json
import math
import os
import threading
import time
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import cv2
import numpy as np

from .baseline_tracker import CausalShapeTracker as BaselineTracker, TrackerConfig, TrackResult
from .phase_registration import PhaseRegistration
from .yolo_graph import (MODE_COMBO, MODE_OFF, CudaGraphForward, LetterBoxer,
                         first_tensor, postprocess, resolve_mode, to_tensor)

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_WEIGHTS = ROOT / "models" / "lie_yolo11s.pt"

# 逐阶段耗时开关：只在排查「infer_ms 花在哪」时打开（LIE_TRACK_PROFILE=1）。
# 关闭时每帧只多一次模块级布尔判断，不进热路径。
PROFILE_STAGES = os.environ.get("LIE_TRACK_PROFILE", "") == "1"

# 本线程 CPU 时间用 QueryThreadCycleTime（TSC 周期）而不是 time.thread_time：
# 本机（Py3.12/Win11）thread_time 的粒度是 15.625 ms 一个调度 tick，
# 20–50 ms 的帧被量化成 0 / 15.6 / 31.2 三档，完全没有分辨力（D-025 实测）。
_CYCLES_PER_S = 0.0
_QTC = None


def _thread_cycles() -> int:
    global _QTC
    if _QTC is None:
        try:
            import ctypes
            import ctypes.wintypes as wt
            fn = ctypes.windll.kernel32.QueryThreadCycleTime
            fn.argtypes = [wt.HANDLE, ctypes.POINTER(ctypes.c_ulonglong)]
            fn.restype = ctypes.c_int
            _QTC = (fn, ctypes)
        except Exception:  # pragma: no cover - 非 Windows
            _QTC = (False, None)
    fn, ctypes = _QTC
    if not fn:
        return -1
    value = ctypes.c_ulonglong()
    if not fn(ctypes.c_void_p(-2), ctypes.byref(value)):  # (HANDLE)-2 = 当前线程
        return -1
    return value.value


def _thread_cpu_s() -> float:
    """本线程累计 CPU 秒（TSC 周期换算）；拿不到时退回 thread_time。"""
    global _CYCLES_PER_S
    cycles = _thread_cycles()
    if cycles < 0:
        try:
            return time.thread_time()
        except AttributeError:  # pragma: no cover
            return time.process_time()
    if _CYCLES_PER_S <= 0.0:
        # 首次调用标定一次 TSC 频率（约 4 ms 忙等，仅 profile 时发生）
        c0, w0 = _thread_cycles(), time.perf_counter()
        while time.perf_counter() - w0 < 0.004:
            pass
        _CYCLES_PER_S = max(1.0, (_thread_cycles() - c0) / max(1e-6, time.perf_counter() - w0))
    return cycles / _CYCLES_PER_S


if PROFILE_STAGES:  # pragma: no cover - 只在排查时执行，把标定挪到 import 期
    _thread_cpu_s()

@lru_cache(maxsize=1)
def half_predict_kwargs() -> dict:
    """半精度 predict 的等价参数：新版用 quantize=16，旧版只有 half=True。

    ultralytics 8.4 起 `half` 已弃用且每帧打一条 WARNING（30 fps 会刷屏），
    但旧版没有 `quantize`。按 DEFAULT_CFG 里的键探测，只探一次。
    """
    try:
        from ultralytics.cfg import DEFAULT_CFG_DICT

        if "quantize" in DEFAULT_CFG_DICT:
            return {"quantize": 16}
    except Exception:  # pragma: no cover - 旧版没有这个符号
        pass
    return {"half": True}


# 相位相关峰值低于此值视为背景跳切，此帧不使用残差判据
MIN_SHIFT_RESPONSE = 0.3
# 配准残差中低于此灰度差的部分视为纹理插值与压缩噪声
RESIDUAL_FLOOR = 15.0
# 整块石盘的平均灰度差低于此值视为重复帧
DUPLICATE_DIFF = 0.25
# 对话框标题栏与底部说明栏相对捕获时的平均灰度差超过此值视为对话框已关闭
CHROME_CHANGED = 20.0
# 石盘内持续这么久没有任何图形，视为小游戏已结束
MAX_EMPTY_SEC = 2.5
# 配准使用的最大宽度，宽于此的石盘先缩小
REGISTER_MAX_WIDTH = 1100
# 残差参考帧至少早于当前帧这么久，使残差强度与采集帧率无关
RESIDUAL_MIN_DT = 0.028
# 检出框「全都不堪用」（NaN / 退化 / 全在 arena 外）持续这么久，说明检测输出坏了，
# 而不是「没东西可检」：走重捕获自愈（D-045）。
MAX_UNUSABLE_SEC = 1.5
# 同样的判定至少要有这么多帧，避免一帧抖动就翻脸
MIN_UNUSABLE_FRAMES = 15
# 审计判死时把「肇事帧」落盘的目录（可用环境变量覆盖）与单进程导出上限。
# 一张 635×423 的 PNG 约 200 KB，一份 JSON 不到 1 KB；只在出故障的那一两帧写。
DIAG_DIR = os.environ.get("LIE_YOLO_DIAG_DIR") or str(ROOT / "outputs" / "diag")
DIAG_MAX_DUMPS = 5


def usable_dets(dets, height: int, width: int) -> int:
    """可用的检出框数量：坐标有限、边长 ≥ 1 px、且与 arena 有交集。

    为什么要有这个函数（D-045，22:49 局）：`len(dets) > 0` 并不等于「这一帧看到了
    东西」。那局每一帧都返回 **134 个** 坐标非有限 / 退化的框，于是
    `_last_dets_t` 被一路刷新、`_empty_timeout` 永远不触发，跟踪器就卡在 COAST
    里出不来（14 秒 0 个可用候选，鼠标不动）。判「有没有信息」必须判**可用性**。
    """
    if dets is None or len(dets) == 0:
        return 0
    b = np.asarray(dets, np.float32)
    if b.ndim != 2 or b.shape[1] < 4:
        return 0
    b = b[:, :4]
    ok = np.isfinite(b).all(axis=1)
    size_w = b[:, 2] - b[:, 0]
    size_h = b[:, 3] - b[:, 1]
    ok &= (size_w >= 1.0) & (size_h >= 1.0)
    ok &= (b[:, 2] >= 0.0) & (b[:, 3] >= 0.0) & (b[:, 0] <= width) & (b[:, 1] <= height)
    return int(ok.sum())


def _pred_stats(pred) -> dict:
    """原始输出张量（1, 4+nc, N）的极值统计，只在故障取证时调用（会同步一次）。

    目的：区分「框分支输出全 0」「类别分支爆表」「整块 NaN」这几种完全不同的坏法。
    """
    out: dict = {"pred_dtype": str(pred.dtype), "pred_shape": [int(v) for v in pred.shape]}
    t = pred
    if t.dim() == 3:
        t = t[0]
    boxes, cls = t[:4], t[4:]
    out["box_absmax"] = round(float(boxes.abs().max()), 3)
    out["box_min"] = round(float(boxes.min()), 3)
    out["box_max"] = round(float(boxes.max()), 3)
    out["box_zero_frac"] = round(float((boxes == 0).float().mean()), 3)
    out["cls_max"] = round(float(cls.max()), 4)
    out["n_nan"] = int((~t.isfinite()).sum())
    return out


@dataclass(frozen=True)
class YoloConfig:
    weights: str = ""
    device: str = ""
    imgsz: int = 0
    conf: float = 0.15
    iou: float = 0.6
    threads: int = 0
    half: bool = False
    # 组合加速开关：只有「半精度 + CUDA Graph」一种可用组合（D-038/D-039）。
    # 单独开 graph 会自动带上半精度；单独开 half 也会升级成组合。
    graph: bool = False

    @classmethod
    def from_env(cls) -> "YoloConfig":
        env = os.environ
        mode = resolve_mode(env)
        return cls(
            weights=env.get("LIE_YOLO_WEIGHTS", ""),
            device=env.get("LIE_YOLO_DEVICE", ""),
            imgsz=int(env.get("LIE_YOLO_IMGSZ", "0") or 0),
            conf=float(env.get("LIE_YOLO_CONF", "0.15") or 0.15),
            iou=float(env.get("LIE_YOLO_IOU", "0.6") or 0.6),
            threads=int(env.get("LIE_YOLO_THREADS", "0") or 0),
            half=mode.half,
            graph=mode.graph,
        )


class YoloShapeDetector:
    """YOLO 推理封装；同一权重、设备与精度档在进程内只加载一次。"""

    # 启动期预热用的 arena ROI（h, w），按实机出现过的窗口尺寸取：
    #   645/646×432 → letterbox 544×768；636×422~424 → letterbox 512×768。
    # 只预热一个形状是不够的：D-044 的 21:51 局窗口是 636×422，真实形状 512×768
    # 正好没预热到。顺序有讲究——**最后一项会保留为绑定形状**，所以把近期常见的
    # 512×768 放最后。预热第二个形状很便宜（kernel 已在第一个形状里加载完）。
    WARM_ROIS = ((432, 646), (422, 636))

    # 键里必须带精度档：CUDA Graph 组合会 `model.half()` 原地改权重，
    # 若与 fp32 共用同一实例，同进程里后建的 fp32 检测器会拿到半精度权重。
    _models: dict[tuple[str, str, str], object] = {}
    _lock = threading.Lock()

    def __init__(self, config: YoloConfig | None = None) -> None:
        cfg = config or YoloConfig.from_env()
        weights = Path(cfg.weights) if cfg.weights else DEFAULT_WEIGHTS
        if not weights.is_absolute():
            weights = ROOT / weights
        if not weights.exists():
            raise FileNotFoundError(f"找不到 YOLO 权重文件: {weights}（可用环境变量 LIE_YOLO_WEIGHTS 指定）")
        # Ultralytics disables OpenCV parallelism when its utilities are first
        # imported. Preserve the application's existing setting for our CPU
        # image pipeline instead of silently inheriting that library side effect.
        application_cv_threads = cv2.getNumThreads()
        try:
            import torch
            from ultralytics import YOLO  # noqa: F401  (仅用于确认依赖存在)
        except ImportError as exc:
            raise ImportError("YOLO 跟踪需要 ultralytics，请先运行 一键安装环境.cmd") from exc

        device = cfg.device or ("cuda:0" if torch.cuda.is_available() else "cpu")
        if cfg.threads > 0:
            torch.set_num_threads(cfg.threads)
        elif device == "cpu":
            # 线程过多反而更慢（大小核调度开销），也会挤占游戏的 CPU
            torch.set_num_threads(min(4, os.cpu_count() or 4))
        else:
            # GPU inference does not need a large PyTorch CPU worker pool for
            # its small per-frame preprocessing tensors. Keep the override above.
            torch.set_num_threads(1)
        cv_threads = os.environ.get("LIE_OPENCV_THREADS")
        cv2.setNumThreads(int(cv_threads) if cv_threads is not None else application_cv_threads)
        self.device = device
        self.cpu_threads = torch.get_num_threads()
        self.opencv_threads = cv2.getNumThreads()
        self.imgsz = cfg.imgsz or (768 if device.startswith("cuda") else 640)
        self.conf = cfg.conf
        self.iou = cfg.iou
        # FP16 只在 CUDA 上有意义；CPU 上 ultralytics 会忽略或报错，这里显式挡住。
        # 半精度只与 CUDA Graph 组合出现（D-038：单独半精度是负优化），
        # 所以 `half=True` 且没有 graph 也一律升级成组合，不提供 fp16-eager 档。
        on_cuda = device.startswith("cuda")
        wanted = bool(cfg.graph or cfg.half)
        self.graph_requested = wanted and on_cuda
        self.half = self.graph_requested
        # 只在降级走 predict 时用到（组合路径不经过 predict）
        self._predict_extra = half_predict_kwargs() if self.half else {}
        self._torch = torch
        self.weights = weights
        self.model = self._load_model(weights, device, self.half)
        self.inference_mode = MODE_COMBO if self.half else MODE_OFF
        self.graph_error = ""
        self.warm_error = ""
        self.warmup_ms = 0.0
        self.warm_shapes: list[list[int]] = []
        self._graph: CudaGraphForward | None = None
        self._lb: LetterBoxer | None = None
        self._pending_fp32 = False
        self._fp32_retries = 0
        # D-045：逐帧审计检出输出，全不可用就回退 fp32（见 `_audit_dets`）
        self._bad_dets = 0
        self.last_dets: dict = {}
        # D-046：判死时保留原始 pred（不触发同步）与已导出份数，供现场取证
        self._last_pred = None
        self._dumps = 0
        if self.half:
            self._install_graph()
            if self._graph is not None:
                self._warm_graph()
        elif wanted:
            self.graph_error = "CUDA Graph 需要 cuda 设备，已按 fp32 运行"

    @classmethod
    def _cache_key(cls, weights: Path, device: str, half: bool) -> tuple[str, str, str]:
        return (str(Path(weights).resolve()), device, "fp16" if half else "fp32")

    @classmethod
    def forget(cls, weights, device: str) -> None:
        """丢掉某权重/设备下所有精度档的缓存（模型加载失败时清理用）。"""
        prefix = (str(Path(weights).resolve()), device)
        with cls._lock:
            for key in [k for k in cls._models if k[:2] == prefix]:
                cls._models.pop(key, None)

    def _load_model(self, weights: Path, device: str, half: bool):
        from ultralytics import YOLO

        key = self._cache_key(weights, device, half)
        with self._lock:
            model = self._models.get(key)
            if model is None:
                model = YOLO(str(weights))
                if half:
                    # 组合路径直接用 model.model 推理（不走 predict 的 deepcopy），
                    # 所以这里要把权重和模块都搬到 GPU 上。
                    model.model.half().to(device).eval()
                # 首次推理含权重融合与内存分配，预热后游戏开始时不会卡顿
                model.predict(np.zeros((480, 720, 3), np.uint8), imgsz=self.imgsz, device=device,
                              verbose=False, **(half_predict_kwargs() if half else {}))
                self._models[key] = model
        return model

    def _install_graph(self) -> None:
        try:
            self._lb = LetterBoxer(self.imgsz)
            self._graph = CudaGraphForward(self.model.model, self.device,
                                           on_fail=self._note_graph_failure)
            self.inference_mode = MODE_COMBO
        except Exception as exc:
            self.graph_error = f"初始化失败: {type(exc).__name__}: {exc}"
            self._graph = None
            self.inference_mode = MODE_OFF
            self._pending_fp32 = True  # 已半精度化，必须重建回 fp32

    def _note_graph_failure(self, reason: str) -> None:
        """图失效：本帧仍由 eager 出框，下一帧重建 fp32 模型回到 predict 原路径。"""
        self.graph_error = reason
        self._graph = None
        self._pending_fp32 = True

    def _warm_graph(self) -> None:
        """把组合路径的一次性开销前移到启动期（D-042）。

        离线实测的原始时序（同一进程、646×432）：构造 5457 ms → **首帧 1590 ms** →
        第二帧 59.5 ms（捕图 51.8）→ 9.2 ms → 7.6 ms。首帧那 1.6 s 是**原实例上的首次
        fp16 forward**：`_load_model` 里的 `predict` 预热跑在 deepcopy 出来的实例上，
        覆盖不到组合路径。实机叠上游戏占 GPU 后是 **1.6–2.8 s**（21:02 局 1607、
        20:55 局 2822，fp32 对照只有 45 ms）。

        这笔开销落在开局第一帧的后果是灾难性的：跟踪器出结果时游戏已跨过阶段，
        20:55 那局就锁在石盘中心 (320.2, 220.2) 不动、后 409 帧全是 ACQUIRE/LOST。
        预热跑 3 次（首次 eager → 捕图 → replay），走完整条 letterbox+NMS 链路。

        D-044 补充：一个形状不够。21:51 局窗口是 636×422（letterbox 512×768），
        而这里原来只预热 646×432（544×768），首帧仍要现付新形状的代价。
        现在按 `WARM_ROIS` 逐个预热，两个形状都覆盖。
        """
        started = time.perf_counter()
        shapes: list[list[int]] = []
        try:
            for h, w in self.WARM_ROIS:
                dummy = np.zeros((h, w, 3), np.uint8)
                for _ in range(3):
                    self._detect_graph(dummy)
                bound = getattr(self._graph, "bound_shape", None) if self._graph is not None else None
                if bound:
                    shapes.append([int(v) for v in bound])
        except Exception as exc:  # pragma: no cover - `_detect_graph` 自己已兜底
            self.warm_error = f"预热失败: {type(exc).__name__}: {exc}"
        self.warm_shapes = shapes
        self.warmup_ms = (time.perf_counter() - started) * 1000.0
        if self._graph is None and self._pending_fp32:
            # 预热阶段就判死（构图/ replay 异常）：构造期直接重建 fp32，
            # 别把 220 ms 的重建留到开局第一帧。
            self._pending_fp32 = False
            self._rebuild_fp32()

    def _rebuild_fp32(self) -> None:
        try:
            model = self._load_model(self.weights, self.device, half=False)
        except Exception as exc:
            # 重建失败（显存不足等）：下一帧再试，最多 3 次；期间用半精度 predict 兜底出框
            self._fp32_retries += 1
            self.graph_error = f"{self.graph_error}；fp32 重建失败: {type(exc).__name__}: {exc}"
            self._pending_fp32 = self._fp32_retries < 3
            return
        self.model = model
        self.half = False
        self._predict_extra = {}
        self._graph = None
        self._fp32_retries = 0
        self.inference_mode = MODE_OFF

    def inference_status(self) -> dict:
        """当前推理档位（写进会话日志的 execution 块与逐帧 identity_diagnostics）。"""
        return {
            "requested": "fp16+graph" if self.graph_requested else "fp32",
            "mode": MODE_COMBO if self._graph is not None else MODE_OFF,
            "half": bool(self.half),
            "graph": self._graph.status() if self._graph is not None else None,
            "warmup_ms": round(float(self.warmup_ms), 1),
            "warm_shapes": [list(s) for s in self.warm_shapes],
            # 回退是「下一帧才重建」的：这一帧 `_graph` 已经置空、模型还是半精度的那一个。
            # 分开记，日志里就不会把「待重建」误读成「已经在跑 fp32」。
            "pending_fp32": bool(self._pending_fp32),
            # 最近一帧的检出审计（D-045）：n=原始框数 / usable=可用框数 /
            # finite=坐标有限数 / x,y=有限框的范围。出问题时这一行就是证据。
            "dets": dict(self.last_dets),
            "error": self.graph_error or self.warm_error or None,
        }

    def detect(self, image: np.ndarray) -> np.ndarray:
        """返回 (N, 5) 的 [x1, y1, x2, y2, conf]，坐标为输入图像像素。"""
        if self._pending_fp32:
            self._pending_fp32 = False
            self._rebuild_fp32()
        if self._graph is not None:
            dets = self._detect_graph(image)
        else:
            dets = self._detect_predict(image)
        self._audit_dets(dets, image.shape[:2], image)
        return dets

    def _audit_dets(self, dets: np.ndarray, shape, image: np.ndarray | None = None) -> None:
        """逐帧审计：组合路径连续两帧一个可用框都没有 → 回退 fp32（D-045）。

        22:49 局全程 `n=134 / 可用 0`（`decoy_ids` 134 个、候选框全被
        `candidate_snapshot` 丢掉），`fallbacks` 却是 0 —— 组合路径自认为一切正常。
        加这道审计后，这种状态下下一帧就会重建 fp32 模型继续跑，而不是锁死。
        只在半精度/组合档生效：fp32 下重试没有意义（重建的还是同一个模型）。

        D-046：判死那一次把肇事画面与原始 `pred` 统计一起落盘。23:07 局的
        `dets` 是 `n=130 / usable=0 / finite=130 / x=[0,0] / y=[0,0]`——坐标不是
        NaN，而是**全部退化成 (0,0,0,0)**，光靠这几个数分不清是「画面本身不正常」
        还是「图 replay 出了错」。存一张原图 + 一次 pred 极值就能一眼定性。

        D-047：23:25 局留到了图，但只有第二帧 —— 离线重放那张图三种精度档全部正常，
        「画面 OOD」被证伪，缺的恰恰是**第一次异常那一帧**。所以现在第一帧坏也落盘，
        一次判死留两张连续坏帧，下回能直接比画面（相同→输入无关，不同→找共性）。
        """
        h, w = int(shape[0]), int(shape[1])
        n = int(len(dets))
        usable = usable_dets(dets, h, w)
        stats: dict = {"n": n, "usable": usable}
        if n:
            b = np.asarray(dets, np.float32)[:, :4]
            finite = np.isfinite(b).all(axis=1)
            stats["finite"] = int(finite.sum())
            if finite.any():
                stats["x"] = [round(float(b[finite, 0].min()), 1), round(float(b[finite, 2].max()), 1)]
                stats["y"] = [round(float(b[finite, 1].min()), 1), round(float(b[finite, 3].max()), 1)]
        self.last_dets = stats
        if n == 0 or usable:
            self._bad_dets = 0
            return
        self._bad_dets += 1
        if self.half and self._bad_dets == 1:
            # 判死要连错两帧，而 D-047 那局只留下了第二帧 —— 第一次异常那一帧的画面
            # 恰恰是最想看的那张（是它先坏，还是画面先变？）。所以第一帧坏就先存一张。
            first = self._dump_frame(image, stats)
            if first:
                self.last_dets = dict(stats, dump=first)
        if self._bad_dets >= 2 and self.half:
            self._bad_dets = 0
            dumped = self._dump_frame(image, stats)
            if dumped:
                self.last_dets = dict(stats, dump=dumped)
            self._note_graph_failure(f"检出全部不可用（n={n}, usable=0），已回退 fp32")

    def _dump_frame(self, image, stats: dict) -> str | None:
        """把「检出全不可用」的那一帧原样存成 PNG，并在同名 JSON 里记原始 pred 统计。

        只在故障帧调用（一次 `.item()` 的同步换一份可复盘的现场），任何异常都吞掉
        ——取证绝不能影响出框。
        """
        if image is None or self._dumps >= DIAG_MAX_DUMPS:
            return None
        try:
            out_dir = Path(os.environ.get("LIE_YOLO_DIAG_DIR") or DIAG_DIR)
            out_dir.mkdir(parents=True, exist_ok=True)
            base = out_dir / f"audit_{time.strftime('%Y%m%d_%H%M%S')}_{self._dumps}"
            ok, buf = cv2.imencode(".png", np.asarray(image))
            png = base.with_suffix(".png")
            if ok:
                buf.tofile(str(png))
            info = {"dets": dict(stats), "image_shape": list(np.shape(image))}
            pred = self._last_pred
            if pred is not None:
                info.update(_pred_stats(pred))
            self._dumps += 1
            base.with_suffix(".json").write_text(
                json.dumps(info, ensure_ascii=False, indent=1), encoding="utf-8")
            return str(png) if ok else str(base.with_suffix(".json"))
        except Exception:  # pragma: no cover - 取证失败不能影响出框
            return None

    def _detect_graph(self, image: np.ndarray) -> np.ndarray:
        """组合路径：letterbox + tensor + forward（CUDA Graph）+ NMS。"""
        try:
            padded, ratio, pad = self._lb(image)
            x = to_tensor(padded, self.device, True)
            with self._torch.inference_mode():
                pred = self._graph(x)
            self._last_pred = first_tensor(pred)  # 仅存引用，不同步；供故障帧取证
            return postprocess(pred, ratio, pad, image.shape[:2], self.conf, self.iou, self.imgsz)
        except Exception as exc:
            self._note_graph_failure(f"graph 路径异常: {type(exc).__name__}: {exc}")
            return self._detect_predict(image)

    def _detect_predict(self, image: np.ndarray) -> np.ndarray:
        """默认路径：完全走 ultralytics 的 predict（fp32，与历史行为一致）。"""
        self._last_pred = None  # 这一帧没有可留存的原始张量，别让取证读到上一帧的
        result = self.model.predict(image, imgsz=self.imgsz, conf=self.conf, iou=self.iou,
                                    device=self.device, verbose=False, **self._predict_extra)[0]
        boxes = result.boxes
        if boxes is None or len(boxes) == 0:
            return np.zeros((0, 5), np.float32)
        if boxes.data.shape[1] != 6:
            # Keep compatibility if a caller supplies tracking Results with
            # an additional identity column rather than detection Results.
            return np.hstack([boxes.xyxy.cpu().numpy(), boxes.conf.cpu().numpy()[:, None]]).astype(np.float32)
        # Detection Results contain [xyxy, confidence, class]. Transfer them
        # once instead of synchronizing CUDA separately for coordinates/score.
        return boxes.data[:, :5].cpu().numpy().astype(np.float32)


class YoloShapeTracker:
    """逐帧因果跟踪：YOLO 候选框 + 背景运动残差 + 轨迹连续性。"""

    # 对话框关闭由本跟踪器判断，状态机不再用石盘纹理判断
    detects_dialog_close = True
    registration_version = 'full-resolution-buffered-cpu-v2'

    def __init__(self, config: TrackerConfig | None = None, detector: YoloShapeDetector | None = None) -> None:
        self.config = config or TrackerConfig()
        self.detector = detector or YoloShapeDetector()
        self.reset()

    def reset(self) -> None:
        self._acquirer = BaselineTracker(self.config)
        self.acquired = False
        self.dialog_roi: tuple[int, int, int, int] | None = None
        self.is_circle = False
        self.target_radius = 48.0
        # 目标中心（石盘局部坐标，原始像素）与速度（像素/秒）
        self.position: np.ndarray | None = None
        self.velocity = np.zeros(2, np.float32)
        self.box_size: np.ndarray | None = None
        self.smooth_output: np.ndarray | None = None
        self.smooth_velocity = np.zeros(2, np.float32)
        self.consecutive_low_conf = 0
        self.mode = "ACQUIRE"
        self.candidates: list[dict] = []
        self.confidence = 0.0
        self._scale = 1.0
        self._window: np.ndarray | None = None
        self._registration: PhaseRegistration | None = None
        # 最近几帧的 (时间, 灰度, 准心掩膜)，用于重复帧判断与选取残差参考帧
        self._history: list[tuple[float, np.ndarray, np.ndarray]] = []
        self._last_t: float | None = None
        self._logical_t = 0.0
        self._last_seen_t: float | None = None
        self._chrome_ref: list[np.ndarray | None] = []
        self._start_t = 0.0
        # D-045：最近一次「有可用检出」的时间/连续不可用帧数
        self._last_usable_t = 0.0
        self._unusable_frames = 0
        self._closed_frames = 0
        self._last_dets_t: float | None = None
        # 候选接管者：位置、残差证据（log 比值的滑动平均）、观测次数、最后观测时间
        self._rivals: list[dict] = []
        self._own_evidence = 0.0
        self._measurement: np.ndarray | None = None
        self._selected: int | None = None
        self._dt = 1.0 / 30.0
        # 白色目标消失后的有效观测次数；达到阈值后不再按白色图形定位，避免误锁「成功!」等白字
        self._free_meas = 0
        # 最近一帧的逐阶段耗时（仅 LIE_TRACK_PROFILE=1 时填充，见模块头 PROFILE_STAGES）
        self.stage_ms: dict | None = None

    def force_set_state(self, position, smooth_output, velocity=None) -> None:
        """强制设置目标状态（网页端误锁测试使用），position 为石盘局部坐标。"""
        self.position = np.array(position, np.float32)
        self.velocity = np.zeros(2, np.float32) if velocity is None else np.array(velocity, np.float32)
        self.smooth_output = np.array(smooth_output, np.float32)
        self.smooth_velocity = np.zeros(2, np.float32)
        self.consecutive_low_conf = 0
        self._rivals = []

    def update(self, frame: np.ndarray, timestamp: float | None = None) -> TrackResult:
        if timestamp is None:
            t = self._logical_t
            self._logical_t += 1.0 / 30.0
        else:
            t = float(timestamp)
        if not self.acquired:
            res = self._acquirer.update(frame, t)
            if not res.initialized or res.dialog_roi is None:
                return res
            self._start(frame, res, t)
        return self._track(frame, t)

    def _start(self, frame: np.ndarray, res: TrackResult, t: float) -> None:
        fh, fw = frame.shape[:2]
        x, y, w, h = res.dialog_roi
        x0, y0 = max(0, x), max(0, y)
        x1, y1 = min(fw, x + w), min(fh, y + h)
        self.dialog_roi = (x0, y0, x1 - x0, y1 - y0)
        self.position = np.array([res.x - x0, res.y - y0], np.float32)
        self.is_circle = bool(self._acquirer.is_circle)
        norm_w = self._acquirer.dialog_roi[2] if self._acquirer.dialog_roi else w
        self.target_radius = float(self._acquirer.target_radius) * (x1 - x0) / max(1, norm_w)
        self._scale = min(1.0, REGISTER_MAX_WIDTH / float(x1 - x0))
        rw, rh = int(round((x1 - x0) * self._scale)), int(round((y1 - y0) * self._scale))
        self._window = cv2.createHanningWindow((rw, rh), cv2.CV_32F)
        self._registration = PhaseRegistration(self._window)
        self._chrome_ref = self._chrome_bands(frame)
        self._start_t = t
        self._last_usable_t = t
        self._unusable_frames = 0
        self._acquirer = None
        self.acquired = True
        self.mode = "TRACK"

    def _chrome_bands(self, frame: np.ndarray) -> list[np.ndarray | None]:
        """石盘上方标题栏与下方说明栏的灰度条带，游戏期间保持不变。"""
        x0, y0, w, h = self.dialog_roi
        fh = frame.shape[0]
        xa, xb = x0 + w // 20, x0 + w - w // 20
        bands = []
        for ya, yb in ((y0 - h * 6 // 100, y0 - h // 100), (y0 + h + h // 100, y0 + h + h // 10)):
            ya, yb = max(0, ya), min(fh, yb)
            bands.append(cv2.cvtColor(frame[ya:yb:2, xa:xb:2], cv2.COLOR_BGR2GRAY).astype(np.int16)
                         if yb - ya >= 4 else None)
        return bands

    def _chrome_changed(self, frame: np.ndarray) -> bool:
        """标题栏与底部说明栏变了 → 对话框已关闭（内容级证据，逐帧可判）。

        注意这里**只**看画面内容，不看时间。时间门见 `_empty_timeout`：它必须
        等这一帧真的检出为空才能用（D-044）。
        """
        diffs = [float(np.abs(cur - ref).mean())
                 for cur, ref in zip(self._chrome_bands(frame), self._chrome_ref)
                 if cur is not None and ref is not None and cur.shape == ref.shape]
        return bool(diffs) and min(diffs) > CHROME_CHANGED

    def _empty_timeout(self, t: float) -> bool:
        """「一帧都没检出」已经超过 `MAX_EMPTY_SEC`。

        调用方必须保证当前这一帧的 `len(dets) == 0`（D-044）：单帧卡顿会让
        `t - _last_dets_t` 直接超过阈值，但那一帧其实检出了十几个框。
        """
        return self._last_dets_t is not None and t - self._last_dets_t > MAX_EMPTY_SEC

    def _close_frame(self, frame: np.ndarray, dt: float, x0: int, y0: int, w: int, h: int,
                     need_frames: int = 2) -> TrackResult:
        """判关路径：第一帧先 LOST 外推，第二帧才真的 reset 回 ACQUIRE。"""
        self._closed_frames += 1
        if self._closed_frames >= need_frames:
            self.reset()
            return TrackResult(x0 + w * 0.5, y0 + h * 0.5, 0.0, False)
        self.mode = "LOST"
        self._coast(dt)
        return self._result(frame.shape, 0.3)

    def _result(self, frame_shape, confidence: float) -> TrackResult:
        x0, y0, w, h = self.dialog_roi
        raw = np.array([self.position[0] + x0, self.position[1] + y0], np.float32)
        self._smooth(raw, frame_shape)
        meas = self._measurement
        self.confidence = confidence
        return TrackResult(
            float(self.smooth_output[0]), float(self.smooth_output[1]), confidence, True,
            float(meas[0] + x0) if meas is not None else 0.0,
            float(meas[1] + y0) if meas is not None else 0.0,
            dialog_roi=self.dialog_roi,
        )

    def _smooth(self, raw: np.ndarray, frame_shape) -> None:
        """临界阻尼平滑，参数与 baseline 输出一致（以 1080p 为基准缩放）。"""
        dt = self._dt
        k = max(1.0, frame_shape[0] / 1080.0, frame_shape[1] / 1920.0)
        if not self.config.enable_human_filter or self.smooth_output is None:
            self.smooth_output = raw.copy()
            self.smooth_velocity = np.zeros(2, np.float32)
            return
        e = self.smooth_output - raw
        dist = float(np.linalg.norm(e)) / k
        if dist > 80.0:
            max_slew = float(np.clip(32.0 * (dt / 0.016), 24.0, 50.0)) * k
            step = min(dist * k, max_slew)
            self.smooth_output = self.smooth_output - e * (step / (dist * k))
            self.smooth_velocity = -e * (step / (dist * k)) / max(0.001, dt)
        else:
            omega = 18.0 + 24.0 * min(1.0, dist / 35.0)
            decay = math.exp(-omega * dt)
            temp = self.smooth_velocity + omega * e
            self.smooth_output = raw + (e + temp * dt) * decay
            self.smooth_velocity = (self.smooth_velocity - omega * temp * dt) * decay

    def _coast(self, dt: float) -> None:
        self.position = self._clamp(self.position + self.velocity * dt)
        if self._last_seen_t is not None and self._last_t - self._last_seen_t > 1.0:
            self.velocity *= 0.9

    def _clamp(self, p: np.ndarray) -> np.ndarray:
        _, _, w, h = self.dialog_roi
        half = (self.box_size if self.box_size is not None else np.array([2.6 * self.target_radius] * 2)) * 0.3
        lo, hi = half, np.array([w, h], np.float32) - half
        for axis in (0, 1):
            if p[axis] < lo[axis] or p[axis] > hi[axis]:
                p[axis] = float(np.clip(p[axis], lo[axis], hi[axis]))
                self.velocity[axis] = -0.5 * self.velocity[axis]
        return p.astype(np.float32)

    def _track(self, frame: np.ndarray, t: float) -> TrackResult:
        x0, y0, w, h = self.dialog_roi
        arena = frame[y0:y0 + h, x0:x0 + w]
        if arena.shape[0] != h or arena.shape[1] != w:
            # 窗口尺寸变化，石盘位置失效
            self.reset()
            return TrackResult(frame.shape[1] * 0.5, frame.shape[0] * 0.5, 0.0, False)
        dt = 1.0 / 30.0 if self._last_t is None else float(np.clip(t - self._last_t, 1e-3, 0.25))
        self._last_t = t
        self._dt = dt
        self._measurement = None

        if t - self._start_t < 0.5:
            # 对话框可能仍在渐显，捕获后的半秒内持续刷新参考条带
            self._chrome_ref = self._chrome_bands(frame)
        elif self._chrome_changed(frame):
            return self._close_frame(frame, dt, x0, y0, w, h)
        self._closed_frames = 0
        if self._last_dets_t is None:
            self._last_dets_t = t

        # 逐阶段计时（LIE_TRACK_PROFILE=1 才记账）：把 infer_ms 拆成
        # guard（关窗/闪白/重复帧）/ pre（灰度+HSV+阈值）/ yolo / reg（相位配准）/ assoc。
        # 另记本线程真实 CPU 时间：wall 与 cpu 的差值就是「等 GIL / 抢不到核」的纯等待，
        # 它会把墙钟时间算进某一个阶段，单看 wall 会把等待误判成算法耗时（D-025）。
        prof = PROFILE_STAGES
        stage = self.stage_ms = {} if prof else None
        t_guard = time.perf_counter() if prof else 0.0
        cpu_guard = _thread_cpu_s() if prof else 0.0

        small_hsv = cv2.cvtColor(cv2.resize(arena, (max(1, w // 4), max(1, h // 4)), interpolation=cv2.INTER_NEAREST),
                                 cv2.COLOR_BGR2HSV)
        if float(np.mean((small_hsv[:, :, 1] < 40) & (small_hsv[:, :, 2] > 215))) > 0.75:
            # 闪白帧：图形全部不可见，按速度外推，下一帧不与白帧配准
            self.mode = "FLASH"
            self.candidates = []
            self._history = []
            self._registration.clear()
            self._last_dets_t = t
            self._coast(dt)
            if prof:
                self._close_stage(stage, t_guard, cpu_guard)
            return self._result(frame.shape, 0.3)

        gray = cv2.cvtColor(arena, cv2.COLOR_BGR2GRAY)
        if self._scale < 1.0:
            gray = cv2.resize(gray, self._window.shape[::-1], interpolation=cv2.INTER_AREA)
        gray = gray.astype(np.float32)
        self._pending_duplicate = bool(self._history and float(cv2.absdiff(gray, self._history[-1][1]).mean()) < DUPLICATE_DIFF)
        if self._pending_duplicate:
            # 重复帧不含新信息
            self._coast(dt)
            if prof:
                self._close_stage(stage, t_guard, cpu_guard)
            return self._result(frame.shape, self.confidence)
        older = [item for item in self._history if t - item[0] >= RESIDUAL_MIN_DT]
        ref = older[-1] if older else (self._history[0] if self._history else None)

        if prof:
            now_p = time.perf_counter()
            stage["guard"] = (now_p - t_guard) * 1000.0
            t_pre = now_p
        hsv = cv2.cvtColor(arena if self._scale >= 1.0 else cv2.resize(arena, gray.shape[::-1]), cv2.COLOR_BGR2HSV)
        # One interleaved SIMD threshold pass instead of multiple strided
        # channel comparisons and full-arena boolean temporaries. Preserve the
        # exact inclusive thresholds and the original 0/1 mask representation.
        green = cv2.inRange(hsv, (32, 80, 120), (85, 255, 255))
        np.right_shift(green, 7, out=green)
        solid = cv2.inRange(hsv, (0, 0, 201), (255, 54, 255))
        np.right_shift(solid, 7, out=solid)
        solid = solid.astype(np.float32)
        if prof:
            now_p = time.perf_counter()
            stage["pre"] = (now_p - t_pre) * 1000.0
            t_detect = now_p
        dets = self.detector.detect(arena)
        if usable_dets(dets, h, w):
            self._last_dets_t = t
            self._last_usable_t = t
            self._unusable_frames = 0
        elif len(dets) == 0:
            if self._empty_timeout(t):
                # 空检出持续 MAX_EMPTY_SEC 才判关。**必须在检测之后判**（D-044）：
                # 21:51 局首帧 yolo 3145 ms，第二帧时间戳就跳了 3.32 s，旧代码在检测
                # 之前用 `t - _last_dets_t > 2.5` 判关 → 第二帧 LOST、第三帧 reset 回
                # ACQUIRE，之后再没捕获成功，鼠标锁死 17 s。
                # 这里只需要 1 帧：条件本身已是「这一帧没框 + 已经空了两秒半」，
                # 比原来的「连续两帧」更严（`_closed_frames` 在上面被清过 0）。
                if prof:
                    self._close_stage(stage, t_guard, cpu_guard)
                return self._close_frame(frame, dt, x0, y0, w, h, need_frames=1)
        else:
            # 有框但一个都用不了（NaN / 退化 / 全在 arena 外）。**这不是「对话框关闭」**
            # ——画面还在，是检测输出坏了。22:49 局每帧 134 个这样的框，`_last_dets_t`
            # 被一路刷新，`_empty_timeout` 永远不触发，于是 291 帧全在 COAST、鼠标不动。
            # 这里单独计时，够久就按「本轮已废」重捕获，让状态机还有机会恢复（D-045）。
            self._unusable_frames += 1
            if (self._unusable_frames >= MIN_UNUSABLE_FRAMES
                    and t - self._last_usable_t > MAX_UNUSABLE_SEC):
                self._unusable_frames = 0
                self._last_usable_t = t
                if prof:
                    self._close_stage(stage, t_guard, cpu_guard)
                return self._close_frame(frame, dt, x0, y0, w, h, need_frames=1)
        if prof:
            now_p = time.perf_counter()
            stage["yolo"] = (now_p - t_detect) * 1000.0
            t_reg = now_p
        ratios = None
        residual = None
        if ref is not None:
            _, prev, prev_green = ref
            (sx, sy), response = self._registration.correlate(prev, gray)
            gh, gw = gray.shape
            if response >= MIN_SHIFT_RESPONSE and abs(sx) < gw * 0.15 and abs(sy) < gh * 0.15:
                m = np.float32([[1, 0, sx], [0, 1, sy]])
                warped = cv2.warpAffine(prev, m, (gw, gh), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
                residual = cv2.absdiff(gray, warped)
                # 准心不随背景移动，当前帧与上一帧的准心位置都要屏蔽
                cursor = green | cv2.warpAffine(prev_green, m, (gw, gh), flags=cv2.INTER_NEAREST)
                residual[cv2.dilate(cursor, np.ones((15, 15), np.uint8)) > 0] = 0
                bx, by = int(math.ceil(abs(sx))) + 2, int(math.ceil(abs(sy))) + 2
                residual[:, :bx] = 0
                residual[:, gw - bx:] = 0
                residual[:by, :] = 0
                residual[gh - by:, :] = 0
                # These float32 intermediates have no remaining readers.
                np.subtract(residual, RESIDUAL_FLOOR, out=residual)
                np.maximum(residual, 0.0, out=residual)
                residual = cv2.GaussianBlur(residual, (0, 0), 3)
                if len(dets) >= 3:
                    energy = np.array([self._box_mean(residual, b) for b in dets], np.float32)
                    ratios = energy / (float(np.median(energy)) + 0.3)
        self._history = (self._history + [(t, gray, green)])[-6:]

        if prof:
            now_p = time.perf_counter()
            stage["reg"] = (now_p - t_reg) * 1000.0
            t_assoc = now_p
            cpu_assoc = _thread_cpu_s()
        self._associate(dets, ratios, residual, solid, dt, t)
        self.candidates = [
            dict(box=[float(b[0] + x0), float(b[1] + y0), float(b[2] + x0), float(b[3] + y0)],
                 conf=float(b[4]), ratio=float(ratios[j]) if ratios is not None else None,
                 selected=j == self._selected)
            for j, b in enumerate(dets)
        ]
        result = self._result(frame.shape, self.confidence)
        if prof:
            stage["assoc"] = (time.perf_counter() - t_assoc) * 1000.0
            stage["assoc_cpu"] = (_thread_cpu_s() - cpu_assoc) * 1000.0
            self._close_stage(stage, t_guard, cpu_guard)
        return result

    def _close_stage(self, stage: dict, t_guard: float, cpu_guard: float) -> None:
        """写入 total 与本线程 CPU 时间；wait = total - cpu 即等待（GIL/调度）。"""
        stage["total"] = (time.perf_counter() - t_guard) * 1000.0
        stage["cpu"] = (_thread_cpu_s() - cpu_guard) * 1000.0
        stage["wait"] = stage["total"] - stage["cpu"]

    def _box_mean(self, image: np.ndarray, box: np.ndarray, shrink: float = 0.84) -> float:
        k = self._scale
        cx, cy = (box[0] + box[2]) * 0.5 * k, (box[1] + box[3]) * 0.5 * k
        hw, hh = (box[2] - box[0]) * 0.5 * k * shrink, (box[3] - box[1]) * 0.5 * k * shrink
        ih, iw = image.shape
        xa, xb = int(max(0, cx - hw)), int(min(iw, cx + hw))
        ya, yb = int(max(0, cy - hh)), int(min(ih, cy + hh))
        if xb <= xa or yb <= ya:
            return 0.0
        return float(image[ya:yb, xa:xb].mean())

    def _associate(self, dets: np.ndarray, ratios, residual, solid, dt: float, t: float) -> None:
        self._selected = None
        if self._last_seen_t is None:
            self._last_seen_t = t
        if self.box_size is None:
            self.box_size = np.array([2.6 * self.target_radius] * 2, np.float32)
        size = self.box_size
        pred = self._clamp(self.position + self.velocity * dt)
        unseen = min(1.0, max(0.0, t - self._last_seen_t))
        reach = float(max(size))
        sigma = max(18.0, 0.2 * reach) + 0.5 * reach * unseen
        gate = max(40.0, 0.45 * reach) + 0.8 * reach * unseen

        in_gate = []
        for j, b in enumerate(dets):
            hx = min(size[0] * 0.425, (b[2] - b[0]) * 0.5)
            hy = min(size[1] * 0.425, (b[3] - b[1]) * 0.5)
            z = np.array([np.clip(pred[0], b[0] + hx, b[2] - hx), np.clip(pred[1], b[1] + hy, b[3] - hy)], np.float32)
            d = float(np.linalg.norm(z - pred))
            if d <= gate:
                in_gate.append((j, z, d))

        if in_gate and self._free_meas < 15:
            frac, j = max((self._box_mean(solid, dets[j], 0.6), j) for j, _, _ in in_gate)
            c = self._weighted_centroid(solid, dets[j]) if frac > 0.2 else None
            if c is not None:
                # 倒计时阶段目标仍是不透明白色，直接取白色质心
                c = self._clamp(c)
                if self.mode == "COUNTDOWN":
                    self.velocity = (0.7 * self.velocity + 0.3 * (c - self.position) / max(dt, 1.0 / 60.0)).astype(np.float32)
                else:
                    self.velocity = np.zeros(2, np.float32)
                self.position = c
                self._selected = j
                self._measurement = c
                self._last_seen_t = t
                self._free_meas = 0
                self.mode = "COUNTDOWN"
                self.confidence = 0.95
                self.consecutive_low_conf = 0
                return

        if ratios is None and unseen > 0.1:
            # 刚经过空白帧或闪白，本帧又无法配准背景时不急于绑定，等下一帧的运动残差
            in_gate = []

        best = None
        for j, z, d in in_gate:
            score = -0.5 * (d / sigma) ** 2 + 0.3 * float(dets[j][4])
            if ratios is not None:
                score += 1.2 * math.log(max(float(ratios[j]), 0.25))
            if best is None or score > best[0]:
                best = (score, j, z)

        if ratios is not None and self._challenge(dets, ratios, best[1] if best else None, t):
            return

        if best is None:
            self.mode = "COAST"
            self.position = pred
            self.confidence = 0.4
            self.consecutive_low_conf += 1
            return

        _, j, z = best
        b = dets[j]
        bw, bh = float(b[2] - b[0]), float(b[3] - b[1])
        merged = bw * bh > 1.35 * size[0] * size[1]
        if merged and residual is not None:
            # 目标与诱饵重叠成一个大框时，用框内残差质心定位真目标
            c = self._weighted_centroid(residual, b)
            if c is not None:
                hx, hy = min(size[0] * 0.425, bw * 0.5), min(size[1] * 0.425, bh * 0.5)
                z = np.array([np.clip(c[0], b[0] + hx, b[2] - hx), np.clip(c[1], b[1] + hy, b[3] - hy)], np.float32)
        elif not merged:
            z = np.array([(b[0] + b[2]) * 0.5, (b[1] + b[3]) * 0.5], np.float32)
            self.box_size = (0.85 * size + 0.15 * np.array([bw, bh], np.float32)).astype(np.float32)

        alpha, beta = (0.35, 0.05) if merged else (0.7, 0.2)
        r = z - pred
        self.position = self._clamp(pred + alpha * r)
        self.velocity = self.velocity + beta * r / max(dt, 1.0 / 60.0)
        vmax = 0.6 * self.dialog_roi[2]
        speed = float(np.linalg.norm(self.velocity))
        if speed > vmax:
            self.velocity *= vmax / speed
        self._selected = j
        self._measurement = z
        self._last_seen_t = t
        self._free_meas += 1
        weak = ratios is not None and float(ratios[j]) < 1.3
        self.mode = "MERGED" if merged else "TRACK"
        self.confidence = 0.6 if weak else 0.9
        self.consecutive_low_conf = self.consecutive_low_conf + 1 if weak else 0

    def _challenge(self, dets: np.ndarray, ratios: np.ndarray, current: int | None, t: float) -> bool:
        """累积多帧运动残差证据，明显强于当前目标的候选接管目标，用于纠正误锁诱饵。"""
        logs = np.log(np.maximum(ratios, 0.25))
        self._own_evidence = 0.75 * self._own_evidence + 0.25 * (float(logs[current]) if current is not None else 0.0)
        reach = float(max(self.box_size))
        own_center = None
        if current is not None:
            own_center = np.array([(dets[current][0] + dets[current][2]) * 0.5,
                                   (dets[current][1] + dets[current][3]) * 0.5], np.float32)
        touched = set()
        for j in np.argsort(-ratios):
            if ratios[j] < 1.6:
                break
            c = np.array([(dets[j][0] + dets[j][2]) * 0.5, (dets[j][1] + dets[j][3]) * 0.5], np.float32)
            if j == current or (own_center is not None and np.linalg.norm(c - own_center) < 0.3 * reach):
                continue
            near = [k for k, rv in enumerate(self._rivals)
                    if k not in touched and np.linalg.norm(c - rv["pos"]) < 0.45 * reach]
            if near:
                k = min(near, key=lambda k: np.linalg.norm(c - self._rivals[k]["pos"]))
                rv = self._rivals[k]
                rv.update(pos=c, ev=0.75 * rv["ev"] + 0.25 * float(logs[j]), n=rv["n"] + 1, t=t, j=int(j))
            else:
                self._rivals.append(dict(pos=c, ev=0.25 * float(logs[j]), n=1, t=t, j=int(j)))
                k = len(self._rivals) - 1
            touched.add(k)
        for k, rv in enumerate(self._rivals):
            if k not in touched:
                rv["ev"] *= 0.75
                rv["j"] = None
        self._rivals = [rv for rv in self._rivals if t - rv["t"] <= 0.3]
        ready = [rv for rv in self._rivals if rv["j"] is not None and rv["n"] >= 3 and rv["ev"] >= 0.6
                 and rv["ev"] >= self._own_evidence + 0.5]
        if not ready:
            return False
        rv = max(ready, key=lambda item: item["ev"])
        self._rivals = []
        self._own_evidence = rv["ev"]
        self.position = rv["pos"]
        self.velocity = np.zeros(2, np.float32)
        self._selected = rv["j"]
        self._measurement = rv["pos"]
        self._last_seen_t = t
        self.mode = "SWITCH"
        self.confidence = 0.8
        self.consecutive_low_conf = 0
        return True

    def _weighted_centroid(self, weight: np.ndarray, box: np.ndarray) -> np.ndarray | None:
        k = self._scale
        ih, iw = weight.shape
        xa, xb = int(max(0, box[0] * k)), int(min(iw, box[2] * k))
        ya, yb = int(max(0, box[1] * k)), int(min(ih, box[3] * k))
        patch = weight[ya:yb, xa:xb]
        total = float(patch.sum())
        if patch.size == 0 or total < 1e-3:
            return None
        ys, xs = np.mgrid[ya:yb, xa:xb]
        return np.array([(xs * patch).sum() / total / k, (ys * patch).sum() / total / k], np.float32)
