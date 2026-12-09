"""LocalKVM 共享内存帧源（双机模式专用）。

背景：双机模式下游戏跑在另一台机器（maple），画面通过 Windows 命名共享内存
`LocalKVM_Frame_v1` 送过来（1366×768 还原帧）。本模块只做「取图」：不抓本地
窗口、不调用任何 Win32 鼠标 API，因此可以独立于本机桌面状态运行。

两个必须解决的问题：

1. **布局未知**：对端可能写「带头的双缓冲」也可能写「裸帧」。这里先按 magic
   探测头部，命中就按头部解析（含 slot / stride / seq），否则退回裸帧解释，
   并把 ``tear_guard`` 标成 ``"none"``，让上层知道没有硬性防撕裂保证。
2. **撕裂帧**：写入方一帧没写完时读，会拿到「上半帧新、下半帧旧」的混合画面。
   头部带 seq 时用「读前读后 seq 相同」判稳（可选再要求 seq 为偶数）；
   连续失败达到上限就放弃本帧——绝不用疑似撕裂的图去驱动鼠标。

头部布局（``LocalKVM_Frame_v1``，小端，共 64 字节）::

    0   u32 magic          b"LKVM" = 0x4D564B4C
    4   u16 version        1
    6   u16 header_size    64
    8   u32 width
    12  u32 height
    16  u32 channels       3=BGR / 4=BGRA
    20  u32 stride         每行字节数（0 表示 width*channels）
    24  u64 seq            写序号；flags.bit1 时写入期间为奇数
    32  u32 slot           当前有效槽（0..slot_count-1）
    36  u32 slot_size      单槽字节数（0 表示 stride*height）
    40  u32 flags          bit0=双缓冲, bit1=写入期间 seq 为奇数
    44  u32 data_offset    数据区起始（0 或 <header_size 时取 header_size）
    48  u64 timestamp_ns   写入时刻（仅参考）
    56  u32 reserved0
    60  u32 reserved1

裸帧布局：整个映射就是 ``stride*height`` 字节，无任何校验能力。
"""

from __future__ import annotations

import mmap
import struct
import threading
import time
from dataclasses import dataclass

import numpy as np

MAGIC = 0x4D564B4C  # "LKVM"（小端）
HEADER_SIZE_V1 = 64
MAX_FRAME_DIM = 8192
DEFAULT_SHM_NAME = "LocalKVM_Frame_v1"

FLAG_DOUBLE_BUFFER = 0x1
FLAG_SEQ_ODD_WHILE_WRITING = 0x2

# Windows 命名对象可能带会话前缀，逐个尝试。
_NAME_VARIANTS = ("{name}", "Local\\{name}", "Global\\{name}")


class FrameSourceError(RuntimeError):
    """共享内存帧源不可用（未创建 / 布局非法 / 已关闭）。"""


@dataclass(frozen=True)
class FrameLayout:
    """一次解析得到的帧布局。"""

    width: int
    height: int
    channels: int
    stride: int
    data_offset: int
    slot_size: int
    slot_count: int
    seq_offset: int
    slot_offset: int
    seq_policy: str  # "equal" / "even" / "none"
    has_header: bool

    @property
    def frame_bytes(self) -> int:
        return self.stride * self.height

    @property
    def tear_guard(self) -> str:
        return "seq" if self.has_header else "none"


def _u16(buf, offset: int) -> int:
    return struct.unpack_from("<H", buf, offset)[0]


def _u32(buf, offset: int) -> int:
    return struct.unpack_from("<I", buf, offset)[0]


def _u64(buf, offset: int) -> int:
    return struct.unpack_from("<Q", buf, offset)[0]


def parse_layout(
    buf,
    width: int = 1366,
    height: int = 768,
    channels: int = 3,
) -> FrameLayout:
    """解析缓冲区布局；magic 不命中时按裸帧处理。

    参数里的 ``width/height/channels`` 只在裸帧模式下生效（带头的以头部为准）。
    """
    size = len(buf)
    if size >= HEADER_SIZE_V1 and _u32(buf, 0) == MAGIC:
        version = _u16(buf, 4)
        header_size = _u16(buf, 6) or HEADER_SIZE_V1
        head_w = _u32(buf, 8)
        head_h = _u32(buf, 12)
        head_ch = _u32(buf, 16) or 3
        stride = _u32(buf, 20)
        slot_size = _u32(buf, 36)
        flags = _u32(buf, 40)
        data_offset = _u32(buf, 44)

        if version not in (0, 1) or not (0 < head_w <= MAX_FRAME_DIM) or not (0 < head_h <= MAX_FRAME_DIM):
            raise FrameSourceError(f"共享内存头部非法：version={version} {head_w}x{head_h}")
        if head_ch not in (3, 4):
            raise FrameSourceError(f"共享内存头部通道数非法：{head_ch}")

        if stride <= 0:
            stride = head_w * head_ch
        if stride < head_w * head_ch:
            raise FrameSourceError(f"共享内存 stride 过小：{stride} < {head_w * head_ch}")
        if slot_size <= 0:
            slot_size = stride * head_h
        if slot_size < stride * head_h:
            raise FrameSourceError(f"共享内存槽过小：{slot_size} < {stride * head_h}")
        if data_offset < header_size:
            data_offset = header_size

        slot_count = 2 if (flags & FLAG_DOUBLE_BUFFER) else 1
        if data_offset + slot_count * slot_size > size:
            # 头部声明比实际映射大：能放几槽算几槽，一槽都放不下就报错。
            slot_count = max(0, (size - data_offset) // slot_size)
            if slot_count <= 0:
                raise FrameSourceError(
                    f"共享内存太小：映射 {size} 字节，头部要求 data_offset={data_offset} "
                    f"slot_size={slot_size}"
                )
        policy = "even" if (flags & FLAG_SEQ_ODD_WHILE_WRITING) else "equal"
        return FrameLayout(
            width=head_w,
            height=head_h,
            channels=head_ch,
            stride=stride,
            data_offset=data_offset,
            slot_size=slot_size,
            slot_count=slot_count,
            seq_offset=24,
            slot_offset=32,
            seq_policy=policy,
            has_header=True,
        )

    # ---- 裸帧兜底 ----
    if channels not in (3, 4):
        raise FrameSourceError(f"裸帧通道数非法：{channels}")
    if not (0 < width <= MAX_FRAME_DIM) or not (0 < height <= MAX_FRAME_DIM):
        raise FrameSourceError(f"裸帧尺寸非法：{width}x{height}")
    stride = width * channels
    need = stride * height
    if size < need:
        raise FrameSourceError(f"共享内存太小：{size} < {need}（{width}x{height}x{channels}）")
    return FrameLayout(
        width=width,
        height=height,
        channels=channels,
        stride=stride,
        data_offset=0,
        slot_size=size,
        slot_count=1,
        seq_offset=0,
        slot_offset=0,
        seq_policy="none",
        has_header=False,
    )


class SharedFrameReader:
    """在任意 buffer 上按布局取帧（纯逻辑，便于用 bytearray 做单测）。

    ``read()`` 返回 ``(frame, seq, torn)``：
    - ``frame`` 为 ``(H, W, 3)`` uint8 BGR 拷贝；撕裂/越界时为 ``None``；
    - ``seq`` 为写入方序号（裸帧模式下是内部自增计数）；
    - ``torn`` 表示本次因撕裂放弃（已计入 ``tear_drops``）。
    """

    def __init__(
        self,
        buf,
        width: int = 1366,
        height: int = 768,
        channels: int = 3,
        seq_policy: str = "auto",
        max_retries: int = 3,
    ) -> None:
        self._buf = buf
        self.layout = parse_layout(buf, width=width, height=height, channels=channels)
        if seq_policy == "auto":
            self.seq_policy = self.layout.seq_policy
        elif seq_policy in ("equal", "even", "none"):
            self.seq_policy = seq_policy
        else:
            raise ValueError(f"未知 seq_policy: {seq_policy}")
        self.max_retries = max(1, int(max_retries))
        self.tear_drops = 0
        self.frames_read = 0
        self._fallback_seq = 0

    # ---- 底层 ----
    def _slice(self, offset: int) -> np.ndarray | None:
        lay = self.layout
        end = offset + lay.stride * (lay.height - 1) + lay.width * lay.channels
        if offset < 0 or end > len(self._buf):
            return None
        arr = np.ndarray(
            (lay.height, lay.width, 3),
            dtype=np.uint8,
            buffer=self._buf,
            offset=offset,
            strides=(lay.stride, lay.channels, 1),
        )
        return arr.copy()

    def _seq(self) -> int:
        return _u64(self._buf, self.layout.seq_offset)

    def _slot(self) -> int:
        return _u32(self._buf, self.layout.slot_offset)

    # ---- 对外 ----
    def read(self) -> tuple[np.ndarray | None, int, bool]:
        if not self.layout.has_header or self.seq_policy == "none":
            frame = self._slice(self.layout.data_offset)
            self._fallback_seq += 1
            if frame is not None:
                self.frames_read += 1
            return frame, self._fallback_seq, False

        for _ in range(self.max_retries):
            seq_before = self._seq()
            slot = self._slot() % self.layout.slot_count
            offset = self.layout.data_offset + slot * self.layout.slot_size
            frame = self._slice(offset)
            seq_after = self._seq()
            if frame is None:
                continue
            stable = seq_before == seq_after
            if stable and self.seq_policy == "even" and (seq_before & 1):
                stable = False
            if stable:
                self.frames_read += 1
                return frame, seq_before, False

        self.tear_drops += 1
        return None, 0, True


def open_named_mapping(name: str = DEFAULT_SHM_NAME) -> mmap.mmap:
    """打开已存在的命名共享内存（只读）。

    Python 的 ``mmap(-1, 0, tagname=...)`` 在 Windows 上等价于
    ``CreateFileMapping(INVALID_HANDLE_VALUE, ..., 0, name)``：名字已存在时打开它，
    length=0 表示沿用现有大小。名字不存在会抛 ``OSError``。
    """
    errors: list[str] = []
    for variant in _NAME_VARIANTS:
        tag = variant.format(name=name)
        try:
            return mmap.mmap(-1, 0, tagname=tag, access=mmap.ACCESS_READ)
        except (OSError, ValueError) as exc:  # 名字不存在 / 平台不支持
            errors.append(f"{tag}: {exc}")
    raise FrameSourceError(
        "无法打开共享内存 " + name + "（已尝试 " + ", ".join(_NAME_VARIANTS) + "）：" + "; ".join(errors)
    )


class LocalKVMSharedFrameSource:
    """轮询 ``LocalKVM_Frame_v1`` 的帧源，接口与 ``ThreadedWindowCapture`` 对齐。

    只实现主循环用到的成员：``read`` / ``wait_new_frame`` / ``close`` /
    ``capture_mode`` / ``hwnd`` / ``is_minimized``。共享内存是拉模式，没有事件，
    因此 ``wait_new_frame`` 用 seq 变化 + 短睡眠轮询实现。
    """

    def __init__(
        self,
        name: str = DEFAULT_SHM_NAME,
        width: int = 1366,
        height: int = 768,
        channels: int = 3,
        target_fps: float = 60.0,
        seq_policy: str = "auto",
        max_retries: int = 3,
        poll_s: float = 0.001,
        open_retry_s: float = 2.0,
    ) -> None:
        self.name = name
        self.target_fps = float(target_fps)
        self.width = int(width)
        self.height = int(height)
        self.channels = int(channels)
        self.seq_policy = seq_policy
        self.max_retries = int(max_retries)
        self.poll_s = float(poll_s)

        self.capture_mode = "LocalKVM-SHM"
        self.hwnd = 0
        self.effective_hwnd = 0
        self.is_minimized = False
        self.latest_frame: np.ndarray | None = None
        self.frame_id = 0
        self.running = True

        self._lock = threading.Lock()
        self._mm: mmap.mmap | None = None
        self._reader: SharedFrameReader | None = None
        self._last_open_error: str | None = None
        self._open_deadline = time.perf_counter() + max(0.0, open_retry_s)
        self._next_emit = 0.0
        self._open(raise_if_missing=False)

    # ---- 打开 ----
    def _open(self, raise_if_missing: bool = True) -> bool:
        try:
            mm = open_named_mapping(self.name)
            reader = SharedFrameReader(
                mm,
                width=self.width,
                height=self.height,
                channels=self.channels,
                seq_policy=self.seq_policy,
                max_retries=self.max_retries,
            )
        except FrameSourceError as exc:
            self._last_open_error = str(exc)
            if raise_if_missing:
                raise
            return False
        with self._lock:
            self._mm = mm
            self._reader = reader
        self._last_open_error = None
        self.capture_mode = f"LocalKVM-SHM[{reader.layout.width}x{reader.layout.height}]"
        return True

    @property
    def available(self) -> bool:
        return self._reader is not None

    @property
    def last_error(self) -> str | None:
        return self._last_open_error

    def stats(self) -> dict:
        reader = self._reader
        return {
            "source": "local_kvm",
            "name": self.name,
            "available": reader is not None,
            "capture_mode": self.capture_mode,
            "frames_read": reader.frames_read if reader else 0,
            "tear_drops": reader.tear_drops if reader else 0,
            "tear_guard": reader.layout.tear_guard if reader else "none",
            "layout": (
                {
                    "width": reader.layout.width,
                    "height": reader.layout.height,
                    "channels": reader.layout.channels,
                    "stride": reader.layout.stride,
                    "slot_count": reader.layout.slot_count,
                    "has_header": reader.layout.has_header,
                }
                if reader
                else None
            ),
            "error": self._last_open_error,
        }

    # ---- 读取 ----
    def _pump(self) -> tuple[np.ndarray | None, int]:
        reader = self._reader
        if reader is None:
            if time.perf_counter() < self._open_deadline:
                self._open(raise_if_missing=False)
                reader = self._reader
            if reader is None:
                return None, 0
        frame, seq, torn = reader.read()
        if frame is not None:
            with self._lock:
                self.latest_frame = frame
                self.frame_id = int(seq) if seq else self.frame_id + 1
        return frame, self.frame_id

    def read(self) -> tuple[np.ndarray | None, bool, int]:
        frame, fid = self._pump()
        if frame is None:
            return self.latest_frame, False, self.frame_id
        return frame, False, fid

    def wait_new_frame(
        self, last_frame_id: int, timeout: float = 0.05
    ) -> tuple[np.ndarray | None, bool, int]:
        deadline = time.perf_counter() + max(0.0, timeout)
        while True:
            frame, fid = self._pump()
            if frame is not None and fid != last_frame_id:
                return frame, False, fid
            now = time.perf_counter()
            if now >= deadline:
                return self.latest_frame, False, self.frame_id
            # 无头裸帧的 seq 是内部计数，会一直「变」；按 target_fps 节流避免空转。
            if self._reader is not None and not self._reader.layout.has_header and self.target_fps > 0:
                self._next_emit = max(self._next_emit, now)
                sleep_s = min(self.poll_s, max(0.0, self._next_emit - now))
            else:
                sleep_s = self.poll_s
            if sleep_s > 0:
                time.sleep(sleep_s)

    def close(self) -> None:
        self.running = False
        with self._lock:
            reader, mm = self._reader, self._mm
            self._reader = None
            self._mm = None
        if mm is not None:
            try:
                mm.close()
            except (BufferError, OSError):
                # 仍有 ndarray 引用时 mmap 关不掉；进程退出会回收，这里不强行处理。
                pass
        del reader

    def __enter__(self) -> "LocalKVMSharedFrameSource":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.close()


def open_frame_source(settings, hwnd: int = 0, target_fps: float = 60.0):
    """按配置返回帧源；双机模式优先共享内存，失败则回退本地窗口抓屏。

    ``settings`` 可以是 ``SettingsManager``（有 ``get``）或普通 dict。
    双机模式且没有本地窗口（``hwnd <= 0``）时，共享内存打不开就返回 ``None``——
    这种情况下退到本地抓屏毫无意义（游戏根本不在本机）。
    """
    getter = settings.get if hasattr(settings, "get") else (lambda k, d=None: settings.get(k, d))

    def _cfg(key, default):
        try:
            value = getter(key, default)
        except Exception:
            value = default
        return default if value is None else value

    remote = bool(_cfg("remote_override_enabled", False))
    if remote:
        source = LocalKVMSharedFrameSource(
            name=str(_cfg("remote_shm_name", DEFAULT_SHM_NAME)),
            width=int(_cfg("remote_frame_width", 1366)),
            height=int(_cfg("remote_frame_height", 768)),
            channels=int(_cfg("remote_frame_channels", 3)),
            target_fps=target_fps,
        )
        if source.available:
            return source
        source.close()
        # 双机模式的硬约束：共享内存打不开就直接报错，绝不回退本地窗口抓屏。
        # 用户要求全程不抓本机游戏窗口；此时即使 hwnd > 0，那也是上次残留的窗口。
        return None

    if not hwnd:
        return None

    from tracker.window_capture import ThreadedWindowCapture  # 局部导入，避免非 Windows 环境导入即失败

    return ThreadedWindowCapture(hwnd=hwnd, client_only=True, target_fps=target_fps)
