"""LocalKVM 共享内存帧源（双机模式专用）。

背景：双机模式下画面由外部本地进程提供：通用共享内存画面输出（`LocalKVM_Frame_v1`，
供外部本地进程只读订阅）送来 1366×768 还原帧。本模块只做「取图」：不抓本地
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

import ctypes
import mmap
from multiprocessing.shared_memory import SharedMemory
import os
import struct
import threading
import time
from dataclasses import dataclass

import numpy as np

LAST_OPEN_ERROR: str | None = None


def get_last_open_error() -> str | None:
    """返回最近一次 ``open_frame_source`` / ``open_named_mapping`` 失败的详细错误。"""
    return LAST_OPEN_ERROR


class _Win32ReadOnlyMapping:
    """Windows 纯只读命名共享内存视图（``OpenFileMapping`` + ``MapViewOfFile(FILE_MAP_READ)``）。

    不调用 ``CreateFileMappingW`` / ``mmap(-1, size, tagname=...)``，避免：
      1. ``mmap(-1, 0, tagname=...)`` 的 ``WinError 87``；
      2. ``SharedMemory(create=False)`` 内部二次调用 ``mmap(-1, size, tagname=...)``
         申请写/创建权限导致的跨进程 ``WinError 5（拒绝访问）``。
    严格只读，零 ``create=True``、零 ``unlink()``。
    """

    def __init__(self, name: str) -> None:
        import _winapi

        self._winapi = _winapi
        self._p_buf = 0
        self._raw = None
        self.buf = None
        self.name = name
        self.size = 0

        h_map = _winapi.OpenFileMapping(_winapi.FILE_MAP_READ, False, name)
        try:
            p_buf = _winapi.MapViewOfFile(h_map, _winapi.FILE_MAP_READ, 0, 0, 0)
        finally:
            _winapi.CloseHandle(h_map)
        try:
            size = int(_winapi.VirtualQuerySize(p_buf))
            if size <= 0:
                raise OSError(f"共享内存视图大小为 0: {name}")
            raw = (ctypes.c_ubyte * size).from_address(p_buf)
            mv = memoryview(raw)
        except Exception:
            _winapi.UnmapViewOfFile(p_buf)
            raise
        self._p_buf = p_buf
        self._raw = raw
        self.buf = mv
        self.size = size

    def close(self) -> None:
        mv, self.buf = self.buf, None
        if mv is not None:
            try:
                mv.release()
            except Exception:
                pass
        self._raw = None
        p_buf, self._p_buf = self._p_buf, 0
        if p_buf:
            try:
                self._winapi.UnmapViewOfFile(p_buf)
            except Exception:
                pass

MAGIC = 0x4D564B4C  # "LKVM"（小端）
MAGIC_BYTES = b"LKVM"
HEADER_SIZE_V1 = 64
LKVM_V1_HEADER_STRUCT = struct.Struct("<4sIIIIIIIQQI12x")
LKVM_MIN_SLOT_SIZE = 6144
LKVM_MAX_SLOT_SIZE = 64 * 1024 * 1024
LKVM_MAX_DATA_LEN = 35389440
FMT_BGR = 1
FMT_BGRA = 3
FMT_RGB = 4
FMT_RGBA = 5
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
    header_format: str = "legacy"  # "lkvm_v1" / "legacy" / "bare"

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
        # 优先识别 SKILL.md Phase 1 / maple LkvmShmWriter 标准 LKVM v1 头部（<4sIIIIIIIQQI12x）：
        # u32 version==1 → offset 6..7 为 0（旧自定义头在 offset 6..7 写 u16 header_size=64）。
        if _u32(buf, 4) == 1 and _u16(buf, 6) == 0:
            (
                _magic, _ver, slot_size, _active_slot,
                head_w, head_h, fmt_code, data_len, _seq, _ts_ns, _writer_pid,
            ) = LKVM_V1_HEADER_STRUCT.unpack_from(buf, 0)
            if not (LKVM_MIN_SLOT_SIZE <= slot_size <= LKVM_MAX_SLOT_SIZE):
                raise FrameSourceError(f"LKVM v1 槽容量非法：slot_size={slot_size}")
            if HEADER_SIZE_V1 + 2 * slot_size > size:
                raise FrameSourceError(
                    f"LKVM v1 映射过小：{size} < {HEADER_SIZE_V1 + 2 * slot_size}"
                )
            # 写入端刚初始化（seq=0 或 w=h=0）时暂用配置尺寸占位，首帧到来后由 read() 动态更新
            if head_w == 0 or head_h == 0:
                eff_w = max(64, int(width))
                eff_h = max(64, int(height))
                eff_ch = 4 if int(channels) == 4 else 3
            else:
                if not (64 <= head_w <= MAX_FRAME_DIM and 64 <= head_h <= MAX_FRAME_DIM):
                    raise FrameSourceError(f"LKVM v1 尺寸非法：{head_w}x{head_h}")
                if fmt_code not in (FMT_BGR, FMT_BGRA, FMT_RGB, FMT_RGBA):
                    raise FrameSourceError(f"LKVM v1 暂不支持像素格式 fmt_code={fmt_code}")
                eff_ch = 4 if fmt_code in (FMT_BGRA, FMT_RGBA) else 3
                expected_len = head_w * head_h * eff_ch
                if data_len != expected_len or data_len > slot_size or data_len > LKVM_MAX_DATA_LEN:
                    raise FrameSourceError(
                        f"LKVM v1 负载长度不匹配：data_len={data_len}, expected={expected_len}, slot_size={slot_size}"
                    )
                eff_w, eff_h = head_w, head_h
            return FrameLayout(
                width=eff_w,
                height=eff_h,
                channels=eff_ch,
                stride=eff_w * eff_ch,
                data_offset=HEADER_SIZE_V1,
                slot_size=slot_size,
                slot_count=2,
                seq_offset=32,
                slot_offset=12,
                seq_policy="equal",
                has_header=True,
                header_format="lkvm_v1",
            )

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
            header_format="legacy",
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
        header_format="bare",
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
        self.writer_closed = False
        self.writer_pid = 0
        self.last_pid = 0
        self.last_seq = 0
        self.restarts = 0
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

    def _record_frame_state(self, seq: int, pid: int = 0) -> None:
        """同步最新 writer_pid 与 seq；检测到换进程或 seq 回退时重置 last_seq。"""
        restarted = False
        if pid != 0:
            if self.last_pid != 0 and pid != self.last_pid:
                self.last_seq = 0
                restarted = True
            self.last_pid = pid
        if seq > 0 and self.last_seq > 0 and seq < self.last_seq:
            self.last_seq = 0
            restarted = True
        if restarted:
            self.restarts += 1
        if seq > 0:
            self.last_seq = int(seq)

    def _read_lkvm_v1(self) -> tuple[np.ndarray | None, int, bool]:
        """SKILL.md Phase 1 标准 LKVM v1 防撕裂读（支持 Case A 静止 / Case B 推进 1 帧至对槽）。"""
        buf = self._buf
        buf_len = len(buf)
        for _ in range(self.max_retries):
            h1 = LKVM_V1_HEADER_STRUCT.unpack_from(buf, 0)
            magic1, ver1, slot_size1, slot1, w1, h1_px, fmt1, dlen1, seq1, _ts1, pid1 = h1
            if magic1 != MAGIC_BYTES or ver1 != 1:
                self.writer_closed = True
                self.writer_pid = 0
                return None, 0, False
            self.writer_pid = int(pid1)
            if pid1 == 0:
                self.writer_closed = True
                return None, 0, False
            self.writer_closed = False
            if (
                seq1 == 0
                or not (64 <= w1 <= MAX_FRAME_DIM and 64 <= h1_px <= MAX_FRAME_DIM)
                or slot1 not in (0, 1)
            ):
                return None, 0, False
            if fmt1 not in (FMT_BGR, FMT_BGRA, FMT_RGB, FMT_RGBA):
                return None, 0, False
            ch = 4 if fmt1 in (FMT_BGRA, FMT_RGBA) else 3
            expected = w1 * h1_px * ch
            offset = HEADER_SIZE_V1 + slot1 * slot_size1
            if dlen1 != expected or dlen1 > slot_size1 or offset + dlen1 > buf_len:
                continue

            raw = np.ndarray(
                (h1_px, w1, ch),
                dtype=np.uint8,
                buffer=buf,
                offset=offset,
            ).copy()

            h2 = LKVM_V1_HEADER_STRUCT.unpack_from(buf, 0)
            magic2, ver2, slot_size2, slot2, w2, h2_px, fmt2, dlen2, seq2, _ts2, pid2 = h2
            if magic2 != MAGIC_BYTES or ver2 != 1 or pid2 == 0:
                self.writer_closed = True
                self.writer_pid = 0
                return None, 0, False
            same_geom = (
                slot_size2 == slot_size1
                and w2 == w1
                and h2_px == h1_px
                and fmt2 == fmt1
                and dlen2 == dlen1
            )
            case_a = same_geom and seq2 == seq1 and slot2 == slot1
            case_b = same_geom and seq2 == seq1 + 1 and slot2 == (1 - slot1)
            if case_a or case_b:
                if fmt1 == FMT_BGRA:
                    frame = np.ascontiguousarray(raw[:, :, :3])
                elif fmt1 == FMT_RGB:
                    frame = np.ascontiguousarray(raw[:, :, ::-1])
                elif fmt1 == FMT_RGBA:
                    frame = np.ascontiguousarray(raw[:, :, 2::-1])
                else:
                    frame = raw
                if (self.layout.width, self.layout.height, self.layout.channels) != (w1, h1_px, ch):
                    self.layout = FrameLayout(
                        width=w1,
                        height=h1_px,
                        channels=ch,
                        stride=w1 * ch,
                        data_offset=HEADER_SIZE_V1,
                        slot_size=slot_size1,
                        slot_count=2,
                        seq_offset=32,
                        slot_offset=12,
                        seq_policy="equal",
                        has_header=True,
                        header_format="lkvm_v1",
                    )
                self.frames_read += 1
                self._record_frame_state(int(seq1), pid=int(pid1))
                return frame, int(seq1), False

        self.tear_drops += 1
        return None, 0, True

    # ---- 对外 ----
    def read(self) -> tuple[np.ndarray | None, int, bool]:
        if self.layout.header_format == "lkvm_v1":
            return self._read_lkvm_v1()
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
                self._record_frame_state(int(seq_before))
                return frame, seq_before, False

        self.tear_drops += 1
        return None, 0, True


def open_named_mapping(name: str = DEFAULT_SHM_NAME):
    """打开已存在的命名共享内存（严格只读附着，绝不 ``create=True`` 或 ``unlink``）。

    Windows 优先走纯只读 ``OpenFileMapping(FILE_MAP_READ)`` + ``MapViewOfFile(FILE_MAP_READ)``，
    彻底规避 ``mmap(-1, 0)`` 的 ``WinError 87`` 以及 ``SharedMemory(create=False)`` 内部
    ``mmap(-1, size)`` 触发的跨进程 ``WinError 5``。
    """
    global LAST_OPEN_ERROR
    errors: list[str] = []
    for variant in _NAME_VARIANTS:
        tag = variant.format(name=name)
        try:
            if os.name == "nt":
                mapping = _Win32ReadOnlyMapping(tag)
            else:
                mapping = SharedMemory(name=tag, create=False)
            LAST_OPEN_ERROR = None
            return mapping
        except (FileNotFoundError, PermissionError, OSError, ValueError) as exc:
            errors.append(f"{tag}: {exc}")
    msg = (
        "无法打开共享内存 " + name + "（已尝试 " + ", ".join(_NAME_VARIANTS) + "）：" + "; ".join(errors)
    )
    LAST_OPEN_ERROR = msg
    raise FrameSourceError(msg)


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
        reopen_interval_s: float = 0.5,
        clock=None,
        opener=None,
    ) -> None:
        self.name = name
        self.target_fps = float(target_fps)
        self.width = int(width)
        self.height = int(height)
        self.channels = int(channels)
        self.seq_policy = seq_policy
        self.max_retries = int(max_retries)
        self.poll_s = float(poll_s)
        self.reopen_interval_s = max(0.05, float(reopen_interval_s))
        self._clock = clock or time.perf_counter
        self._opener = opener or open_named_mapping

        self.capture_mode = "LocalKVM-SHM"
        self.hwnd = 0
        self.effective_hwnd = 0
        self.is_minimized = False
        self.latest_frame: np.ndarray | None = None
        self.frame_id = 0
        self.last_pid = 0
        self.last_seq = 0
        self.reconnect_count = 0
        self.restart_count = 0
        self.running = True

        self._lock = threading.RLock()
        self._shm: SharedMemory | None = None
        self._reader: SharedFrameReader | None = None
        self._last_open_error: str | None = None
        self._open_deadline = self._clock() + max(0.0, open_retry_s)
        self._next_reopen_at = 0.0
        self._next_emit = 0.0
        self._seen_lkvm_v1 = False
        self._waiting_reconnect = False
        self._was_disconnected = False
        self._open(raise_if_missing=False)

    # ---- 打开 ----
    def _is_uninitialized_lkvm_buffer(self, buf) -> bool:
        """判定共享内存是否处于 LKVM 未就绪状态（writer_pid=0 或头部刚清零）。"""
        buf_len = len(buf)
        if buf_len < HEADER_SIZE_V1:
            return self._seen_lkvm_v1
        magic = _u32(buf, 0)
        if magic == MAGIC and _u32(buf, 4) == 1 and _u16(buf, 6) == 0:
            self._seen_lkvm_v1 = True
            pid = LKVM_V1_HEADER_STRUCT.unpack_from(buf, 0)[10]
            return pid == 0
        if self._seen_lkvm_v1:
            return True
        if self.seq_policy != "none" and buf_len >= HEADER_SIZE_V1 + 2 * LKVM_MIN_SLOT_SIZE:
            if bytes(buf[:HEADER_SIZE_V1]) == b"\x00" * HEADER_SIZE_V1:
                probe_end = min(buf_len, HEADER_SIZE_V1 + 256)
                if bytes(buf[HEADER_SIZE_V1:probe_end]) == b"\x00" * (probe_end - HEADER_SIZE_V1):
                    return True
        return False

    def _open(self, raise_if_missing: bool = True) -> bool:
        shm = None
        try:
            shm = self._opener(self.name)
            if self._is_uninitialized_lkvm_buffer(shm.buf):
                raise FrameSourceError("写入端已关闭或未就绪（writer_pid=0），等待重连")
            reader = SharedFrameReader(
                shm.buf,
                width=self.width,
                height=self.height,
                channels=self.channels,
                seq_policy=self.seq_policy,
                max_retries=self.max_retries,
            )
            if reader.layout.header_format == "lkvm_v1":
                self._seen_lkvm_v1 = True
        except FrameSourceError as exc:
            if shm is not None:
                try:
                    shm.close()
                except Exception:
                    pass
            self._last_open_error = str(exc)
            if raise_if_missing:
                raise
            return False
        with self._lock:
            old_shm = self._shm
            old_reader = self._reader
            self._shm = shm
            self._reader = reader
            self._waiting_reconnect = False
            if self._was_disconnected:
                self.reconnect_count += 1
                self.last_seq = 0
                self._was_disconnected = False
        if old_reader is not None:
            old_reader._buf = None
            del old_reader
        if old_shm is not None:
            try:
                old_shm.close()
            except (BufferError, OSError):
                pass
        self._last_open_error = None
        self.capture_mode = f"LocalKVM-SHM[{reader.layout.width}x{reader.layout.height}]"
        return True

    def _drop_handle(self, clear_latest: bool = False) -> None:
        with self._lock:
            reader, shm = self._reader, self._shm
            self._reader = None
            self._shm = None
            if clear_latest:
                self.latest_frame = None
        if reader is not None:
            reader._buf = None
            del reader
        if shm is not None:
            try:
                shm.close()
            except (BufferError, OSError):
                pass

    @property
    def available(self) -> bool:
        return self._reader is not None

    @property
    def last_error(self) -> str | None:
        return self._last_open_error

    def stats(self) -> dict:
        with self._lock:
            reader = self._reader
            return {
                "source": "local_kvm",
                "name": self.name,
                "available": reader is not None,
                "waiting_reconnect": self._waiting_reconnect,
                "capture_mode": self.capture_mode,
                "frames_read": reader.frames_read if reader else 0,
                "tear_drops": reader.tear_drops if reader else 0,
                "tear_guard": reader.layout.tear_guard if reader else "none",
                "header_format": reader.layout.header_format if reader else None,
                "writer_pid": reader.writer_pid if reader else 0,
                "last_pid": self.last_pid,
                "last_seq": self.last_seq,
                "reconnect_count": self.reconnect_count,
                "restart_count": self.restart_count,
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
        with self._lock:
            reader = self._reader
            if reader is None:
                now = self._clock()
                if now >= self._next_reopen_at:
                    self._next_reopen_at = now + self.reopen_interval_s
                    self._open(raise_if_missing=False)
                    reader = self._reader
                if reader is None:
                    return None, self.frame_id

            frame, seq, _torn = reader.read()
            if reader.writer_closed:
                # 写入端已优雅退出（writer_pid=0），释放旧句柄以便对端重启后自动重连
                self._last_open_error = "写入端已关闭（writer_pid=0），等待重连"
                self._drop_handle(clear_latest=True)
                self._waiting_reconnect = True
                self._was_disconnected = True
                self._next_reopen_at = self._clock() + self.reopen_interval_s
                self.capture_mode = "LocalKVM-SHM[等待重连]"
                return None, self.frame_id
            if frame is None:
                return None, self.frame_id

            cur_pid = int(reader.writer_pid)
            seq_int = int(seq) if seq else 0
            restarted = False
            if cur_pid != 0:
                if self.last_pid != 0 and cur_pid != self.last_pid:
                    self.last_seq = 0
                    restarted = True
                self.last_pid = cur_pid
            if self.last_seq > 0 and 0 < seq_int < self.last_seq:
                self.last_seq = 0
                restarted = True
            if restarted:
                self.restart_count += 1

            # 有头帧且 seq 与上一次一致时，说明对端未出新帧（或多消费者重读），保持 frame_id 不变
            if reader.layout.has_header and seq_int > 0 and seq_int == self.last_seq:
                return self.latest_frame, self.frame_id

            if seq_int > 0:
                self.last_seq = seq_int
            self.capture_mode = f"LocalKVM-SHM[{frame.shape[1]}x{frame.shape[0]}]"
            self.latest_frame = frame
            self.frame_id += 1
            return frame, self.frame_id

    def read(self) -> tuple[np.ndarray | None, bool, int]:
        frame, fid = self._pump()
        if frame is None:
            with self._lock:
                return self.latest_frame, False, self.frame_id
        return frame, False, fid

    def wait_new_frame(
        self, last_frame_id: int, timeout: float = 0.05
    ) -> tuple[np.ndarray | None, bool, int]:
        deadline = self._clock() + max(0.0, timeout)
        while True:
            frame, fid = self._pump()
            if frame is not None and fid != last_frame_id:
                return frame, False, fid
            now = self._clock()
            with self._lock:
                reader = self._reader
                has_header = reader.layout.has_header if reader is not None else True
                latest = self.latest_frame
                cur_fid = self.frame_id
            if now >= deadline:
                return latest, False, cur_fid
            # 无头裸帧的 seq 是内部计数，会一直「变」；按 target_fps 节流避免空转。
            if reader is not None and not has_header and self.target_fps > 0:
                self._next_emit = max(self._next_emit, now)
                sleep_s = min(self.poll_s, max(0.0, self._next_emit - now))
            else:
                sleep_s = self.poll_s
            if sleep_s > 0:
                time.sleep(sleep_s)

    def close(self) -> None:
        self.running = False
        self._waiting_reconnect = False
        self._drop_handle(clear_latest=True)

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
        global LAST_OPEN_ERROR
        source = LocalKVMSharedFrameSource(
            name=str(_cfg("remote_shm_name", DEFAULT_SHM_NAME)),
            width=int(_cfg("remote_frame_width", 1366)),
            height=int(_cfg("remote_frame_height", 768)),
            channels=int(_cfg("remote_frame_channels", 3)),
            target_fps=target_fps,
        )
        if source.available:
            LAST_OPEN_ERROR = None
            return source
        LAST_OPEN_ERROR = source.last_error
        source.close()
        # 双机模式的硬约束：共享内存打不开就直接报错，绝不回退本地窗口抓屏。
        # 用户要求全程不抓本机游戏窗口；此时即使 hwnd > 0，那也是上次残留的窗口。
        return None

    if not hwnd:
        return None

    from tracker.window_capture import ThreadedWindowCapture  # 局部导入，避免非 Windows 环境导入即失败

    return ThreadedWindowCapture(hwnd=hwnd, client_only=True, target_fps=target_fps)
