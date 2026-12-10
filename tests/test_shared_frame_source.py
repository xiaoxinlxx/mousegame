"""LocalKVM 共享内存帧源的布局解析与防撕裂约束。

对端（maple）写什么布局我们控制不了，所以这里锁死两件事：
1. 带头部时按头部解释（尺寸/stride/槽/seq），不带时按裸帧解释；
2. seq 前后不一致（或写入期为奇数）就判撕裂并放弃该帧，绝不把混合画面交出去。
"""

import struct
import unittest

import numpy as np

from tracker.shared_frame_source import (
    MAGIC,
    FrameSourceError,
    SharedFrameReader,
    open_frame_source,
    parse_layout,
)

W, H, CH = 64, 48, 3
STRIDE = W * CH
SLOT = STRIDE * H
DATA_OFF = 64


def make_header_buffer(
    *,
    width=W,
    height=H,
    channels=CH,
    stride=STRIDE,
    seq=1,
    slot=0,
    slot_size=SLOT,
    flags=0x1,
    data_offset=DATA_OFF,
    slots=2,
    pad=0,
):
    buf = bytearray(data_offset + slot_size * slots + pad)
    struct.pack_into(
        "<IHHIIIIQIIIIQII",
        buf,
        0,
        MAGIC,
        1,
        64,
        width,
        height,
        channels,
        stride,
        seq,
        slot,
        slot_size,
        flags,
        data_offset,
        0,  # timestamp_ns
        0,
        0,
    )
    return buf


def fill_slot(buf, slot_index, value, slot_size=SLOT, data_offset=DATA_OFF):
    start = data_offset + slot_index * slot_size
    buf[start:start + slot_size] = bytes([value]) * slot_size


class HeaderLayoutTests(unittest.TestCase):
    def test_parses_header_fields(self):
        buf = make_header_buffer()
        lay = parse_layout(buf)
        self.assertTrue(lay.has_header)
        self.assertEqual((lay.width, lay.height, lay.channels), (W, H, CH))
        self.assertEqual(lay.stride, STRIDE)
        self.assertEqual(lay.slot_count, 2)
        self.assertEqual(lay.seq_policy, "equal")
        self.assertEqual(lay.tear_guard, "seq")

    def test_single_buffer_when_flag_clear(self):
        buf = make_header_buffer(flags=0x0, slots=1)
        lay = parse_layout(buf)
        self.assertEqual(lay.slot_count, 1)

    def test_odd_seq_policy_when_flag_set(self):
        buf = make_header_buffer(flags=0x3, slots=1)
        lay = parse_layout(buf)
        self.assertEqual(lay.seq_policy, "even")

    def test_stride_padding_is_respected(self):
        """stride 大于 width*channels 时按行偏移切片，不能按连续内存读。"""
        padded = STRIDE + 8
        buf = make_header_buffer(stride=padded, slot_size=padded * H, slots=1)
        start = DATA_OFF
        for row in range(H):
            row_off = start + row * padded
            buf[row_off:row_off + W * CH] = bytes([row % 256]) * (W * CH)
            buf[row_off + W * CH:row_off + padded] = b"\xff" * 8  # 填充区是垃圾值
        reader = SharedFrameReader(buf)
        frame, _seq, torn = reader.read()
        self.assertFalse(torn)
        self.assertIsNotNone(frame)
        self.assertEqual(frame.shape, (H, W, 3))
        # 每行都应是该行的值，填充区不能渗进来
        for row in (0, 1, H - 1):
            self.assertTrue(np.all(frame[row] == row % 256))

    def test_four_channel_frame_keeps_three(self):
        ch4 = 4
        stride4 = W * ch4
        slot4 = stride4 * H
        buf = make_header_buffer(channels=ch4, stride=stride4, slot_size=slot4, slots=1)
        start = DATA_OFF
        for row in range(H):
            for col in range(W):
                off = start + row * stride4 + col * ch4
                buf[off:off + 4] = bytes([10, 20, 30, 255])
        reader = SharedFrameReader(buf)
        frame, _seq, torn = reader.read()
        self.assertFalse(torn)
        self.assertEqual(frame.shape, (H, W, 3))
        self.assertTrue(np.all(frame[:, :, 0] == 10))
        self.assertTrue(np.all(frame[:, :, 2] == 30))

    def test_too_small_mapping_raises(self):
        buf = make_header_buffer(slots=1)
        # 把 data_offset 声明到映射之外
        struct.pack_into("<I", buf, 44, len(buf) + 1000)
        with self.assertRaises(FrameSourceError):
            parse_layout(buf)

    def test_bad_dimensions_raise(self):
        buf = make_header_buffer(width=0)
        with self.assertRaises(FrameSourceError):
            parse_layout(buf)


class BareFrameTests(unittest.TestCase):
    def test_bare_buffer_uses_config(self):
        buf = bytearray(W * H * CH)
        lay = parse_layout(buf, width=W, height=H, channels=CH)
        self.assertFalse(lay.has_header)
        self.assertEqual(lay.data_offset, 0)
        self.assertEqual(lay.tear_guard, "none")
        self.assertEqual(lay.seq_policy, "none")

    def test_bare_buffer_too_small_raises(self):
        buf = bytearray(10)
        with self.assertRaises(FrameSourceError):
            parse_layout(buf, width=W, height=H, channels=CH)

    def test_bare_buffer_reads_full_frame(self):
        buf = bytearray(W * H * CH)
        buf[:] = bytes([77]) * len(buf)
        reader = SharedFrameReader(buf, width=W, height=H, channels=CH)
        frame, seq, torn = reader.read()
        self.assertFalse(torn)
        self.assertEqual(frame.shape, (H, W, 3))
        self.assertTrue(np.all(frame == 77))
        self.assertGreater(seq, 0)


class TearGuardTests(unittest.TestCase):
    def test_stable_seq_returns_frame(self):
        buf = make_header_buffer(seq=4)
        fill_slot(buf, 0, 11)
        reader = SharedFrameReader(buf)
        frame, seq, torn = reader.read()
        self.assertFalse(torn)
        self.assertEqual(seq, 4)
        self.assertTrue(np.all(frame == 11))

    def test_seq_changed_mid_read_is_torn(self):
        """读前读后 seq 不一致 ⇒ 写入方正在写，必须放弃。"""
        buf = make_header_buffer(seq=4)

        original = SharedFrameReader._slice
        calls = {"n": 0}

        def flaky_slice(self, offset):
            calls["n"] += 1
            frame = original(self, offset)
            if calls["n"] == 1:
                struct.pack_into("<Q", buf, 24, 6)  # 拷贝期间对端又写了一帧
            return frame

        SharedFrameReader._slice = flaky_slice
        try:
            reader = SharedFrameReader(buf, max_retries=1)
            frame, _seq, torn = reader.read()
        finally:
            SharedFrameReader._slice = original
        self.assertTrue(torn)
        self.assertIsNone(frame)
        self.assertEqual(reader.tear_drops, 1)

    def test_retry_succeeds_after_transient_tear(self):
        buf = make_header_buffer(seq=2)
        fill_slot(buf, 0, 33)
        original = SharedFrameReader._slice
        calls = {"n": 0}

        def flaky_slice(self, offset):
            calls["n"] += 1
            frame = original(self, offset)
            if calls["n"] == 1:
                struct.pack_into("<Q", buf, 24, 3)  # 第一次读被撕裂
            return frame

        SharedFrameReader._slice = flaky_slice
        try:
            reader = SharedFrameReader(buf, max_retries=3)
            frame, seq, torn = reader.read()
        finally:
            SharedFrameReader._slice = original
        self.assertFalse(torn)
        self.assertEqual(seq, 3)
        self.assertTrue(np.all(frame == 33))
        self.assertEqual(reader.tear_drops, 0)

    def test_even_policy_rejects_odd_seq(self):
        buf = make_header_buffer(seq=5, flags=0x3, slots=1)
        fill_slot(buf, 0, 9)
        reader = SharedFrameReader(buf, max_retries=1)
        frame, _seq, torn = reader.read()
        self.assertTrue(torn)
        self.assertIsNone(frame)

        struct.pack_into("<Q", buf, 24, 6)
        frame, seq, torn = reader.read()
        self.assertFalse(torn)
        self.assertEqual(seq, 6)
        self.assertTrue(np.all(frame == 9))


class SlotTests(unittest.TestCase):
    def test_slot_index_selects_data(self):
        buf = make_header_buffer(seq=8, slot=1)
        fill_slot(buf, 0, 1)
        fill_slot(buf, 1, 2)
        reader = SharedFrameReader(buf)
        frame, _seq, torn = reader.read()
        self.assertFalse(torn)
        self.assertTrue(np.all(frame == 2))

        struct.pack_into("<I", buf, 32, 0)
        struct.pack_into("<Q", buf, 24, 9)
        frame, _seq, torn = reader.read()
        self.assertFalse(torn)
        self.assertTrue(np.all(frame == 1))

    def test_slot_index_wraps(self):
        buf = make_header_buffer(seq=8, slot=5)
        fill_slot(buf, 1, 7)
        reader = SharedFrameReader(buf)
        frame, _seq, torn = reader.read()
        self.assertFalse(torn)
        self.assertTrue(np.all(frame == 7), "越界槽号应取模到有效槽")


class OpenFrameSourceTests(unittest.TestCase):
    """双机模式的硬约束：共享内存打不开时绝不回退本地窗口抓屏。"""

    def test_remote_mode_never_falls_back_to_local_capture(self):
        settings = {
            "remote_override_enabled": True,
            "remote_shm_name": "LocalKVM_Definitely_Not_Exist_v1",
            "remote_frame_width": 1366,
            "remote_frame_height": 768,
            "remote_frame_channels": 3,
        }
        # 即使带着一个「上次残留」的 hwnd，也不能退到 ThreadedWindowCapture
        self.assertIsNone(open_frame_source(settings, hwnd=12345, target_fps=30.0))

    def test_local_mode_without_hwnd_returns_none(self):
        self.assertIsNone(open_frame_source({"remote_override_enabled": False}, hwnd=0))

    def test_remote_flag_defaults_to_false(self):
        # 没有这个键时必须按本地模式走（hwnd=0 -> None），不能默认进双机
        self.assertIsNone(open_frame_source({}, hwnd=0))


class LkvmV1StandardLayoutTests(unittest.TestCase):
    """SKILL.md Phase 1 / maple LkvmShmWriter 标准 LKVM v1 64B 头部（<4sIIIIIIIQQI12x）。"""

    HEADER = struct.Struct("<4sIIIIIIIQQI12x")

    def _make_lkvm_v1(self, w=64, h=64, fmt=1, seq=1, slot=0, pid=12345, val=42):
        ch = 4 if fmt in (3, 5) else 3
        slot_size = max(6144, ((w * h * ch + 4095) // 4096) * 4096)
        buf = bytearray(64 + 2 * slot_size)
        dlen = w * h * ch
        self.HEADER.pack_into(buf, 0, b"LKVM", 1, slot_size, slot, w, h, fmt, dlen, seq, 999999, pid)
        off = 64 + slot * slot_size
        buf[off : off + dlen] = bytes([val]) * dlen
        return buf, slot_size

    def test_parses_standard_lkvm_v1_and_reads_bgr(self):
        buf, slot_size = self._make_lkvm_v1(w=64, h=64, fmt=1, seq=3, slot=1, pid=2222, val=88)
        lay = parse_layout(buf)
        self.assertEqual(lay.header_format, "lkvm_v1")
        self.assertEqual((lay.width, lay.height, lay.channels), (64, 64, 3))
        self.assertEqual(lay.slot_size, slot_size)
        reader = SharedFrameReader(buf)
        frame, seq, torn = reader.read()
        self.assertFalse(torn)
        self.assertEqual(seq, 3)
        self.assertIsNotNone(frame)
        self.assertEqual(frame.shape, (64, 64, 3))
        self.assertTrue(np.all(frame == 88))
        self.assertEqual(reader.writer_pid, 2222)

    def test_lkvm_v1_writer_pid_zero_signals_closed(self):
        buf, _ = self._make_lkvm_v1(w=64, h=64, fmt=1, seq=5, slot=0, pid=0, val=10)
        reader = SharedFrameReader(buf)
        frame, seq, torn = reader.read()
        self.assertIsNone(frame)
        self.assertEqual(seq, 0)
        self.assertFalse(torn)
        self.assertTrue(reader.writer_closed)

    def test_lkvm_v1_empty_init_then_first_frame(self):
        slot_size = max(6144, ((64 * 64 * 3 + 4095) // 4096) * 4096)
        buf = bytearray(64 + 2 * slot_size)
        self.HEADER.pack_into(buf, 0, b"LKVM", 1, slot_size, 0, 0, 0, 1, 0, 0, 0, 3333)
        reader = SharedFrameReader(buf)
        f0, seq0, torn0 = reader.read()
        self.assertIsNone(f0)
        self.assertEqual(seq0, 0)
        self.assertFalse(torn0)

        # 首帧写入后立刻读出并更新尺寸
        dlen = 64 * 64 * 3
        buf[64 : 64 + dlen] = bytes([55]) * dlen
        self.HEADER.pack_into(buf, 0, b"LKVM", 1, slot_size, 0, 64, 64, 1, dlen, 1, 1000, 3333)
        f1, seq1, torn1 = reader.read()
        self.assertFalse(torn1)
        self.assertEqual(seq1, 1)
        self.assertEqual(f1.shape, (64, 64, 3))
        self.assertTrue(np.all(f1 == 55))


if __name__ == "__main__":
    unittest.main()
