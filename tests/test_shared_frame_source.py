"""LocalKVM 共享内存帧源的布局解析与防撕裂约束。

对端（maple）写什么布局我们控制不了，所以这里锁死两件事：
1. 带头部时按头部解释（尺寸/stride/槽/seq），不带时按裸帧解释；
2. seq 前后不一致（或写入期为奇数）就判撕裂并放弃该帧，绝不把混合画面交出去。
"""

import struct
import time
import unittest

import numpy as np

from tracker.shared_frame_source import (
    MAGIC,
    FrameSourceError,
    LocalKVMSharedFrameSource,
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


class _FakeShmMapping:
    """模拟命名共享内存句柄，用于验证断开释放与重启重开。"""

    def __init__(self, buf: bytearray) -> None:
        self.buf = buf
        self.closed = False

    def close(self) -> None:
        self.closed = True


class ProducerRestartReconnectTests(unittest.TestCase):
    """验证生产者退出（writer_pid=0）释放句柄、0.5s 重试重连与 PID/seq 回退恢复。"""

    HEADER = struct.Struct("<4sIIIIIIIQQI12x")

    def _new_lkvm_buf(self, max_w: int = 80, max_h: int = 64) -> tuple[bytearray, int]:
        slot_size = max(6144, ((max_w * max_h * 3 + 4095) // 4096) * 4096)
        return bytearray(64 + 2 * slot_size), slot_size

    def _write_frame(
        self,
        buf: bytearray,
        slot_size: int,
        *,
        w: int,
        h: int,
        seq: int,
        slot: int,
        pid: int,
        val: int,
    ) -> None:
        dlen = w * h * 3
        if dlen > 0:
            off = 64 + slot * slot_size
            buf[off : off + dlen] = bytes([val]) * dlen
        self.HEADER.pack_into(buf, 0, b"LKVM", 1, slot_size, slot, w, h, 1, dlen, seq, 1000 + seq, pid)

    def test_exit_releases_handle_polls_every_half_sec_and_recovers_after_restart(self):
        buf1, slot_size = self._new_lkvm_buf()
        self._write_frame(buf1, slot_size, w=64, h=64, seq=10, slot=0, pid=1001, val=21)

        fake_clock = [0.0]
        state = {"shm_present": True, "buf": buf1, "handles": [], "open_calls": 0}

        def opener(_name: str):
            state["open_calls"] += 1
            if not state["shm_present"]:
                raise FrameSourceError("映射尚未重建")
            h = _FakeShmMapping(state["buf"])
            state["handles"].append(h)
            return h

        src = LocalKVMSharedFrameSource(
            name="FakeLocalKVM",
            width=64,
            height=64,
            reopen_interval_s=0.5,
            clock=lambda: fake_clock[0],
            opener=opener,
        )
        self.addCleanup(src.close)
        self.assertTrue(src.available)
        self.assertEqual(state["open_calls"], 1)

        # 1) 正常读取第 1 帧
        f1, is_min1, fid1 = src.wait_new_frame(0, timeout=0.0)
        self.assertFalse(is_min1)
        self.assertEqual(fid1, 1)
        self.assertEqual(f1.shape, (64, 64, 3))
        self.assertTrue(np.all(f1 == 21))
        self.assertEqual(src.last_pid, 1001)
        self.assertEqual(src.last_seq, 10)

        # 2) maple 退出：writer_pid=0 -> 释放旧句柄，进入等待重连状态，不再吐出旧帧
        self._write_frame(buf1, slot_size, w=64, h=64, seq=10, slot=0, pid=0, val=21)
        state["shm_present"] = False
        f_closed, _, fid_closed = src.read()
        self.assertIsNone(f_closed)
        self.assertEqual(fid_closed, fid1)
        self.assertTrue(state["handles"][0].closed)
        self.assertFalse(src.available)
        self.assertTrue(src.stats()["waiting_reconnect"])
        calls_at_close = state["open_calls"]

        # 3) 未满 0.5s 不重开；每过 0.5s 尝试重开 1 次，且全零头或 pid=0 时不退化成 bare 帧
        fake_clock[0] = 0.2
        src.read()
        self.assertEqual(state["open_calls"], calls_at_close)

        # 0.5s：对端刚建段（全零缓冲），应拒绝并立即关闭临时句柄
        buf2, slot_size2 = self._new_lkvm_buf()
        state["shm_present"] = True
        state["buf"] = buf2
        fake_clock[0] = 0.5
        f_zero, _, _ = src.read()
        self.assertIsNone(f_zero)
        self.assertEqual(state["open_calls"], calls_at_close + 1)
        self.assertTrue(state["handles"][-1].closed)
        self.assertFalse(src.available)

        # 1.0s：对端写出 LKVM 头但 writer_pid=0，仍拒绝并释放句柄
        self._write_frame(buf2, slot_size2, w=80, h=64, seq=1, slot=0, pid=0, val=33)
        fake_clock[0] = 1.0
        f_pid0, _, _ = src.read()
        self.assertIsNone(f_pid0)
        self.assertEqual(state["open_calls"], calls_at_close + 2)
        self.assertTrue(state["handles"][-1].closed)

        # 1.5s：新进程 pid=2002 启动，先写入 w=0,h=0,seq=0 占位头 -> 重连成功但暂不出空帧
        self._write_frame(buf2, slot_size2, w=0, h=0, seq=0, slot=0, pid=2002, val=0)
        fake_clock[0] = 1.5
        f_init, _, _ = src.wait_new_frame(fid_closed, timeout=0.0)
        self.assertIsNone(f_init)
        self.assertTrue(src.available)
        self.assertFalse(state["handles"][-1].closed)
        self.assertFalse(src.stats()["waiting_reconnect"])
        self.assertEqual(src.reconnect_count, 1)

        # 4) 新进程发出 seq=1（80x64）-> 无缝恢复出图，frame_id 单调递增且捕获模式更新
        self._write_frame(buf2, slot_size2, w=80, h=64, seq=1, slot=0, pid=2002, val=77)
        f2, _, fid2 = src.wait_new_frame(fid_closed, timeout=0.0)
        self.assertIsNotNone(f2)
        self.assertEqual(f2.shape, (64, 80, 3))
        self.assertTrue(np.all(f2 == 77))
        self.assertGreater(fid2, fid1)
        self.assertEqual(src.last_pid, 2002)
        self.assertEqual(src.last_seq, 1)
        self.assertEqual(src.restart_count, 1)
        self.assertEqual(src.capture_mode, "LocalKVM-SHM[80x64]")

        # 5) 后续帧 seq=2 正常递增
        self._write_frame(buf2, slot_size2, w=80, h=64, seq=2, slot=1, pid=2002, val=88)
        f3, _, fid3 = src.wait_new_frame(fid2, timeout=0.0)
        self.assertEqual(fid3, fid2 + 1)
        self.assertTrue(np.all(f3 == 88))

    def test_in_place_pid_change_and_seq_reset_without_zero_pid_pause(self):
        buf, slot_size = self._new_lkvm_buf()
        self._write_frame(buf, slot_size, w=64, h=64, seq=50, slot=0, pid=1001, val=11)

        src = LocalKVMSharedFrameSource(
            name="FakeInPlace",
            width=64,
            height=64,
            opener=lambda _n: _FakeShmMapping(buf),
        )
        self.addCleanup(src.close)

        f1, _, fid1 = src.wait_new_frame(0, timeout=0.0)
        self.assertTrue(np.all(f1 == 11))
        self.assertEqual((src.last_pid, src.last_seq), (1001, 50))

        # 读端未采到 pid=0，对端直接原地重启为 pid=2002 且 seq 从 1 重新开始
        self._write_frame(buf, slot_size, w=64, h=64, seq=1, slot=1, pid=2002, val=22)
        f2, _, fid2 = src.wait_new_frame(fid1, timeout=0.0)
        self.assertTrue(np.all(f2 == 22))
        self.assertGreater(fid2, fid1)
        self.assertEqual((src.last_pid, src.last_seq, src.restart_count), (2002, 1, 1))

        # 即使 seq 恰好同为 1，但 writer_pid 再次切换（2002 -> 3003），也必须识别为新帧
        self._write_frame(buf, slot_size, w=64, h=64, seq=1, slot=0, pid=3003, val=33)
        f3, _, fid3 = src.wait_new_frame(fid2, timeout=0.0)
        self.assertTrue(np.all(f3 == 33))
        self.assertGreater(fid3, fid2)
        self.assertEqual((src.last_pid, src.last_seq, src.restart_count), (3003, 1, 2))

    def test_same_pid_seq_rollback_resets_last_seq_in_reader_and_source(self):
        buf, slot_size = self._new_lkvm_buf()
        self._write_frame(buf, slot_size, w=64, h=64, seq=20, slot=0, pid=4004, val=44)

        reader = SharedFrameReader(buf)
        f1, seq1, torn1 = reader.read()
        self.assertFalse(torn1)
        self.assertEqual((seq1, reader.last_pid, reader.last_seq, reader.restarts), (20, 4004, 20, 0))
        self.assertTrue(np.all(f1 == 44))

        # seq 回退到 1（同 PID 内部重置）
        self._write_frame(buf, slot_size, w=64, h=64, seq=1, slot=1, pid=4004, val=55)
        f2, seq2, torn2 = reader.read()
        self.assertFalse(torn2)
        self.assertEqual((seq2, reader.last_pid, reader.last_seq, reader.restarts), (1, 4004, 1, 1))
        self.assertTrue(np.all(f2 == 55))

        # 验证 LocalKVMSharedFrameSource 对同 PID seq 回退也能推进 frame_id
        self._write_frame(buf, slot_size, w=64, h=64, seq=15, slot=0, pid=4004, val=66)
        src = LocalKVMSharedFrameSource(
            name="FakeRollback",
            width=64,
            height=64,
            opener=lambda _n: _FakeShmMapping(buf),
        )
        self.addCleanup(src.close)
        _, _, fid1 = src.wait_new_frame(0, timeout=0.0)
        self._write_frame(buf, slot_size, w=64, h=64, seq=1, slot=1, pid=4004, val=77)
        f3, _, fid2 = src.wait_new_frame(fid1, timeout=0.0)
        self.assertTrue(np.all(f3 == 77))
        self.assertEqual(fid2, fid1 + 1)
        self.assertEqual((src.last_seq, src.restart_count), (1, 1))

    def test_dual_consumers_stay_consistent_across_restart(self):
        buf, slot_size = self._new_lkvm_buf()
        self._write_frame(buf, slot_size, w=64, h=64, seq=1, slot=0, pid=5001, val=12)
        src = LocalKVMSharedFrameSource(
            name="FakeDual",
            width=64,
            height=64,
            reopen_interval_s=0.05,
            opener=lambda _n: _FakeShmMapping(buf),
        )
        self.addCleanup(src.close)

        # 两个下游（例如 web_gui_server + RemoteVisionLoop）共用同一帧源实例
        fa1, _, a_fid1 = src.wait_new_frame(0, timeout=0.0)
        fb1, _, b_fid1 = src.wait_new_frame(0, timeout=0.0)
        self.assertEqual(a_fid1, b_fid1)
        self.assertTrue(np.all(fa1 == 12))
        self.assertTrue(np.all(fb1 == 12))

        # 写入端退出 -> 两方都不再拿到旧帧
        self._write_frame(buf, slot_size, w=64, h=64, seq=1, slot=0, pid=0, val=12)
        fa_down, _, _ = src.wait_new_frame(a_fid1, timeout=0.0)
        fb_down, _, _ = src.wait_new_frame(b_fid1, timeout=0.0)
        self.assertIsNone(fa_down)
        self.assertIsNone(fb_down)

        # 写入端重启发 seq=1 -> 两方均能检测到 fid != last_fid 并恢复出图
        time.sleep(0.06)
        self._write_frame(buf, slot_size, w=64, h=64, seq=1, slot=0, pid=5002, val=99)
        fa2, _, a_fid2 = src.wait_new_frame(a_fid1, timeout=0.0)
        fb2, _, b_fid2 = src.wait_new_frame(b_fid1, timeout=0.0)
        self.assertGreater(a_fid2, a_fid1)
        self.assertEqual(b_fid2, a_fid2)
        self.assertTrue(np.all(fa2 == 99))
        self.assertTrue(np.all(fb2 == 99))


if __name__ == "__main__":
    unittest.main()
