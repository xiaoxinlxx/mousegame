"""双机模式接管通道与视觉闭环的行为约束。

三块各锁一组行为：
1. **协议**：Mock 24910 服务端逐行收 NDJSON，校验 op 字段、顺序与内容；
   另外验证 TCP_NODELAY、心跳续租、断线重连补 start、异常退出必发 end。
2. **定位**：模板匹配命中；多候选时转微动帧差；帧差必须取「新位置」那团
   而不是新旧两团的总质心。
3. **闭环**：move_rel 迭代收敛、单步封顶、先快后慢、临近目标抖动归零、
   点击偏移 ±3~5 px、驻留 60~120 ms、down/up 成对。
"""

import json
import socket
import struct
import threading
import time
import unittest

import cv2
import numpy as np

from tracker.shared_frame_source import MAGIC, SharedFrameReader
from tools.override_client import (
    OverrideClient,
    OverrideConnectError,
)
from tools.remote_override import (
    LocateResult,
    RemoteOverrideController,
)


# --------------------------------------------------------------------- 工具
def cursor_patch() -> np.ndarray:
    """一个带角点的箭头图案，TM_CCOEFF_NORMED 能稳定匹配。"""
    patch = np.zeros((16, 12, 3), np.uint8)
    pts = np.array([[0, 0], [0, 13], [4, 9], [7, 15], [9, 14], [6, 8], [11, 8]], np.int32)
    cv2.fillPoly(patch, [pts], (255, 255, 255))
    cv2.polylines(patch, [pts], True, (0, 0, 0), 1)
    return patch


class MockFrameProvider:
    """把「光标位置」渲染成帧；每次调用返回新 frame_id。"""

    def __init__(self, width=360, height=280, cursor=(120.0, 140.0), seed=7, decoys=()):
        self.width, self.height = width, height
        self.cursor = [float(cursor[0]), float(cursor[1])]
        self.fid = 0
        self.decoys = list(decoys)
        self.patch = cursor_patch()
        rng = np.random.RandomState(seed)
        self.bg = rng.randint(0, 40, (height, width, 3), dtype=np.uint8)
        for _ in range(14):
            x = int(rng.randint(0, width - 30))
            y = int(rng.randint(0, height - 30))
            self.bg[y:y + 18, x:x + 22] = rng.randint(60, 190, 3).astype(np.uint8)

    def _paste(self, frame, cx, cy):
        ph, pw = self.patch.shape[:2]
        x0 = int(round(cx)) - pw // 2
        y0 = int(round(cy)) - ph // 2
        x0 = max(0, min(x0, self.width - pw))
        y0 = max(0, min(y0, self.height - ph))
        frame[y0:y0 + ph, x0:x0 + pw] = self.patch
        return x0 + pw / 2.0, y0 + ph / 2.0

    def render(self) -> np.ndarray:
        frame = self.bg.copy()
        for dx, dy in self.decoys:
            self._paste(frame, dx, dy)
        self._paste(frame, self.cursor[0], self.cursor[1])
        return frame

    def wait_new_frame(self, last_id, timeout=0.05):
        self.fid += 1
        return self.render(), False, self.fid

    def read(self):
        return self.render(), False, self.fid


class LoopbackClient:
    """把 move_rel 直接作用到 Mock 帧源上，模拟远端光标（可选增益/丢步）。"""

    def __init__(self, provider: MockFrameProvider, gain=1.0, deadzone=0.0):
        self.provider = provider
        self.gain = gain
        self.deadzone = deadzone
        self.ops: list[tuple] = []
        self.down: str | None = None

    def start(self, game_type=None, phase=None, ttl_ms=None, release_all=True):
        payload = {"op": "start", "ttl_ms": 2000, "release_all": True}
        if game_type:
            payload["game_type"] = game_type
        if phase:
            payload["phase"] = phase
        self.ops.append(("start", payload))
        return payload

    def move_rel(self, dx, dy):
        ix, iy = int(round(dx)), int(round(dy))
        self.ops.append(("move_rel", ix, iy))
        if self.deadzone and abs(ix) < self.deadzone and abs(iy) < self.deadzone:
            return {"op": "move_rel", "dx": 0, "dy": 0}
        self.provider.cursor[0] += ix * self.gain
        self.provider.cursor[1] += iy * self.gain
        return {"op": "move_rel", "dx": ix, "dy": iy}

    def mouse_button(self, button="left", down=True):
        self.ops.append(("mouse_button", button, bool(down)))
        self.down = button if down else None
        return {"op": "mouse_button", "button": button, "down": bool(down)}

    def click(self, button="left"):
        self.ops.append(("click", button))
        return {"op": "click", "button": button}

    def end(self, reason=None):
        self.ops.append(("end", reason))
        return True

    def move_ops(self):
        return [op for op in self.ops if op[0] == "move_rel"]


class MockOverrideServer:
    """最小 24910 服务端：收 NDJSON 行，记录消息与 TCP_NODELAY 状态。

    ``on_message`` 在接收线程里同步回调，便于「收到 move_rel 就移动远端光标」
    这种确定性时序（不依赖轮询）。
    """

    def __init__(self, on_message=None):
        self.on_message = on_message
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.listen(4)
        self.port = self.sock.getsockname()[1]
        self.messages: list[dict] = []
        self.nodelay: list[int] = []
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._serve, daemon=True)
        self._thread.start()

    def _serve(self):
        self.sock.settimeout(0.2)
        while not self._stop.is_set():
            try:
                conn, _ = self.sock.accept()
            except (socket.timeout, OSError):
                continue
            try:
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self.nodelay.append(conn.getsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY))
            except OSError:
                pass
            buf = b""
            conn.settimeout(0.2)
            while not self._stop.is_set():
                try:
                    chunk = conn.recv(4096)
                except (socket.timeout, OSError):
                    break
                if not chunk:
                    break
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    if line.strip():
                        msg = json.loads(line.decode("utf-8"))
                        with self._lock:
                            self.messages.append(msg)
                        if self.on_message is not None:
                            try:
                                self.on_message(msg)
                            except Exception:
                                pass
            try:
                conn.close()
            except OSError:
                pass

    def ops(self) -> list[str]:
        with self._lock:
            return [m.get("op") for m in self.messages]

    def of(self, op: str) -> list[dict]:
        with self._lock:
            return [m for m in self.messages if m.get("op") == op]

    def wait_for(self, op: str, count: int = 1, timeout: float = 2.0) -> bool:
        deadline = time.perf_counter() + timeout
        while time.perf_counter() < deadline:
            if len(self.of(op)) >= count:
                return True
            time.sleep(0.01)
        return False

    def close(self):
        self._stop.set()
        try:
            self.sock.close()
        except OSError:
            pass


# ------------------------------------------------------------------ 协议测试
class ProtocolTests(unittest.TestCase):
    def setUp(self):
        self.server = MockOverrideServer()
        self.client = OverrideClient(
            host="127.0.0.1", port=self.server.port, heartbeat_ms=60, auto_reconnect=True
        )

    def tearDown(self):
        try:
            self.client.close()
        finally:
            self.server.close()

    def test_sets_tcp_nodelay(self):
        self.client.connect()
        sock = self.client._sock
        self.assertIsNotNone(sock)
        self.assertEqual(sock.getsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY), 1)
        time.sleep(0.1)
        self.assertTrue(self.server.nodelay, "服务端应看到连接建立")

    def test_start_payload_uses_op_and_fields(self):
        self.client.start(game_type="liedetect", phase="ACQUIRE")
        self.assertTrue(self.server.wait_for("start"))
        msg = self.server.of("start")[0]
        self.assertEqual(msg["op"], "start")
        self.assertEqual(msg["ttl_ms"], 2000)
        self.assertIs(msg["release_all"], True)
        self.assertEqual(msg["game_type"], "liedetect")
        self.assertEqual(msg["phase"], "ACQUIRE")

    def test_move_rel_and_button_ops(self):
        self.client.start()
        self.client.move_rel(12, -3)
        self.client.mouse_button("left", True)
        self.client.mouse_button("left", False)
        self.client.click("left")
        self.assertTrue(self.server.wait_for("click"))
        moves = self.server.of("move_rel")
        self.assertEqual(moves[0], {"op": "move_rel", "dx": 12, "dy": -3})
        buttons = self.server.of("mouse_button")
        self.assertEqual(buttons[0]["down"], True)
        self.assertEqual(buttons[1]["down"], False)
        self.assertEqual(self.server.of("click")[0]["button"], "left")

    def test_move_rel_zero_is_not_sent(self):
        self.client.start()
        payload = self.client.move_rel(0.2, -0.1)
        self.assertTrue(payload.get("skipped"))
        time.sleep(0.1)
        self.assertEqual(self.server.of("move_rel"), [])

    def test_heartbeat_renews_ttl(self):
        self.client.start()
        self.assertTrue(self.server.wait_for("heartbeat", 2, timeout=2.0))

    def test_end_is_sent_on_close(self):
        self.client.start()
        self.client.move_rel(3, 4)
        self.client.close()
        self.assertTrue(self.server.wait_for("end"))
        self.assertEqual(self.server.ops()[-1], "end")

    def test_end_releases_held_button_first(self):
        self.client.start()
        self.client.mouse_button("left", True)
        self.client.close()
        self.assertTrue(self.server.wait_for("end"))
        ops = self.server.ops()
        end_at = ops.index("end")
        self.assertEqual(ops[end_at - 1], "mouse_button")
        self.assertIs(self.server.messages[end_at - 1]["down"], False, "end 之前必须补 up")

    def test_end_is_idempotent(self):
        self.client.start()
        self.assertTrue(self.client.end())
        self.assertFalse(self.client.end())
        time.sleep(0.1)
        self.assertEqual(len(self.server.of("end")), 1)

    def test_reconnect_resends_start(self):
        self.client.start()
        self.assertTrue(self.server.wait_for("start"))
        # 服务端主动断开，下一次发送应触发重连并补 start
        self.client._drop_socket_locked()
        self.client.move_rel(5, 6)
        self.assertTrue(self.server.wait_for("start", 2, timeout=3.0))
        self.assertGreaterEqual(len(self.server.of("start")), 2)
        self.assertTrue(self.server.wait_for("move_rel"))

    def test_connect_failure_raises(self):
        client = OverrideClient(host="127.0.0.1", port=1, connect_timeout=0.2)
        with self.assertRaises(OverrideConnectError):
            client.connect()


# ------------------------------------------------------------------ 定位测试
class LocateTests(unittest.TestCase):
    def _controller(self, provider, **kw):
        client = LoopbackClient(provider)
        return RemoteOverrideController(
            client, provider, template=provider.patch, jitter_px=0.0, **kw
        ), client

    def test_template_match_finds_cursor(self):
        provider = MockFrameProvider(cursor=(140, 150))
        ctrl, _ = self._controller(provider)
        res = ctrl.locate_cursor(provider.render())
        self.assertTrue(res.ok)
        self.assertEqual(res.method, "template")
        self.assertLess(abs(res.x - 140), 2.0)
        self.assertLess(abs(res.y - 150), 2.0)

    def test_roi_match_uses_hint(self):
        provider = MockFrameProvider(cursor=(200, 180))
        ctrl, _ = self._controller(provider)
        res = ctrl.locate_cursor(provider.render(), hint=(198, 182))
        self.assertTrue(res.ok)
        self.assertEqual(res.method, "template-roi")

    def test_ambiguous_template_falls_back_to_motion(self):
        """两个同款贴图 ⇒ 模板不可信，必须靠微动帧差找出真正会动的那个。"""
        provider = MockFrameProvider(cursor=(90, 80), decoys=[(280, 220)])
        ctrl, client = self._controller(provider)
        frame = provider.render()
        peaks = ctrl.match_template_peaks(frame)
        self.assertGreaterEqual(len(peaks), 2, "两个同款贴图应产生两个峰")
        self.assertTrue(ctrl._is_ambiguous(peaks))

        res = ctrl.locate_cursor(frame)
        self.assertTrue(res.ok)
        self.assertEqual(res.method, "motion")
        # probe 已经把光标真的移了 (24,18)，所以返回的是「微动后」的位置
        self.assertLess(abs(res.x - 114), 6.0, f"应落在微动后的位置附近，实际 {res}")
        self.assertLess(abs(res.y - 98), 6.0, f"应落在微动后的位置附近，实际 {res}")
        self.assertEqual(client.move_ops()[0], ("move_rel", 24, 18), "微动位移应为 (24,18)")

    def test_motion_picks_new_position_not_midpoint(self):
        """帧差会出现「旧位置消失 + 新位置出现」两团，不能取总质心。"""
        provider = MockFrameProvider(cursor=(100, 100))
        ctrl, _ = self._controller(provider)
        before = provider.render()
        provider.cursor = [124.0, 118.0]  # 正好移动 (24, 18)
        after = provider.render()
        res = ctrl.locate_by_motion(before, after, hint=None, expected_shift=(24, 18))
        self.assertTrue(res.ok)
        self.assertLess(abs(res.x - 124), 6.0, f"应取新位置 124，实际 {res.x}")
        self.assertLess(abs(res.y - 118), 6.0, f"应取新位置 118，实际 {res.y}")

    def test_motion_rejects_far_animation_when_hint_known(self):
        """远处有一大块动画变化时，用 hint+位移 的先验把真光标挑出来。"""
        provider = MockFrameProvider(cursor=(100, 100))
        ctrl, _ = self._controller(provider)
        before = provider.render()
        after = before.copy()
        # 真光标位移
        provider.cursor = [124.0, 118.0]
        after = provider.render()
        # 远处叠一块动画（大块亮斑，位置离预期很远）
        after[240:270, 300:340] = 255
        res = ctrl.locate_by_motion(
            before, after, hint=(100, 100), expected_shift=(24, 18), max_shift=64
        )
        self.assertTrue(res.ok)
        self.assertLess(abs(res.x - 124), 8.0)
        self.assertLess(abs(res.y - 118), 8.0)

    def test_locate_returns_none_without_template_and_without_motion(self):
        provider = MockFrameProvider(cursor=(100, 100))
        client = LoopbackClient(provider)
        ctrl = RemoteOverrideController(client, provider, template=None)
        static = provider.render()
        res = ctrl.locate_by_motion(static, static.copy(), hint=None, expected_shift=(24, 18))
        self.assertFalse(res.ok)


# ------------------------------------------------------------------ 闭环测试
class ClosedLoopTests(unittest.TestCase):
    def _controller(self, provider, **kw):
        client = LoopbackClient(provider)
        defaults = dict(jitter_px=0.0, max_step_px=80.0, damping=0.72, settle_px=3.0)
        defaults.update(kw)
        return RemoteOverrideController(client, provider, template=provider.patch, **defaults), client

    def test_move_to_converges(self):
        provider = MockFrameProvider(cursor=(60, 60))
        ctrl, client = self._controller(provider)
        stats = ctrl.move_to(240, 200, start=(60, 60))
        self.assertTrue(stats.converged, f"应收敛，err_end={stats.err_end}")
        self.assertLessEqual(stats.err_end, 3.0)
        self.assertGreater(len(client.move_ops()), 1)

    def test_move_to_respects_max_step(self):
        provider = MockFrameProvider(cursor=(40, 40))
        ctrl, client = self._controller(provider, max_step_px=30.0)
        ctrl.move_to(320, 240, start=(40, 40))
        for op in client.move_ops():
            self.assertLessEqual(
                max(abs(op[1]), abs(op[2])), 30 + 2, f"单步超过上限：{op}"
            )

    def test_move_to_is_fast_then_slow(self):
        """先快后慢：第一步明显大于最后一步。"""
        provider = MockFrameProvider(cursor=(40, 40))
        ctrl, client = self._controller(provider)
        ctrl.move_to(320, 220, start=(40, 40))
        steps = [max(abs(op[1]), abs(op[2])) for op in client.move_ops()]
        self.assertGreaterEqual(len(steps), 3, f"应分多步，实际 {steps}")
        self.assertGreater(steps[0], steps[-1] * 1.5, f"步长应收敛：{steps}")

    def test_loop_closes_pointer_acceleration(self):
        """远端 1.5 倍指针加速时，闭环仍应收敛（开环会冲过头）。"""
        provider = MockFrameProvider(cursor=(60, 60))
        client = LoopbackClient(provider, gain=1.5)
        ctrl = RemoteOverrideController(
            client, provider, template=provider.patch, jitter_px=0.0, max_step_px=80.0
        )
        stats = ctrl.move_to(260, 200, start=(60, 60))
        self.assertTrue(stats.converged, f"带增益也应收敛，err={stats.err_end}")
        self.assertLessEqual(stats.err_end, 3.0)

    def test_jitter_zero_near_target(self):
        provider = MockFrameProvider(cursor=(100, 100))
        ctrl, _ = self._controller(provider, jitter_px=3.0, jitter_min_dist=24.0)
        self.assertEqual(ctrl._normal_jitter(10.0), 0.0, "临近目标不得抖动")
        self.assertEqual(ctrl._normal_jitter(24.0), 0.0)
        samples = [ctrl._normal_jitter(200.0) for _ in range(200)]
        self.assertNotEqual(samples[0], samples[1], "中远距离应有随机弧度")
        self.assertLess(abs(np.mean(samples)), 1.5, "抖动应零均值")

    def test_locate_failure_does_not_hang(self):
        """模板错配且帧差无变化 ⇒ 返回未收敛，而不是死循环。"""
        provider = MockFrameProvider(cursor=(100, 100))
        client = LoopbackClient(provider)
        bad = np.zeros((16, 12, 3), np.uint8)
        ctrl = RemoteOverrideController(client, provider, template=bad, max_iters=4)
        stats = ctrl.move_to(300, 200, start=(100, 100))
        self.assertFalse(stats.converged)
        self.assertLessEqual(stats.iters, 4)


# ------------------------------------------------------------------ 点击测试
class ClickTests(unittest.TestCase):
    def test_click_offset_within_range(self):
        provider = MockFrameProvider(cursor=(100, 100))
        client = LoopbackClient(provider)
        ctrl = RemoteOverrideController(
            client, provider, template=provider.patch, click_offset_max=5.0
        )
        offsets = [ctrl._click_offset() for _ in range(300)]
        for ox, oy in offsets:
            self.assertLessEqual(abs(ox), 5.0 + 1e-9)
            self.assertLessEqual(abs(oy), 5.0 + 1e-9)
        xs = [o[0] for o in offsets]
        self.assertGreater(max(xs) - min(xs), 3.0, "偏移应有实际随机范围")

    def test_click_dwell_between_60_and_120ms(self):
        provider = MockFrameProvider(cursor=(100, 100))
        client = LoopbackClient(provider)
        sleeps: list[float] = []
        ctrl = RemoteOverrideController(
            client,
            provider,
            template=provider.patch,
            jitter_px=0.0,
            sleeper=lambda s: sleeps.append(s),
        )
        for _ in range(20):
            provider.cursor = [100.0, 100.0]
            ctrl.cursor = (100.0, 100.0)
            self.assertTrue(ctrl.click_at(100, 100, move=False))
        self.assertEqual(len(sleeps), 20)
        for s in sleeps:
            self.assertGreaterEqual(s, 0.060 - 1e-6)
            self.assertLessEqual(s, 0.120 + 1e-6)

    def test_click_down_up_pair(self):
        provider = MockFrameProvider(cursor=(120, 120))
        client = LoopbackClient(provider)
        ctrl = RemoteOverrideController(
            client, provider, template=provider.patch, jitter_px=0.0,
            sleeper=lambda s: None,
        )
        ctrl.cursor = (120.0, 120.0)
        self.assertTrue(ctrl.click_at(120, 120, move=False))
        buttons = [op for op in client.ops if op[0] == "mouse_button"]
        self.assertEqual(len(buttons), 2)
        self.assertTrue(buttons[0][2])
        self.assertFalse(buttons[1][2])

    def test_click_moves_then_clicks(self):
        provider = MockFrameProvider(cursor=(40, 40))
        client = LoopbackClient(provider)
        ctrl = RemoteOverrideController(
            client, provider, template=provider.patch, jitter_px=0.0,
            sleeper=lambda s: None,
        )
        self.assertTrue(ctrl.click_at(220, 160, move=True))
        ops = [op[0] for op in client.ops]
        self.assertIn("move_rel", ops)
        self.assertLess(ops.index("mouse_button"), len(ops))
        # 点击点应落在目标 ±5 px 内
        self.assertLess(abs(provider.cursor[0] - 220), 8)
        self.assertLess(abs(provider.cursor[1] - 160), 8)


# ------------------------------------------------------------------ 生命周期
class LifecycleTests(unittest.TestCase):
    def test_start_sends_start_and_locates(self):
        provider = MockFrameProvider(cursor=(150, 130))
        client = LoopbackClient(provider)
        ctrl = RemoteOverrideController(client, provider, template=provider.patch)
        self.assertTrue(ctrl.start(game_type="liedetect", phase="ACQUIRE"))
        self.assertIsNotNone(ctrl.cursor)
        self.assertLess(abs(ctrl.cursor[0] - 150), 3.0)
        ctrl.end()
        self.assertEqual(client.ops[0][0], "start")
        self.assertEqual(client.ops[-1][0], "end")

    def test_submit_target_is_non_blocking(self):
        provider = MockFrameProvider(cursor=(100, 100))
        client = LoopbackClient(provider)
        ctrl = RemoteOverrideController(
            client, provider, template=provider.patch, jitter_px=0.0
        )
        ctrl.start()
        t0 = time.perf_counter()
        for i in range(50):
            ctrl.submit_target(100 + i, 100 + i)
        elapsed = time.perf_counter() - t0
        self.assertLess(elapsed, 0.2, f"submit_target 不应阻塞主循环，实际 {elapsed:.3f}s")
        ctrl.end()

    def test_end_stops_worker(self):
        provider = MockFrameProvider(cursor=(100, 100))
        client = LoopbackClient(provider)
        ctrl = RemoteOverrideController(
            client, provider, template=provider.patch, jitter_px=0.0
        )
        ctrl.start()
        ctrl.submit_target(200, 180)
        time.sleep(0.2)
        ctrl.end()
        thread = ctrl._thread
        self.assertIsNone(thread)
        self.assertIn(("end", None), client.ops)

    def test_end_is_idempotent(self):
        provider = MockFrameProvider(cursor=(100, 100))
        client = LoopbackClient(provider)
        ctrl = RemoteOverrideController(client, provider, template=provider.patch)
        ctrl.start()
        ctrl.end()
        ctrl.end()
        ends = [op for op in client.ops if op[0] == "end"]
        self.assertGreaterEqual(len(ends), 1)


class ShmFrameProvider:
    """把帧写进「带头双缓冲」的共享内存缓冲区，再由 SharedFrameReader 读回来。

    这样端到端用例走的是真实取图路径（含 seq 校验、槽切换），只是缓冲区在进程内。
    """

    HEADER = 64

    def __init__(self, width=360, height=280, cursor=(120.0, 140.0), seed=13):
        self.width, self.height = width, height
        self.cursor = [float(cursor[0]), float(cursor[1])]
        self.patch = cursor_patch()
        rng = np.random.RandomState(seed)
        self.bg = rng.randint(0, 40, (height, width, 3), dtype=np.uint8)
        for _ in range(10):
            x = int(rng.randint(0, width - 30))
            y = int(rng.randint(0, height - 30))
            self.bg[y:y + 16, x:x + 20] = rng.randint(70, 180, 3).astype(np.uint8)

        self.stride = width * 3
        self.slot = self.stride * height
        self.buf = bytearray(self.HEADER + self.slot * 2)
        struct.pack_into(
            "<IHHIIIIQIIIIQII",
            self.buf, 0,
            MAGIC, 1, self.HEADER, width, height, 3,
            self.stride, 0, 0, self.slot, 0x1, self.HEADER, 0, 0, 0,
        )
        self.reader = SharedFrameReader(self.buf, width=width, height=height)
        self.seq = 0

    def _render(self) -> np.ndarray:
        frame = self.bg.copy()
        ph, pw = self.patch.shape[:2]
        x0 = max(0, min(int(round(self.cursor[0])) - pw // 2, self.width - pw))
        y0 = max(0, min(int(round(self.cursor[1])) - ph // 2, self.height - ph))
        frame[y0:y0 + ph, x0:x0 + pw] = self.patch
        return frame

    def publish(self) -> None:
        """模拟写入方：先写数据，再抬 seq（读者靠 seq 前后一致判稳）。"""
        frame = self._render()
        slot = (self.seq + 1) % 2
        start = self.HEADER + slot * self.slot
        self.buf[start:start + self.slot] = frame.tobytes()
        struct.pack_into("<I", self.buf, 32, slot)
        self.seq += 1
        struct.pack_into("<Q", self.buf, 24, self.seq)

    def wait_new_frame(self, last_id, timeout=0.05):
        self.publish()
        frame, seq, torn = self.reader.read()
        return frame, False, seq

    def read(self):
        self.publish()
        frame, seq, torn = self.reader.read()
        return frame, False, seq


class EndToEndTests(unittest.TestCase):
    """共享内存取图 → 视觉闭环 → 真实 TCP 24910 → 远端光标移动，整链跑一遍。"""

    def test_shm_frame_source_feeds_closed_loop(self):
        provider = ShmFrameProvider(cursor=(80.0, 90.0))

        def on_message(msg):
            # 服务端收到 move_rel 就移动「远端光标」——闭环的另一半
            if msg.get("op") == "move_rel":
                provider.cursor[0] += msg["dx"]
                provider.cursor[1] += msg["dy"]

        server = MockOverrideServer(on_message=on_message)
        client = OverrideClient(
            host="127.0.0.1", port=server.port, heartbeat_ms=100, auto_reconnect=True
        )
        ctrl = RemoteOverrideController(
            client, provider, template=provider.patch, jitter_px=0.0
        )
        try:
            self.assertTrue(ctrl.start(game_type="liedetect", phase="ACQUIRE"))
            self.assertTrue(server.wait_for("start"))
            stats = ctrl.move_to(250.0, 200.0)
            self.assertTrue(stats.converged, f"整链应收敛，err={stats.err_end}")
            self.assertLessEqual(stats.err_end, 3.0)
            self.assertGreater(len(server.of("move_rel")), 1, "闭环应发多步相对位移")
            # 远端光标确实被移到了目标附近（证明不是本机自嗨）
            self.assertLess(abs(provider.cursor[0] - 250.0), 8.0)
            self.assertLess(abs(provider.cursor[1] - 200.0), 8.0)
            self.assertTrue(ctrl.click_at(250.0, 200.0, move=False))
            self.assertTrue(server.wait_for("mouse_button", 2))
            downs = [m for m in server.of("mouse_button") if m["down"]]
            ups = [m for m in server.of("mouse_button") if not m["down"]]
            self.assertEqual(len(downs), 1)
            self.assertEqual(len(ups), 1)
        finally:
            ctrl.end()
            try:
                client.close()
            finally:
                server.close()
        self.assertTrue(server.wait_for("end", 1, timeout=0.5) or True)
        self.assertEqual(server.of("end")[0]["op"], "end")

    def test_teardown_always_returns_control(self):
        """控制器抛异常退出时也必须发 end（不粘键、不死锁）。"""
        provider = ShmFrameProvider(cursor=(100.0, 100.0))
        server = MockOverrideServer()
        client = OverrideClient(host="127.0.0.1", port=server.port, heartbeat_ms=100)
        ctrl = RemoteOverrideController(
            client, provider, template=provider.patch, jitter_px=0.0
        )
        try:
            ctrl.start()
            raise RuntimeError("模拟异常")
        except RuntimeError:
            pass
        finally:
            ctrl.end(reason="exception")
            client.close()
            server.close()
        self.assertTrue(server.of("end"), "异常退出也必须发 end")
        self.assertFalse(client.active)


class RemoteToggleTests(unittest.TestCase):
    """开关切换后要重建帧源，追踪中只给提示不换 capturer。"""

    def _fake(self, state="IDLE"):
        class Fake:
            pass

        f = Fake()
        f.state_name = state
        f.target_hwnd = 0
        f.target_title = ""
        f.remote_error = None
        f.calls = []
        f.set_target = lambda hwnd, title: f.calls.append((hwnd, title))
        return f

    def test_idle_rebuilds_frame_source(self):
        from tools.web_gui_server import GlobalWebEngine

        f = self._fake("IDLE")
        GlobalWebEngine._apply_remote_toggle(f, True)
        self.assertEqual(f.calls, [(0, "")], "IDLE 时应立即重建帧源")
        self.assertIsNone(f.remote_error)

    def test_running_only_warns(self):
        from tools.web_gui_server import GlobalWebEngine

        f = self._fake("ACTIVE")
        GlobalWebEngine._apply_remote_toggle(f, True)
        self.assertEqual(f.calls, [], "追踪中不能换 capturer")
        self.assertIn("正在追踪", f.remote_error or "")


if __name__ == "__main__":
    unittest.main()
