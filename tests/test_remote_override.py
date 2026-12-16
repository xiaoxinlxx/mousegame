"""双机模式接管通道与视觉闭环的行为约束。

三块各锁一组行为：
1. **协议**：Mock 24910 服务端逐行收 NDJSON，校验 op 字段、顺序与内容；
   另外验证 TCP_NODELAY、心跳续租、断线重连补 start、异常退出必发 end。
2. **定位**：模板匹配命中；多候选时转微动帧差；帧差必须取「新位置」那团
   而不是新旧两团的总质心。
3. **闭环**：move_rel 迭代收敛、单步封顶、先快后慢、临近目标抖动归零、
   点击偏移 ±3~5 px、驻留 60~120 ms、down/up 成对。
"""

import glob
import json
import math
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
    _OneEuroAxis,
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

    def test_bgra_masked_template_matches_across_backgrounds_with_hotspot(self):
        """4 通道 BGRA 透明掩码模板在不同背景色上都能命中，且坐标按 hotspot 返回指尖位置。"""
        bgr = np.zeros((20, 16, 3), np.uint8)
        pts = np.array([[2, 2], [2, 16], [6, 12], [9, 18], [12, 17], [9, 11], [14, 11]], np.int32)
        cv2.fillPoly(bgr, [pts], (255, 255, 255))
        cv2.polylines(bgr, [pts], True, (0, 0, 0), 1)
        mask = np.zeros((20, 16), np.uint8)
        cv2.fillPoly(mask, [pts], 255)
        cv2.polylines(mask, [pts], True, 255, 2)
        tpl = np.dstack([bgr, mask])

        provider = MockFrameProvider(cursor=(100, 100))
        client = LoopbackClient(provider)
        ctrl = RemoteOverrideController(
            client, provider, template=tpl, locate_conf=0.80, hotspot=(2.0, 2.0)
        )
        for bg_color in ((30, 110, 40), (180, 130, 80)):
            frame = np.full((280, 360, 3), bg_color, dtype=np.uint8)
            x0, y0 = 150, 120
            m = tpl[:, :, 3] > 127
            roi = frame[y0:y0 + 20, x0:x0 + 16]
            roi[m] = tpl[:, :, :3][m]
            res = ctrl.locate_cursor(frame, allow_probe=False)
            self.assertTrue(res.ok, f"背景 {bg_color} 下掩码模板应命中")
            self.assertEqual(res.method, "template")
            self.assertLess(abs(res.x - (x0 + 2.0)), 1.5)
            self.assertLess(abs(res.y - (y0 + 2.0)), 1.5)

    def test_motion_without_template_ignores_large_liedetect_shape(self):
        """无模板时 140x150 的大测谎图形移动不能被误认为鼠标光标。"""
        before = np.full((400, 500, 3), 50, dtype=np.uint8)
        after = before.copy()
        after[100:250, 120:260] = 220  # 140x150 大面积色块
        provider = MockFrameProvider(cursor=(100, 100))
        client = LoopbackClient(provider)
        ctrl = RemoteOverrideController(client, provider, template=None)
        res = ctrl.locate_by_motion(before, after, hint=None, expected_shift=(24, 18))
        self.assertFalse(res.ok, "140x150 测谎大图形应被尺度上限过滤掉")

    def test_multi_template_switches_between_cursor_shapes(self):
        """传入 [tpl_a, tpl_b, tpl_c] 时，光标在多形态间切换均能准确命中，且单模板属性向后兼容。"""
        tpl_a = cursor_patch()  # 16x12 白色箭头
        tpl_b = np.zeros((18, 18, 3), np.uint8)  # 绿色圆环/准星（模拟测谎区绿色光标）
        cv2.circle(tpl_b, (9, 9), 7, (40, 230, 60), 2)
        cv2.line(tpl_b, (9, 1), (9, 16), (255, 255, 255), 1)
        cv2.line(tpl_b, (1, 9), (16, 9), (255, 255, 255), 1)
        tpl_c = np.zeros((14, 14, 3), np.uint8)  # 橙色菱形
        pts_c = np.array([[7, 1], [12, 7], [7, 12], [1, 7]], np.int32)
        cv2.fillPoly(tpl_c, [pts_c], (20, 150, 240))

        provider = MockFrameProvider(cursor=(120, 120))
        client = LoopbackClient(provider)
        ctrl = RemoteOverrideController(
            client, provider, template=[tpl_a, tpl_b, tpl_c], locate_conf=0.82, jitter_px=0.0
        )
        self.assertEqual(len(ctrl.templates), 3)
        self.assertIsNotNone(ctrl.template)
        self.assertEqual(ctrl.template.shape, tpl_a.shape)

        def _render_with(tpl, cx, cy):
            frame = provider.bg.copy()
            th, tw = tpl.shape[:2]
            x0, y0 = cx - tw // 2, cy - th // 2
            frame[y0:y0 + th, x0:x0 + tw] = tpl
            return frame

        # 形态 A 全图命中
        fr_a = _render_with(tpl_a, 140, 110)
        res_a = ctrl.locate_cursor(fr_a, allow_probe=False)
        self.assertTrue(res_a.ok)
        self.assertEqual(res_a.method, "template")
        self.assertLess(abs(res_a.x - 140), 2.0)
        self.assertLess(abs(res_a.y - 110), 2.0)

        # 切到形态 B：带 hint 局部 ROI 命中
        fr_b = _render_with(tpl_b, 165, 130)
        res_b_roi = ctrl.locate_cursor(fr_b, hint=(140, 110), allow_probe=False)
        self.assertTrue(res_b_roi.ok)
        self.assertEqual(res_b_roi.method, "template-roi")
        self.assertLess(abs(res_b_roi.x - 165), 2.0)
        self.assertLess(abs(res_b_roi.y - 130), 2.0)

        # 形态 B 远跳出 ROI 后回退全图多模板命中
        fr_b_far = _render_with(tpl_b, 310, 230)
        res_b_full = ctrl.locate_cursor(fr_b_far, hint=(50, 50), allow_probe=False)
        self.assertTrue(res_b_full.ok)
        self.assertEqual(res_b_full.method, "template")
        self.assertLess(abs(res_b_full.x - 310), 2.0)
        self.assertLess(abs(res_b_full.y - 230), 2.0)

        # 单 np.ndarray 传参保持原行为
        ctrl_single = RemoteOverrideController(client, provider, template=tpl_a, locate_conf=0.82)
        self.assertEqual(len(ctrl_single.templates), 1)
        res_single = ctrl_single.locate_cursor(fr_a, allow_probe=False)
        self.assertTrue(res_single.ok)
        self.assertEqual(res_single.method, "template")

    def test_multi_template_ambiguous_falls_back_to_motion(self):
        """多模板下若得分最高模板出现两个同分候选，仍应回退到微动帧差。"""
        tpl_b = np.zeros((18, 18, 3), np.uint8)
        cv2.circle(tpl_b, (9, 9), 7, (40, 230, 60), 2)
        provider = MockFrameProvider(cursor=(90, 80), decoys=[(280, 220)])
        client = LoopbackClient(provider)
        ctrl = RemoteOverrideController(
            client, provider, template=[provider.patch, tpl_b], jitter_px=0.0
        )
        res = ctrl.locate_cursor(provider.render())
        self.assertTrue(res.ok)
        self.assertEqual(res.method, "motion")
        self.assertLess(abs(res.x - 114), 6.0)
        self.assertLess(abs(res.y - 98), 6.0)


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

    def test_adaptive_gain_converges_under_225_windows_gain(self):
        """实测游戏机 Windows 指针增益 ~2.25 px/count：在线增益自适应必须不振荡并收敛。"""
        provider = MockFrameProvider(cursor=(50, 50))
        client = LoopbackClient(provider, gain=2.25)
        ctrl = RemoteOverrideController(
            client,
            provider,
            template=provider.patch,
            jitter_px=0.0,
            damping=0.70,
            max_step_px=90.0,
            settle_px=4.0,
            initial_gain=1.0,
            adaptive_gain=True,
        )
        stats = ctrl.move_to(280, 210, start=(50, 50))
        self.assertTrue(stats.converged, f"2.25x 增益下应快速收敛，err={stats.err_end}")
        self.assertLessEqual(stats.err_end, 4.0)
        self.assertGreater(ctrl.stats["gain_x"], 1.7, f"gain_x 应自适应上调，实际 {ctrl.stats['gain_x']}")

    def test_live_worker_tracks_continuously_moving_target(self):
        """连续移动目标下，跟随线程每步都抢占读取最新目标+速度前馈，不卡死在旧目标上。"""
        provider = MockFrameProvider(width=500, height=360, cursor=(100, 120))
        client = LoopbackClient(provider, gain=2.25)
        ctrl = RemoteOverrideController(
            client,
            provider,
            template=provider.patch,
            jitter_px=0.0,
            damping=0.72,
            max_step_px=90.0,
            settle_px=5.0,
            settle_delay_s=0.005,
            initial_gain=2.0,
            feedforward_lead_s=0.03,
        )
        ctrl.start()
        try:
            t0 = time.perf_counter()
            errs = []
            for i in range(18):
                dt = time.perf_counter() - t0
                tx = 120.0 + 180.0 * dt
                ty = 120.0 + 90.0 * dt
                ctrl.submit_target(tx, ty, click=False)
                time.sleep(0.02)
                if i >= 6:
                    errs.append(
                        ((provider.cursor[0] - tx) ** 2 + (provider.cursor[1] - ty) ** 2) ** 0.5
                    )
            self.assertTrue(errs)
            self.assertLess(float(np.mean(errs)), 25.0, f"移动目标平均误差过大：{np.mean(errs):.1f}px")
        finally:
            ctrl.end()

    def test_dual_loop_smith_predictor_smooth_under_80ms_hardware_delay(self):
        """模拟真实双机 80ms 视觉回传延迟：100Hz 微步 + Smith 预估器应丝滑跟踪、零大步、零振荡。"""
        from collections import deque

        provider = MockFrameProvider(width=640, height=440, cursor=(140, 200))
        client = LoopbackClient(provider, gain=1.05)

        # 构造带 80ms 真实延迟的帧源包装
        class DelayedProvider:
            def __init__(self, base, delay_s=0.080):
                self.base = base
                self.delay_s = delay_s
                self.buf = deque()
                self.fid = 0

            def _snapshot(self):
                self.buf.append((time.perf_counter(), tuple(self.base.cursor)))
                cutoff = time.perf_counter() - 0.5
                while len(self.buf) > 2 and self.buf[0][0] < cutoff:
                    self.buf.popleft()

            def wait_new_frame(self, last_id, timeout=0.05):
                self._snapshot()
                t_query = time.perf_counter() - self.delay_s
                pos = self.buf[0][1]
                for ts, p in self.buf:
                    if ts <= t_query:
                        pos = p
                    else:
                        break
                saved = list(self.base.cursor)
                self.base.cursor = [pos[0], pos[1]]
                frame = self.base.render()
                self.base.cursor = saved
                self.fid += 1
                return frame, False, self.fid

        dprov = DelayedProvider(provider, delay_s=0.080)
        orig_mv = client.move_rel

        def _snap_move(dx, dy):
            r = orig_mv(dx, dy)
            dprov._snapshot()
            return r

        client.move_rel = _snap_move
        ctrl = RemoteOverrideController(
            client,
            dprov,
            template=provider.patch,
            output_hz=100.0,
            vision_period_s=0.035,
            hardware_latency_s=0.080,
            kp=7.8,
            vel_tau_s=0.036,
            max_micro_step_cnt=10,
            initial_gain=1.0,
            feedforward_lead_s=0.020,
            arc_max_ratio=0.0,
        )
        ctrl.start()
        try:
            t0 = time.perf_counter()
            errs = []
            while True:
                dt = time.perf_counter() - t0
                if dt > 0.75:
                    break
                tx = 180.0 + 220.0 * dt
                ty = 200.0 + 45.0 * np.sin(3.5 * dt)
                ctrl.submit_target(tx, ty, click=False)
                dprov._snapshot()
                if dt >= 0.25:
                    errs.append(float(np.hypot(provider.cursor[0] - tx, provider.cursor[1] - ty)))
                time.sleep(0.025)
            moves = client.move_ops()
            self.assertGreater(len(moves), 25, f"100Hz 连续输出应产生高频微步，实际仅 {len(moves)} 步")
            max_cnt = max(max(abs(m[1]), abs(m[2])) for m in moves)
            self.assertLessEqual(max_cnt, 10, f"微步应锁死在 <=10 count 线性区，实际最大 {max_cnt}")
            self.assertLess(float(np.mean(errs)), 25.0, f"80ms 延迟下 Smith 预估误差过大：{np.mean(errs):.1f}px")
            # 单向水平追击期间不得出现高频 X 方向反复反转抽搐
            xs = [m[1] for m in moves[10:] if m[1] != 0]
            reversals = sum(1 for a, b in zip(xs, xs[1:]) if a * b < 0)
            self.assertLessEqual(reversals, 1, f"水平平滑追击不应左右反转晃动，实际反转 {reversals} 次")
        finally:
            ctrl.end()

    def test_assets_cursors_dir_sets_center_hotspot_for_square_reticle_and_tip_for_glove(self):
        """assets/cursors 中 38x38 对称绿准心应取中心 (19,19)，28x21 手掌应取指尖 (3,3)。"""
        from tools.web_gui_server import GlobalWebEngine

        class FakeMgr:
            def get(self, k, default=None):
                return "assets/cursors" if k == "remote_cursor_template" else default

        class Fake:
            settings_manager = FakeMgr()

        tpls = GlobalWebEngine._remote_cursor_template(Fake())
        self.assertGreaterEqual(len(tpls), 2, f"assets/cursors 应至少加载 2 张模板，实际 {len(tpls)}")
        provider = MockFrameProvider(cursor=(100, 100))
        ctrl = RemoteOverrideController(LoopbackClient(provider), provider, template=tpls)
        by_shape = {(e["th"], e["tw"]): (e["hx"], e["hy"]) for e in ctrl._compiled_templates}
        self.assertEqual(by_shape[(38, 38)], (19.0, 19.0), "38x38 对称准心热点必须是中心 (19,19)")
        self.assertEqual(by_shape[(28, 21)], (3.0, 3.0), "28x21 非对称手掌热点必须是指尖 (3,3)")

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

    def test_remote_cursor_template_loads_bgra_relative_path(self):
        """相对路径 assets/maple_cursor.png 应被解析为含 4 通道 BGRA 掩码模板的列表。"""
        from tools.web_gui_server import GlobalWebEngine

        class FakeMgr:
            def get(self, k, default=None):
                if k == "remote_cursor_template":
                    return "assets/maple_cursor.png"
                return default

        f = self._fake("IDLE")
        f.settings_manager = FakeMgr()
        tpls = GlobalWebEngine._remote_cursor_template(f)
        self.assertIsInstance(tpls, list)
        self.assertEqual(len(tpls), 1)
        self.assertEqual(tpls[0].ndim, 3)
        self.assertEqual(tpls[0].shape[2], 4, f"应保留 alpha 透明通道，实际 shape={tpls[0].shape}")

    def test_remote_cursor_template_supports_multi_paths_and_directory(self):
        """支持文件夹自动扫描（含中文路径 .png/.jpg/.bmp）以及 ;/,/换行分隔的多路径。"""
        import os
        import tempfile
        from tools.web_gui_server import GlobalWebEngine

        with tempfile.TemporaryDirectory() as tmp:
            cn_dir = os.path.join(tmp, "指针模板")
            os.makedirs(cn_dir, exist_ok=True)
            p1 = os.path.join(cn_dir, "手指.png")
            p2 = os.path.join(cn_dir, "绿圈.jpg")
            p3 = os.path.join(cn_dir, "箭头.bmp")
            p_txt = os.path.join(cn_dir, "说明.txt")

            ok1, b1 = cv2.imencode(".png", cursor_patch())
            ok2, b2 = cv2.imencode(".jpg", cursor_patch())
            ok3, b3 = cv2.imencode(".bmp", cursor_patch())
            self.assertTrue(ok1 and ok2 and ok3)
            b1.tofile(p1)
            b2.tofile(p2)
            b3.tofile(p3)
            with open(p_txt, "w", encoding="utf-8") as fh:
                fh.write("ignore me")

            def _load(val):
                class FakeMgr:
                    def get(self, k, default=None):
                        return val if k == "remote_cursor_template" else default

                f = self._fake("IDLE")
                f.settings_manager = FakeMgr()
                return GlobalWebEngine._remote_cursor_template(f)

            # 1) 文件夹扫描应读取 3 张图，忽略 .txt
            dir_tpls = _load(cn_dir)
            self.assertEqual(len(dir_tpls), 3)

            # 2) 分号/逗号/换行混合分隔 + 去重
            multi_tpls = _load(f"{p1}; {p2},\n{p3};{p1}")
            self.assertEqual(len(multi_tpls), 3)

            # 3) 空值或不存在路径返回空列表
            self.assertEqual(_load(""), [])
            self.assertEqual(_load(os.path.join(tmp, "不存在.png")), [])

    def test_human_pursuit_reversal_lag_cadence_jitter_and_status_telemetry(self):
        """真人拟人双环：180°折返应触发反应滞后，发包节拍有界抖动，status 输出完整光标遥测。"""
        import random
        clock = [0.0]

        def now():
            return clock[0]

        prov = MockFrameProvider(cursor=(200.0, 200.0))

        class _Client:
            def __init__(self):
                self.moves = []

            def start(self, **kw):
                pass

            def end(self, **kw):
                pass

            def move_rel(self, dx, dy):
                self.moves.append((dx, dy))
                prov.cursor[0] += dx
                prov.cursor[1] += dy

        cli = _Client()
        ctrl = RemoteOverrideController(
            cli,
            prov,
            template=prov.patch,
            hardware_latency_s=0.0,
            human_pursuit_enabled=True,
            human_aim_drift_px=11.0,
            human_reversal_lag_s=0.085,
            human_cadence_jitter=0.16,
            rng=random.Random(2026),
            clock=now,
            sleeper=lambda _: None,
        )
        ctrl._active = True
        ctrl._reset_dual_loop_state((200.0, 200.0))
        ctrl.cursor = (200.0, 200.0)

        # 1) 验证发包周期抖动落在 [base*(1-j), base*(1+j)] 且不全相等
        periods = [ctrl._next_step_period(0.010) for _ in range(40)]
        self.assertGreater(max(periods) - min(periods), 0.001)
        self.assertTrue(all(0.0083 <= p <= 0.0117 for p in periods))

        # 2) 目标先向右匀速移动 0.4s，再突然 180° 折返向左 -> 触发 in_reversal_lag
        x = 200.0
        for _ in range(40):
            clock[0] += 0.010
            x += 2.0  # +200 px/s
            ctrl.submit_target(x, 200.0)
            ctrl._motion_step(0.010)
        self.assertFalse(ctrl.status()["in_reversal_lag"])

        triggered = False
        for _ in range(25):
            clock[0] += 0.010
            x -= 2.4  # -240 px/s 急折返
            ctrl.submit_target(x, 200.0)
            ctrl._motion_step(0.010)
            if ctrl.status()["in_reversal_lag"]:
                triggered = True
                break
        self.assertTrue(triggered, "180°急折返应触发真人反应滞后窗口 in_reversal_lag")

        st = ctrl.status()
        self.assertTrue(st["human_pursuit_enabled"])
        self.assertIsNotNone(st["est_cursor"])
        self.assertIsNotNone(st["obs_age_ms"])
        self.assertIsNotNone(st["last_move_age_ms"])
        self.assertGreaterEqual(st["aim_drift_px"], 0.0)
        self.assertLessEqual(st["aim_drift_px"], 12.0)

    def test_result_dialog_detector_and_humanized_esc_dismiss(self):
        """测谎结算弹窗识别（pass/fail）+ 非阻塞拟人延迟(>1.1s)发 key_tap('esc') + 消失后释放接管。"""
        import random
        from pathlib import Path
        from tracker.result_dialog_detector import ResultDialogDetector
        from tools.web_gui_server import GlobalWebEngine

        det = ResultDialogDetector()
        self.assertTrue(det.ready, "assets/confirm_dialog 应已就绪 3 张管理员模板")

        # 1) 空白背景不得误报
        blank = np.full((768, 1366, 3), (60, 50, 40), dtype=np.uint8)
        self.assertFalse(det.detect(blank).detected)

        # 2) 把真实 UIAdmin0_pass.png 贴到画面中心 -> 必须准确检出 kind='pass'
        p_pass = Path(__file__).resolve().parent.parent / "assets" / "confirm_dialog" / "UIAdmin0_pass.png"
        admin = cv2.imdecode(np.fromfile(str(p_pass), dtype=np.uint8), cv2.IMREAD_UNCHANGED)
        frame_popup = blank.copy()
        ah, aw = admin.shape[:2]
        ox, oy = 600, 320
        alpha = (admin[:, :, 3:4].astype(np.float32) / 255.0)
        roi = frame_popup[oy:oy + ah, ox:ox + aw].astype(np.float32)
        frame_popup[oy:oy + ah, ox:ox + aw] = (
            admin[:, :, :3].astype(np.float32) * alpha + roi * (1.0 - alpha)
        ).astype(np.uint8)
        hit = det.detect(frame_popup)
        self.assertTrue(hit.detected, f"应检出测谎通过弹窗，score={hit.score}")
        self.assertEqual(hit.kind, "pass")

        # 3) 验证非阻塞状态机：连续 2 帧检出 → 延迟 1.15~1.85s → 发 key_tap('esc') → 消失 2 帧释放接管
        class _FakeClient:
            def __init__(self):
                self.taps = []

            def key_tap(self, key="esc", *, hold_ms=75):
                self.taps.append((key, hold_ms))

        class _FakeMgr:
            def get(self, k, default=None):
                return default

        eng = self._fake("IDLE")
        eng.settings_manager = _FakeMgr()
        eng.result_dialog_detector = det
        eng.remote_client = _FakeClient()
        eng.remote_controller = None
        eng._remote_session_active = True
        eng._result_rng = random.Random(7)
        eng.stopped_reasons = []
        eng._stop_remote_session = lambda reason="idle": (
            eng.stopped_reasons.append(reason),
            GlobalWebEngine._reset_result_dialog_wait(eng),
            setattr(eng, "_remote_session_active", False),
        )
        eng._reset_result_dialog_wait = lambda: GlobalWebEngine._reset_result_dialog_wait(eng)
        eng._sample_result_esc_delay = lambda: GlobalWebEngine._sample_result_esc_delay(eng)

        GlobalWebEngine._enter_result_dialog_wait(eng, 10.0)
        # t=10.10 & 10.20 连续两帧检出弹窗，设置拟人延迟 due
        GlobalWebEngine._tick_remote_result_dialog(eng, frame_popup, 10.10)
        GlobalWebEngine._tick_remote_result_dialog(eng, frame_popup, 10.20)
        self.assertGreaterEqual(eng._result_esc_due - 10.20, 1.14)
        self.assertLessEqual(eng._result_esc_due - 10.20, 1.86)
        self.assertEqual(eng.remote_client.taps, [], "未到拟人延迟前不得提前按 ESC")

        # t=11.00 尚未到期，不按
        GlobalWebEngine._tick_remote_result_dialog(eng, frame_popup, 11.00)
        self.assertEqual(eng.remote_client.taps, [])

        # 到期后发硬件 ESC
        due = eng._result_esc_due
        GlobalWebEngine._tick_remote_result_dialog(eng, frame_popup, due + 0.05)
        self.assertEqual(len(eng.remote_client.taps), 1)
        self.assertEqual(eng.remote_client.taps[0][0], "esc")
        self.assertTrue(55 <= eng.remote_client.taps[0][1] <= 110)

        # 弹窗消失连续 2 帧 → 自动释放接管
        GlobalWebEngine._tick_remote_result_dialog(eng, blank, due + 0.20)
        GlobalWebEngine._tick_remote_result_dialog(eng, blank, due + 0.35)
        self.assertEqual(eng.stopped_reasons, ["result_dialog_closed"])

    def test_assets_cursors_three_templates_hotspots(self):
        """assets/cursors 三张指针（手掌 28x21、绿准心 38x38、小箭头 18x12）应分别命中对应智能热点。"""
        from tools.web_gui_server import GlobalWebEngine

        class _FakeMgr:
            def get(self, k, default=None):
                return "assets/cursors" if k == "remote_cursor_template" else default

        f = self._fake("IDLE")
        f.settings_manager = _FakeMgr()
        tpls = GlobalWebEngine._remote_cursor_template(f)
        self.assertEqual(len(tpls), 3)
        ctrl = RemoteOverrideController(None, None, template=tpls)
        by_shape = {(c["th"], c["tw"]): (c["hx"], c["hy"]) for c in ctrl._compiled_templates}
        self.assertEqual(by_shape[(38, 38)], (19.0, 19.0))
        self.assertEqual(by_shape[(28, 21)], (3.0, 3.0))
        self.assertEqual(by_shape[(18, 12)], (1.0, 1.0))

    def test_low_confidence_guard_and_dialog_roi_bounds_prevent_excursion(self):
        """低置信度(conf<0.42)飘框不得把目标拽偏，且 dialog_roi 围栏严格阻止目标越出石盘框。"""
        clock = [1.0]
        prov = MockFrameProvider(cursor=(500.0, 300.0), width=1366, height=768)

        class _Client:
            def start(self, **kw): pass
            def end(self, **kw): pass
            def move_rel(self, dx, dy): pass

        ctrl = RemoteOverrideController(
            _Client(), prov, template=prov.patch,
            hardware_latency_s=0.0, clock=lambda: clock[0], sleeper=lambda _: None,
        )
        ctrl._active = True
        ctrl._reset_dual_loop_state((500.0, 300.0))
        roi = (307.0, 115.0, 751.0, 501.0)  # x in [321, 1044], y in [129, 602]

        # 1) 高置信锚定在 (500, 300)
        ctrl.submit_target(500.0, 300.0, confidence=0.88, bounds=roi)
        # 2) 突然来一帧 conf=0.25 飘到 (500, 180)（偏离 120px）-> 应被 0.30 阻尼拉回锚点附近
        clock[0] += 0.03
        ctrl.submit_target(500.0, 180.0, confidence=0.25, bounds=roi)
        tx, ty = ctrl._target
        self.assertGreater(ty, 250.0, f"低置信飘框不应把目标直接拽走，实际 ty={ty}")

        # 3) 高置信目标尝试越出石盘外 (1200, 50) -> 严格钳制在石盘安全围栏内
        clock[0] += 0.03
        ctrl.submit_target(1200.0, 50.0, confidence=0.92, bounds=roi)
        bx, by = ctrl._target
        self.assertLessEqual(bx, 307.0 + 751.0 - 14.0 + 1e-6)
        self.assertGreaterEqual(by, 115.0 + 14.0 - 1e-6)

    def test_human_micro_pause_safe_zone_gating_and_interrupt(self):
        """D-066：安全区微停顿仅在安全误差带内触发；一旦目标拉远立即打断恢复追靶；--no-human 永不触发。"""
        import random

        def _make_ctrl(*, human_enabled: bool, pause_rate: float = 2.5):
            clock = [1.0]
            prov = MockFrameProvider(cursor=(400.0, 300.0), width=1366, height=768)

            class _Client:
                def __init__(self):
                    self.moves = []

                def start(self, **kw):
                    pass

                def end(self, **kw):
                    pass

                def move_rel(self, dx, dy):
                    self.moves.append((clock[0], dx, dy))
                    prov.cursor[0] += dx
                    prov.cursor[1] += dy

            cli = _Client()
            ctrl = RemoteOverrideController(
                cli,
                prov,
                template=prov.patch,
                hardware_latency_s=0.0,
                human_pursuit_enabled=human_enabled,
                human_pause_enabled=True,
                human_pause_rate_hz=pause_rate,
                human_pause_ms=60.0,
                human_pause_max_err_px=24.0,
                rng=random.Random(123),
                clock=lambda: clock[0],
                sleeper=lambda _: None,
            )
            ctrl._active = True
            ctrl._reset_dual_loop_state((400.0, 300.0))
            ctrl.cursor = (400.0, 300.0)
            ctrl._pause_cooldown_until = 0.0
            return ctrl, cli, clock

        # 1) 开启拟人且处于安全区 (core_dist ~ 12px, t_spd ~ 120px/s)：必触发微停顿且停顿拍不发 move_rel
        ctrl, cli, clock = _make_ctrl(human_enabled=True, pause_rate=2.5)
        tx = 412.0
        paused_at = None
        for _ in range(150):
            clock[0] += 0.010
            tx += 1.2  # 120 px/s
            ctrl.submit_target(tx, 300.0)
            n_before = len(cli.moves)
            ctrl._motion_step(0.010)
            if ctrl.status()["in_human_pause"]:
                paused_at = clock[0]
                self.assertEqual(len(cli.moves), n_before, "微停顿期间不得发出 move_rel")
                break
        self.assertIsNotNone(paused_at, "安全区内应能触发微停顿")
        self.assertGreaterEqual(ctrl.status()["human_pause_count"], 1)

        # 2) 微停顿期间目标突然逃逸 > max_err + 4 px -> 必须立刻打断微停顿并恢复发包追靶
        clock[0] += 0.010
        ctrl.submit_target(tx + 90.0, 300.0)
        n_before = len(cli.moves)
        ctrl._motion_step(0.010)
        self.assertFalse(ctrl.status()["in_human_pause"], "误差扩大时微停顿必须立即打断")
        self.assertGreater(len(cli.moves), n_before, "打断后应立即输出追靶位移")

        # 3) human_pursuit_enabled=False 时永不触发微停顿
        ctrl_pure, _, clock_p = _make_ctrl(human_enabled=False, pause_rate=2.5)
        tx_p = 412.0
        for _ in range(150):
            clock_p[0] += 0.010
            tx_p += 1.2
            ctrl_pure.submit_target(tx_p, 300.0)
            ctrl_pure._motion_step(0.010)
        self.assertEqual(ctrl_pure.status()["human_pause_count"], 0)
        self.assertFalse(ctrl_pure.status()["in_human_pause"])

    def test_long_range_bell_startup_ramp_and_controlled_overshoot(self):
        """D-066：dist>70px 远距切入段应有钟形起步缓冲与单次受控小过冲，且纯伺服关闭该机制。"""
        import random

        def _run_step(human_enabled: bool):
            clock = [1.0]
            prov = MockFrameProvider(cursor=(400.0, 300.0), width=1366, height=768)

            class _Client:
                def __init__(self):
                    self.moves = []

                def start(self, **kw):
                    pass

                def end(self, **kw):
                    pass

                def move_rel(self, dx, dy):
                    self.moves.append((dx, dy))
                    prov.cursor[0] += dx
                    prov.cursor[1] += dy

            cli = _Client()
            ctrl = RemoteOverrideController(
                cli,
                prov,
                template=prov.patch,
                hardware_latency_s=0.0,
                human_pursuit_enabled=human_enabled,
                human_aim_drift_px=0.0,
                human_pause_enabled=False,
                human_startup_ramp_s=0.10,
                human_overshoot_px=7.0,
                human_tremor_ratio=0.0,
                arc_max_ratio=0.0,
                rng=random.Random(7),
                clock=lambda: clock[0],
                sleeper=lambda _: None,
            )
            ctrl._active = True
            ctrl._reset_dual_loop_state((400.0, 300.0))
            ctrl.cursor = (400.0, 300.0)

            early_steps = []
            overshoot_armed = 0
            was_armed = False
            xs = []
            for i in range(60):
                clock[0] += 0.010
                ctrl.submit_target(560.0, 300.0)  # +160px 阶跃
                n0 = len(cli.moves)
                ctrl._motion_step(0.010)
                dx = cli.moves[-1][0] if len(cli.moves) > n0 else 0
                if i < 5:
                    early_steps.append(dx)
                armed_now = ctrl._overshoot_until > clock[0]
                if armed_now and not was_armed:
                    overshoot_armed += 1
                was_armed = armed_now
                xs.append(prov.cursor[0])
            return early_steps, overshoot_armed, max(xs), xs[-1]

        early_h, ov_cnt_h, max_x_h, end_x_h = _run_step(True)
        early_p, ov_cnt_p, max_x_p, _ = _run_step(False)

        # 1) 钟形起步缓冲：拟人模式前 5 拍累计位移明显更柔和，不顶满最大步长
        self.assertLess(sum(early_h), sum(early_p), f"远距起步应更柔和: human={early_h}, pure={early_p}")
        # 2) 单次受控轻过冲并回拉收敛
        self.assertEqual(ov_cnt_h, 1, "单次远距高速切入应仅触发 1 次受控轻过冲")
        self.assertGreater(max_x_h, 560.0, "应出现轻微过冲")
        self.assertLessEqual(max_x_h - 560.0, 14.0, f"过冲幅度应受控: {max_x_h - 560.0:.2f}px")
        self.assertLess(abs(end_x_h - 560.0), 6.0, f"过冲后应柔和回拉收敛，终点={end_x_h:.1f}")
        # 3) 纯伺服关闭该机制
        self.assertEqual(ov_cnt_p, 0)
        self.assertLessEqual(max_x_p - 560.0, 1.0)

    def test_velocity_coupled_tremor_zero_at_low_speed_and_hold(self):
        """D-066：输出层生理微抖仅在高速离圈时生效，低速、进滞回带、近终点或纯伺服必须严格归零。"""
        import random

        clock = [1.0]
        prov = MockFrameProvider(cursor=(400.0, 300.0), width=1366, height=768)

        class _Client:
            def start(self, **kw):
                pass

            def end(self, **kw):
                pass

            def move_rel(self, dx, dy):
                prov.cursor[0] += dx
                prov.cursor[1] += dy

        ctrl = RemoteOverrideController(
            _Client(),
            prov,
            template=prov.patch,
            hardware_latency_s=0.0,
            human_pursuit_enabled=True,
            human_pause_enabled=False,
            human_aim_drift_px=0.0,
            human_startup_ramp_s=0.0,
            human_overshoot_px=0.0,
            human_tremor_ratio=0.025,
            arc_max_ratio=0.0,
            rng=random.Random(19),
            clock=lambda: clock[0],
            sleeper=lambda _: None,
        )
        ctrl._active = True
        ctrl._reset_dual_loop_state((400.0, 300.0))
        ctrl.cursor = (400.0, 300.0)

        # 1) 高速离圈移动 -> 输出层微抖非零且幅值有界
        seen_nonzero = 0.0
        for i in range(20):
            clock[0] += 0.010
            ctrl.submit_target(650.0, 300.0)
            ctrl._motion_step(0.010)
            seen_nonzero = max(seen_nonzero, ctrl._last_tremor_px_s)
        self.assertGreater(seen_nonzero, 0.5, "高速赶路阶段应激活速度耦合生理微抖")
        self.assertLessEqual(seen_nonzero, 18.0 + 1e-6)

        # 2) 进入滞回带 (_in_hold=True) -> 严格归零
        ctrl._est_pos = [644.0, 300.0]
        ctrl._est_vel = [300.0, 0.0]
        ctrl._in_hold = True
        clock[0] += 0.010
        ctrl.submit_target(650.0, 300.0)
        ctrl._motion_step(0.010)
        self.assertEqual(ctrl._last_tremor_px_s, 0.0, "滞回带内生理微抖必须严格归零")

        # 3) 低速（即使不在 hold 且距离 > 20px）-> 严格归零
        ctrl._est_pos = [610.0, 300.0]
        ctrl._est_vel = [0.0, 0.0]
        ctrl._in_hold = False
        ctrl.kp = 1.5  # 1.5 * 40 = 60 px/s < 95 px/s
        clock[0] += 0.010
        ctrl.submit_target(650.0, 300.0)
        ctrl._motion_step(0.010)
        self.assertEqual(ctrl._last_tremor_px_s, 0.0, "低速阶段生理微抖必须严格归零")

        # 4) 关闭拟人 -> 严格归零
        ctrl.kp = 9.0
        ctrl.human_pursuit_enabled = False
        ctrl._est_pos = [400.0, 300.0]
        ctrl._est_vel = [350.0, 0.0]
        clock[0] += 0.010
        ctrl.submit_target(650.0, 300.0)
        ctrl._motion_step(0.010)
        self.assertEqual(ctrl._last_tremor_px_s, 0.0, "human_pursuit_enabled=False 时必须归零")

    def test_one_euro_suppresses_low_speed_jitter_without_high_speed_lag(self):
        """D-069：One-Euro 静止期大幅压制 ±3px 检测框抖动，高速斜坡与阶跃大跳仍保持低滞后与零过冲。"""
        import random

        # 1) 1D 滤波器：静止叠加 ±3px 振荡噪声，输出峰峰值应明显衰减
        oe = _OneEuroAxis(min_cutoff=1.6, beta=0.18, d_cutoff=1.2)
        rng = random.Random(101)
        outs_static = []
        for i in range(60):
            noisy = 500.0 + (2.8 if (i % 2 == 0) else -2.8) + rng.uniform(-0.6, 0.6)
            outs_static.append(oe.filter(noisy, 0.030))
        steady_std = float(np.std(outs_static[15:]))
        self.assertLess(steady_std, 1.35, f"静止框抖动方差应显著衰减，实际 std={steady_std:.2f}px")

        # 2) 高速 240 px/s 斜坡：稳态跟随滞后应控制在 ~10ms（<3.0px）以内
        oe_ramp = _OneEuroAxis(min_cutoff=1.6, beta=0.18, d_cutoff=1.2)
        errs_ramp = []
        for i in range(50):
            true_x = 100.0 + 240.0 * (i * 0.030)
            y = oe_ramp.filter(true_x, 0.030)
            if i >= 20:
                errs_ramp.append(abs(true_x - y))
        self.assertLess(max(errs_ramp), 3.0, f"高速斜坡 One-Euro 滞后过大: max={max(errs_ramp):.2f}px")

        # 3) 控制器端：+160px 大阶跃立刻重置 One-Euro，避免把大跳拖慢或反向超调
        clock = [0.0]
        prov = MockFrameProvider(cursor=(400.0, 300.0), width=1366, height=768)

        class _NoopClient:
            def start(self, **kw): pass
            def end(self, **kw): pass
            def move_rel(self, dx, dy): pass

        ctrl = RemoteOverrideController(
            _NoopClient(), prov, template=prov.patch, hardware_latency_s=0.0, clock=lambda: clock[0]
        )
        ctrl._active = True
        ctrl._reset_dual_loop_state((400.0, 300.0))
        ctrl.submit_target(400.0, 300.0)
        clock[0] += 0.030
        ctrl.submit_target(560.0, 300.0)
        self.assertAlmostEqual(ctrl._smooth_target[0], 560.0, places=3)

    def test_in_hold_hysteresis_deadband_freezes_and_relocks(self):
        """D-069：in_hold 滞回死区在 <=3.5px 冻结（0 脉冲），单拍毛刺不解锁，连续 3 拍 >5px 解锁、追回 <2px 重锁；含分轴静音。"""
        import random

        clock = [1.0]
        prov = MockFrameProvider(cursor=(500.0, 300.0), width=1366, height=768)
        moves: list[tuple[int, int]] = []

        class _Client:
            def start(self, **kw): pass
            def end(self, **kw): pass
            def move_rel(self, dx, dy):
                moves.append((dx, dy))
                prov.cursor[0] += dx
                prov.cursor[1] += dy

        ctrl = RemoteOverrideController(
            _Client(),
            prov,
            template=prov.patch,
            hardware_latency_s=0.0,
            human_pursuit_enabled=True,
            human_pause_enabled=False,
            human_aim_drift_px=5.0,
            arc_max_ratio=0.0,
            rng=random.Random(7),
            clock=lambda: clock[0],
            sleeper=lambda _: None,
        )
        ctrl._active = True
        ctrl._reset_dual_loop_state((500.0, 300.0))
        ctrl.cursor = (500.0, 300.0)

        # 1) 目标距光标 <= 3.5px -> 进入 _in_hold 并锁死 2D 死区，静止抖动 25 拍零脉冲
        for i in range(25):
            clock[0] += 0.010
            tx = 502.5 + (0.6 if i % 2 == 0 else -0.6)
            ctrl.submit_target(tx, 301.2)
            ctrl._motion_step(0.010)
        self.assertTrue(ctrl._in_hold)
        self.assertTrue(ctrl._hold_deadband_locked)
        frozen_moves_before = len(moves)
        for i in range(15):
            clock[0] += 0.010
            tx = 502.2 + (0.9 if i % 2 == 0 else -0.9)
            ctrl.submit_target(tx, 300.8)
            ctrl._motion_step(0.010)
        self.assertEqual(len(moves), frozen_moves_before, "2D 死区锁死期不应发送任何 move_rel 脉冲")

        # 2) 单拍 >5.0px 检测毛刺不应提前解锁
        ctrl.one_euro_enabled = False
        clock[0] += 0.010
        ctrl._smooth_target = (506.0, 300.0)
        ctrl._target = (506.0, 300.0)
        ctrl._motion_step(0.010)
        self.assertTrue(ctrl._hold_deadband_locked, "单拍 >5.0px 毛刺不得立即打破死区锁死")
        self.assertEqual(len(moves), frozen_moves_before)

        # 3) 连续 3 拍 >5.0px（约 6.5px）解锁并追随，直到追回 <2.0px 后重锁
        for _ in range(3):
            clock[0] += 0.010
            ctrl._smooth_target = (506.5, 300.0)
            ctrl._target = (506.5, 300.0)
            ctrl._motion_step(0.010)
        self.assertFalse(ctrl._hold_deadband_locked, "连续 >=3 拍 >5.0px 应退出死区锁死")
        for _ in range(35):
            clock[0] += 0.010
            ctrl.submit_target(506.5, 300.0)
            ctrl._motion_step(0.010)
        self.assertGreater(len(moves), frozen_moves_before)
        self.assertTrue(ctrl._hold_deadband_locked, "追回 <2.0px 后应重新锁死死区")

        # 4) 分轴低速死区：Y 轴 120 px/s 匀速移动，X 静止带 ±2.5px 帧抖动 -> Y 正常追随且 X 脉冲冻结
        moves.clear()
        ctrl._reset_dual_loop_state((500.0, 300.0))
        ctrl.one_euro_enabled = True
        ctrl.human_pursuit_enabled = False
        for i in range(60):
            clock[0] += 0.010
            t_cur = clock[0] - 1.0
            nx = 500.0 + (2.5 if (i // 3) % 2 == 0 else -2.5)
            ny = 300.0 + 120.0 * t_cur
            if i % 3 == 0:
                ctrl.submit_target(nx, ny)
            ctrl._motion_step(0.010)
        dx_tail = [abs(dx) for (dx, _dy) in moves[-25:]]
        dy_tail = [abs(dy) for (_dx, dy) in moves[-25:]]
        self.assertLessEqual(sum(dx_tail), 1, f"Y 移动 + X 静止抖动时 X 轴应基本冻结: {dx_tail}")
        self.assertGreater(sum(dy_tail), 5, "Y 轴运动跟随不应被 X 轴死区阻断")

    def test_vision_outlier_jump_gating_blocks_false_26_74_and_allows_confirmed_reanchor(self):
        """D-069：拦截 (26,74) 超时假跳变、防止目标区内定位失败误甩左上角、确认连续一致才允许重锚。"""
        clock = [10.0]
        prov = MockFrameProvider(cursor=(688.0, 355.0), width=1366, height=768)
        home_moves: list[tuple[int, int]] = []

        class _Client:
            def start(self, **kw): pass
            def end(self, **kw): pass
            def move_rel(self, dx, dy):
                home_moves.append((dx, dy))

        ctrl = RemoteOverrideController(
            _Client(), prov, template=prov.patch, hardware_latency_s=0.100, clock=lambda: clock[0], sleeper=lambda _: None
        )
        ctrl._active = True
        ctrl._reset_dual_loop_state((681.0, 361.2))
        ctrl.cursor = (688.0, 355.0)
        ctrl.submit_target(681.4, 363.2, bounds=(305, 115, 754, 502))

        # 1) 石盘有效区内光标被遮挡连续 4 次 locate 失败：严禁调用 _home_cursor_to_center()
        orig_wait = prov.wait_new_frame
        prov.wait_new_frame = lambda fid, timeout=0.05: (np.zeros((768, 1366, 3), np.uint8), False, fid + 1)
        try:
            for _ in range(4):
                clock[0] += 0.025
                ctrl._vision_step()
            self.assertEqual(len(home_moves), 0, "光标位于石盘目标区内时定位失败禁止甩往左上角归位")
        finally:
            prov.wait_new_frame = orig_wait

        # 2) 连续 2 次超时 (26, 74) 假观测（实机 age=498ms / 514ms）必须完全拦截，est_pos 零拉偏
        est_before = list(ctrl._est_pos)
        ok1 = ctrl.apply_vision_observation(26.0, 74.0, t_obs=10.0, now=10.498, fw=1366, fh=768)
        ok2 = ctrl.apply_vision_observation(26.0, 74.0, t_obs=10.49, now=11.004, fw=1366, fh=768)
        self.assertFalse(ok1)
        self.assertFalse(ok2)
        self.assertEqual(ctrl._est_pos, est_before, "(26,74) 离群假点绝对不能拉偏 est_cursor")
        self.assertEqual(ctrl.cursor, (688.0, 355.0), "被拦截假点不得污染 self.cursor")
        self.assertEqual(ctrl.stats["vision_outlier_drops"], 2)

        # 3) 回到真实区域且新鲜观测（或连续确认 2 帧一致的真实大位移），允许重锚恢复
        clock[0] = 11.10
        ok_real1 = ctrl.apply_vision_observation(420.0, 260.0, t_obs=11.07, now=11.10, fw=1366, fh=768)
        self.assertFalse(ok_real1, "第 1 帧内区大跳 (>150px) 应等待第 2 帧确认")
        ok_real2 = ctrl.apply_vision_observation(425.0, 262.0, t_obs=11.10, now=11.13, fw=1366, fh=768)
        self.assertTrue(ok_real2, "连续 2 帧新鲜内区一致大位移应允许重锚恢复")
        self.assertEqual(ctrl.stats["vision_reanchors"], 1)
        self.assertLess(ctrl._est_pos[0], 560.0)

    def test_real_session_logs_offline_replay_eliminates_hold_jitter_and_cursor_jump(self):
        """D-069：用实测异常日志回放，验证 in_hold 倒计时/全程抽搐收敛且 (26,74) 不再拉偏 est_cursor。"""
        import random
        from tools.bench_visual_servo import DelayedCursorPlant

        targets_logs = []
        for pat in ("session_20261216_211326_1*.jsonl", "session_20261215_203221_2*.jsonl"):
            found = sorted(glob.glob(f"outputs/sessions/{pat}"))
            if found:
                targets_logs.append(found[0])
        if not targets_logs:
            self.skipTest("实测异常 session 日志不在本地，跳过离线回放验证")

        def _count_x_rev(xs, eps=0.25):
            dxs = [xs[k] - xs[k - 1] for k in range(1, len(xs))]
            signs = [1 if d > eps else (-1 if d < -eps else 0) for d in dxs]
            signs = [s for s in signs if s != 0]
            return sum(1 for a, b in zip(signs, signs[1:]) if a * b < 0)

        def _run_log(fp: str, enable_fix: bool):
            with open(fp, encoding="utf-8") as fh:
                rows = [json.loads(l) for l in fh if l.strip() and '"motion"' in l]
            cp0 = rows[0]["motion"]["cursor_point"]
            plant = DelayedCursorPlant(
                init_cursor=(float(cp0[0]), float(cp0[1])),
                act_delay_s=0.050,
                sens_delay_s=0.050,
                gain_fn=lambda _t: (1.0, 1.0),
                rng=random.Random(17),
            )
            ctrl = RemoteOverrideController(
                plant,
                plant,
                template=plant.patch,
                hardware_latency_s=0.100,
                human_pursuit_enabled=True,
                one_euro_enabled=enable_fix,
                hold_deadband_enabled=enable_fix,
                vision_jump_gating_enabled=enable_fix,
                rng=random.Random(47),
                clock=plant.clock,
                sleeper=lambda _: None,
            )
            ctrl._active = True
            ctrl._reset_dual_loop_state((float(cp0[0]), float(cp0[1])))
            ctrl.cursor = (float(cp0[0]), float(cp0[1]))

            motion_t = 0.010
            vision_t = 0.025
            cd_ec_xs, cd_steps = [], []
            jump_max_step = 0.0
            prev_ec = tuple(ctrl._est_pos)
            injected_false = 0
            for r in rows:
                t = float(r["time_offset_sec"])
                while motion_t <= t + 1e-9:
                    plant.advance_to(motion_t)
                    if motion_t >= vision_t:
                        ctrl._vision_step()
                        vision_t += 0.025
                    ctrl._motion_step(0.010)
                    motion_t += 0.010
                plant.advance_to(t)
                m = r["motion"]
                tp = m["target_point"]
                cp = m["cursor_point"]
                age_ms = float(m.get("cursor_age_ms") or 0.0)
                ctrl.submit_target(
                    tp[0],
                    tp[1],
                    confidence=float(r.get("confidence") or 1.0),
                    bounds=r.get("dialog_roi"),
                )
                # 将日志中真实发生的 (26, 74) 超时观测回放注入（仅取首次和第 2 次上报时刻）
                if abs(cp[0] - 26.0) < 1.0 and abs(cp[1] - 74.0) < 1.0 and injected_false < 2 and age_ms > 450.0:
                    if injected_false == 0 or age_ms < 520.0:
                        ec_pre = tuple(ctrl._est_pos)
                        ctrl.apply_vision_observation(
                            cp[0], cp[1], t_obs=max(0.0, t - age_ms / 1000.0), now=t, fw=1366, fh=768
                        )
                        ec_post = tuple(ctrl._est_pos)
                        jump_max_step = max(
                            jump_max_step, math.hypot(ec_post[0] - ec_pre[0], ec_post[1] - ec_pre[1])
                        )
                        injected_false += 1
                ec_now = tuple(ctrl._est_pos)
                if 1.2 <= t < 4.7 and ctrl._in_hold:
                    cd_ec_xs.append(ec_now[0])
                    cd_steps.append(math.hypot(ec_now[0] - prev_ec[0], ec_now[1] - prev_ec[1]))
                prev_ec = ec_now
            return {
                "cd_rev": _count_x_rev(cd_ec_xs),
                "cd_step": (sum(cd_steps) / len(cd_steps)) if cd_steps else 0.0,
                "jump_step": jump_max_step,
                "drops": ctrl.stats["vision_outlier_drops"],
            }

        for log_path in targets_logs:
            res_old = _run_log(log_path, enable_fix=False)
            res_new = _run_log(log_path, enable_fix=True)
            self.assertGreater(res_old["jump_step"], 400.0, f"未开启门控时应复现 (26,74) 大拉偏: {res_old}")
            self.assertEqual(res_new["jump_step"], 0.0, f"(26,74) 假点不得再拉偏 est_cursor: {res_new}")
            self.assertGreaterEqual(res_new["drops"], 1)
            self.assertLessEqual(res_new["cd_rev"], 2, f"倒计时 in_hold X 反向次数应近零: {res_new}")
            self.assertLess(res_new["cd_step"], 0.15, f"倒计时 in_hold 平均步长应近零: {res_new}")


if __name__ == "__main__":
    unittest.main()
