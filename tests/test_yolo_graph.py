"""CUDA Graph 组合开关与回退逻辑的离线测试（不需要 GPU / 权重）。

真机跑的是 `LIE_YOLO_GRAPH=1` + 真实帧；这里锁死三件会影响结论的事：
1. 开关只有「fp32 / fp16+Graph」两档，半精度单独开必须被升级，不能悄悄跑 fp16-eager；
2. 形状绑定：换 arena 必须重捕，捕图次数封顶，不能每帧构图；
3. 任何构图/replay 异常都只能影响当前帧（仍用 eager 出正确结果），并且只通知一次回退。
"""
import os
import unittest
from unittest import mock

import numpy as np

from tracker.yolo_graph import (MODE_COMBO, MODE_OFF, CudaGraphForward, GraphPolicy,
                               parse_flag, resolve_mode)


class ParseFlagTest(unittest.TestCase):
    def test_truthy_and_falsy(self):
        for value in ("1", "true", "True", "yes", "on", " ON "):
            self.assertIs(parse_flag(value), True, value)
        for value in ("0", "false", "False", "no", "off"):
            self.assertIs(parse_flag(value), False, value)

    def test_absent_and_garbage(self):
        self.assertIsNone(parse_flag(None))
        self.assertIsNone(parse_flag(""))
        self.assertIsNone(parse_flag("maybe"))


class ResolveModeTest(unittest.TestCase):
    def test_default_is_fp32(self):
        mode = resolve_mode({})
        self.assertEqual(mode.mode, MODE_OFF)
        self.assertFalse(mode.half)
        self.assertFalse(mode.graph)

    def test_graph_implies_half(self):
        mode = resolve_mode({"LIE_YOLO_GRAPH": "1"})
        self.assertEqual(mode.mode, MODE_COMBO)
        self.assertTrue(mode.half and mode.graph)

    def test_half_alone_upgrades_to_combo(self):
        # 单独半精度是负优化（D-038），不能留这个状态
        mode = resolve_mode({"LIE_YOLO_HALF": "1"})
        self.assertEqual(mode.mode, MODE_COMBO)
        self.assertTrue(mode.graph)
        self.assertIn("组合", mode.note)

    def test_graph_off_wins_over_half(self):
        mode = resolve_mode({"LIE_YOLO_GRAPH": "0", "LIE_YOLO_HALF": "1"})
        self.assertEqual(mode.mode, MODE_OFF)
        self.assertFalse(mode.half)
        self.assertIn("忽略", mode.note)

    def test_graph_on_with_explicit_half_off(self):
        mode = resolve_mode({"LIE_YOLO_GRAPH": "1", "LIE_YOLO_HALF": "0"})
        self.assertEqual(mode.mode, MODE_COMBO)


class GraphPolicyTest(unittest.TestCase):
    def test_needs_two_consecutive_hits(self):
        policy = GraphPolicy(stable_hits=2)
        self.assertFalse(policy.offer((544, 768), "half"))
        self.assertTrue(policy.offer((544, 768), "half"))

    def test_shape_change_restarts_counting(self):
        policy = GraphPolicy(stable_hits=2)
        policy.offer((544, 768), "half")
        self.assertTrue(policy.offer((544, 768), "half"))
        self.assertFalse(policy.offer((512, 768), "half"))
        self.assertTrue(policy.offer((512, 768), "half"))

    def test_dtype_change_is_a_new_binding(self):
        policy = GraphPolicy(stable_hits=1)
        self.assertTrue(policy.offer((544, 768), "half"))
        self.assertTrue(policy.offer((544, 768), "float"))

    def test_budget_exhausts(self):
        policy = GraphPolicy(stable_hits=1, max_captures=2)
        for shape in ((544, 768), (512, 768)):
            self.assertTrue(policy.offer(shape, "half"))
        self.assertFalse(policy.offer((576, 768), "half"))
        self.assertTrue(policy.exhausted)


# ------------------------------------------------------------------ 假的 torch 面


class _Device:
    type = "cuda"


class FakeTensor:
    def __init__(self, shape, dtype="torch.float16"):
        self.shape = tuple(shape)
        self.dtype = dtype
        self.device = _Device()


class FakeRunner:
    def __init__(self, backend, shape):
        self.backend = backend
        self.shape = shape

    def run(self, x):
        self.backend.replays.append(tuple(x.shape[2:]))
        if self.backend.fail_replay:
            raise RuntimeError("replay boom")
        return ("graph-out", tuple(x.shape[2:]))


class FakeBackend:
    def __init__(self, fail_capture=False, fail_replay=False, accept=True):
        self.fail_capture = fail_capture
        self.fail_replay = fail_replay
        self.accept = accept
        self.captured = []
        self.replays = []

    def accepts(self, x):
        return self.accept

    def capture(self, shape, dtype):
        if self.fail_capture:
            raise RuntimeError("capture boom")
        self.captured.append((tuple(shape), str(dtype)))
        return FakeRunner(self, tuple(shape))


class FakeNet:
    def __init__(self):
        self.eager = 0

    def forward(self, x):
        self.eager += 1
        return ("eager-out", tuple(x.shape[2:]))


class CudaGraphForwardTest(unittest.TestCase):
    def _make(self, **kwargs):
        net = FakeNet()
        backend = FakeBackend(**kwargs)
        failures = []
        graph = CudaGraphForward(net, "cuda:0", backend=backend,
                                 policy=GraphPolicy(stable_hits=2, max_captures=4),
                                 on_fail=failures.append)
        return net, backend, graph, failures

    def test_first_frame_eager_second_frame_graph(self):
        net, backend, graph, _ = self._make()
        first = graph(FakeTensor((1, 3, 544, 768)))
        self.assertEqual(first[0], "eager-out")
        self.assertEqual(backend.captured, [])
        second = graph(FakeTensor((1, 3, 544, 768)))
        self.assertEqual(second[0], "graph-out")
        self.assertEqual(backend.captured, [((544, 768), "torch.float16")])
        self.assertEqual(backend.replays, [(544, 768)])
        self.assertEqual(net.eager, 1)
        self.assertTrue(graph.armed)

    def test_shape_change_recaptures(self):
        _, backend, graph, _ = self._make()
        for _ in range(2):
            graph(FakeTensor((1, 3, 544, 768)))
        graph(FakeTensor((1, 3, 512, 768)))       # 换 arena：这一帧 eager
        graph(FakeTensor((1, 3, 512, 768)))       # 同形状第二帧才重捕
        self.assertEqual(backend.captured[-1], ((512, 768), "torch.float16"))
        self.assertEqual(graph.bound_shape, (512, 768))
        self.assertEqual(graph.captures, 2)

    def test_single_visit_shape_keeps_existing_graph(self):
        """D-042：`local_model` 的 96×96 校验探针只出现一次，不能拆掉已绑定的图。

        旧行为是「只要形状对不上就 release」，于是预热/已捕获的图被探针白扔，
        真实形状还得重新攒 2 帧（第二帧再花 50 ms 构图）。
        """
        _, backend, graph, _ = self._make()
        for _ in range(2):
            graph(FakeTensor((1, 3, 544, 768)))
        self.assertEqual(graph.captures, 1)

        probe = graph(FakeTensor((1, 3, 96, 96)))   # 单次异形：eager，但不拆图
        self.assertEqual(probe[0], "eager-out")
        self.assertEqual(graph.bound_shape, (544, 768))
        self.assertEqual(graph.captures, 1)
        self.assertTrue(graph.armed)

        again = graph(FakeTensor((1, 3, 544, 768)))  # 真实帧直接 replay，不用重捕
        self.assertEqual(again[0], "graph-out")
        self.assertEqual(graph.captures, 1)
        self.assertEqual(len(backend.captured), 1)

    def test_capture_failure_falls_back_once(self):
        net, backend, graph, failures = self._make(fail_capture=True)
        out = graph(FakeTensor((1, 3, 544, 768)))
        self.assertEqual(out[0], "eager-out")
        out = graph(FakeTensor((1, 3, 544, 768)))
        self.assertEqual(out[0], "eager-out")     # 已解除，不再尝试构图
        self.assertFalse(graph.armed)
        self.assertEqual(len(failures), 1)
        self.assertIn("构图失败", graph.error)
        self.assertEqual(graph.fallbacks, 1)
        self.assertEqual(backend.captured, [])

    def test_replay_failure_returns_eager_and_disarms(self):
        _, backend, graph, failures = self._make(fail_replay=True)
        graph(FakeTensor((1, 3, 544, 768)))
        out = graph(FakeTensor((1, 3, 544, 768)))
        self.assertEqual(out[0], "eager-out")
        self.assertFalse(graph.armed)
        self.assertEqual(len(failures), 1)
        self.assertIn("replay", graph.error)

    def test_shape_budget_exhausted(self):
        net = FakeNet()
        backend = FakeBackend()
        failures = []
        graph = CudaGraphForward(net, "cuda:0", backend=backend,
                                 policy=GraphPolicy(stable_hits=1, max_captures=1),
                                 on_fail=failures.append)
        graph(FakeTensor((1, 3, 544, 768)))
        graph(FakeTensor((1, 3, 512, 768)))       # 预算用完 → 解除
        self.assertFalse(graph.armed)
        self.assertIn("预算", graph.error)
        self.assertEqual(len(failures), 1)

    def test_backend_reject_stays_eager(self):
        net, backend, graph, _ = self._make(accept=False)
        for _ in range(4):
            self.assertEqual(graph(FakeTensor((1, 3, 544, 768)))[0], "eager-out")
        self.assertEqual(backend.captured, [])
        self.assertTrue(graph.armed)

    def test_status_shape(self):
        _, _, graph, _ = self._make()
        graph(FakeTensor((1, 3, 544, 768)))
        graph(FakeTensor((1, 3, 544, 768)))
        status = graph.status()
        self.assertEqual(status["mode"], MODE_COMBO)
        self.assertEqual(status["shape"], [544, 768])
        self.assertEqual(status["captures"], 1)
        self.assertTrue(status["armed"])
        self.assertIsNone(status["error"])

    def test_status_after_fallback(self):
        _, _, graph, _ = self._make(fail_capture=True)
        graph(FakeTensor((1, 3, 544, 768)))
        graph(FakeTensor((1, 3, 544, 768)))
        status = graph.status()
        self.assertEqual(status["mode"], "fp32-eager(fallback)")
        self.assertFalse(status["armed"])
        self.assertIsNotNone(status["error"])


# ------------------------------------------------------------------ 启动期预热

class EagerKeepsHeadAnchorsTest(unittest.TestCase):
    """D-048：异形 eager 前向不能改掉 head 的 anchors。

    `Detect.forward` 在形状变化时 `self.anchors, self.strides = make_anchors(...)`，
    这是普通属性赋值（换地址）。CUDA Graph 把「读旧 anchors 地址」捕获成固定 kernel，
    旧内存一旦被 allocator 复用，replay 出来的框就精确变成 0 —— 现场就是
    「开局第 2 帧起 n≈130 / usable=0 / box_absmax=0，类别分支仍正常」。
    启用者：`tools/local_model.py` 每次启动都会拿 96×96 合成图跑一次 detect。
    """

    class _Head:
        def __init__(self):
            self.anchors = "bound-anchors"
            self.strides = "bound-strides"
            self.shape = (512, 768)

    def _net(self, head, store):
        class Net:
            def __init__(self):
                self.model = [object(), head]

            def forward(self, x):
                store.append(tuple(x.shape[2:]))
                # 模拟形状变化时的重建：属性被换成新对象（地址不再相同）
                head.anchors, head.strides, head.shape = "rebuilt", "rebuilt", tuple(x.shape)
                return ("eager-out", tuple(x.shape[2:]))

        return Net()

    def test_eager_restores_anchors(self):
        head = self._Head()
        seen = []
        graph = CudaGraphForward(self._net(head, seen), "cuda:0",
                                 backend=FakeBackend(accept=False))
        graph(FakeTensor((1, 3, 96, 96)))
        self.assertEqual(seen, [(96, 96)], "异形仍要真的跑一遍 eager")
        self.assertEqual(head.anchors, "bound-anchors", "图还锚在旧地址上，不能换")
        self.assertEqual(head.strides, "bound-strides")
        self.assertEqual(head.shape, (512, 768))

    def test_restore_happens_even_if_forward_raises(self):
        head = self._Head()

        class Boom:
            def __init__(self):
                self.model = [object(), head]

            def forward(self, x):
                head.anchors = "rebuilt"
                raise RuntimeError("forward boom")

        graph = CudaGraphForward(Boom(), "cuda:0", backend=FakeBackend(accept=False))
        with self.assertRaises(RuntimeError):
            graph(FakeTensor((1, 3, 96, 96)))
        self.assertEqual(head.anchors, "bound-anchors")

    def test_net_without_head_is_untouched(self):
        net = FakeNet()
        graph = CudaGraphForward(net, "cuda:0", backend=FakeBackend(accept=False))
        graph(FakeTensor((1, 3, 512, 768)))
        self.assertEqual(net.eager, 1)


class WarmGraphTest(unittest.TestCase):
    """D-042：组合路径的一次性开销必须在构造期吃掉，不能落在开局第一帧。

    实机证据：20:55 局首帧 yolo **2822 ms**、21:02 局 **1607 ms**，同机 fp32 对照只有
    45 ms。首帧慢的代价是跟踪器出结果时游戏已跨阶段——20:55 那局直接锁在石盘中心
    (320.2, 220.2) 不动，后 409 帧全是 ACQUIRE/LOST。
    """

    def _bare(self):
        """绕过 `__init__`（不加载权重），只测预热这段逻辑。"""
        from tracker.yolo_tracker import YoloShapeDetector

        det = object.__new__(YoloShapeDetector)
        det._graph = object()
        det._pending_fp32 = False
        det.warm_error = ""
        det.warmup_ms = 0.0
        return det

    def test_runs_three_passes_per_warm_shape(self):
        det = self._bare()
        seen = []

        def fake_detect(image):
            seen.append(tuple(image.shape))
            return np.zeros((0, 5), np.float32)

        det._detect_graph = fake_detect
        det._warm_graph()

        # 每个形状 3 次：首次 eager（1.6 s）→ 捕图（50 ms）→ replay，正好覆盖整条链
        from collections import Counter

        counts = Counter(seen)
        self.assertEqual(sorted(counts), [(422, 636, 3), (432, 646, 3)])
        self.assertEqual(list(counts.values()), [3, 3])
        # 顺序有意义：最后一个 ROI 决定预热结束后保留的绑定形状
        self.assertEqual(seen[:3], [(432, 646, 3)] * 3)
        self.assertEqual(seen[3:], [(422, 636, 3)] * 3)
        self.assertGreater(det.warmup_ms, 0.0)
        self.assertEqual(det.warm_error, "")

    def test_warmup_failure_rebuilds_fp32_immediately(self):
        det = self._bare()
        rebuilt = []

        def boom(image):
            det._graph = None            # `_note_graph_failure` 的效果
            det._pending_fp32 = True
            raise RuntimeError("capture boom")

        det._detect_graph = boom
        det._rebuild_fp32 = lambda: rebuilt.append(1)
        det._warm_graph()

        self.assertEqual(rebuilt, [1], "预热判死要在构造期重建 fp32，别留到第一帧")
        self.assertFalse(det._pending_fp32, "已重建过，不能下一帧再触发一次")
        self.assertGreater(det.warmup_ms, 0.0)


class YoloConfigEnvTest(unittest.TestCase):
    def test_env_matrix(self):
        from tracker.yolo_tracker import YoloConfig

        cases = [
            ({}, (False, False)),
            ({"LIE_YOLO_GRAPH": "1"}, (True, True)),
            ({"LIE_YOLO_HALF": "1"}, (True, True)),
            ({"LIE_YOLO_GRAPH": "0", "LIE_YOLO_HALF": "1"}, (False, False)),
            ({"LIE_YOLO_GRAPH": "1", "LIE_YOLO_HALF": "0"}, (True, True)),
        ]
        for env, expected in cases:
            with mock.patch.dict(os.environ, env, clear=True):
                cfg = YoloConfig.from_env()
                self.assertEqual((cfg.half, cfg.graph), expected, env)


# ------------------------------------------------------------------ 诊断字段完整性

LEGACY_IDENTITY_KEYS = {
    "background_offset", "ellipse_ready", "decoy_ids", "decoy_motion_support",
    "ellipse_fit_error", "mode", "prediction_only", "center_probe",
    "recovery_confirmation", "point_motion_support", "box_ids", "hypotheses",
}


class _StubDetector:
    device = "cuda:0"
    half = True
    imgsz = 768

    def detect(self, image):  # pragma: no cover - 这条路径不该走到 YOLO
        raise AssertionError("诊断测试不应调用 detect")

    def inference_status(self):
        return {"requested": "fp16+graph", "mode": MODE_COMBO, "half": True}


class IdentityDiagnosticsTest(unittest.TestCase):
    """首局实机 A/B 要对比 identity_diagnostics，所以它一个键都不能少。"""

    def _tracker(self):
        import numpy as np
        from tracker.yolo_motion_tracker import YoloMotionTracker

        tracker = YoloMotionTracker(detector=_StubDetector())
        tracker.acquired = True
        tracker.dialog_roi = (0, 0, 646, 432)
        tracker._scale = 1.0
        tracker.target_radius = 48.0
        tracker.position = np.array([300.0, 200.0], np.float32)
        tracker.box_size = np.array([124.8, 124.8], np.float32)
        tracker.mode = "TRACK"
        tracker._source_height = 432
        return tracker

    def test_track_branch_keeps_every_key(self):
        import numpy as np

        tracker = self._tracker()
        tracker._white_finished = True   # 走束解码分支，而不是白色质心分支
        solid = np.zeros((432, 646), np.float32)
        solid[180:220, 280:320] = 0.5
        residual = np.zeros((432, 646), np.float32)
        residual[180:220, 280:320] = 30
        dets = np.array([[280, 180, 320, 220, 0.9],
                         [420, 300, 460, 340, 0.8],
                         [100, 100, 140, 140, 0.7]], np.float32)
        tracker._associate(dets, np.array([2.0, 0.8, 1.0], np.float32), residual,
                           solid, 1 / 30, 1.5)
        keys = set(tracker.identity_diagnostics)
        self.assertTrue(LEGACY_IDENTITY_KEYS <= keys, LEGACY_IDENTITY_KEYS - keys)
        self.assertEqual(tracker.identity_diagnostics["inference"]["mode"], MODE_COMBO)

    def test_countdown_branch_also_records_inference(self):
        import numpy as np

        tracker = self._tracker()
        tracker._white_finished = False
        solid = np.zeros((432, 646), np.float32)
        solid[180:220, 280:320] = 0.5
        dets = np.array([[280, 180, 320, 220, 0.9]], np.float32)
        tracker._associate(dets, None, None, solid, 1 / 30, 1.5)
        self.assertIn("center_probe", tracker.identity_diagnostics)
        self.assertEqual(tracker.identity_diagnostics["inference"]["mode"], MODE_COMBO)


if __name__ == "__main__":
    unittest.main()
