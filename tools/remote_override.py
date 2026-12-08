"""双机模式的远程视觉闭环控制器。

链路：共享内存取帧 → 视觉找光标 → 相对位移闭环 → 视觉复核 → 点击。
全程只用 ``move_rel`` / ``mouse_button`` 走接管通道，**不调用任何本地 Win32
鼠标合成 API，也不抓本地窗口**。

三个设计要点：

1. **光标位置只能靠看**。远端光标不在本机坐标系里，``GetCursorPos`` 毫无意义，
   所以用「游戏指针模板匹配」定位；模板缺失或多候选时发一次 ``move_rel(24, 18)``，
   用前后两帧的帧差找「动了的那个小块」——动画干扰用「位移范围 + 面积/形状」
   两道约束排掉。
2. **闭环而不是开环**。每发一步相对位移，都等一帧新画面重新测光标位置再算下一步，
   所以远端指针加速、丢步、限幅都能被自动吸收。步长按阻尼系数 0.65~0.8 收缩、
   单步封顶 80 px，天然形成「先快后慢」。
3. **拟人在法线方向**。中远距离沿法线叠一点正态抖动（临近目标按距离衰减到 0），
   避免机械直线；点击前对目标叠 ±3~5 px 截断高斯偏移，按下后随机驻留 60~120 ms。
"""

from __future__ import annotations

import math
import random
import threading
import time
from dataclasses import dataclass, field

import cv2
import numpy as np

# ---- 可调默认值（都能被配置覆盖）----
DEFAULT_LOCATE_CONF = 0.85
DEFAULT_DAMPING = 0.72
DEFAULT_MAX_STEP_PX = 80.0
DEFAULT_SETTLE_PX = 3.0
DEFAULT_MAX_ITERS = 24
DEFAULT_JITTER_PX = 2.2
DEFAULT_JITTER_MIN_DIST = 24.0
DEFAULT_JITTER_FULL_DIST = 160.0
DEFAULT_ROI_PAD_PX = 96
DEFAULT_CLICK_OFFSET_MAX = 4.0
DEFAULT_DWELL_MS = (60.0, 120.0)
DEFAULT_PROBE_STEP = (24, 18)
DEFAULT_MOTION_MIN_AREA = 6
DEFAULT_MOTION_MAX_AREA_RATIO = 0.05
DEFAULT_FRAME_TIMEOUT_S = 0.08


@dataclass
class LocateResult:
    """一次光标定位的结果。"""

    x: float
    y: float
    score: float = 0.0
    method: str = "none"  # template / template-roi / motion / none
    candidates: int = 1

    @property
    def ok(self) -> bool:
        return self.method != "none"


@dataclass
class MoveStats:
    """一次 move_to 的过程记录（用于日志与测试）。"""

    iters: int = 0
    sent: list[tuple[int, int]] = field(default_factory=list)
    err_start: float = 0.0
    err_end: float = 0.0
    converged: bool = False
    locate_failures: int = 0


class RemoteOverrideController:
    """远程接管控制器：定位、闭环移动、拟人点击。

    ``frame_provider`` 需提供 ``wait_new_frame(last_id, timeout) -> (frame, minimized, id)``，
    与 ``ThreadedWindowCapture`` / ``LocalKVMSharedFrameSource`` 接口一致。
    """

    def __init__(
        self,
        client,
        frame_provider,
        template: np.ndarray | None = None,
        *,
        locate_conf: float = DEFAULT_LOCATE_CONF,
        damping: float = DEFAULT_DAMPING,
        max_step_px: float = DEFAULT_MAX_STEP_PX,
        settle_px: float = DEFAULT_SETTLE_PX,
        max_iters: int = DEFAULT_MAX_ITERS,
        jitter_px: float = DEFAULT_JITTER_PX,
        jitter_min_dist: float = DEFAULT_JITTER_MIN_DIST,
        jitter_full_dist: float = DEFAULT_JITTER_FULL_DIST,
        roi_pad_px: int = DEFAULT_ROI_PAD_PX,
        click_offset_max: float = DEFAULT_CLICK_OFFSET_MAX,
        dwell_ms: tuple[float, float] = DEFAULT_DWELL_MS,
        probe_step: tuple[int, int] = DEFAULT_PROBE_STEP,
        frame_timeout: float = DEFAULT_FRAME_TIMEOUT_S,
        rng: random.Random | None = None,
        clock=time.perf_counter,
        sleeper=time.sleep,
    ) -> None:
        self.client = client
        self.frame_provider = frame_provider
        self.template = template
        self.locate_conf = float(locate_conf)
        self.damping = min(0.95, max(0.1, float(damping)))
        self.max_step_px = float(max_step_px)
        self.settle_px = float(settle_px)
        self.max_iters = max(1, int(max_iters))
        self.jitter_px = float(jitter_px)
        self.jitter_min_dist = float(jitter_min_dist)
        self.jitter_full_dist = float(max(jitter_full_dist, jitter_min_dist + 1.0))
        self.roi_pad_px = int(roi_pad_px)
        self.click_offset_max = float(click_offset_max)
        self.dwell_ms = (float(dwell_ms[0]), float(dwell_ms[1]))
        self.probe_step = (int(probe_step[0]), int(probe_step[1]))
        self.frame_timeout = float(frame_timeout)
        self.rng = rng or random.Random()
        self._clock = clock
        self._sleep = sleeper

        self._last_frame_id = -1
        self._last_frame: np.ndarray | None = None
        self._frame_lock = threading.Lock()

        self.cursor: tuple[float, float] | None = None
        self.stats = {
            "locate_ok": 0,
            "locate_fail": 0,
            "locate_template": 0,
            "locate_motion": 0,
            "moves": 0,
            "clicks": 0,
            "settle_fail": 0,
            "frames_waited": 0,
            "last_err": None,
        }

        # 跟随线程
        self._lock = threading.RLock()
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._active = False
        self._target: tuple[float, float] | None = None
        self._target_seq = 0
        self._want_click = False
        self._clicked_seq = -1
        self._last_move: MoveStats | None = None

    # ------------------------------------------------------------------ 帧
    def _wait_frame(self, timeout: float | None = None):
        """等一帧新画面；超时返回当前最新帧（可能为 None）。"""
        timeout = self.frame_timeout if timeout is None else timeout
        try:
            frame, _minimized, fid = self.frame_provider.wait_new_frame(
                self._last_frame_id, timeout=timeout
            )
        except Exception:
            return self._last_frame
        if frame is not None:
            with self._frame_lock:
                self._last_frame = frame
                self._last_frame_id = fid
            self.stats["frames_waited"] += 1
        return frame if frame is not None else self._last_frame

    def _current_frame(self):
        with self._frame_lock:
            return self._last_frame

    # ------------------------------------------------------------------ 定位
    @staticmethod
    def _clamp_roi(roi, shape):
        h, w = shape[:2]
        x0, y0, x1, y1 = roi
        x0 = max(0, min(int(x0), w - 1))
        y0 = max(0, min(int(y0), h - 1))
        x1 = max(x0 + 1, min(int(x1), w))
        y1 = max(y0 + 1, min(int(y1), h))
        return x0, y0, x1, y1

    def match_template_peaks(
        self, frame, template=None, roi=None, threshold: float | None = None, max_peaks: int = 4
    ):
        """返回按置信度降序的 ``[(score, cx, cy), ...]``。"""
        tpl = template if template is not None else self.template
        if tpl is None or frame is None:
            return []
        threshold = self.locate_conf if threshold is None else float(threshold)
        th, tw = tpl.shape[:2]
        if th <= 0 or tw <= 0 or frame.shape[0] < th or frame.shape[1] < tw:
            return []

        if roi is not None:
            x0, y0, x1, y1 = self._clamp_roi(roi, frame.shape)
            if (x1 - x0) < tw or (y1 - y0) < th:
                return []
            sub = frame[y0:y1, x0:x1]
            ox, oy = x0, y0
        else:
            sub = frame
            ox = oy = 0

        if sub.dtype != tpl.dtype:
            sub = sub.astype(tpl.dtype)
        try:
            res = cv2.matchTemplate(sub, tpl, cv2.TM_CCOEFF_NORMED)
        except cv2.error:
            return []

        peaks: list[tuple[float, float, float]] = []
        work = res.copy()
        for _ in range(max(1, int(max_peaks))):
            _minv, maxv, _minl, maxl = cv2.minMaxLoc(work)
            if not np.isfinite(maxv) or maxv < threshold:
                break
            cx = maxl[0] + ox + tw / 2.0
            cy = maxl[1] + oy + th / 2.0
            peaks.append((float(maxv), float(cx), float(cy)))
            # 抑制邻域，避免同一目标被重复计数
            sx0 = max(0, maxl[0] - tw // 2)
            sy0 = max(0, maxl[1] - th // 2)
            sx1 = min(work.shape[1], maxl[0] + tw // 2 + 1)
            sy1 = min(work.shape[0], maxl[1] + th // 2 + 1)
            work[sy0:sy1, sx0:sx1] = -1.0
        return peaks

    @staticmethod
    def _is_ambiguous(peaks) -> bool:
        """次峰与首峰接近且相距够远 ⇒ 多候选，不能只信模板。"""
        if len(peaks) < 2:
            return False
        (s0, x0, y0), (s1, x1, y1) = peaks[0], peaks[1]
        if s1 < 0.92 * s0:
            return False
        return math.hypot(x1 - x0, y1 - y0) > 8.0

    def locate_by_motion(
        self,
        before: np.ndarray,
        after: np.ndarray,
        hint: tuple[float, float] | None = None,
        expected_shift: tuple[float, float] | None = None,
        max_shift: float = 64.0,
    ) -> LocateResult:
        """微动帧差定位：找「动了的那个小块」的质心。

        这里有个必须处理的陷阱：光标从 A 移到 B 之后，帧差会出现**两团**——
        A 处「消失了」、B 处「出现了」。取两团的总质心会落在中间（实测偏移
        约位移的一半），所以必须二选一：

        - 已知 ``hint``（微动前位置）时，用 ``hint + expected_shift`` 当先验，
          取距离最近且不超过 ``max_shift`` 的那团；
        - 首帧没有 ``hint`` 时，用「沿位移方向投影最大」的那团——新位置一定
          在旧位置的位移方向上。

        另外用「面积接近模板」「宽高比接近 1」排除界面动画与细长条。
        """
        if before is None or after is None:
            return LocateResult(0, 0, 0.0, "none")
        if before.shape != after.shape:
            return LocateResult(0, 0, 0.0, "none")

        g0 = cv2.cvtColor(before, cv2.COLOR_BGR2GRAY) if before.ndim == 3 else before
        g1 = cv2.cvtColor(after, cv2.COLOR_BGR2GRAY) if after.ndim == 3 else after
        diff = cv2.absdiff(g1, g0)
        _t, mask = cv2.threshold(diff, 25, 255, cv2.THRESH_BINARY)
        kernel = np.ones((3, 3), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=1)

        count, _labels, comp_stats, centroids = cv2.connectedComponentsWithStats(mask, 8)
        if count <= 1:
            return LocateResult(0, 0, 0.0, "none")

        h, w = g0.shape[:2]
        max_area = DEFAULT_MOTION_MAX_AREA_RATIO * h * w
        tpl_area = (
            float(self.template.shape[0] * self.template.shape[1])
            if self.template is not None
            else 0.0
        )

        candidates: list[tuple[float, float, float]] = []  # (cx, cy, area)
        for idx in range(1, count):
            area = float(comp_stats[idx, cv2.CC_STAT_AREA])
            if area < DEFAULT_MOTION_MIN_AREA or area > max_area:
                continue
            bw = float(comp_stats[idx, cv2.CC_STAT_WIDTH])
            bh = float(comp_stats[idx, cv2.CC_STAT_HEIGHT])
            if bw <= 0 or bh <= 0:
                continue
            if max(bw, bh) / min(bw, bh) > 4.0:  # 细长条多为界面边缘/动画扫过
                continue
            candidates.append((float(centroids[idx][0]), float(centroids[idx][1]), area))
        if not candidates:
            return LocateResult(0, 0, 0.0, "none")

        best = None
        if hint is not None:
            sx, sy = expected_shift or (0.0, 0.0)
            ex, ey = hint[0] + sx, hint[1] + sy
            # 取「离预期最近」的那团，而不是第一个落进范围的——旧位置也常落在范围内
            nearest = min(candidates, key=lambda c: math.hypot(c[0] - ex, c[1] - ey))
            if math.hypot(nearest[0] - ex, nearest[1] - ey) <= max_shift:
                best = nearest
        elif expected_shift and len(candidates) >= 2:
            dx, dy = float(expected_shift[0]), float(expected_shift[1])
            norm = math.hypot(dx, dy)
            if norm > 1e-6:
                # 投影到位移方向，取最靠前的那团（= 新位置）
                best = max(candidates, key=lambda c: (c[0] * dx + c[1] * dy) / norm)
        if best is None:
            if tpl_area > 0:
                best = min(candidates, key=lambda c: abs(c[2] - tpl_area))
            else:
                best = candidates[0]

        cx, cy, area = best
        score = 1.0
        if tpl_area > 0:
            score = max(0.0, 1.0 - abs(area - tpl_area) / tpl_area)
        return LocateResult(cx, cy, float(score), "motion")

    def locate_cursor(
        self,
        frame: np.ndarray | None = None,
        hint: tuple[float, float] | None = None,
        allow_probe: bool = True,
    ) -> LocateResult:
        """定位光标：先局部/全局模板匹配，失败或多候选再走微动帧差。"""
        frame = frame if frame is not None else self._wait_frame()
        if frame is None:
            self.stats["locate_fail"] += 1
            return LocateResult(0, 0, 0.0, "none")

        peaks: list = []
        if self.template is not None:
            if hint is not None:
                pad = self.roi_pad_px
                roi = (hint[0] - pad, hint[1] - pad, hint[0] + pad, hint[1] + pad)
                peaks = self.match_template_peaks(frame, roi=roi)
                if peaks and not self._is_ambiguous(peaks):
                    self.stats["locate_ok"] += 1
                    self.stats["locate_template"] += 1
                    s, x, y = peaks[0]
                    return LocateResult(x, y, s, "template-roi", len(peaks))
            peaks = self.match_template_peaks(frame)
            if peaks and not self._is_ambiguous(peaks):
                self.stats["locate_ok"] += 1
                self.stats["locate_template"] += 1
                s, x, y = peaks[0]
                return LocateResult(x, y, s, "template", len(peaks))

        if not allow_probe:
            self.stats["locate_fail"] += 1
            return LocateResult(0, 0, 0.0, "none")

        # ---- 微动帧差兜底 ----
        before = frame
        dx, dy = self.probe_step
        try:
            self.client.move_rel(dx, dy)
        except Exception:
            self.stats["locate_fail"] += 1
            return LocateResult(0, 0, 0.0, "none")

        after = None
        for _ in range(2):  # 等 1~2 帧刷新
            after = self._wait_frame(timeout=max(self.frame_timeout, 0.02))
            if after is not None and after is not before:
                break
        if after is None or after is before:
            self.stats["locate_fail"] += 1
            return LocateResult(0, 0, 0.0, "none")

        res = self.locate_by_motion(
            before, after, hint=hint, expected_shift=(dx, dy), max_shift=abs(dx) + abs(dy) + 32.0
        )
        if res.ok:
            self.stats["locate_ok"] += 1
            self.stats["locate_motion"] += 1
            return res
        self.stats["locate_fail"] += 1
        return LocateResult(0, 0, 0.0, "none")

    # ------------------------------------------------------------------ 移动
    def _normal_jitter(self, err: float) -> float:
        """法线方向的抖动幅度：中远距离最大，临近目标归零。"""
        if self.jitter_px <= 0 or err <= self.jitter_min_dist:
            return 0.0
        span = self.jitter_full_dist - self.jitter_min_dist
        ramp = min(1.0, (err - self.jitter_min_dist) / span)
        # 接近 settle 时再次衰减，避免在目标附近画圈
        return self.rng.gauss(0.0, self.jitter_px * ramp)

    def move_to(
        self,
        target_x: float,
        target_y: float,
        *,
        max_iters: int | None = None,
        start: tuple[float, float] | None = None,
    ) -> MoveStats:
        """闭环把光标移到目标点，返回过程统计（``converged`` 表示是否收敛）。"""
        max_iters = self.max_iters if max_iters is None else max(1, int(max_iters))
        stats = MoveStats()
        cur = start or self.cursor
        if cur is None:
            loc = self.locate_cursor()
            if not loc.ok:
                stats.converged = False
                return stats
            cur = (loc.x, loc.y)
        self.cursor = cur
        stats.err_start = math.hypot(target_x - cur[0], target_y - cur[1])

        for _ in range(max_iters):
            ex = target_x - cur[0]
            ey = target_y - cur[1]
            err = math.hypot(ex, ey)
            stats.iters += 1
            if err <= self.settle_px:
                stats.converged = True
                stats.err_end = err
                self.stats["last_err"] = err
                return stats
            if err <= 1e-6:
                stats.converged = True
                stats.err_end = 0.0
                return stats

            step = min(err * self.damping, self.max_step_px, err)
            ux, uy = ex / err, ey / err
            off = self._normal_jitter(err)
            dx = ux * step + (-uy) * off
            dy = uy * step + (ux) * off
            ix, iy = int(round(dx)), int(round(dy))
            if ix == 0 and iy == 0:
                # 亚像素误差：直接按方向补 1 px，否则永远收敛不了
                ix = 1 if ex > 0 else (-1 if ex < 0 else 0)
                iy = 1 if ey > 0 else (-1 if ey < 0 else 0)
            try:
                self.client.move_rel(ix, iy)
            except Exception:
                stats.converged = False
                stats.err_end = err
                return stats
            stats.sent.append((ix, iy))
            self.stats["moves"] += 1

            prev_fid = self._last_frame_id
            frame = self._wait_frame()
            if self._last_frame_id == prev_fid:
                # 帧还没刷新就用旧图算，会重复发同一步 → 过冲，所以再等一拍
                frame = self._wait_frame()
            loc = self.locate_cursor(frame, hint=(cur[0] + ix, cur[1] + iy), allow_probe=False)
            if not loc.ok:
                # 局部跟丢：全局模板重找，再不行才用微动
                loc = self.locate_cursor(frame, hint=None, allow_probe=False)
            if not loc.ok:
                loc = self.locate_cursor(frame, hint=(cur[0] + ix, cur[1] + iy), allow_probe=True)
            if not loc.ok:
                stats.locate_failures += 1
                stats.converged = False
                stats.err_end = err
                return stats
            cur = (loc.x, loc.y)
            self.cursor = cur

        stats.err_end = math.hypot(target_x - cur[0], target_y - cur[1])
        stats.converged = stats.err_end <= self.settle_px
        self.stats["last_err"] = stats.err_end
        if not stats.converged:
            self.stats["settle_fail"] += 1
        return stats

    # ------------------------------------------------------------------ 点击
    def _click_offset(self) -> tuple[float, float]:
        """±(3~5) px 的截断高斯偏移，保证仍在有效点击框内。"""
        limit = self.rng.uniform(3.0, max(3.0, self.click_offset_max))
        sigma = limit / 2.0

        def _one() -> float:
            return max(-limit, min(limit, self.rng.gauss(0.0, sigma)))

        return _one(), _one()

    def click_at(self, target_x: float, target_y: float, *, move: bool = True) -> bool:
        """在目标点附近点击：偏移 → 到位 → down → 随机驻留 → up。"""
        ox, oy = self._click_offset()
        tx, ty = target_x + ox, target_y + oy
        if move:
            stats = self.move_to(tx, ty)
            if not stats.converged:
                return False
        else:
            cur = self.cursor
            if cur is not None and math.hypot(tx - cur[0], ty - cur[1]) > self.settle_px * 2:
                return False
        try:
            self.client.mouse_button("left", True)
        except Exception:
            return False
        dwell = self.rng.uniform(self.dwell_ms[0], self.dwell_ms[1]) / 1000.0
        try:
            self._sleep(dwell)
        finally:
            try:
                self.client.mouse_button("left", False)
            except Exception:
                return False
        self.stats["clicks"] += 1
        return True

    # ------------------------------------------------------------------ 生命周期
    def start(self, game_type: str | None = None, phase: str | None = None) -> bool:
        """进入接管：发 start，定位首帧光标，启动跟随线程。"""
        self.client.start(game_type=game_type, phase=phase)
        loc = self.locate_cursor()
        self.cursor = (loc.x, loc.y) if loc.ok else None
        with self._lock:
            self._active = True
            self._stop.clear()
            if self._thread is None or not self._thread.is_alive():
                self._thread = threading.Thread(
                    target=self._worker, daemon=True, name="RemoteOverride"
                )
                self._thread.start()
        return loc.ok

    def end(self, reason: str | None = None) -> None:
        """结束接管：停跟随线程并归还控制权。幂等。"""
        with self._lock:
            self._active = False
            self._stop.set()
            self._wake.set()
            thread = self._thread
            self._thread = None
        if thread is not None and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=1.0)
        try:
            self.client.end(reason=reason)
        except Exception:
            pass

    @property
    def active(self) -> bool:
        with self._lock:
            return self._active

    # ------------------------------------------------------------------ 跟随线程
    def submit_target(self, x: float, y: float, *, click: bool = False) -> None:
        """提交最新目标（非阻塞）。工作线程总是处理「最新」目标，不排队。"""
        with self._lock:
            self._target = (float(x), float(y))
            self._target_seq += 1
            if click:
                self._want_click = True
                self._clicked_seq = -1
        self._wake.set()

    def _worker(self) -> None:
        while not self._stop.is_set():
            if not self._wake.wait(0.05):
                continue
            self._wake.clear()
            with self._lock:
                if not self._active:
                    continue
                target = self._target
                seq = self._target_seq
                want_click = self._want_click
                clicked = self._clicked_seq
            if target is None:
                continue
            stats = self.move_to(target[0], target[1])
            self._last_move = stats
            if stats.converged and want_click and clicked != seq:
                if self.click_at(target[0], target[1], move=False):
                    with self._lock:
                        self._clicked_seq = seq
                        self._want_click = False

    def status(self) -> dict:
        with self._lock:
            return {
                "active": self._active,
                "cursor": self.cursor,
                "target": self._target,
                "template": self.template is not None,
                "damping": self.damping,
                "max_step_px": self.max_step_px,
                "settle_px": self.settle_px,
                **self.stats,
            }

    def __enter__(self) -> "RemoteOverrideController":
        self.start()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.end(reason="context_exit")
