# -*- coding: utf-8 -*-
"""内置内存环形缓存录像器（Ring Buffer -> MP4）。

用途：
- 在采集/取帧主循环中维护固定时长窗口（默认 19 秒）的纯净画面环形队列；
- 仅在开启内置录像时启用缓存；关闭时清空队列，零额外内存占用；
- 测谎小游戏结束并延迟收尾（默认 0.45 秒）后，瞬时冻结当前缓存并交由后台线程异步编码为 `.mp4`；
- 按缓存帧实际时间跨度计算编码 FPS，保证回放倍速准确、不阻塞主识别与控鼠线程；
- 支持自动清理超出保留数量上限（默认保留最近 20 个）的历史录像。
"""

from __future__ import annotations

from collections import deque
from datetime import datetime
from pathlib import Path
import queue
import threading
import time
from typing import Callable

import cv2
import numpy as np

DEFAULT_BUFFER_SECONDS = 19.0
DEFAULT_POST_ROLL_S = 0.45
DEFAULT_MAX_KEEP = 20
DEFAULT_MAX_MEMORY_MB = 4096.0
DEFAULT_RECORDINGS_DIR = Path(__file__).resolve().parent.parent / "outputs" / "recordings"


def compute_effective_fps(
    timestamps: list[float],
    *,
    min_fps: float = 10.0,
    max_fps: float = 120.0,
    fallback_fps: float = 30.0,
) -> float:
    """根据缓存帧的真实时间跨度计算编码帧率，确保回放倍速准确。"""
    n = len(timestamps)
    if n < 2:
        return fallback_fps
    span = float(timestamps[-1]) - float(timestamps[0])
    if span <= 1e-3:
        return fallback_fps
    fps = (n - 1) / span
    return max(min_fps, min(max_fps, float(fps)))


def cleanup_old_recordings(output_dir: Path, max_keep: int) -> list[Path]:
    """按修改时间保留最近 `max_keep` 个 `.mp4` 文件，删除更早的文件（`max_keep <= 0` 不清理）。"""
    if max_keep <= 0 or not output_dir.is_dir():
        return []
    files = sorted(
        (p for p in output_dir.glob("*.mp4") if p.is_file()),
        key=lambda p: (p.stat().st_mtime, p.name),
        reverse=True,
    )
    removed: list[Path] = []
    for old in files[max_keep:]:
        try:
            old.unlink()
            removed.append(old)
        except OSError:
            pass
    return removed


class FrameRingBufferRecorder:
    """线程安全的非阻塞环形缓存录像器。"""

    def __init__(
        self,
        *,
        enabled: bool = True,
        buffer_seconds: float = DEFAULT_BUFFER_SECONDS,
        post_roll_s: float = DEFAULT_POST_ROLL_S,
        max_keep: int = DEFAULT_MAX_KEEP,
        max_memory_mb: float = DEFAULT_MAX_MEMORY_MB,
        output_dir: str | Path = DEFAULT_RECORDINGS_DIR,
        fourcc: str = "mp4v",
        clock: Callable[[], float] = time.perf_counter,
        on_saved: Callable[[Path, int, float], None] | None = None,
    ) -> None:
        self._lock = threading.RLock()
        self._enabled = bool(enabled)
        self._buffer_seconds = max(3.0, min(120.0, float(buffer_seconds)))
        self._post_roll_s = max(0.0, min(3.0, float(post_roll_s)))
        self._max_keep = max(0, int(max_keep))
        self._max_memory_bytes = max(64, int(float(max_memory_mb) * 1024 * 1024))
        self._output_dir = Path(output_dir)
        self._fourcc = str(fourcc or "mp4v")
        self._clock = clock
        self._on_saved = on_saved

        # deque 条目：(timestamp, frame_bgr, nbytes)
        self._frames: deque[tuple[float, np.ndarray, int]] = deque()
        self._total_bytes: int = 0

        # 非阻塞延迟收尾状态
        self._pending_flush_at: float | None = None
        self._pending_meta: dict = {}

        # 状态统计
        self._round_counter: int = 0
        self._last_saved_path: str | None = None
        self._last_saved_frames: int = 0
        self._last_saved_fps: float = 0.0
        self._last_save_duration_ms: float | None = None
        self._last_error: str | None = None
        self._saved_count: int = 0
        self._dropped_jobs: int = 0

        # 后台单写盘线程（队列最多积压 3 局，避免极端情况下内存暴涨）
        self._write_queue: queue.Queue[tuple[list[tuple[float, np.ndarray]], dict] | None] = queue.Queue(
            maxsize=3
        )
        self._stop_event = threading.Event()
        self._writer_thread: threading.Thread | None = None

    def _ensure_writer_locked(self) -> None:
        if self._writer_thread is None or not self._writer_thread.is_alive():
            self._stop_event.clear()
            self._writer_thread = threading.Thread(
                target=self._writer_loop, daemon=True, name="RingBufferVideoWriter"
            )
            self._writer_thread.start()

    def configure(
        self,
        *,
        enabled: bool | None = None,
        buffer_seconds: float | None = None,
        post_roll_s: float | None = None,
        max_keep: int | None = None,
    ) -> None:
        with self._lock:
            if enabled is not None:
                self._enabled = bool(enabled)
                if not self._enabled:
                    self._frames.clear()
                    self._total_bytes = 0
                    self._pending_flush_at = None
                    self._pending_meta = {}
            if buffer_seconds is not None:
                self._buffer_seconds = max(3.0, min(120.0, float(buffer_seconds)))
                self._evict_locked(self._frames[-1][0] if self._frames else self._clock())
            if post_roll_s is not None:
                self._post_roll_s = max(0.0, min(3.0, float(post_roll_s)))
            if max_keep is not None:
                self._max_keep = max(0, int(max_keep))

    def _evict_locked(self, now: float) -> None:
        cutoff = now - self._buffer_seconds
        while self._frames and self._frames[0][0] < cutoff:
            _, _, nb = self._frames.popleft()
            self._total_bytes = max(0, self._total_bytes - nb)
        while len(self._frames) > 1 and self._total_bytes > self._max_memory_bytes:
            _, _, nb = self._frames.popleft()
            self._total_bytes = max(0, self._total_bytes - nb)

    def push_frame(self, frame: np.ndarray | None, timestamp: float | None = None, *, copy: bool = False) -> None:
        """向环形缓存推入一帧纯净 BGR 画面；关闭时直接无开销返回。"""
        if frame is None:
            return
        ts = self._clock() if timestamp is None else float(timestamp)
        with self._lock:
            if not self._enabled:
                return
            arr = frame.copy() if copy else frame
            if arr.ndim == 2:
                arr = cv2.cvtColor(arr, cv2.COLOR_GRAY2BGR)
            elif arr.ndim == 3 and arr.shape[2] == 4:
                arr = np.ascontiguousarray(arr[:, :, :3])
            nb = int(arr.nbytes)
            self._frames.append((ts, arr, nb))
            self._total_bytes += nb
            self._evict_locked(ts)

    def schedule_save(
        self,
        now: float | None = None,
        *,
        round_idx: int | None = None,
        target_shape: str | None = None,
    ) -> bool:
        """在检测到测谎小游戏结束时预约延迟收尾存盘（非阻塞）。"""
        ts = self._clock() if now is None else float(now)
        with self._lock:
            if not self._enabled:
                return False
            self._round_counter += 1
            r_idx = int(round_idx) if round_idx is not None else self._round_counter
            self._pending_meta = {
                "round_idx": r_idx,
                "target_shape": str(target_shape or "").strip(),
                "wall_time": datetime.now().strftime("%Y%m%d_%H%M%S"),
            }
            if self._post_roll_s <= 1e-6:
                self._pending_flush_at = ts
                return self.poll_flush(now=ts)
            self._pending_flush_at = ts + self._post_roll_s
            return True

    def force_flush(self, now: float | None = None) -> bool:
        """立即结算已预约的那一局（服务关闭 / 进程退出时用），不等 `post_roll_s` 到期。

        正常路径靠主循环每帧 `poll_flush()` 到期触发；退出路径没有"下一帧"可等，
        所以这里把到期时间清零，复用同一段"快照 -> 投递后台线程"逻辑，不重复实现。
        """
        with self._lock:
            if self._pending_flush_at is None:
                return False
            self._pending_flush_at = 0.0
        return self.poll_flush(now=self._clock() if now is None else float(now))

    def cancel_pending(self) -> None:
        with self._lock:
            self._pending_flush_at = None
            self._pending_meta = {}

    def poll_flush(self, now: float | None = None) -> bool:
        """主循环每帧调用：若到达延迟收尾时间，则瞬时快照并投递后台写盘线程。"""
        ts = self._clock() if now is None else float(now)
        with self._lock:
            if not self._enabled or self._pending_flush_at is None:
                return False
            if ts < self._pending_flush_at:
                return False
            self._pending_flush_at = None
            meta = dict(self._pending_meta)
            self._pending_meta = {}
            if len(self._frames) < 2:
                self._last_error = "缓存有效帧不足（<2帧），跳过写盘"
                return False
            # 浅拷贝帧引用列表并清空缓冲，避免下一局重复录制同一段画面且不阻塞主循环
            snapshot = [(f_ts, f_arr) for (f_ts, f_arr, _nb) in self._frames]
            self._frames.clear()
            self._total_bytes = 0
            self._ensure_writer_locked()

        try:
            self._write_queue.put_nowait((snapshot, meta))
            return True
        except queue.Full:
            with self._lock:
                self._dropped_jobs += 1
                self._last_error = "后台编码队列已满，已丢弃一局录像快照"
            return False

    def _encode_snapshot(self, snapshot: list[tuple[float, np.ndarray]], meta: dict) -> Path | None:
        if len(snapshot) < 2:
            return None
        t0 = time.perf_counter()
        self._output_dir.mkdir(parents=True, exist_ok=True)
        timestamps = [item[0] for item in snapshot]
        fps = compute_effective_fps(timestamps)

        first = snapshot[0][1]
        h, w = int(first.shape[0]), int(first.shape[1])
        wall_tag = meta.get("wall_time") or datetime.now().strftime("%Y%m%d_%H%M%S")
        r_idx = meta.get("round_idx") or 1
        out_path = self._output_dir / f"replay_{wall_tag}_r{r_idx}.mp4"

        fourcc = cv2.VideoWriter_fourcc(*self._fourcc)
        writer = cv2.VideoWriter(str(out_path), fourcc, fps, (w, h))
        if not writer.isOpened():
            with self._lock:
                self._last_error = f"VideoWriter 打开失败: {out_path.name}"
            return None

        written = 0
        try:
            for _ts, frame in snapshot:
                if frame.shape[0] != h or frame.shape[1] != w:
                    frame = cv2.resize(frame, (w, h), interpolation=cv2.INTER_LINEAR)
                writer.write(frame)
                written += 1
        finally:
            writer.release()

        cleanup_old_recordings(self._output_dir, self._max_keep)
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        with self._lock:
            self._last_saved_path = str(out_path)
            self._last_saved_frames = written
            self._last_saved_fps = round(fps, 2)
            self._last_save_duration_ms = round(elapsed_ms, 1)
            self._last_error = None
            self._saved_count += 1
        if self._on_saved is not None:
            try:
                self._on_saved(out_path, written, fps)
            except Exception:
                pass
        print(
            f"[recorder] 已保存纯净录像 {out_path.name} ({written}帧 @ {fps:.1f}fps, 耗时 {elapsed_ms:.0f}ms)",
            flush=True,
        )
        return out_path

    def _writer_loop(self) -> None:
        while not self._stop_event.is_set():
            try:
                job = self._write_queue.get(timeout=0.2)
            except queue.Empty:
                continue
            if job is None:
                self._write_queue.task_done()
                break
            snapshot, meta = job
            try:
                self._encode_snapshot(snapshot, meta)
            except Exception as exc:
                with self._lock:
                    self._last_error = f"异步编码异常: {exc}"
            finally:
                self._write_queue.task_done()

    def clear(self) -> None:
        with self._lock:
            self._frames.clear()
            self._total_bytes = 0
            self._pending_flush_at = None
            self._pending_meta = {}

    def flush_and_wait(self, timeout: float = 10.0) -> bool:
        """测试或退出时等待后台写盘队列完成。"""
        with self._lock:
            th = self._writer_thread
        if th is None or not th.is_alive():
            return True
        deadline = time.perf_counter() + max(0.1, float(timeout))
        while self._write_queue.unfinished_tasks > 0 and time.perf_counter() < deadline:
            time.sleep(0.02)
        return self._write_queue.unfinished_tasks == 0

    def close(self, wait_timeout: float = 5.0) -> None:
        self.clear()
        with self._lock:
            th = self._writer_thread
            self._writer_thread = None
        if th is not None and th.is_alive():
            self._stop_event.set()
            try:
                self._write_queue.put_nowait(None)
            except queue.Full:
                pass
            th.join(timeout=wait_timeout)

    def status(self) -> dict:
        with self._lock:
            n = len(self._frames)
            span = (self._frames[-1][0] - self._frames[0][0]) if n >= 2 else 0.0
            return {
                "enabled": self._enabled,
                "buffer_seconds": round(self._buffer_seconds, 1),
                "post_roll_s": round(self._post_roll_s, 2),
                "max_keep": self._max_keep,
                "output_dir": str(self._output_dir),
                "buffered_frames": n,
                "buffered_span_s": round(span, 2),
                "buffered_mb": round(self._total_bytes / (1024.0 * 1024.0), 1),
                "pending_flush": self._pending_flush_at is not None,
                "saved_count": self._saved_count,
                "last_saved_path": self._last_saved_path,
                "last_saved_frames": self._last_saved_frames,
                "last_saved_fps": self._last_saved_fps,
                "last_save_duration_ms": self._last_save_duration_ms,
                "dropped_jobs": self._dropped_jobs,
                "last_error": self._last_error,
            }
