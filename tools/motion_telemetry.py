# -*- coding: utf-8 -*-
"""全链路埋点与会话记录（跟随效率优化 阶段 A/B）。

只记录时间戳、坐标与配置快照，**不改变任何识别、轨迹或鼠标行为**。

调用时序：
- 识别线程：`begin_frame(capture_ts)` → `mark_infer_done()` →
  （`MouseFollower.update_position` 内部）`mark_target_submitted(...)` → `close_frame()`
- 鼠标工作线程：每次真实写指针后调用 `note_cursor_write(...)`

输出：每帧一行 JSONL（增量写 + 定期 flush + 进程退出兜底 flush）。

字段口径（与 UnifiedMonitor 的 elapsed_capture_to_result_ms 对齐）：
- `capture_to_result_ms`：本帧采集可用 → 目标提交给鼠标工作线程。
- `submit_to_cursor_ms`：目标提交 → 其后第一次真实写指针（含运动线程排队与 Win32 调用）。
- `last_cursor_write_offset_ms`：最近一次写指针相对本帧采集时刻的毫秒偏移，
  可能为负（表示该次写入发生在本帧采集之前，属正常的跨帧异步关系）。
- 识别链内部的 预处理/推理/tracker 拆分需要改动 tracker，本轮未做，见 STATUS 待确认项。

本模块不依赖 Win32，可在离线环境独立测试。
"""

from __future__ import annotations

import atexit
import json
import os
import threading
import time
from collections import deque

SCHEMA_VERSION = 4


def summarize(values) -> dict:
    """返回 n/mean/p50/p95/max；空序列返回 n=0 且其余为 None。"""
    data = sorted(float(v) for v in values if v is not None)
    if not data:
        return {"n": 0, "mean": None, "p50": None, "p95": None, "max": None}

    def _pct(q: float) -> float:
        pos = (len(data) - 1) * q
        low = int(pos)
        high = min(low + 1, len(data) - 1)
        frac = pos - low
        return data[low] + (data[high] - data[low]) * frac

    return {
        "n": len(data),
        "mean": round(sum(data) / len(data), 3),
        "p50": round(_pct(0.50), 3),
        "p95": round(_pct(0.95), 3),
        "max": round(data[-1], 3),
    }


class MotionTelemetry:
    """线程安全的逐帧链路时间戳记录器。"""

    def __init__(self, enabled: bool = True, history: int = 600) -> None:
        self.enabled = bool(enabled)
        self._lock = threading.Lock()
        self._history = deque(maxlen=max(16, int(history)))
        self._current: dict | None = None
        self._last_cursor: dict | None = None
        self._last_submit_ts: float | None = None
        self._submit_to_cursor = deque(maxlen=600)
        self.frame_count = 0

    def set_enabled(self, enabled: bool) -> None:
        with self._lock:
            self.enabled = bool(enabled)
            if not self.enabled:
                self._current = None

    # ---- 识别线程 ----------------------------------------------------
    def begin_frame(self, capture_ts: float | None = None) -> None:
        if not self.enabled:
            return
        ts = time.perf_counter() if capture_ts is None else float(capture_ts)
        with self._lock:
            self._current = {
                "capture_ts": ts,
                "infer_done_ts": None,
                "target_submit_ts": None,
                "target_point": None,
                "motion_backend": None,
                "motion_params": {},
            }

    def mark_infer_done(self, ts: float | None = None) -> None:
        if not self.enabled:
            return
        with self._lock:
            if self._current is not None:
                self._current["infer_done_ts"] = time.perf_counter() if ts is None else float(ts)

    def mark_target_submitted(self, target, backend: str, params: dict | None = None,
                              ts: float | None = None) -> None:
        """由 MouseFollower 在目标真正放入 pending_target 后调用。

        `params` 按「值快照」存：浅拷贝不够——`pause` 是嵌套 dict，若与调用方
        共享，后续再改参数会把已经落盘的帧一起改掉。这里只多复制一层，成本
        ~0.3 µs（每帧一次），换来「日志里的配置就是当帧真实生效的配置」。
        """
        if not self.enabled:
            return
        now = time.perf_counter() if ts is None else float(ts)
        snapshot = dict(params or {})
        nested = snapshot.get("pause")
        if isinstance(nested, dict):
            snapshot["pause"] = dict(nested)
        with self._lock:
            self._last_submit_ts = now
            if self._current is not None:
                self._current["target_submit_ts"] = now
                self._current["target_point"] = [float(target[0]), float(target[1])] if target else None
                self._current["motion_backend"] = str(backend)
                self._current["motion_params"] = snapshot

    # ---- 鼠标工作线程 ------------------------------------------------
    def note_cursor_write(self, point, backend: str, ts: float | None = None) -> None:
        if not self.enabled:
            return
        now = time.perf_counter() if ts is None else float(ts)
        with self._lock:
            self._last_cursor = {"ts": now, "point": [int(point[0]), int(point[1])], "backend": str(backend)}
            if self._last_submit_ts is not None and now >= self._last_submit_ts:
                self._submit_to_cursor.append((now - self._last_submit_ts) * 1000.0)

    def last_cursor(self) -> dict | None:
        with self._lock:
            return dict(self._last_cursor) if self._last_cursor else None

    # ---- 帧收尾 ------------------------------------------------------
    def close_frame(self) -> dict | None:
        """生成该帧的链路记录；未调用 begin_frame 或未启用时返回 None。"""
        if not self.enabled:
            return None
        with self._lock:
            cur = self._current
            if cur is None:
                return None
            self._current = None
            capture = cur["capture_ts"]
            now = time.perf_counter()
            infer_done = cur["infer_done_ts"]
            submit = cur["target_submit_ts"]
            cursor = self._last_cursor
            record = {
                "capture_ts": round(capture, 6),
                "infer_ms": round((infer_done - capture) * 1000.0, 3) if infer_done else None,
                "capture_to_result_ms": round((submit - capture) * 1000.0, 3) if submit else None,
                "target_submit_ts": round(submit, 6) if submit else None,
                "target_point": cur["target_point"],
                "motion_backend": cur["motion_backend"],
                "motion_params": cur["motion_params"],
                "cursor_point": list(cursor["point"]) if cursor else None,
                "cursor_backend": cursor["backend"] if cursor else None,
                "last_cursor_write_offset_ms": round((cursor["ts"] - capture) * 1000.0, 3) if cursor else None,
                "cursor_age_ms": round((now - cursor["ts"]) * 1000.0, 3) if cursor else None,
            }
            self._history.append(record)
            self.frame_count += 1
            return record

    def recent_summary(self) -> dict:
        """供 /api/status 展示：近期 capture→result 与 submit→cursor 分布。"""
        with self._lock:
            frames = list(self._history)
            submit_to_cursor = list(self._submit_to_cursor)
        return {
            "schema_version": SCHEMA_VERSION,
            "frames_recorded": self.frame_count,
            "capture_to_result_ms": summarize(f["capture_to_result_ms"] for f in frames),
            "infer_ms": summarize(f["infer_ms"] for f in frames),
            "submit_to_cursor_ms": summarize(submit_to_cursor),
        }


class SessionJSONLWriter:
    """会话 JSONL 增量写盘器：定期 flush，进程退出时兜底 flush。"""

    def __init__(self, directory: str, prefix: str = "motion_session",
                 flush_every: int = 30, flush_interval: float = 0.5) -> None:
        os.makedirs(directory, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.path = os.path.join(directory, f"{prefix}_{stamp}_{os.getpid()}.jsonl")
        self._lock = threading.Lock()
        self._fh = open(self.path, "a", encoding="utf-8")
        self._flush_every = max(1, int(flush_every))
        self._flush_interval = float(flush_interval)
        self._pending = 0
        self._last_flush = time.perf_counter()
        self._closed = False
        atexit.register(self.close)

    def write(self, record: dict) -> None:
        line = json.dumps(record, ensure_ascii=False)
        with self._lock:
            if self._closed:
                return
            self._fh.write(line + "\n")
            self._pending += 1
            now = time.perf_counter()
            if self._pending >= self._flush_every or (now - self._last_flush) >= self._flush_interval:
                self._fh.flush()
                self._pending = 0
                self._last_flush = now

    def flush(self) -> None:
        with self._lock:
            if not self._closed:
                self._fh.flush()
                self._pending = 0
                self._last_flush = time.perf_counter()

    def close(self) -> None:
        with self._lock:
            if self._closed:
                return
            try:
                self._fh.flush()
                self._fh.close()
            except Exception:
                pass
            self._closed = True
