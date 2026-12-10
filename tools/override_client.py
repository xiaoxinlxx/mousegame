"""`127.0.0.1:24910` NDJSON 接管客户端（双机模式）。

对端是 maple 的 ``override_server.py``：TCP + ``TCP_NODELAY``，每行一条 JSON。
本客户端只做三件事——按 ``op`` 协议发消息、续租看门狗、保证归还控制权。

协议（严格使用 ``op`` 字段）::

    {"op": "start",        "ttl_ms": 2000, "release_all": true, "game_type": ..., "phase": ...}
    {"op": "heartbeat",    "ttl_ms": 2000}
    {"op": "move_rel",     "dx": 12, "dy": -3}
    {"op": "mouse_button", "button": "left", "down": true}
    {"op": "click",        "button": "left"}
    {"op": "end"}

三条不能违反的约束：

1. **不粘键**：``mouse_button(down=True)`` 之后必须有对应的 ``up``；
   ``close()`` / ``end()`` 会补发 ``up``（若仍按下）再发 ``end``。
2. **不死锁**：心跳线程是 daemon，任何发送失败都不会阻塞调用方超过 socket 超时；
   ``end()`` 幂等，重复调用安全。
3. **异常必归还**：``end()`` 挂在 ``atexit`` 与上下文管理器上，进程正常退出或
   控制器异常退出都会把控制权还给 maple。进程被强杀无法保证，对端 TTL 会兜底。
"""

from __future__ import annotations

import atexit
import json
import select
import socket
import threading
import time
import weakref

DEFAULT_HOST = "127.0.0.1"
DEFAULT_PORT = 24910
DEFAULT_TTL_MS = 2000
DEFAULT_HEARTBEAT_MS = 500

_BUTTONS = ("left", "right", "middle")


class OverrideError(RuntimeError):
    """接管通道异常基类。"""


class OverrideConnectError(OverrideError):
    """连接/重连失败。"""


class OverrideDisconnected(OverrideError):
    """发送时发现对端已断开。"""


_ACTIVE_CLIENTS: "weakref.WeakSet[OverrideClient]" = weakref.WeakSet()


@atexit.register
def _cleanup_all_clients() -> None:
    """进程退出兜底：给所有仍存活的客户端补一次 end。"""
    for client in list(_ACTIVE_CLIENTS):
        try:
            client.close(reason="process_exit")
        except Exception:
            pass


class OverrideClient:
    """线程安全的 NDJSON 接管客户端。"""

    def __init__(
        self,
        host: str = DEFAULT_HOST,
        port: int = DEFAULT_PORT,
        ttl_ms: int = DEFAULT_TTL_MS,
        heartbeat_ms: int = DEFAULT_HEARTBEAT_MS,
        connect_timeout: float = 1.0,
        send_timeout: float = 1.0,
        auto_reconnect: bool = True,
        history_size: int = 256,
        noreply: bool = False,
    ) -> None:
        self.host = str(host)
        self.port = int(port)
        self.ttl_ms = max(100, int(ttl_ms))
        self.heartbeat_ms = max(50, int(heartbeat_ms))
        self.connect_timeout = float(connect_timeout)
        self.send_timeout = float(send_timeout)
        self.auto_reconnect = bool(auto_reconnect)
        self.history_size = max(16, int(history_size))
        self.noreply = bool(noreply)

        self._sock: socket.socket | None = None
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._active = False
        self._ended = False
        self._button_down: str | None = None
        self._game_type: str | None = None
        self._phase: str | None = None

        self.counters = {
            "start": 0,
            "heartbeat": 0,
            "move_rel": 0,
            "mouse_button": 0,
            "click": 0,
            "key_tap": 0,
            "end": 0,
            "errors": 0,
            "reconnects": 0,
        }
        self.sent_ops: list[dict] = []
        _ACTIVE_CLIENTS.add(self)

    # ------------------------------------------------------------------ 连接
    @property
    def connected(self) -> bool:
        with self._lock:
            return self._sock is not None

    @property
    def active(self) -> bool:
        """是否处于接管期（start 已发、end 未发）。"""
        with self._lock:
            return self._active

    def connect(self) -> bool:
        with self._lock:
            return self._connect_locked()

    def _connect_locked(self) -> bool:
        self._drop_socket_locked()
        try:
            sock = socket.create_connection(
                (self.host, self.port), timeout=self.connect_timeout
            )
        except OSError as exc:
            self.counters["errors"] += 1
            raise OverrideConnectError(
                f"无法连接接管通道 {self.host}:{self.port}：{exc}"
            ) from exc
        try:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.settimeout(self.send_timeout)
        except OSError:
            pass
        self._sock = sock
        return True

    def _drop_socket_locked(self) -> None:
        sock, self._sock = self._sock, None
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass

    # ------------------------------------------------------------------ 发送
    @staticmethod
    def _encode(payload: dict) -> bytes:
        return (json.dumps(payload, ensure_ascii=False, separators=(",", ":")) + "\n").encode("utf-8")

    def _record(self, payload: dict) -> None:
        self.sent_ops.append(dict(payload))
        if len(self.sent_ops) > self.history_size:
            del self.sent_ops[: len(self.sent_ops) - self.history_size]

    def _drain_replies_locked(self) -> None:
        """非阻塞抽干对端 NDJSON 回包，防止高频 move_rel 写满 TCP 接收缓冲导致服务端 sendall 阻塞。"""
        sock = self._sock
        if sock is None:
            return
        try:
            for _ in range(16):
                rlist, _, _ = select.select([sock], [], [], 0.0)
                if not rlist:
                    break
                chunk = sock.recv(4096)
                if not chunk:
                    raise OverrideDisconnected("对端已关闭接管通道")
        except OverrideDisconnected:
            raise
        except OSError:
            pass

    def _write_locked(self, payload: dict) -> None:
        if self._sock is None:
            raise OverrideDisconnected("接管通道未连接")
        self._drain_replies_locked()
        wire = payload
        if self.noreply and "noreply" not in payload:
            wire = dict(payload)
            wire["noreply"] = True
        data = self._encode(wire)
        try:
            self._sock.sendall(data)
        except OSError as exc:
            raise OverrideDisconnected(f"发送失败：{exc}") from exc
        self._record(payload)

    def _send(self, payload: dict) -> None:
        """发送一条消息；断线时按需重连一次并补发 start。"""
        with self._lock:
            if self._sock is None:
                self._connect_locked()
                if self._active and payload.get("op") != "start":
                    # 接管期内重连：对端看门狗已经失效，必须先重新 start 再发本条
                    self._write_locked(self._start_payload())
                    self.counters["reconnects"] += 1
            try:
                self._write_locked(payload)
                return
            except OverrideDisconnected:
                self.counters["errors"] += 1
                self._drop_socket_locked()
                if not self.auto_reconnect:
                    raise
                self._connect_locked()
                self.counters["reconnects"] += 1
                if self._active and payload.get("op") != "start":
                    self._write_locked(self._start_payload())
                self._write_locked(payload)

    # ------------------------------------------------------------------ 协议
    def _start_payload(self) -> dict:
        payload: dict = {
            "op": "start",
            "ttl_ms": self.ttl_ms,
            "release_all": True,
        }
        if self._game_type is not None:
            payload["game_type"] = self._game_type
        if self._phase is not None:
            payload["phase"] = self._phase
        return payload

    def start(
        self,
        game_type: str | None = None,
        phase: str | None = None,
        ttl_ms: int | None = None,
        release_all: bool = True,
    ) -> dict:
        """进入接管：发 start 并启动心跳。返回实际发出的 payload。"""
        with self._lock:
            if ttl_ms is not None:
                self.ttl_ms = max(100, int(ttl_ms))
            self._game_type = game_type
            self._phase = phase
            payload = self._start_payload()
            payload["release_all"] = bool(release_all)
            self._active = True
            self._ended = False
            self._send(payload)
            self.counters["start"] += 1
            self._ensure_heartbeat_locked()
            return payload

    def heartbeat(self, **extra) -> dict:
        with self._lock:
            payload = {"op": "heartbeat", "ttl_ms": self.ttl_ms}
            payload.update({k: v for k, v in extra.items() if v is not None})
            self._send(payload)
            self.counters["heartbeat"] += 1
            return payload

    def move_rel(self, dx: float, dy: float) -> dict:
        """发相对位移。坐标规整为整数（协议要求）；(0,0) 不发，返回 payload 但计数 +0。"""
        ix, iy = int(round(dx)), int(round(dy))
        if ix == 0 and iy == 0:
            return {"op": "move_rel", "dx": 0, "dy": 0, "skipped": True}
        payload = {"op": "move_rel", "dx": ix, "dy": iy}
        self._send(payload)
        self.counters["move_rel"] += 1
        return payload

    def mouse_button(self, button: str = "left", down: bool = True) -> dict:
        if button not in _BUTTONS:
            raise ValueError(f"不支持的按键：{button}")
        payload = {"op": "mouse_button", "button": button, "down": bool(down)}
        self._send(payload)
        self.counters["mouse_button"] += 1
        with self._lock:
            self._button_down = button if down else (None if self._button_down == button else self._button_down)
        return payload

    def click(self, button: str = "left") -> dict:
        if button not in _BUTTONS:
            raise ValueError(f"不支持的按键：{button}")
        payload = {"op": "click", "button": button}
        self._send(payload)
        self.counters["click"] += 1
        return payload

    def key_tap(self, key: str = "esc", *, hold_ms: int = 75) -> dict:
        """通过双机接管通道发送一次硬件键盘点按（如测谎结算弹窗按 ESC 关闭）。"""
        k = str(key or "").strip().lower()
        if not k or len(k) > 16 or not all(ch.isalnum() or ch == "_" for ch in k):
            raise ValueError(f"不支持的按键：{key!r}")
        hms = max(20, min(500, int(round(hold_ms))))
        payload = {"op": "key_tap", "key": k, "hold_ms": hms}
        self._send(payload)
        self.counters["key_tap"] += 1
        return payload

    def end(self, reason: str | None = None) -> bool:
        """归还控制权。幂等；若仍按住则先补 up。"""
        with self._lock:
            self._stop.set()
            if self._ended:
                return False
            self._active = False
            if self._sock is not None:
                try:
                    if self._button_down is not None:
                        self._write_locked(
                            {"op": "mouse_button", "button": self._button_down, "down": False}
                        )
                        self._button_down = None
                    payload: dict = {"op": "end"}
                    if reason:
                        payload["reason"] = str(reason)
                    self._write_locked(payload)
                    self.counters["end"] += 1
                except (OverrideDisconnected, OverrideConnectError, OSError):
                    self.counters["errors"] += 1
            self._ended = True
            return True

    def close(self, reason: str | None = None) -> None:
        """结束接管并断开连接（幂等）。"""
        try:
            self.end(reason=reason)
        finally:
            with self._lock:
                self._stop.set()
                self._drop_socket_locked()

    # ------------------------------------------------------------------ 心跳
    def _ensure_heartbeat_locked(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(
            target=self._heartbeat_loop, daemon=True, name="OverrideHeartbeat"
        )
        self._thread.start()

    def _heartbeat_loop(self) -> None:
        interval = self.heartbeat_ms / 1000.0
        while not self._stop.wait(interval):
            with self._lock:
                if not self._active or self._sock is None:
                    continue
            try:
                self.heartbeat()
            except (OverrideError, OSError):
                # 失败不在这里重试：下一次显式发送会走 _send 的重连逻辑。
                pass

    # ------------------------------------------------------------------ 杂项
    def stats(self) -> dict:
        with self._lock:
            return {
                "host": self.host,
                "port": self.port,
                "connected": self._sock is not None,
                "active": self._active,
                "button_down": self._button_down,
                "ttl_ms": self.ttl_ms,
                "heartbeat_ms": self.heartbeat_ms,
                **self.counters,
            }

    def __enter__(self) -> "OverrideClient":
        self.connect()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.close(reason="context_exit")

    def __del__(self) -> None:  # pragma: no cover - 仅兜底
        try:
            self.close(reason="gc")
        except Exception:
            pass


def wait_for_server(host: str, port: int, timeout: float = 2.0, interval: float = 0.05) -> bool:
    """等待对端端口可连（启动期用）。返回是否在超时前连上。"""
    deadline = time.perf_counter() + max(0.0, timeout)
    while True:
        try:
            with socket.create_connection((host, port), timeout=min(0.3, timeout or 0.3)):
                return True
        except OSError:
            if time.perf_counter() >= deadline:
                return False
            time.sleep(interval)
