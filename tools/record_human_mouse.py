# -*- coding: utf-8 -*-
"""真人鼠标流录制：250 Hz 采 (t, x, y, ev)，供 `human_profile.py build` 学画像。

两个后端，自动选择：
- **pynput**（装了就用）—— 走 WH_MOUSE_LL 低级钩子，**每一次**鼠标移动都会回调，
  时间戳在回调里取 `perf_counter()`，能拿到 1000 Hz 鼠标的绝大多数事件。
- **ctypes 轮询**（零依赖兜底）—— 按 `--hz` 调 `GetCursorPos` + `GetAsyncKeyState`。
  轮询的固有问题：采样点被量化到轮询周期，快速甩鼠标时两个采样点之间可能跨过十几
  像素，**不会**产生中间点。对「菲茨定律 / 弧偏 / 速度占比」影响很小（这些量对
  采样间隔不敏感），但**过冲检测会偏保守**——真实的 3 ms 微过冲可能整个落在两个
  采样点之间。所以能用 pynput 就用。

三个容易踩的坑，已经在代码里处理：
1. **DPI 缩放**。不声明 DPI 感知时 `GetCursorPos` 返回的是被系统缩放过的虚拟坐标，
   在 125%/150% 缩放的屏幕上会和游戏内的物理像素差一个系数，D 和过冲全错。
   进主循环前调 `SetProcessDpiAwareness(2)`（per-monitor v2）。
2. **睡眠精度**。Windows 默认定时器精度 15.6 ms，`time.sleep(0.004)` 实际睡 15 ms。
   轮询前调 `timeBeginPeriod(1)`，退出时还原。
3. **崩溃丢数据**。边录边写 JSONL（每行一个事件），中途被杀也只丢最后半行；
   结束时再写一份带汇总的 .json。

用法：
    python tools/record_human_mouse.py --countdown 3
    # 玩几局测谎，按 Ctrl+C 结束（会自动提示生成的画像）
    python tools/human_profile.py build outputs/human/rec_xxx.jsonl
"""

from __future__ import annotations

import ctypes
import json
import os
import sys
import time
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
# 直接 `python tools/record_human_mouse.py` 跑时 sys.path[0] 是 tools/，
# 末尾要 `from tools import human_profile`，所以显式把项目根加进来。
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
DEFAULT_DIR = ROOT / "outputs" / "human"

RECORDER_VERSION = 1


def _now_iso() -> str:
    return datetime.now().astimezone().isoformat(timespec="seconds")


def _enable_dpi_awareness() -> str:
    """让坐标变成物理像素。返回实际生效的级别，写进 header 供事后核对。"""
    if not sys.platform.startswith("win"):
        return "non-windows"
    try:
        # 2 = PROCESS_PER_MONITOR_DPI_AWARE；Win10 1703+ 有更细的 v2
        ctypes.windll.user32.SetProcessDpiAwarenessContext(ctypes.c_void_p(-4))
        return "per-monitor-v2"
    except Exception:
        pass
    try:
        ctypes.windll.shcore.SetProcessDpiAwareness(2)
        return "per-monitor"
    except Exception:
        pass
    try:
        ctypes.windll.user32.SetProcessDPIAware()
        return "system"
    except Exception:
        return "none"


class _Recorder:
    """事件落盘 + 统计。两个后端共用，保证输出格式一致。"""

    def __init__(self, path: Path, backend: str, hz: float, header_extra: dict) -> None:
        self.path = path
        self.backend = backend
        self.hz = hz
        self.fh = path.open("w", encoding="utf-8", buffering=1)  # 行缓冲 = 崩溃也只丢一行
        self.t0 = time.perf_counter()
        self.count = 0
        self.moves = 0
        self.clicks = 0
        self.last: tuple[float, float] | None = None
        self.polls = 0            # 轮询后端：采样次数（用于算真实采样率）
        self._gaps: list[float] = []
        self._last_t: float | None = None
        header = {
            "type": "header",
            "version": RECORDER_VERSION,
            "started_at": _now_iso(),
            "backend": backend,
            "target_hz": hz,
            "platform": sys.platform,
            "python": sys.version.split()[0],
            "dpi_awareness": _enable_dpi_awareness(),
        }
        header.update(header_extra)
        self._write(header)
        self.header = header

    def _write(self, obj: dict) -> None:
        self.fh.write(json.dumps(obj, ensure_ascii=False, separators=(",", ":")) + "\n")

    def emit(self, x: float, y: float, ev: str, t: float | None = None) -> None:
        now = time.perf_counter()
        stamp = now if t is None else t
        rel = stamp - self.t0
        if self._last_t is not None:
            self._gaps.append(rel - self._last_t)
        self._last_t = rel
        self._write({"t": round(rel, 6), "x": float(x), "y": float(y), "ev": ev})
        self.count += 1
        if ev == "move":
            self.moves += 1
        else:
            self.clicks += 1
        self.last = (float(x), float(y))

    def tick(self) -> None:
        self.polls += 1

    def emit_move(self, x: float, y: float, t: float | None = None) -> None:
        if self.last is not None and abs(self.last[0] - x) < 1e-9 and abs(self.last[1] - y) < 1e-9:
            return
        self.emit(x, y, "move", t)

    def close(self) -> dict:
        duration = time.perf_counter() - self.t0
        self.fh.flush()
        self.fh.close()
        gaps = sorted(g for g in self._gaps if g > 0)
        # 采样率看「每秒取了多少次样」，不是「鼠标动了几次」——后者在手不动时是 0，
        # 会把正常录制误判成采样不足。
        rate = (self.polls or self.moves) / duration if duration > 0 else 0.0
        summary = {
            "type": "summary",
            "ended_at": _now_iso(),
            "duration_s": round(duration, 3),
            "events": self.count,
            "moves": self.moves,
            "clicks": self.clicks,
            "achieved_hz": round(rate, 2),
            "gap_ms_p50": round(gaps[len(gaps) // 2] * 1000, 2) if gaps else None,
            "gap_ms_p90": round(gaps[int(len(gaps) * 0.9)] * 1000, 2) if gaps else None,
        }
        # summary 也追加进 jsonl，便于单文件自解释
        with self.path.open("a", encoding="utf-8") as fh:
            fh.write(json.dumps(summary, ensure_ascii=False, separators=(",", ":")) + "\n")
        return summary


def _record_ctypes(rec: _Recorder, hz: float, stop_at: float | None) -> None:
    """GetCursorPos 轮询 + GetAsyncKeyState 边沿检测。"""
    class POINT(ctypes.Structure):
        _fields_ = [("x", ctypes.c_long), ("y", ctypes.c_long)]

    user32 = ctypes.windll.user32
    user32.GetCursorPos.argtypes = [ctypes.POINTER(POINT)]
    user32.GetCursorPos.restype = ctypes.c_int
    # GetAsyncKeyState 返回 SHORT：不声明 restype 时高位是垃圾，虽然 &0x8000 仍可用，
    # 但显式声明能避免以后有人改成 `!= 0` 判断。
    user32.GetAsyncKeyState.argtypes = [ctypes.c_int]
    user32.GetAsyncKeyState.restype = ctypes.c_short
    period_set = False
    try:
        ctypes.windll.winmm.timeBeginPeriod(1)
        period_set = True
    except Exception:
        pass
    buttons = (("left", 0x01), ("right", 0x02), ("middle", 0x04))
    state = {name: False for name, _ in buttons}
    pt = POINT()
    interval = 1.0 / hz
    next_t = time.perf_counter()
    try:
        while True:
            now = time.perf_counter()
            if stop_at is not None and now - rec.t0 >= stop_at:
                break
            rec.tick()
            if user32.GetCursorPos(ctypes.byref(pt)):
                rec.emit_move(float(pt.x), float(pt.y), now)
            for name, vk in buttons:
                down = bool(user32.GetAsyncKeyState(vk) & 0x8000)
                if down != state[name]:
                    state[name] = down
                    rec.emit(float(pt.x), float(pt.y), f"{name}_{'down' if down else 'up'}", now)
            next_t += interval
            delay = next_t - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            else:
                next_t = time.perf_counter()  # 落后了就别追，重置节拍避免累积漂移
    finally:
        if period_set:
            try:
                ctypes.windll.winmm.timeEndPeriod(1)
            except Exception:
                pass


def _record_pynput(rec: _Recorder, stop_at: float | None) -> None:
    from pynput import mouse  # 延迟导入：没装也不影响 ctypes 后端

    stop_flag = {"stop": False}

    def on_move(x, y):
        rec.emit_move(float(x), float(y))

    def on_click(x, y, button, pressed):
        name = getattr(button, "name", "button")
        rec.emit(float(x), float(y), f"{name}_{'down' if pressed else 'up'}")

    listener = mouse.Listener(on_move=on_move, on_click=on_click)
    listener.start()
    try:
        while True:
            if stop_at is not None and time.perf_counter() - rec.t0 >= stop_at:
                break
            if stop_flag["stop"]:
                break
            time.sleep(0.05)
    finally:
        listener.stop()
        listener.join(timeout=1.0)


def main(argv: list[str] | None = None) -> int:
    import argparse

    ap = argparse.ArgumentParser(description="录制真人鼠标轨迹（供 human_profile.py 学画像）")
    ap.add_argument("--out", default="", help="输出 .jsonl 路径（默认 outputs/human/rec_时间.jsonl）")
    ap.add_argument("--hz", type=float, default=250.0, help="轮询后端的目标频率（默认 250）")
    ap.add_argument("--backend", choices=("auto", "pynput", "poll"), default="auto")
    ap.add_argument("--countdown", type=float, default=3.0, help="开始前倒计时秒数")
    ap.add_argument("--seconds", type=float, default=0.0, help="限时录制（0 = 手动 Ctrl+C）")
    ap.add_argument("--note", default="", help="写进 header 的备注（例如这局用的模式）")
    args = ap.parse_args(argv)

    if not sys.platform.startswith("win"):
        print("本脚本只用 Win32 API，当前平台不支持。", file=sys.stderr)
        return 2

    backend = args.backend
    if backend == "auto":
        try:
            import pynput  # noqa: F401
            backend = "pynput"
        except ImportError:
            backend = "poll"
    if backend == "pynput":
        try:
            import pynput  # noqa: F401
        except ImportError:
            print("未安装 pynput，退回轮询后端。想用钩子模式: pip install pynput", file=sys.stderr)
            backend = "poll"

    out = Path(args.out) if args.out else DEFAULT_DIR / f"rec_{datetime.now():%Y%m%d_%H%M%S}.jsonl"
    out.parent.mkdir(parents=True, exist_ok=True)
    user32 = ctypes.windll.user32
    header_extra = {
        "screen": {"width": int(user32.GetSystemMetrics(0)), "height": int(user32.GetSystemMetrics(1))},
        "note": args.note,
    }

    if args.countdown > 0:
        print(f"{out.name}：{args.countdown:.0f} 秒后开始，请切到游戏窗口…")
        for left in range(int(args.countdown), 0, -1):
            print(f"  {left}…", end="", flush=True)
            time.sleep(1.0)
        print("\n开始录制（Ctrl+C 结束）")

    rec = _Recorder(out, backend, args.hz, header_extra)
    stop_at = args.seconds if args.seconds > 0 else None
    hz = args.hz
    print(f"后端={backend}  目标 {args.hz:.0f} Hz  写 {out}")
    try:
        if backend == "pynput":
            _record_pynput(rec, stop_at)
        else:
            _record_ctypes(rec, args.hz, stop_at)
    except KeyboardInterrupt:
        print("\n收到 Ctrl+C，收尾中…")
    except Exception as exc:  # 钩子被安全软件拦之类
        print(f"\n录制中断：{type(exc).__name__}: {exc}", file=sys.stderr)
    finally:
        summary = rec.close()

    print(f"事件 {summary['events']}（移动 {summary['moves']} + 点击 {summary['clicks']}）"
          f"  时长 {summary['duration_s']:.1f} s  实测 {summary['achieved_hz']:.0f} Hz"
          f"  间隔 p50 {summary['gap_ms_p50']} ms / p90 {summary['gap_ms_p90']} ms")
    if summary["achieved_hz"] < hz * 0.6 and backend == "poll":
        print("提示：实测频率偏低，可能被 timeBeginPeriod 或后台占用拖住；"
              "建议改用 --backend pynput。", file=sys.stderr)
    if summary["clicks"] < 8:
        print(f"提示：只采到 {summary['clicks']} 次点击，样本太少，建议至少 100 次（约 2 局）。",
              file=sys.stderr)

    # 顺手把画像算出来，省一步
    profile_path = out.with_suffix(".profile.json")
    try:
        from tools import human_profile

        events, header = human_profile.load_events(out)
        seg = human_profile.segment_strokes(events)
        profile = human_profile.build_from_strokes(
            seg.strokes, header={"source_file": out.name, **header},
            reasons=seg.reasons, event_count=len(events),
            # 本游戏全程不点击，切不出段落是常态；传 events 让它自动改出连续跟随签名（D-051）
            events=events)
        profile_path.write_text(json.dumps(profile, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"\n画像已写入 {profile_path}")
        human_profile.print_report(profile)
    except Exception as exc:
        print(f"\n画像自动生成失败（录制文件没丢，可手动跑 build）：{type(exc).__name__}: {exc}",
              file=sys.stderr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
