# -*- coding: utf-8 -*-
"""合成目标轨迹场景（阶段 E：补充 cycle_00065 覆盖不到的大位移/持续移动工况）。

cycle_00065 目标活动范围仅约 26 px，无法评价匀速段稳态滞后与高速段表现。
这里提供可重复、无随机性的解析轨迹，供 compare_motion_modes.py 与单元测试使用。
全部为数学仿真，不移动真实鼠标。
"""

from __future__ import annotations

import math

SCENES = ("const200", "const400", "circle", "steps", "sine")


def make_scene(name: str, fps: float = 30.0) -> tuple[list[float], list[tuple[float, float] | None], dict]:
    """返回 (times, targets, info)，与 track_video 会话时间线结构一致。"""
    fps = float(fps)
    if fps <= 0:
        raise ValueError("fps 必须为正")

    def _timeline(duration_s: float):
        count = int(round(duration_s * fps)) + 1
        return [i / fps for i in range(count)]

    if name in ("const200", "const400"):
        speed = 200.0 if name == "const200" else 400.0
        times = _timeline(4.0)
        targets = [(400.0 + speed * t, 500.0) for t in times]
        desc = f"水平匀速 {speed:.0f} px/s，4 s（考察匀速段稳态滞后与前馈收益）"
    elif name == "circle":
        times = _timeline(6.0)
        radius, omega = 120.0, 2.0 * math.pi * 1.0
        targets = [(700.0 + radius * math.cos(omega * t), 500.0 + radius * math.sin(omega * t)) for t in times]
        desc = "半径 120 px、1 Hz 圆周，峰值速度约 754 px/s（考察持续变向与高速段）"
    elif name == "steps":
        times = _timeline(6.0)
        targets = []
        for t in times:
            # 每 0.5 s 阶跃 150 px，方向交替，其余时间静止（考察起步延迟与终点精度）。
            index = int(t / 0.5)
            targets.append((525.0, 500.0) if index % 2 == 0 else (675.0, 500.0))
        desc = "每 0.5 s 阶跃 150 px 并静止（考察起步响应、过冲与终点收敛）"
    elif name == "sine":
        times = _timeline(6.0)
        amplitude, omega = 150.0, 2.0 * math.pi * 0.75
        targets = [(700.0 + amplitude * math.sin(omega * t), 500.0) for t in times]
        desc = "幅度 150 px、0.75 Hz 正弦，峰值速度约 707 px/s（考察加减速段跟随）"
    else:
        raise ValueError(f"未知场景 {name!r}，可选: {', '.join(SCENES)}")

    info = {
        "video": f"synthetic_{name}",
        "fps": fps,
        "width": 1400,
        "height": 1000,
        "total_frames": len(times),
        "active_frames": len(times),
        "duration_s": round(times[-1] - times[0], 3),
        "description": desc,
        "synthetic": True,
    }
    return times, targets, info
