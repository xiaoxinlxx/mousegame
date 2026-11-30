# -*- coding: utf-8 -*-
"""真人「停—动节奏」的停顿时刻表（D-034 离线验证，D-035 接入在线链路）。

为什么单独一个模块：
    `PauseSchedule` 最早长在 `tools/track_rhythm.py`（离线分析工具）里，但
    `tools/input_controller.py` 的 MouseFollower 也要用它，而后者不应该为了一个
    20 行的调度器去 import numpy 与整个重放工具链。这里放无依赖的规范实现，
    `track_rhythm.PauseSchedule` 只是转出口，行为完全一致。

实测依据（三局 250 Hz 真人录制，两局有效）：
    - 停顿到达间隔近似泊松：中位 466 ms、均值 667 ms → λ≈1.5 次/秒；
    - 单次时长对数正态：中位 80 ms、p90 205 ms（σ≈0.73）、最长 448 ms；
    - 空档 p99 只有 52 ms：要么每 4 ms 动一下，要么彻底不动，分布是双峰的。

用法：每个输出 tick 调一次 `schedule(t, cursor)`，返回 True 表示本 tick 应冻结输出。
"""

from __future__ import annotations

import math
import random


class PauseSchedule:
    """按实测节奏生成「完全停住」的时刻表。

    参数就是实测的两个量：到达率 λ（次/秒）与单次时长 lognormal(中位, σ)。
    `lo/hi` 是硬夹取，防止对数正态长尾抽出 1 s 以上的「卡死」。
    """

    def __init__(self, rate_hz: float = 1.5, p50_s: float = 0.080, sigma: float = 0.73,
                 lo_s: float = 0.05, hi_s: float = 0.50, seed: int | None = 2026):
        self.rate = float(rate_hz)
        self.p50 = float(p50_s)
        self.sigma = float(sigma)
        self.lo, self.hi = float(lo_s), float(hi_s)
        self.rng = random.Random(seed)
        self._next_on: float | None = None
        self._until = 0.0
        self.count = 0
        self.total_s = 0.0
        self.intervals: list[tuple[float, float]] = []

    def __call__(self, t: float, cursor) -> bool:
        if self.rate <= 0.0:
            return False
        if self._next_on is None:
            self._next_on = t + self.rng.expovariate(self.rate)
            return False
        # 顺序很关键：先判「正在停」，否则刚触发的那次会立刻被 _next_on 判否，
        # 冻结只维持一个 tick（D-034 的实测 bug：计划 181 次 × 106 ms，实际只剩 34 段）。
        if t < self._until:
            return True
        if t < self._next_on:
            return False
        dur = min(self.hi, max(self.lo, self.rng.lognormvariate(math.log(self.p50), self.sigma)))
        self._until = t + dur
        self._next_on = self._until + self.rng.expovariate(self.rate)
        self.count += 1
        self.total_s += dur
        self.intervals.append((t, self._until))
        return True

    def reset(self) -> None:
        """新一局开始时清空状态；`_next_on=None` 会让第一次停顿重新抽到达间隔。"""
        self._next_on = None
        self._until = 0.0
        self.count = 0
        self.total_s = 0.0
        self.intervals.clear()

    def is_frozen(self, t: float) -> bool:
        """只查询当前是否在冻结窗口内（不推进状态机），供日志/测试使用。"""
        return t < self._until
