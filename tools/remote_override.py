"""双机模式的远程视觉闭环控制器（100 Hz 连续微步平滑输出 + Smith 预估器视觉闭环）。

链路：共享内存取帧 → 异步视觉多模板定位（Smith 延迟对齐纠偏）→ 100 Hz 连续速度微步输出 → 24910 NDJSON → ESP32 硬件 HID。
全程只用 ``move_rel`` / ``mouse_button`` 走接管通道，**不调用任何本地 Win32 鼠标合成 API，也不抓本地窗口**。

核心设计（彻底解决双机 16Hz 大步跳停与 80ms 硬件延迟引起的来回过冲晃动）：
1. **双环解耦（内环 100 Hz 丝滑输出 + 外环 ~18 Hz 视觉闭环）**：
   - 内环每 ~10 ms 发 1 记 `1~10 count` 连续微步（带小数余量累积与加速度限幅），视觉上如真人手腕
     连续滑动，同时把所有 HID 包锁死在 Windows 指针曲线的线性小步区，杜绝大步 EPP 暴冲；
   - 外环异步读 `LocalKVM_Frame_v1` 做多模板定位，用 **Smith 预估器** 将观测光标 `obs(t)` 与
     `t - hardware_latency_s`（实机实测 ~80 ms）前的预测位置做差，从控制原理上消除硬件延迟振荡。
2. **低频拟人弧线 + 滞回伴行带**：
   - 取消逐拍白噪声左右乱抽，改为 0.45~0.70 s 慢变同侧浅弧（接近目标自动衰减归零）；
   - 目标误差进入 `hold_enter_px`（默认 10 px）滞回带后以目标平滑速度匀速伴行，杜绝原地高频微抖。
3. **多指针模板与智能热点**：
   - 支持单模板或模板列表（普通 3 通道 BGR 与 4 通道 BGRA 透明掩码混合）；
   - 对称方形准心（如 38×38 `Mobile_cursor_17.png`）自动取中心热点，非对称手掌/箭头取指尖热点。
"""

from __future__ import annotations

from collections import deque
from collections.abc import Sequence
import ctypes
import math
import random
import sys
import threading
import time
from dataclasses import dataclass, field

import cv2
import numpy as np

# ---- 可调默认值（都能被配置覆盖）----
DEFAULT_LOCATE_CONF = 0.78
DEFAULT_DAMPING = 0.72
DEFAULT_MAX_STEP_PX = 90.0
DEFAULT_SETTLE_PX = 5.0
DEFAULT_MAX_ITERS = 24
DEFAULT_JITTER_PX = 2.2
DEFAULT_JITTER_MIN_DIST = 24.0
DEFAULT_JITTER_FULL_DIST = 160.0
DEFAULT_ROI_PAD_PX = 128
DEFAULT_CLICK_OFFSET_MAX = 4.0
DEFAULT_DWELL_MS = (60.0, 120.0)
DEFAULT_PROBE_STEP = (24, 18)
DEFAULT_MOTION_MIN_AREA = 6
DEFAULT_MOTION_MAX_AREA_RATIO = 0.05
DEFAULT_MOTION_NO_TPL_MAX_AREA = 2500.0
DEFAULT_MOTION_NO_TPL_MAX_SIDE = 64.0
DEFAULT_FRAME_TIMEOUT_S = 0.06
DEFAULT_GAIN_MIN = 0.35
DEFAULT_GAIN_MAX = 4.5
DEFAULT_GAIN_EMA = 0.25
DEFAULT_FEEDFORWARD_MAX_PX = 55.0
DEFAULT_MAX_TARGET_SPEED_PX_S = 600.0

# ---- 双环连续微步默认值（2-DOF 延迟补偿 + 过阻尼抗振 + 鲁棒 Smith 延迟适配）----
DEFAULT_OUTPUT_HZ = 100.0
DEFAULT_VISION_PERIOD_S = 0.025
DEFAULT_HARDWARE_LATENCY_S = 0.100
DEFAULT_FEEDFORWARD_LEAD_S = 0.078
DEFAULT_KP = 9.0
DEFAULT_VEL_TAU_S = 0.024
DEFAULT_MAX_SPEED_PX_S = 950.0
DEFAULT_MAX_MICRO_STEP_CNT = 10
DEFAULT_DRIFT_CORR_GAIN = 0.32
DEFAULT_HOLD_ENTER_PX = 8.0
DEFAULT_HOLD_EXIT_PX = 14.0
DEFAULT_TARGET_SMOOTH_S = 0.022
DEFAULT_ARC_MAX_RATIO = 0.025
DEFAULT_LATENCY_MIN_S = 0.060
DEFAULT_LATENCY_MAX_S = 0.160
DEFAULT_LATENCY_MAX_RATE_S = 0.050

# ---- 目标 One-Euro 自适应滤波 + in_hold 滞回死区 + 视觉离群跳变门控（D-069）----
DEFAULT_ONE_EURO_ENABLED = True
DEFAULT_ONE_EURO_MIN_CUTOFF = 1.6
DEFAULT_ONE_EURO_BETA = 0.18
DEFAULT_ONE_EURO_D_CUTOFF = 1.2
DEFAULT_HOLD_DEADBAND_ENABLED = True
DEFAULT_HOLD_DEADBAND_ENTER_PX = 3.5
DEFAULT_HOLD_DEADBAND_EXIT_PX = 5.0
DEFAULT_HOLD_DEADBAND_REENTER_PX = 2.0
DEFAULT_HOLD_DEADBAND_EXIT_TICKS = 3
DEFAULT_HOLD_DEADBAND_MAX_SPEED_PX_S = 35.0
DEFAULT_HOLD_AXIS_DEADBAND_MAX_SPEED_PX_S = 22.0
DEFAULT_VISION_JUMP_GATING_ENABLED = True
DEFAULT_VISION_JUMP_MAX_PX = 150.0
DEFAULT_VISION_MAX_OBS_AGE_MS = 350.0
DEFAULT_VISION_REANCHOR_FRAMES = 2
DEFAULT_VISION_SUSPICIOUS_REANCHOR_FRAMES = 3
DEFAULT_VISION_REANCHOR_TOL_PX = 45.0

# ---- 真人连续跟靶拟人默认值（过阻尼零画圈 + 折返滞后冷却 + 安全区微停顿 + 远距起步缓冲/微过冲 + 速度耦合微抖）----
DEFAULT_HUMAN_PURSUIT_ENABLED = True
DEFAULT_HUMAN_AIM_DRIFT_PX = 5.0
DEFAULT_HUMAN_REVERSAL_LAG_S = 0.055
DEFAULT_HUMAN_CADENCE_JITTER = 0.16
DEFAULT_HUMAN_PAUSE_ENABLED = True
DEFAULT_HUMAN_PAUSE_RATE_HZ = 0.40
DEFAULT_HUMAN_PAUSE_MS = 55.0
DEFAULT_HUMAN_PAUSE_MAX_ERR_PX = 24.0
DEFAULT_HUMAN_STARTUP_RAMP_S = 0.095
DEFAULT_HUMAN_OVERSHOOT_PX = 6.5
DEFAULT_HUMAN_TREMOR_RATIO = 0.022


def _winmm_begin_period(ms: int = 1) -> bool:
    if sys.platform != "win32":
        return False
    try:
        return int(ctypes.windll.winmm.timeBeginPeriod(int(ms))) == 0
    except Exception:
        return False


def _winmm_end_period(ms: int = 1) -> None:
    if sys.platform != "win32":
        return
    try:
        ctypes.windll.winmm.timeEndPeriod(int(ms))
    except Exception:
        pass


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


class _OneEuroAxis:
    """一维 One-Euro 自适应低通滤波器（Casiez et al., 2012）。

    低速/静止时 cutoff 收敛到 min_cutoff，压制检测框微抖；
    目标高速移动时按 beta * |dx/dt| 自动放宽截止频率以消除相位滞后。
    """

    def __init__(
        self,
        min_cutoff: float = DEFAULT_ONE_EURO_MIN_CUTOFF,
        beta: float = DEFAULT_ONE_EURO_BETA,
        d_cutoff: float = DEFAULT_ONE_EURO_D_CUTOFF,
    ) -> None:
        self.min_cutoff = max(0.05, float(min_cutoff))
        self.beta = max(0.0, float(beta))
        self.d_cutoff = max(0.05, float(d_cutoff))
        self._x_prev: float | None = None
        self._dx_prev: float = 0.0

    @staticmethod
    def _alpha(cutoff: float, dt: float) -> float:
        r = math.tau * cutoff * dt
        return r / (r + 1.0)

    def reset(self, x: float | None = None) -> None:
        self._x_prev = None if x is None else float(x)
        self._dx_prev = 0.0

    def filter(self, x: float, dt: float) -> float:
        x = float(x)
        if self._x_prev is None or dt <= 1e-6:
            self._x_prev = x
            self._dx_prev = 0.0
            return x
        dx = (x - self._x_prev) / dt
        a_d = self._alpha(self.d_cutoff, dt)
        dx_hat = self._dx_prev + a_d * (dx - self._dx_prev)
        cutoff = self.min_cutoff + self.beta * abs(dx_hat)
        a = self._alpha(cutoff, dt)
        x_hat = self._x_prev + a * (x - self._x_prev)
        self._x_prev = x_hat
        self._dx_prev = dx_hat
        return x_hat


class RemoteOverrideController:
    """远程接管控制器：异步多模板视觉闭环（Smith 预估器）+ 100 Hz 连续微步平滑输出。"""

    def __init__(
        self,
        client,
        frame_provider,
        template: np.ndarray | Sequence[np.ndarray] | None = None,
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
        settle_delay_s: float = 0.0,
        initial_gain: float = 1.0,
        adaptive_gain: bool = True,
        adaptive_latency: bool = True,
        latency_bounds_s: tuple[float, float] = (DEFAULT_LATENCY_MIN_S, DEFAULT_LATENCY_MAX_S),
        feedforward_lead_s: float = DEFAULT_FEEDFORWARD_LEAD_S,
        hotspot: tuple[float, float] | None = None,
        # ---- 双环连续微步与 Smith 预估器参数 ----
        output_hz: float = DEFAULT_OUTPUT_HZ,
        vision_period_s: float = DEFAULT_VISION_PERIOD_S,
        hardware_latency_s: float | None = None,
        kp: float = DEFAULT_KP,
        vel_tau_s: float = DEFAULT_VEL_TAU_S,
        max_speed_px_s: float = DEFAULT_MAX_SPEED_PX_S,
        max_micro_step_cnt: int = DEFAULT_MAX_MICRO_STEP_CNT,
        drift_corr_gain: float = DEFAULT_DRIFT_CORR_GAIN,
        hold_enter_px: float = DEFAULT_HOLD_ENTER_PX,
        hold_exit_px: float = DEFAULT_HOLD_EXIT_PX,
        target_smooth_s: float = DEFAULT_TARGET_SMOOTH_S,
        arc_max_ratio: float = DEFAULT_ARC_MAX_RATIO,
        # ---- One-Euro / Hold 滞回死区 / 视觉离群门控（D-069）----
        one_euro_enabled: bool = DEFAULT_ONE_EURO_ENABLED,
        one_euro_min_cutoff: float = DEFAULT_ONE_EURO_MIN_CUTOFF,
        one_euro_beta: float = DEFAULT_ONE_EURO_BETA,
        one_euro_d_cutoff: float = DEFAULT_ONE_EURO_D_CUTOFF,
        hold_deadband_enabled: bool = DEFAULT_HOLD_DEADBAND_ENABLED,
        hold_deadband_enter_px: float = DEFAULT_HOLD_DEADBAND_ENTER_PX,
        hold_deadband_exit_px: float = DEFAULT_HOLD_DEADBAND_EXIT_PX,
        hold_deadband_reenter_px: float = DEFAULT_HOLD_DEADBAND_REENTER_PX,
        hold_deadband_exit_ticks: int = DEFAULT_HOLD_DEADBAND_EXIT_TICKS,
        hold_deadband_max_speed_px_s: float = DEFAULT_HOLD_DEADBAND_MAX_SPEED_PX_S,
        hold_axis_deadband_max_speed_px_s: float = DEFAULT_HOLD_AXIS_DEADBAND_MAX_SPEED_PX_S,
        vision_jump_gating_enabled: bool = DEFAULT_VISION_JUMP_GATING_ENABLED,
        vision_jump_max_px: float = DEFAULT_VISION_JUMP_MAX_PX,
        vision_max_obs_age_ms: float = DEFAULT_VISION_MAX_OBS_AGE_MS,
        vision_reanchor_frames: int = DEFAULT_VISION_REANCHOR_FRAMES,
        vision_suspicious_reanchor_frames: int = DEFAULT_VISION_SUSPICIOUS_REANCHOR_FRAMES,
        vision_reanchor_tol_px: float = DEFAULT_VISION_REANCHOR_TOL_PX,
        # ---- 真人连续跟靶拟人参数 ----
        human_pursuit_enabled: bool = DEFAULT_HUMAN_PURSUIT_ENABLED,
        human_aim_drift_px: float = DEFAULT_HUMAN_AIM_DRIFT_PX,
        human_reversal_lag_s: float = DEFAULT_HUMAN_REVERSAL_LAG_S,
        human_cadence_jitter: float = DEFAULT_HUMAN_CADENCE_JITTER,
        human_pause_enabled: bool = DEFAULT_HUMAN_PAUSE_ENABLED,
        human_pause_rate_hz: float = DEFAULT_HUMAN_PAUSE_RATE_HZ,
        human_pause_ms: float = DEFAULT_HUMAN_PAUSE_MS,
        human_pause_max_err_px: float = DEFAULT_HUMAN_PAUSE_MAX_ERR_PX,
        human_startup_ramp_s: float = DEFAULT_HUMAN_STARTUP_RAMP_S,
        human_overshoot_px: float = DEFAULT_HUMAN_OVERSHOOT_PX,
        human_tremor_ratio: float = DEFAULT_HUMAN_TREMOR_RATIO,
        rng: random.Random | None = None,
        clock=time.perf_counter,
        sleeper=time.sleep,
    ) -> None:
        self.client = client
        self.frame_provider = frame_provider
        self.templates: list[np.ndarray] = []
        self._compiled_templates: list[dict] = []
        self._hotspot = (float(hotspot[0]), float(hotspot[1])) if hotspot is not None else None
        self._set_templates(template)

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
        self.settle_delay_s = max(0.0, float(settle_delay_s))

        g0 = max(DEFAULT_GAIN_MIN, min(DEFAULT_GAIN_MAX, float(initial_gain)))
        self._gain_x = g0
        self._gain_y = g0
        self.adaptive_gain = bool(adaptive_gain)
        self.adaptive_latency = bool(adaptive_latency)
        lat_lo = max(0.020, float(latency_bounds_s[0]))
        lat_hi = max(lat_lo + 0.010, float(latency_bounds_s[1]))
        self.latency_bounds_s = (lat_lo, lat_hi)
        self.feedforward_lead_s = max(0.0, float(feedforward_lead_s))

        # 双环参数
        self.output_hz = max(20.0, min(250.0, float(output_hz)))
        self.vision_period_s = max(0.010, float(vision_period_s))
        # 未显式传 hardware_latency_s 时沿用 settle_delay_s（离线单测 0~5ms，实机 100ms）
        self.hardware_latency_s = max(
            0.0,
            float(settle_delay_s if hardware_latency_s is None else hardware_latency_s),
        )
        self._est_latency_s = self.hardware_latency_s
        self.kp = max(1.0, min(20.0, float(kp)))
        self.vel_tau_s = max(0.008, min(0.15, float(vel_tau_s)))
        self.max_speed_px_s = max(150.0, float(max_speed_px_s))
        self.max_micro_step_cnt = max(2, min(40, int(max_micro_step_cnt)))
        self.drift_corr_gain = max(0.05, min(0.95, float(drift_corr_gain)))
        self.hold_enter_px = max(0.0, float(hold_enter_px))
        self.hold_exit_px = max(self.hold_enter_px + 2.0, float(hold_exit_px))
        self.target_smooth_s = max(0.0, float(target_smooth_s))
        self.arc_max_ratio = max(0.0, min(0.15, float(arc_max_ratio)))
        self.one_euro_enabled = bool(one_euro_enabled)
        self.one_euro_min_cutoff = max(0.05, min(12.0, float(one_euro_min_cutoff)))
        self.one_euro_beta = max(0.0, min(2.0, float(one_euro_beta)))
        self.one_euro_d_cutoff = max(0.05, min(12.0, float(one_euro_d_cutoff)))
        self.hold_deadband_enabled = bool(hold_deadband_enabled)
        self.hold_deadband_reenter_px = max(0.2, min(8.0, float(hold_deadband_reenter_px)))
        self.hold_deadband_enter_px = max(self.hold_deadband_reenter_px + 0.2, min(12.0, float(hold_deadband_enter_px)))
        self.hold_deadband_exit_px = max(self.hold_deadband_enter_px + 0.5, min(16.0, float(hold_deadband_exit_px)))
        self.hold_deadband_exit_ticks = max(1, min(12, int(hold_deadband_exit_ticks)))
        self.hold_deadband_max_speed_px_s = max(5.0, min(200.0, float(hold_deadband_max_speed_px_s)))
        self.hold_axis_deadband_max_speed_px_s = max(5.0, min(200.0, float(hold_axis_deadband_max_speed_px_s)))
        self.vision_jump_gating_enabled = bool(vision_jump_gating_enabled)
        self.vision_jump_max_px = max(40.0, min(800.0, float(vision_jump_max_px)))
        self.vision_max_obs_age_ms = max(60.0, min(2000.0, float(vision_max_obs_age_ms)))
        self.vision_reanchor_frames = max(2, min(6, int(vision_reanchor_frames)))
        self.vision_suspicious_reanchor_frames = max(self.vision_reanchor_frames, min(8, int(vision_suspicious_reanchor_frames)))
        self.vision_reanchor_tol_px = max(10.0, min(150.0, float(vision_reanchor_tol_px)))
        self.human_pursuit_enabled = bool(human_pursuit_enabled)
        self.human_aim_drift_px = max(0.0, min(28.0, float(human_aim_drift_px)))
        self.human_reversal_lag_s = max(0.0, min(0.25, float(human_reversal_lag_s)))
        self.human_cadence_jitter = max(0.0, min(0.45, float(human_cadence_jitter)))
        self.human_pause_enabled = bool(human_pause_enabled)
        self.human_pause_rate_hz = max(0.0, min(2.5, float(human_pause_rate_hz)))
        self.human_pause_ms = max(30.0, min(120.0, float(human_pause_ms)))
        self.human_pause_max_err_px = max(8.0, min(60.0, float(human_pause_max_err_px)))
        self.human_startup_ramp_s = max(0.0, min(0.25, float(human_startup_ramp_s)))
        self.human_overshoot_px = max(0.0, min(18.0, float(human_overshoot_px)))
        self.human_tremor_ratio = max(0.0, min(0.08, float(human_tremor_ratio)))

        self.rng = rng or random.Random()
        self._clock = clock
        self._sleep = sleeper

        self._last_frame_id = -1
        self._last_frame: np.ndarray | None = None
        self._frame_lock = threading.Lock()
        self._frame_size: tuple[int, int] = (1366, 768)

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
            "last_drift_px": None,
            "gain_x": round(g0, 3),
            "gain_y": round(g0, 3),
            "est_latency_ms": round(self._est_latency_s * 1000.0, 1),
            "output_hz": round(self.output_hz, 1),
            "vision_outlier_drops": 0,
            "vision_reanchors": 0,
        }

        # ---- 双环状态（全部由 self._lock 保护）----
        self._lock = threading.RLock()
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None  # 内环 100Hz 运动线程
        self._vision_thread: threading.Thread | None = None  # 外环视觉闭环线程
        self._active = False

        # 目标滤波状态（α-β 滤波器 + 噪声自适应门控 + 低置信保护 + 石盘安全围栏）
        self._target: tuple[float, float] | None = None
        self._smooth_target: tuple[float, float] | None = None
        self._high_conf_anchor: tuple[float, float] | None = None
        self._target_bounds: tuple[float, float, float, float] | None = None  # (x0, y0, x1, y1)
        self._target_vel: tuple[float, float] = (0.0, 0.0)
        self._target_acc: tuple[float, float] = (0.0, 0.0)
        self._prev_inst_vel: tuple[float, float] | None = None
        self._target_noise_px: float = 0.0
        self._target_ts: float = 0.0
        self._target_seq = 0
        self._want_click = False
        self._clicked_seq = -1

        # 虚拟连续光标 + 小数累积 + Smith 预估历史
        self._est_pos: list[float] | None = None
        self._est_vel: list[float] = [0.0, 0.0]
        self._rem_cnt: list[float] = [0.0, 0.0]
        self._cum_cnt: list[int] = [0, 0]
        self._abs_cum_cnt: list[int] = [0, 0]
        # 条目：(t, est_x, est_y, cum_x, cum_y, abs_cum_x, abs_cum_y)
        self._est_history: deque[tuple[float, float, float, int, int, int, int]] = deque(maxlen=256)
        # 独立分轴 RLS 增益估计状态 + 滑动观测环 + 在线延迟估计状态
        self._gain_rls_p: list[float] = [0.02, 0.02]
        self._gain_mismatch_streak: list[int] = [0, 0]  # 带符号连续同向大误差计数
        self._gain_last_upd: list[float] = [-1e9, -1e9]
        # 条目：(t_obs, obs_x, obs_y, del_cx, del_cy, del_acx, del_acy)
        self._obs_ring: deque[tuple[float, float, float, float, float, float, float]] = deque(maxlen=48)
        self._lat_obs_ring: deque[tuple[float, float, float]] = deque(maxlen=28)
        self._last_lat_upd_ts: float = -1e9
        self._last_gain_jump_ts: float = -1e9
        self._drift_ema: list[float] = [0.0, 0.0]
        # 前馈方向一致性门控 [0, 1]（平滑运动=1.0 零滞后，急折返/阶跃迅速降权防过冲）
        self._ff_coherence: float = 1.0
        self._in_hold: bool = False
        self._one_euro_x = _OneEuroAxis(
            self.one_euro_min_cutoff, self.one_euro_beta, self.one_euro_d_cutoff
        )
        self._one_euro_y = _OneEuroAxis(
            self.one_euro_min_cutoff, self.one_euro_beta, self.one_euro_d_cutoff
        )
        self._hold_deadband_locked: bool = False
        self._hold_need_relock: bool = False
        self._hold_exit_streak: int = 0
        self._axis_hold_locked: list[bool] = [False, False]
        self._axis_hold_need_relock: list[bool] = [False, False]
        self._axis_hold_enter_streak: list[int] = [0, 0]
        self._axis_hold_exit_streak: list[int] = [0, 0]
        self._vision_outlier_pos: tuple[float, float] | None = None
        self._vision_outlier_streak: int = 0
        self._vision_outlier_ts: float = -1e9

        # 低频慢变拟人弧度状态
        self._arc_target: float = 0.0
        self._arc_cur: float = 0.0
        self._arc_next_ts: float = 0.0

        # 真人连续跟靶生理状态（内圈低频漫游、子运动节律呼吸增益、折返滞后、安全区微停顿、远距起步/过冲、输出层生理微抖）
        self._drift_target: list[float] = [0.0, 0.0]
        self._drift_cur: list[float] = [0.0, 0.0]
        self._drift_next_ts: float = 0.0
        self._pulse_target: float = 1.0
        self._pulse_cur: float = 1.0
        self._pulse_next_ts: float = 0.0
        self._vel_ref_dir: tuple[float, float] = (0.0, 0.0)
        self._reversal_until: float = 0.0
        self._reversal_cooldown_until: float = 0.0
        self._pause_until: float = 0.0
        self._pause_cooldown_until: float = 0.0
        self._pause_count: int = 0
        self._approach_active: bool = False
        self._approach_start_ts: float = 0.0
        self._approach_u0: float = 0.0
        self._approach_dir: tuple[float, float] = (0.0, 0.0)
        self._approach_peak_spd: float = 0.0
        self._overshoot_vec: list[float] = [0.0, 0.0]
        self._overshoot_peak_ts: float = 0.0
        self._overshoot_until: float = 0.0
        self._overshoot_cooldown_until: float = 0.0
        self._tremor_phase: float = 0.0
        self._tremor_env: float = 1.0
        self._tremor_env_target: float = 1.0
        self._tremor_env_next_ts: float = 0.0
        self._tremor_oblique: float = 0.0
        self._tremor_oblique_target: float = 0.0
        self._tremor_oblique_next_ts: float = 0.0
        self._last_tremor_px_s: float = 0.0

        # 遥测时间戳（供 session 日志回写光标观测延迟与发包时序）
        self._last_obs_ts: float | None = None
        self._last_move_ts: float | None = None

        self._consec_locate_fail: int = 0
        self._last_home_ts: float = 0.0
        self._homing_in_progress: bool = False

    # ------------------------------------------------------------------ 模板管理
    @property
    def template(self) -> np.ndarray | None:
        """向后兼容的单模板视图（返回首个有效模板，无模板时为 None）。"""
        return self.templates[0] if self.templates else None

    @template.setter
    def template(self, value: np.ndarray | Sequence[np.ndarray] | None) -> None:
        self._set_templates(value)

    @staticmethod
    def _normalize_templates(
        template: np.ndarray | Sequence[np.ndarray] | None,
    ) -> list[np.ndarray]:
        if template is None:
            return []
        if isinstance(template, np.ndarray):
            return [template] if template.size > 0 and template.ndim in (2, 3) else []
        if isinstance(template, Sequence) and not isinstance(template, (str, bytes, bytearray)):
            out: list[np.ndarray] = []
            for item in template:
                if item is None:
                    continue
                arr = np.asarray(item)
                if arr.size > 0 and arr.ndim in (2, 3):
                    out.append(arr)
            return out
        arr = np.asarray(template)
        return [arr] if arr.size > 0 and arr.ndim in (2, 3) else []

    def _compile_template(self, arr: np.ndarray, *, apply_hotspot: bool) -> dict | None:
        if arr.size == 0 or arr.ndim not in (2, 3):
            return None
        th, tw = arr.shape[:2]
        if th <= 0 or tw <= 0:
            return None
        mask: np.ndarray | None = None
        use_gray = False
        if arr.ndim == 3 and arr.shape[2] == 4:
            bgr = np.ascontiguousarray(arr[:, :, :3])
            alpha = arr[:, :, 3]
            if bool(np.any(alpha <= 127)):
                tpl_m = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
                mask = np.ascontiguousarray(np.where(alpha > 127, 255, 0).astype(np.uint8))
                use_gray = True
            else:
                tpl_m = bgr
        elif arr.ndim == 3 and arr.shape[2] == 3:
            tpl_m = np.ascontiguousarray(arr)
        elif arr.ndim == 2:
            tpl_m = np.ascontiguousarray(arr)
            use_gray = True
        else:
            return None

        # 智能热点：对称方形准心（如 38x38 Mobile_cursor_17.png）始终取中心；
        # 非对称指向指针（如 28x21 手掌取 (3,3)、18x12 系统小箭头 Mobile_cursor_2.png 取 (1,1)）
        is_square_reticle = abs(tw - th) <= 2
        if apply_hotspot and self._hotspot is not None:
            if len(self.templates) <= 1 or (mask is not None and not is_square_reticle):
                hx, hy = self._hotspot
            else:
                hx, hy = tw / 2.0, th / 2.0
        elif apply_hotspot and mask is not None and not is_square_reticle:
            if max(tw, th) <= 20:
                hx, hy = 1.0, 1.0
            else:
                hx, hy = 3.0, 3.0
        else:
            hx, hy = tw / 2.0, th / 2.0

        return {
            "raw": arr,
            "tpl_m": tpl_m,
            "mask": mask,
            "use_gray": use_gray,
            "tw": tw,
            "th": th,
            "hx": float(hx),
            "hy": float(hy),
        }

    def _set_templates(self, template: np.ndarray | Sequence[np.ndarray] | None) -> None:
        raw_list = self._normalize_templates(template)
        self.templates = raw_list
        compiled: list[dict] = []
        for arr in raw_list:
            entry = self._compile_template(arr, apply_hotspot=True)
            if entry is not None:
                compiled.append(entry)
        self._compiled_templates = compiled
        self.templates = [c["raw"] for c in compiled]

    # ------------------------------------------------------------------ 增益与换算
    def _update_gain(self, sent_dx: float, sent_dy: float, real_dx: float, real_dy: float) -> None:
        """在线估计远端每 HID count 对应的真实像素位移（用于 move_to 及窗口化双环）。"""
        if not self.adaptive_gain:
            return
        if abs(sent_dx) >= 3.0 and real_dx * sent_dx > 0.0:
            gx = real_dx / float(sent_dx)
            if DEFAULT_GAIN_MIN <= gx <= DEFAULT_GAIN_MAX:
                self._gain_x = (1.0 - DEFAULT_GAIN_EMA) * self._gain_x + DEFAULT_GAIN_EMA * gx
                self.stats["gain_x"] = round(self._gain_x, 3)
        if abs(sent_dy) >= 3.0 and real_dy * sent_dy > 0.0:
            gy = real_dy / float(sent_dy)
            if DEFAULT_GAIN_MIN <= gy <= DEFAULT_GAIN_MAX:
                self._gain_y = (1.0 - DEFAULT_GAIN_EMA) * self._gain_y + DEFAULT_GAIN_EMA * gy
                self.stats["gain_y"] = round(self._gain_y, 3)

    def _px_to_hid_step(self, dx_px: float, dy_px: float, ex: float, ey: float) -> tuple[int, int]:
        """将目标像素步长按在线增益换算为 HID 相对计数，并避免零步长卡死。"""
        ix = int(round(dx_px / self._gain_x))
        iy = int(round(dy_px / self._gain_y))
        if ix == 0 and iy == 0:
            ix = 1 if ex > 0 else (-1 if ex < 0 else 0)
            iy = 1 if ey > 0 else (-1 if ey < 0 else 0)
        return ix, iy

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
                self._frame_size = (int(frame.shape[1]), int(frame.shape[0]))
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

    @staticmethod
    def _match_entry_peaks(
        sub: np.ndarray,
        sub_gray: np.ndarray | None,
        ox: int,
        oy: int,
        entry: dict,
        threshold: float,
        max_peaks: int,
    ) -> list[tuple[float, float, float]]:
        th, tw = entry["th"], entry["tw"]
        if sub.shape[0] < th or sub.shape[1] < tw:
            return []
        tpl_m = entry["tpl_m"]
        mask = entry["mask"]
        if entry["use_gray"]:
            sub_m = (
                sub_gray
                if sub_gray is not None
                else (cv2.cvtColor(sub, cv2.COLOR_BGR2GRAY) if sub.ndim == 3 else sub)
            )
        else:
            sub_m = sub
            if sub_m.ndim == 2 and tpl_m.ndim == 3:
                sub_m = cv2.cvtColor(sub_m, cv2.COLOR_GRAY2BGR)
        if sub_m.dtype != tpl_m.dtype:
            sub_m = sub_m.astype(tpl_m.dtype)

        try:
            if mask is not None:
                res = cv2.matchTemplate(sub_m, tpl_m, cv2.TM_CCOEFF_NORMED, mask=mask)
            else:
                res = cv2.matchTemplate(sub_m, tpl_m, cv2.TM_CCOEFF_NORMED)
        except cv2.error:
            return []

        hx, hy = entry["hx"], entry["hy"]
        peaks: list[tuple[float, float, float]] = []
        work = np.nan_to_num(res, nan=-1.0, posinf=-1.0, neginf=-1.0)
        for _ in range(max(1, int(max_peaks))):
            _minv, maxv, _minl, maxl = cv2.minMaxLoc(work)
            if not np.isfinite(maxv) or maxv < threshold:
                break
            cx = maxl[0] + ox + hx
            cy = maxl[1] + oy + hy
            peaks.append((float(maxv), float(cx), float(cy)))
            sx0 = max(0, maxl[0] - tw // 2)
            sy0 = max(0, maxl[1] - th // 2)
            sx1 = min(work.shape[1], maxl[0] + tw // 2 + 1)
            sy1 = min(work.shape[0], maxl[1] + th // 2 + 1)
            work[sy0:sy1, sx0:sx1] = -1.0
        return peaks

    def match_template_peaks(
        self, frame, template=None, roi=None, threshold: float | None = None, max_peaks: int = 4
    ):
        """返回按置信度降序的 ``[(score, cx, cy), ...]``，支持多模板与 4 通道 BGRA 掩码。"""
        if frame is None:
            return []
        use_self = template is None
        if use_self:
            entries = self._compiled_templates
        else:
            raw_list = self._normalize_templates(template)
            entries = [
                e
                for e in (self._compile_template(a, apply_hotspot=False) for a in raw_list)
                if e is not None
            ]
        if not entries:
            return []
        threshold = self.locate_conf if threshold is None else float(threshold)

        if roi is not None:
            x0, y0, x1, y1 = self._clamp_roi(roi, frame.shape)
            sub = frame[y0:y1, x0:x1]
            ox, oy = x0, y0
        else:
            sub = frame
            ox = oy = 0

        need_gray = any(e["use_gray"] for e in entries)
        sub_gray = (
            (cv2.cvtColor(sub, cv2.COLOR_BGR2GRAY) if sub.ndim == 3 else sub)
            if need_gray
            else None
        )

        best_peaks: list[tuple[float, float, float]] = []
        best_score = -1.0
        for entry in entries:
            peaks = self._match_entry_peaks(sub, sub_gray, ox, oy, entry, threshold, max_peaks)
            if peaks and peaks[0][0] > best_score:
                best_score = peaks[0][0]
                best_peaks = peaks
        return best_peaks

    @staticmethod
    def _is_ambiguous(peaks) -> bool:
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
        """微动帧差定位：找「动了的那个小块」的质心，沿位移方向取新位置。"""
        if before is None or after is None or before.shape != after.shape:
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
        if self.template is None:
            max_area = min(max_area, DEFAULT_MOTION_NO_TPL_MAX_AREA)
        tpl_area = (
            float(self.template.shape[0] * self.template.shape[1])
            if self.template is not None
            else 0.0
        )

        candidates: list[tuple[float, float, float]] = []
        for idx in range(1, count):
            area = float(comp_stats[idx, cv2.CC_STAT_AREA])
            if area < DEFAULT_MOTION_MIN_AREA or area > max_area:
                continue
            bw = float(comp_stats[idx, cv2.CC_STAT_WIDTH])
            bh = float(comp_stats[idx, cv2.CC_STAT_HEIGHT])
            if bw <= 0 or bh <= 0:
                continue
            if self.template is None and max(bw, bh) > DEFAULT_MOTION_NO_TPL_MAX_SIDE:
                continue
            if max(bw, bh) / min(bw, bh) > 4.0:
                continue
            candidates.append((float(centroids[idx][0]), float(centroids[idx][1]), area))
        if not candidates:
            return LocateResult(0, 0, 0.0, "none")

        best = None
        if hint is not None:
            sx, sy = expected_shift or (0.0, 0.0)
            ex, ey = hint[0] + sx, hint[1] + sy
            nearest = min(candidates, key=lambda c: math.hypot(c[0] - ex, c[1] - ey))
            if math.hypot(nearest[0] - ex, nearest[1] - ey) <= max_shift:
                best = nearest
        elif expected_shift and len(candidates) >= 2:
            dx, dy = float(expected_shift[0]), float(expected_shift[1])
            norm = math.hypot(dx, dy)
            if norm > 1e-6:
                best = max(candidates, key=lambda c: (c[0] * dx + c[1] * dy) / norm)
        if best is None:
            if tpl_area > 0:
                best = min(candidates, key=lambda c: abs(c[2] - tpl_area))
            else:
                best = candidates[0]

        cx, cy, area = best
        score = 1.0 if tpl_area <= 0 else max(0.0, 1.0 - abs(area - tpl_area) / tpl_area)
        return LocateResult(cx, cy, float(score), "motion")

    def locate_cursor(
        self,
        frame: np.ndarray | None = None,
        hint: tuple[float, float] | None = None,
        allow_probe: bool = True,
    ) -> LocateResult:
        """定位光标：先局部/全局多模板匹配，失败或多候选再走微动帧差。"""
        frame = frame if frame is not None else self._wait_frame()
        if frame is None:
            self.stats["locate_fail"] += 1
            return LocateResult(0, 0, 0.0, "none")

        if self.templates:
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

        before = frame
        dx, dy = self.probe_step
        try:
            self.client.move_rel(dx, dy)
        except Exception:
            self.stats["locate_fail"] += 1
            return LocateResult(0, 0, 0.0, "none")

        if self.settle_delay_s > 0.0:
            self._sleep(self.settle_delay_s)

        after = None
        for _ in range(2):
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

    # ------------------------------------------------------------------ 同步定点移动（兼容 move_to / click_at）
    def _normal_jitter(self, err: float) -> float:
        """法线方向的抖动幅度：中远距离最大，临近目标归零（供 move_to 兼容使用）。"""
        if self.jitter_px <= 0 or err <= self.jitter_min_dist:
            return 0.0
        span = self.jitter_full_dist - self.jitter_min_dist
        ramp = min(1.0, (err - self.jitter_min_dist) / span)
        return self.rng.gauss(0.0, self.jitter_px * ramp)

    def move_to(
        self,
        target_x: float,
        target_y: float,
        *,
        max_iters: int | None = None,
        start: tuple[float, float] | None = None,
    ) -> MoveStats:
        """同步闭环把光标移到静态目标点（用于定点点击与兼容旧测试）。"""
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
            if err <= self.settle_px or err <= 1e-6:
                stats.converged = True
                stats.err_end = 0.0 if err <= 1e-6 else err
                self.stats["last_err"] = stats.err_end
                return stats

            step = min(err * self.damping, self.max_step_px, err)
            ux, uy = ex / err, ey / err
            off = self._normal_jitter(err)
            dx = ux * step + (-uy) * off
            dy = uy * step + (ux) * off
            ix, iy = self._px_to_hid_step(dx, dy, ex, ey)
            prev_frame = self._current_frame()
            if prev_frame is None:
                prev_frame = self._wait_frame()
            try:
                self.client.move_rel(ix, iy)
            except Exception:
                stats.converged = False
                stats.err_end = err
                return stats
            stats.sent.append((ix, iy))
            self.stats["moves"] += 1

            if self.settle_delay_s > 0.0:
                self._sleep(self.settle_delay_s)

            prev_fid = self._last_frame_id
            frame = self._wait_frame()
            if self._last_frame_id == prev_fid:
                frame = self._wait_frame()

            pred_x = cur[0] + ix * self._gain_x
            pred_y = cur[1] + iy * self._gain_y
            if not self.templates and prev_frame is not None and frame is not None:
                loc = self.locate_by_motion(
                    prev_frame,
                    frame,
                    hint=cur,
                    expected_shift=(ix * self._gain_x, iy * self._gain_y),
                    max_shift=abs(ix * self._gain_x) + abs(iy * self._gain_y) + 48.0,
                )
                if loc.ok:
                    self.stats["locate_ok"] += 1
                    self.stats["locate_motion"] += 1
                else:
                    loc = self.locate_cursor(frame, hint=(pred_x, pred_y), allow_probe=True)
            else:
                loc = self.locate_cursor(frame, hint=(pred_x, pred_y), allow_probe=False)
                if not loc.ok:
                    loc = self.locate_cursor(frame, hint=None, allow_probe=False)
                if not loc.ok:
                    loc = self.locate_cursor(frame, hint=(pred_x, pred_y), allow_probe=True)
            if not loc.ok:
                stats.locate_failures += 1
                stats.converged = False
                stats.err_end = err
                return stats
            self._update_gain(ix, iy, loc.x - cur[0], loc.y - cur[1])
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
        limit = self.rng.uniform(3.0, max(3.0, self.click_offset_max))
        sigma = limit / 2.0

        def _one() -> float:
            return max(-limit, min(limit, self.rng.gauss(0.0, sigma)))

        return _one(), _one()

    def click_at(self, target_x: float, target_y: float, *, move: bool = True) -> bool:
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
    def _reset_dual_loop_state(self, init_pos: tuple[float, float] | None) -> None:
        now = self._clock()
        with self._lock:
            self._est_pos = [float(init_pos[0]), float(init_pos[1])] if init_pos is not None else None
            self._est_vel = [0.0, 0.0]
            self._rem_cnt = [0.0, 0.0]
            self._cum_cnt = [0, 0]
            self._abs_cum_cnt = [0, 0]
            self._est_history.clear()
            if self._est_pos is not None:
                self._est_history.append((now, self._est_pos[0], self._est_pos[1], 0, 0, 0, 0))
            self._est_latency_s = self.hardware_latency_s
            self.stats["est_latency_ms"] = round(self._est_latency_s * 1000.0, 1)
            self._gain_rls_p = [0.02, 0.02]
            self._gain_mismatch_streak = [0, 0]
            self._gain_last_upd = [-1e9, -1e9]
            self._obs_ring.clear()
            self._lat_obs_ring.clear()
            self._last_lat_upd_ts = now
            self._last_gain_jump_ts = -1e9
            self._drift_ema = [0.0, 0.0]
            self._target_acc = (0.0, 0.0)
            self._prev_inst_vel = None
            self._target_noise_px = 0.0
            self._ff_coherence = 1.0
            self._in_hold = False
            self._one_euro_x.reset(init_pos[0] if init_pos is not None else None)
            self._one_euro_y.reset(init_pos[1] if init_pos is not None else None)
            self._hold_deadband_locked = False
            self._hold_need_relock = False
            self._hold_exit_streak = 0
            self._axis_hold_locked = [False, False]
            self._axis_hold_need_relock = [False, False]
            self._axis_hold_enter_streak = [0, 0]
            self._axis_hold_exit_streak = [0, 0]
            self._vision_outlier_pos = None
            self._vision_outlier_streak = 0
            self._vision_outlier_ts = -1e9
            self._consec_locate_fail = 0
            self._arc_cur = 0.0
            self._arc_target = 0.0
            self._arc_next_ts = now + self.rng.uniform(0.35, 0.65)
            self._drift_cur = [0.0, 0.0]
            self._drift_target = [0.0, 0.0]
            self._drift_next_ts = now + self.rng.uniform(0.8, 1.6)
            self._pulse_cur = 1.0
            self._pulse_target = 1.0
            self._pulse_next_ts = now + self.rng.uniform(0.32, 0.72)
            self._vel_ref_dir = (0.0, 0.0)
            self._reversal_until = 0.0
            self._reversal_cooldown_until = 0.0
            self._pause_until = 0.0
            self._pause_cooldown_until = now + 0.35 if self.human_pursuit_enabled else 0.0
            self._pause_count = 0
            self._approach_active = False
            self._approach_start_ts = 0.0
            self._approach_u0 = 0.0
            self._approach_dir = (0.0, 0.0)
            self._approach_peak_spd = 0.0
            self._overshoot_vec = [0.0, 0.0]
            self._overshoot_peak_ts = 0.0
            self._overshoot_until = 0.0
            self._overshoot_cooldown_until = 0.0
            self._tremor_phase = self.rng.uniform(0.0, math.tau) if self.human_pursuit_enabled else 0.0
            self._tremor_env = 1.0
            self._tremor_env_target = 1.0
            self._tremor_env_next_ts = now
            self._tremor_oblique = 0.0
            self._tremor_oblique_target = 0.0
            self._tremor_oblique_next_ts = now
            self._last_tremor_px_s = 0.0
            self._high_conf_anchor = None
            self._target_bounds = None
            self._last_obs_ts = now if init_pos is not None else None
            self._last_move_ts = None

    def start(self, game_type: str | None = None, phase: str | None = None) -> bool:
        """进入接管：发 start，定位首帧光标，启动双环（100 Hz 运动 + 视觉闭环）线程。"""
        self.client.start(game_type=game_type, phase=phase)
        loc = self.locate_cursor()
        init_pos = (loc.x, loc.y) if loc.ok else None
        self.cursor = init_pos
        self._reset_dual_loop_state(init_pos)
        with self._lock:
            self._active = True
            self._stop.clear()
            if self._thread is None or not self._thread.is_alive():
                self._thread = threading.Thread(
                    target=self._motion_worker, daemon=True, name="RemoteMotion100Hz"
                )
                self._thread.start()
            if self._vision_thread is None or not self._vision_thread.is_alive():
                self._vision_thread = threading.Thread(
                    target=self._vision_worker, daemon=True, name="RemoteVisionLoop"
                )
                self._vision_thread.start()
        return loc.ok

    def pause_tracking(self) -> None:
        """暂停鼠标跟随输出（清空目标并归零速度），但保持接管通道与心跳不断开（用于测谎结束关弹窗）。"""
        with self._lock:
            self._target = None
            self._smooth_target = None
            self._target_vel = (0.0, 0.0)
            self._target_acc = (0.0, 0.0)
            self._est_vel = [0.0, 0.0]
            self._rem_cnt = [0.0, 0.0]
            self._want_click = False
            self._in_hold = False
            self._one_euro_x.reset(None)
            self._one_euro_y.reset(None)
            self._hold_deadband_locked = False
            self._hold_need_relock = False
            self._hold_exit_streak = 0
            self._axis_hold_locked = [False, False]
            self._axis_hold_need_relock = [False, False]
            self._axis_hold_enter_streak = [0, 0]
            self._axis_hold_exit_streak = [0, 0]

    def end(self, reason: str | None = None) -> None:
        """结束接管：停双环线程并归还控制权。幂等。"""
        with self._lock:
            self._active = False
            self._stop.set()
            self._wake.set()
            m_thread = self._thread
            v_thread = self._vision_thread
            self._thread = None
            self._vision_thread = None
        cur_th = threading.current_thread()
        for th in (m_thread, v_thread):
            if th is not None and th.is_alive() and th is not cur_th:
                th.join(timeout=1.0)
        try:
            self.client.end(reason=reason)
        except Exception:
            pass

    @property
    def active(self) -> bool:
        with self._lock:
            return self._active

    # ------------------------------------------------------------------ 目标提交（α-β 滤波 + 低置信保护 + 石盘围栏）
    def submit_target(
        self,
        x: float,
        y: float,
        *,
        click: bool = False,
        confidence: float = 1.0,
        bounds: tuple[float, float, float, float] | None = None,
    ) -> None:
        """提交最新目标（非阻塞）。用 α-β 滤波消除检测抖动，并防低置信飘框与越出石盘框。

        bounds: 可选石盘 ROI `(x, y, w, h)`，目标与预测点均严格钳制在其内缩安全区内。
        """
        nx, ny = float(x), float(y)
        conf = float(confidence)
        now = self._clock()
        with self._lock:
            if bounds is not None and len(bounds) == 4:
                bx, by, bw, bh = [float(v) for v in bounds]
                if bw > 40.0 and bh > 40.0:
                    pad = 14.0
                    self._target_bounds = (bx + pad, by + pad, bx + bw - pad, by + bh - pad)
            if self._target_bounds is not None:
                x0, y0, x1, y1 = self._target_bounds
                nx = max(x0, min(x1, nx))
                ny = max(y0, min(y1, ny))

            # 低置信度飘框保护：conf < 0.42（COAST/弱检）偏离高置信锚点 >38px 时阻尼回拉，防被假框拽出图形
            low_conf = conf < 0.42
            if not low_conf:
                self._high_conf_anchor = (nx, ny)
            elif self._high_conf_anchor is not None:
                ax, ay = self._high_conf_anchor
                dev = math.hypot(nx - ax, ny - ay)
                if dev > 38.0:
                    blend = 0.30
                    nx = ax + (nx - ax) * blend
                    ny = ay + (ny - ay) * blend

            if self._smooth_target is None or (now - self._target_ts) > 0.35:
                self._one_euro_x.reset(nx)
                self._one_euro_y.reset(ny)
                self._smooth_target = (nx, ny)
                self._target_vel = (0.0, 0.0)
                self._target_acc = (0.0, 0.0)
                self._prev_inst_vel = None
                self._ff_coherence = 0.0
            else:
                dt = max(0.005, min(0.25, now - self._target_ts))
                sx, sy = self._smooth_target
                vx, vy = self._target_vel
                ax_t, ay_t = self._target_acc
                prev_raw = self._target if self._target is not None else (sx, sy)
                inst_vx = (nx - prev_raw[0]) / dt
                inst_vy = (ny - prev_raw[1]) / dt
                inst_spd = math.hypot(inst_vx, inst_vy)
                prev_spd = math.hypot(vx, vy)
                # 预测当前平滑目标
                px = sx + vx * dt
                py = sy + vy * dt
                rmag_raw = math.hypot(nx - px, ny - py)
                if rmag_raw > 45.0:
                    # 阶跃大跳/重锁：同步重置 One-Euro 与目标速度/加速度/前馈一致性，杜绝阶跃滞后与超调
                    self._one_euro_x.reset(nx)
                    self._one_euro_y.reset(ny)
                    self._smooth_target = (nx, ny)
                    self._target_vel = (0.0, 0.0)
                    self._target_acc = (0.0, 0.0)
                    self._prev_inst_vel = None
                    self._ff_coherence = 0.0
                else:
                    # One-Euro 速度自适应前置平滑：低速/静止压掉 2~5px 检测框抖动，高速自动放开零滞后
                    if self.one_euro_enabled:
                        self._one_euro_x.min_cutoff = self.one_euro_min_cutoff
                        self._one_euro_x.beta = self.one_euro_beta
                        self._one_euro_x.d_cutoff = self.one_euro_d_cutoff
                        self._one_euro_y.min_cutoff = self.one_euro_min_cutoff
                        self._one_euro_y.beta = self.one_euro_beta
                        self._one_euro_y.d_cutoff = self.one_euro_d_cutoff
                        fx = self._one_euro_x.filter(nx, dt)
                        fy = self._one_euro_y.filter(ny, dt)
                    else:
                        fx, fy = nx, ny
                    rx = fx - px
                    ry = fy - py
                    rmag = math.hypot(rx, ry)

                    # 在线估计检测二阶抖动噪声底（基于原始输入）：匀速斜坡=0、实机YOLO框抖动≈1.5~4.5px
                    if self._prev_inst_vel is not None:
                        d2_px = 0.5 * math.hypot(
                            inst_vx - self._prev_inst_vel[0],
                            inst_vy - self._prev_inst_vel[1],
                        ) * dt
                        noise_sample = min(6.0, d2_px)
                        n_tau = 0.18 if noise_sample > self._target_noise_px else 0.45
                        na = 1.0 - math.exp(-dt / n_tau)
                        self._target_noise_px += na * (noise_sample - self._target_noise_px)
                    self._prev_inst_vel = (inst_vx, inst_vy)
                    noise_blend = max(0.0, min(1.0, (self._target_noise_px - 0.55) / 1.25))

                    if rmag >= (1.2 + 0.8 * noise_blend) or prev_spd > 25.0 or (self.one_euro_enabled and rmag >= 0.35):
                        # 前馈方向一致性门控：平滑运动迅速恢复至 1.0，急折返/急刹立刻降权防甩飞
                        coh_target = 1.0
                        if prev_spd > 45.0 and inst_spd > 45.0:
                            cos_align = (inst_vx * vx + inst_vy * vy) / (inst_spd * prev_spd)
                            if cos_align < 0.35:
                                coh_target = max(0.0, (cos_align + 0.35) / 0.70)
                        elif prev_spd > 65.0 and inst_spd < 0.30 * prev_spd:
                            coh_target = 0.25
                        if low_conf:
                            coh_target *= 0.45
                        coh_tau = 0.018 if coh_target < self._ff_coherence else 0.085
                        coh_a = 1.0 - math.exp(-dt / coh_tau)
                        self._ff_coherence += coh_a * (coh_target - self._ff_coherence)

                        # 噪声自适应临界阻尼 α-β 滤波：干净轨迹低滞后，实机 YOLO 抖动自动加厚滤波带宽
                        tau = self.target_smooth_s + 0.032 * noise_blend
                        if tau <= 1e-4:
                            alpha, beta = 1.0, 1.0
                        else:
                            theta = math.exp(-dt / tau)
                            alpha = max(0.25, min(1.0, 1.0 - theta * theta))
                            beta = (1.0 - theta) * (1.0 - theta)
                        if low_conf:
                            alpha *= 0.55
                            beta *= 0.45
                        new_sx = px + alpha * rx
                        new_sy = py + alpha * ry
                        new_vx = vx + (beta / dt) * rx
                        new_vy = vy + (beta / dt) * ry
                        if low_conf:
                            new_vx *= 0.65
                            new_vy *= 0.65
                        spd = math.hypot(new_vx, new_vy)
                        if spd > DEFAULT_MAX_TARGET_SPEED_PX_S:
                            sc = DEFAULT_MAX_TARGET_SPEED_PX_S / spd
                            new_vx *= sc
                            new_vy *= sc

                        # 低通平滑加速度（仅在干净低噪轨迹生效；噪声高时门控抑制，杜绝二阶微分放大框抖动）
                        raw_ax = (new_vx - vx) / dt
                        raw_ay = (new_vy - vy) / dt
                        acc_a = 1.0 - math.exp(-dt / 0.048)
                        new_ax = ax_t + acc_a * (raw_ax - ax_t)
                        new_ay = ay_t + acc_a * (raw_ay - ay_t)
                        if low_conf or coh_target < 0.5:
                            new_ax *= 0.4
                            new_ay *= 0.4
                        amag = math.hypot(new_ax, new_ay)
                        max_acc = 2200.0
                        if amag > max_acc:
                            sc_a = max_acc / amag
                            new_ax *= sc_a
                            new_ay *= sc_a

                        self._smooth_target = (new_sx, new_sy)
                        self._target_vel = (new_vx, new_vy)
                        self._target_acc = (new_ax, new_ay)
                    else:
                        # 目标静止小噪声：速度与加速度平滑归零
                        decay = math.exp(-dt / 0.04)
                        self._target_vel = (vx * decay, vy * decay)
                        self._target_acc = (ax_t * decay, ay_t * decay)
                        self._ff_coherence *= math.exp(-dt / 0.06)

            self._target = (nx, ny)
            self._target_ts = now
            self._target_seq += 1
            if click:
                self._want_click = True
                self._clicked_seq = -1
        self._wake.set()

    # ------------------------------------------------------------------ Smith 预估器历史插值 + 在线延迟/增益估计
    def _lookup_delayed_est_locked(
        self, target_t: float
    ) -> tuple[float, float, float, float, float, float] | None:
        """从历史缓冲线性插值出 `target_t` 时刻的预测位置、累计计数与累计绝对步数。"""
        hist = self._est_history
        if not hist:
            return None
        if target_t <= hist[0][0]:
            _, ex, ey, cx, cy, acx, acy = hist[0]
            return ex, ey, float(cx), float(cy), float(acx), float(acy)
        if target_t >= hist[-1][0]:
            _, ex, ey, cx, cy, acx, acy = hist[-1]
            return ex, ey, float(cx), float(cy), float(acx), float(acy)
        for i in range(len(hist) - 1, 0, -1):
            t1, x1, y1, c1x, c1y, a1x, a1y = hist[i]
            t0, x0, y0, c0x, c0y, a0x, a0y = hist[i - 1]
            if t0 <= target_t <= t1:
                span = max(1e-6, t1 - t0)
                u = (target_t - t0) / span
                return (
                    x0 + u * (x1 - x0),
                    y0 + u * (y1 - y0),
                    c0x + u * (c1x - c0x),
                    c0y + u * (c1y - c0y),
                    a0x + u * (a1x - a0x),
                    a0y + u * (a1y - a0y),
                )
        _, ex, ey, cx, cy, acx, acy = hist[-1]
        return ex, ey, float(cx), float(cy), float(acx), float(acy)

    def _reproject_inflight_gain_locked(
        self,
        t_delayed: float,
        del_cx: float,
        del_cy: float,
        dgx: float,
        dgy: float,
        fw: int,
        fh: int,
    ) -> None:
        """增益更新后，按新增益重投影 [t_obs - L, t_obs] 在途管线计数，消除 Smith 漂移尖峰。"""
        if abs(dgx) < 1e-9 and abs(dgy) < 1e-9:
            return
        if self._est_pos is not None:
            inflight_x = float(self._cum_cnt[0]) - del_cx
            inflight_y = float(self._cum_cnt[1]) - del_cy
            self._est_pos[0] = max(0.0, min(fw - 1.0, self._est_pos[0] + inflight_x * dgx))
            self._est_pos[1] = max(0.0, min(fh - 1.0, self._est_pos[1] + inflight_y * dgy))
        if self._est_history:
            reproj: deque[tuple[float, float, float, int, int, int, int]] = deque(
                maxlen=self._est_history.maxlen
            )
            for ht, hx, hy, hcx, hcy, hacx, hacy in self._est_history:
                if ht >= t_delayed:
                    hx = max(0.0, min(fw - 1.0, hx + (float(hcx) - del_cx) * dgx))
                    hy = max(0.0, min(fh - 1.0, hy + (float(hcy) - del_cy) * dgy))
                reproj.append((ht, hx, hy, hcx, hcy, hacx, hacy))
            self._est_history = reproj

    def _update_gain_rls_locked(
        self,
        t_obs: float,
        obs_x: float,
        obs_y: float,
        est_dx: float,
        est_dy: float,
        del_cx: float,
        del_cy: float,
        del_acx: float,
        del_acy: float,
        fw: int,
        fh: int,
    ) -> None:
        """独立分轴抗 UVC 抖动 RLS 增益估计（[0.35, 4.5] + 长窗口单调门控 + 同向漂移一致阶跃确认 + 速度相关方差）。"""
        ring = self._obs_ring
        old_gx, old_gy = self._gain_x, self._gain_y
        cur_obs = (obs_x, obs_y)
        cur_est = (est_dx, est_dy)
        cur_del = (del_cx, del_cy)
        cur_abs = (del_acx, del_acy)
        gains = [old_gx, old_gy]

        for ax in (0, 1):
            st_abs = abs(self._gain_mismatch_streak[ax])
            in_jump = st_abs >= 2
            if in_jump:
                min_cooldown = 0.045
                min_dt_pair = 0.055
                min_mono = 0.80
                min_dc = 7.0
                min_dc_hi = 5.0
                min_do_hi = 14.0
            elif st_abs == 1:
                # 首次发现大偏差：保持足够窗口宽度 (>=120ms) 抗 UVC 抖动，同时缩短复核冷却快速确认真阶跃
                min_cooldown = 0.055
                min_dt_pair = 0.120
                min_mono = 0.86
                min_dc = 11.0
                min_dc_hi = 8.0
                min_do_hi = 20.0
            else:
                min_cooldown = 0.105
                min_dt_pair = 0.145
                min_mono = 0.88
                min_dc = 12.0
                min_dc_hi = 9.0
                min_do_hi = 24.0
            if (t_obs - self._gain_last_upd[ax]) < min_cooldown:
                continue
            anchor = None
            for i in range(len(ring) - 1, -1, -1):
                entry = ring[i]
                dt_pair = t_obs - entry[0]
                if dt_pair < min_dt_pair:
                    continue
                if dt_pair > 0.65:
                    break
                dc = cur_del[ax] - entry[3 + ax]
                dpath = cur_abs[ax] - entry[5 + ax]
                do_cand = cur_obs[ax] - entry[1 + ax]
                if (
                    dpath > 1e-6
                    and (abs(dc) / dpath) >= min_mono
                    and (abs(dc) >= min_dc or (abs(dc) >= min_dc_hi and abs(do_cand) >= min_do_hi))
                ):
                    anchor = (entry[1 + ax], dc, dt_pair)
                    break
            if anchor is None:
                continue

            obs_ref, dc, dt_pair = anchor
            do = cur_obs[ax] - obs_ref
            if do * dc <= 0.0:
                continue
            g_meas = do / dc
            if not (DEFAULT_GAIN_MIN <= g_meas <= DEFAULT_GAIN_MAX):
                continue

            g_cur = gains[ax]
            rel_err = abs(g_meas - g_cur) / max(DEFAULT_GAIN_MIN, g_cur)
            err_px = do - g_cur * dc
            axis_drift = cur_obs[ax] - cur_est[ax]
            # 真实增益阶跃必然同时产生：>25% 相对增益误差 + 显著像素残差 + 同向 Smith 漂移；
            # 实机 ±18~24ms UVC 帧到达抖动为零均值小漂移，天然被漂移一致性门控拦截！
            drift_consistent = (
                abs(err_px) >= 6.0
                and abs(axis_drift) >= 4.5
                and (axis_drift * err_px) > 0.0
            )
            err_sign = 1 if g_meas > g_cur else -1
            if rel_err > 0.25 and (drift_consistent or in_jump):
                prev_st = self._gain_mismatch_streak[ax]
                if prev_st * err_sign > 0:
                    self._gain_mismatch_streak[ax] = prev_st + err_sign
                else:
                    self._gain_mismatch_streak[ax] = err_sign
            else:
                self._gain_mismatch_streak[ax] = 0
            confirmed_jump = abs(self._gain_mismatch_streak[ax]) >= 2
            if confirmed_jump:
                self._gain_rls_p[ax] = max(self._gain_rls_p[ax], 0.058)

            lam = 0.78 if confirmed_jump else 0.90
            p_pred = min(0.08, self._gain_rls_p[ax] / lam)
            # 物理测量方差：包含模板定位底噪 + 实机 UVC ~16ms 帧时间戳抖动带来的速度相关误差
            v_obs = abs(do) / max(0.06, dt_pair)
            sigma_px = 3.5 + 0.018 * v_obs
            r_base = sigma_px * sigma_px
            if confirmed_jump:
                r_eff = 3.5
                step_lo, step_hi = 0.50, 1.60
            else:
                scale = max(10.0, abs(dc) * g_cur * 0.45)
                excess = max(0.0, abs(err_px) / scale - 1.0)
                r_eff = r_base * (1.0 + excess * excess)
                step_lo, step_hi = 0.92, 1.08
            denom = r_eff + dc * dc * p_pred
            k_rls = (p_pred * dc) / max(1e-9, denom)
            g_cand = g_cur + k_rls * err_px
            g_cand = max(g_cur * step_lo, min(g_cur * step_hi, g_cand))
            g_new = max(DEFAULT_GAIN_MIN, min(DEFAULT_GAIN_MAX, g_cand))
            self._gain_rls_p[ax] = max(1e-5, (1.0 - k_rls * dc) * p_pred)
            self._gain_last_upd[ax] = t_obs
            if abs(g_new - g_cur) >= 0.004:
                gains[ax] = g_new

        dgx = gains[0] - old_gx
        dgy = gains[1] - old_gy
        if abs(dgx) >= 1e-6 or abs(dgy) >= 1e-6:
            self._gain_x = gains[0]
            self._gain_y = gains[1]
            self.stats["gain_x"] = round(self._gain_x, 3)
            self.stats["gain_y"] = round(self._gain_y, 3)
            if abs(dgx) > 0.025 * old_gx or abs(dgy) > 0.025 * old_gy:
                self._reproject_inflight_gain_locked(
                    t_obs - self._est_latency_s, del_cx, del_cy, dgx, dgy, fw, fh
                )
            if abs(dgx) > 0.20 * old_gx:
                self._drift_ema[0] *= 0.35
                self._last_gain_jump_ts = t_obs
            elif abs(dgx) > 0.12 * old_gx:
                self._drift_ema[0] *= 0.35
            if abs(dgy) > 0.20 * old_gy:
                self._drift_ema[1] *= 0.35
                self._last_gain_jump_ts = t_obs
            elif abs(dgy) > 0.12 * old_gy:
                self._drift_ema[1] *= 0.35

    def _update_online_latency_locked(self, t_obs: float) -> None:
        """有界慢速在线延迟估计（[60, 160] ms + 变化率限幅）：分轴去均值归一化互相关，天然对增益失配免疫。"""
        if not self.adaptive_latency or self.hardware_latency_s < 0.030:
            return
        if (t_obs - self._last_gain_jump_ts) < 0.20 or max(abs(self._gain_mismatch_streak[0]), abs(self._gain_mismatch_streak[1])) >= 2:
            return
        dt_upd = t_obs - self._last_lat_upd_ts
        if dt_upd < 0.14:
            return
        obs = self._lat_obs_ring
        hist = self._est_history
        if len(obs) < 12 or len(hist) < 25:
            return
        lat_lo, lat_hi = self.latency_bounds_s
        # 确保命令历史覆盖最早观测往前 lat_hi
        if hist[0][0] > (obs[0][0] - lat_hi - 0.01):
            return

        # 构造 2 帧步长（~50ms）观测位移序列，检查激励充分性（匀速直线/静止无变向激励时跳过，杜绝误估）
        step_k = 2
        pairs: list[tuple[float, float, float, float]] = []  # (t_prev, t_cur, dox, doy)
        for i in range(step_k, len(obs)):
            t0, x0, y0 = obs[i - step_k]
            t1, x1, y1 = obs[i]
            if 0.03 <= (t1 - t0) <= 0.12:
                pairs.append((t0, t1, x1 - x0, y1 - y0))
        if len(pairs) < 8:
            return

        m = float(len(pairs))
        ax_list = [p[2] for p in pairs]
        ay_list = [p[3] for p in pairs]
        mx = sum(ax_list) / m
        my = sum(ay_list) / m
        ax_zm = [v - mx for v in ax_list]
        ay_zm = [v - my for v in ay_list]
        var_x = sum(v * v for v in ax_zm) / m
        var_y = sum(v * v for v in ay_zm) / m
        energy = (sum(v * v for v in ax_list) + sum(v * v for v in ay_list)) / m
        # 必须既有足够运动幅值又有明显速度/方向变化（防止匀速斜坡或静止噪声误估延迟）
        if energy < 25.0 or (var_x + var_y) < 14.0:
            return

        # 5 ms 网格扫描 [lat_lo, lat_hi] + 抛物线子采样细化
        n_grid = int(round((lat_hi - lat_lo) / 0.005)) + 1
        cands = [lat_lo + i * 0.005 for i in range(n_grid)]
        scores: list[float] = []
        norm_ax = math.sqrt(max(1e-9, sum(v * v for v in ax_zm)))
        norm_ay = math.sqrt(max(1e-9, sum(v * v for v in ay_zm)))

        for cand_l in cands:
            bx_list: list[float] = []
            by_list: list[float] = []
            valid = True
            for t0, t1, _, _ in pairs:
                d0 = self._lookup_delayed_est_locked(t0 - cand_l)
                d1 = self._lookup_delayed_est_locked(t1 - cand_l)
                if d0 is None or d1 is None:
                    valid = False
                    break
                bx_list.append(d1[2] - d0[2])
                by_list.append(d1[3] - d0[3])
            if not valid:
                scores.append(-1.0)
                continue

            num_score = 0.0
            den_w = 0.0
            if var_x >= 6.0:
                mbx = sum(bx_list) / m
                bx_zm = [v - mbx for v in bx_list]
                nbx = math.sqrt(sum(v * v for v in bx_zm))
                if nbx > 1e-4:
                    cx = sum(a * b for a, b in zip(ax_zm, bx_zm)) / (norm_ax * nbx)
                    num_score += var_x * cx
                    den_w += var_x
            if var_y >= 6.0:
                mby = sum(by_list) / m
                by_zm = [v - mby for v in by_list]
                nby = math.sqrt(sum(v * v for v in by_zm))
                if nby > 1e-4:
                    cy = sum(a * b for a, b in zip(ay_zm, by_zm)) / (norm_ay * nby)
                    num_score += var_y * cy
                    den_w += var_y
            scores.append((num_score / den_w) if den_w > 1e-6 else -1.0)

        best_i = max(range(len(scores)), key=lambda idx: scores[idx])
        best_s = scores[best_i]
        if best_s < 0.88:
            return
        # 检查峰值尖锐度：若曲线几乎平坦说明信息不足，不更新
        edge_min = min(scores[0], scores[-1])
        if (best_s - edge_min) < 0.02:
            return

        l_meas = cands[best_i]
        if 0 < best_i < len(scores) - 1:
            s0, s1, s2 = scores[best_i - 1], scores[best_i], scores[best_i + 1]
            denom = s0 - 2.0 * s1 + s2
            if denom < -1e-9:
                delta = max(-0.5, min(0.5, 0.5 * (s0 - s2) / denom))
                l_meas += delta * 0.005
        l_meas = max(lat_lo, min(lat_hi, l_meas))

        # 慢速一阶融合 + 严格变化率限幅（<= 50 ms/s 且单步 <= 12 ms，防增益瞬态误跳同时确保 1.2s 内收敛）
        raw_step = (l_meas - self._est_latency_s) * 0.42
        max_step = min(0.012, DEFAULT_LATENCY_MAX_RATE_S * dt_upd)
        step = max(-max_step, min(max_step, raw_step))
        self._est_latency_s = max(lat_lo, min(lat_hi, self._est_latency_s + step))
        self._last_lat_upd_ts = t_obs
        self.stats["est_latency_ms"] = round(self._est_latency_s * 1000.0, 1)

    def _home_cursor_to_center(self) -> None:
        """光标在游戏窗口外不可见时，先贴左上角 (0,0) 再用中等步长拉入屏幕中心区。"""
        with self._lock:
            self._homing_in_progress = True
        try:
            for _ in range(10):
                if self._stop.is_set():
                    return
                self.client.move_rel(-100, -100)
                if self.hardware_latency_s > 0.0:
                    self._sleep(0.008)
            for _ in range(10):
                if self._stop.is_set():
                    return
                self.client.move_rel(30, 24)
                if self.hardware_latency_s > 0.0:
                    self._sleep(0.012)
            self.stats["moves"] += 20
            if self.hardware_latency_s > 0.0:
                self._sleep(max(self.hardware_latency_s, 0.08))
        except Exception:
            pass
        finally:
            with self._lock:
                self._homing_in_progress = False

    # ------------------------------------------------------------------ 外环：异步视觉闭环 + Smith 预估器
    def _vision_step(self) -> None:
        with self._lock:
            if not self._active or self._homing_in_progress:
                return
            est_now = tuple(self._est_pos) if self._est_pos is not None else self.cursor

        prev_fid = self._last_frame_id
        frame = self._wait_frame(timeout=max(0.02, self.frame_timeout))
        if frame is None or (self._last_frame_id == prev_fid and prev_fid >= 0):
            return
        t_obs = self._clock()
        fh, fw = frame.shape[:2]

        # 用延迟补偿后的位置作为 ROI 搜索提示，精准框住当前真实画面中的光标
        with self._lock:
            delayed = self._lookup_delayed_est_locked(t_obs - self._est_latency_s)
            if delayed is not None:
                hint = (
                    max(0.0, min(fw - 1.0, delayed[0])),
                    max(0.0, min(fh - 1.0, delayed[1])),
                )
            elif est_now is not None:
                hint = (
                    max(0.0, min(fw - 1.0, est_now[0])),
                    max(0.0, min(fh - 1.0, est_now[1])),
                )
            else:
                hint = None

        if self.templates:
            loc = self.locate_cursor(frame, hint=hint, allow_probe=False)
            if not loc.ok and hint is not None:
                loc = self.locate_cursor(frame, hint=None, allow_probe=False)
        else:
            loc = self.locate_cursor(frame, hint=hint, allow_probe=True)

        if not loc.ok:
            self._consec_locate_fail += 1
            if self.templates and self._consec_locate_fail >= 3:
                # 若估计光标仍在石盘有效区内或靠近当前目标（多为光标悬停目标时被图形遮挡），
                # 严禁调用 _home_cursor_to_center() 把光标强制甩往左上角。
                in_local_zone = False
                with self._lock:
                    if self._est_pos is not None:
                        ex_c, ey_c = self._est_pos
                        if self._target_bounds is not None:
                            bx0, by0, bx1, by1 = self._target_bounds
                            if (bx0 - 40.0) <= ex_c <= (bx1 + 40.0) and (by0 - 40.0) <= ey_c <= (by1 + 40.0):
                                in_local_zone = True
                        if (not in_local_zone) and self._target is not None:
                            if math.hypot(self._target[0] - ex_c, self._target[1] - ey_c) <= 45.0:
                                in_local_zone = True
                if not in_local_zone:
                    now_h = self._clock()
                    if (now_h - self._last_home_ts) >= 2.0:
                        self._last_home_ts = now_h
                        self._home_cursor_to_center()
            return

        self._consec_locate_fail = 0
        obs_x, obs_y = float(loc.x), float(loc.y)
        self.apply_vision_observation(
            obs_x,
            obs_y,
            t_obs=t_obs,
            now=self._clock(),
            fw=fw,
            fh=fh,
        )

    def apply_vision_observation(
        self,
        obs_x: float,
        obs_y: float,
        *,
        t_obs: float,
        now: float | None = None,
        fw: int | None = None,
        fh: int | None = None,
    ) -> bool:
        """处理单帧视觉光标观测（含离群跳变门控、在线延迟估计、RLS 增益自适应与 Smith 纠偏）。

        返回 True 表示观测通过校验并已更新估计器；False 表示作为离群/超时假点被拦截。
        """
        obs_x = float(obs_x)
        obs_y = float(obs_y)
        cur_now = float(t_obs if now is None else now)
        obs_age_ms = max(0.0, (cur_now - t_obs) * 1000.0)

        with self._lock:
            if fw is None or fh is None:
                fw, fh = self._frame_size
            fw = max(64, int(fw))
            fh = max(64, int(fh))

            if self._est_pos is None:
                self.cursor = (obs_x, obs_y)
                self._last_obs_ts = t_obs
                self._est_pos = [obs_x, obs_y]
                self._vision_outlier_pos = None
                self._vision_outlier_streak = 0
                self._est_history.append(
                    (t_obs, obs_x, obs_y, self._cum_cnt[0], self._cum_cnt[1], self._abs_cum_cnt[0], self._abs_cum_cnt[1])
                )
                return True

            delayed = self._lookup_delayed_est_locked(t_obs - self._est_latency_s)
            ref_x = delayed[0] if delayed is not None else self._est_pos[0]
            ref_y = delayed[1] if delayed is not None else self._est_pos[1]
            jump_dist = math.hypot(obs_x - ref_x, obs_y - ref_y)

            in_top_left = obs_x < 120.0 and obs_y < 120.0
            near_screen_edge = (obs_x < 40.0 or obs_x > fw - 40.0 or obs_y < 40.0 or obs_y > fh - 40.0)
            outside_roi = False
            if self._target_bounds is not None:
                bx0, by0, bx1, by1 = self._target_bounds
                if obs_x < (bx0 - 60.0) or obs_x > (bx1 + 60.0) or obs_y < (by0 - 60.0) or obs_y > (by1 + 60.0):
                    outside_roi = True
            is_suspicious_region = in_top_left or near_screen_edge or outside_roi
            is_stale_obs = obs_age_ms > self.vision_max_obs_age_ms

            is_outlier = False
            if self.vision_jump_gating_enabled:
                if jump_dist > self.vision_jump_max_px:
                    is_outlier = True
                elif is_stale_obs and jump_dist > 60.0:
                    is_outlier = True

            if is_outlier:
                need_frames = (
                    self.vision_suspicious_reanchor_frames
                    if (is_stale_obs or is_suspicious_region)
                    else self.vision_reanchor_frames
                )
                if (
                    self._vision_outlier_pos is not None
                    and (cur_now - self._vision_outlier_ts) <= 1.2
                    and math.hypot(obs_x - self._vision_outlier_pos[0], obs_y - self._vision_outlier_pos[1]) <= self.vision_reanchor_tol_px
                ):
                    self._vision_outlier_streak += 1
                else:
                    self._vision_outlier_streak = 1
                self._vision_outlier_pos = (obs_x, obs_y)
                self._vision_outlier_ts = cur_now
                if self._vision_outlier_streak < need_frames:
                    # 单帧/未确认离群跳变（如超时假点 (26,74)）：严禁覆写 cursor 与 est_cursor
                    self.stats["vision_outlier_drops"] = int(self.stats.get("vision_outlier_drops", 0)) + 1
                    return False
                # 连续多帧稳定一致，确认发生真实大幅重定位：清零异常统计后放行重锚
                self._vision_outlier_pos = None
                self._vision_outlier_streak = 0
                self.stats["vision_reanchors"] = int(self.stats.get("vision_reanchors", 0)) + 1
            else:
                self._vision_outlier_pos = None
                self._vision_outlier_streak = 0

            self.cursor = (obs_x, obs_y)
            self._last_obs_ts = t_obs

            margin = 28.0
            in_bounds = (margin <= obs_x <= fw - margin) and (margin <= obs_y <= fh - margin)
            if in_bounds:
                self._lat_obs_ring.append((t_obs, obs_x, obs_y))
                self._update_online_latency_locked(t_obs)

            if delayed is None:
                return True
            est_dx, est_dy, del_cx, del_cy, del_acx, del_acy = delayed

            # 先做分轴 RLS 增益自适应与在途管线重投影，再计算残余 Smith 漂移（消除增益跳变引发的伪漂移）
            if self.adaptive_gain and in_bounds:
                self._update_gain_rls_locked(
                    t_obs, obs_x, obs_y, est_dx, est_dy, del_cx, del_cy, del_acx, del_acy, fw, fh
                )
                self._obs_ring.append((t_obs, obs_x, obs_y, del_cx, del_cy, del_acx, del_acy))
                delayed = self._lookup_delayed_est_locked(t_obs - self._est_latency_s)
                if delayed is not None:
                    est_dx, est_dy, del_cx, del_cy, del_acx, del_acy = delayed

            drift_x = obs_x - est_dx
            drift_y = obs_y - est_dy
            drift_mag = math.hypot(drift_x, drift_y)
            self.stats["last_drift_px"] = round(drift_mag, 2)

            # 轻量鲁棒 Smith 滤波：常规漂移经一阶低通抑制观测噪声与微弱延迟失配，大偏差快速拉回
            if drift_mag > 120.0:
                gain_c = 0.75
                cx_corr, cy_corr = drift_x * gain_c, drift_y * gain_c
                self._est_vel[0] *= 0.4
                self._est_vel[1] *= 0.4
                self._drift_ema = [0.0, 0.0]
            else:
                alpha_d = 0.65 if drift_mag <= 18.0 else 0.88
                self._drift_ema[0] += alpha_d * (drift_x - self._drift_ema[0])
                self._drift_ema[1] += alpha_d * (drift_y - self._drift_ema[1])
                eff_dg = self.drift_corr_gain if drift_mag <= 18.0 else min(0.65, self.drift_corr_gain * 1.6)
                cx_corr = max(-30.0, min(30.0, self._drift_ema[0] * eff_dg))
                cy_corr = max(-30.0, min(30.0, self._drift_ema[1] * eff_dg))

            self._est_pos[0] = max(0.0, min(fw - 1.0, self._est_pos[0] + cx_corr))
            self._est_pos[1] = max(0.0, min(fh - 1.0, self._est_pos[1] + cy_corr))

            # 同步平移历史轨迹基准，避免同一漂移在下一视觉帧被重复纠偏造成振荡！
            if len(self._est_history) > 0:
                shifted = deque(
                    (
                        (ht, hx + cx_corr, hy + cy_corr, hcx, hcy, hacx, hacy)
                        for (ht, hx, hy, hcx, hcy, hacx, hacy) in self._est_history
                    ),
                    maxlen=self._est_history.maxlen,
                )
                self._est_history = shifted
            return True

    def _vision_worker(self) -> None:
        while not self._stop.is_set():
            t0 = self._clock()
            with self._lock:
                active = self._active and self._target is not None
            if not active:
                self._wake.wait(0.05)
                continue
            self._vision_step()
            spent = self._clock() - t0
            rem = self.vision_period_s - spent
            if rem > 0.002 and not self._stop.is_set():
                self._stop.wait(rem)

    # ------------------------------------------------------------------ 内环：100 Hz 连续微步平滑轨迹
    def _motion_step(self, dt: float) -> None:
        now = self._clock()
        with self._lock:
            if not self._active or self._target is None or self._est_pos is None or self._homing_in_progress:
                return
            tx, ty = self._smooth_target if self._smooth_target is not None else self._target
            raw_tx, raw_ty = self._target
            vx_t, vy_t = self._target_vel
            ax_t, ay_t = self._target_acc
            tts = self._target_ts
            seq = self._target_seq
            want_click = self._want_click
            clicked = self._clicked_seq
            ex0, ey0 = self._est_pos[0], self._est_pos[1]
            evx, evy = self._est_vel[0], self._est_vel[1]
            gx, gy = self._gain_x, self._gain_y
            fw, fh = self._frame_size
            t_bounds = self._target_bounds
            ff_coh = self._ff_coherence
            lat_delta = self._est_latency_s - self.hardware_latency_s
            noise_blend = max(0.0, min(1.0, (self._target_noise_px - 0.55) / 1.25))

        # 1) 目标前馈（停更 >0.10s 时平滑衰减，不盲冲；高检测噪声时自动衰减二阶加速度项防微抖）
        age = max(0.0, now - tts)
        vel_decay = 1.0 if age <= 0.10 else math.exp(-(age - 0.10) / 0.05)
        acc_clean = (1.0 - noise_blend) * (1.0 - noise_blend)
        svx = vx_t * vel_decay
        svy = vy_t * vel_decay
        sax = ax_t * vel_decay * ff_coh * acc_clean
        say = ay_t * vel_decay * ff_coh * acc_clean
        t_spd = math.hypot(svx, svy)

        # 1.5) 真人连续跟靶生理调制（带 0.85s 冷却的折返滞后 + 轻度内圈漫游 + 呼吸增益）
        in_reversal = False
        pulse_mult = 1.0
        drift_ox = 0.0
        drift_oy = 0.0
        if self.human_pursuit_enabled:
            # A) 急转/折返生理反应延迟：带 0.85s 冷却，彻底杜绝连环锁死导致甩出图形/画圈
            if self.human_reversal_lag_s > 0.0 and t_spd > 55.0:
                ux_t, uy_t = svx / t_spd, svy / t_spd
                rx_dir, ry_dir = self._vel_ref_dir
                r_mag = math.hypot(rx_dir, ry_dir)
                if r_mag > 0.35:
                    cos_turn = (ux_t * rx_dir + uy_t * ry_dir) / r_mag
                    if cos_turn < 0.45 and now >= self._reversal_until and now >= self._reversal_cooldown_until:
                        jitter_lag = self.human_reversal_lag_s * self.rng.uniform(0.75, 1.25)
                        self._reversal_until = now + jitter_lag
                        self._reversal_cooldown_until = self._reversal_until + 0.85
                dir_a = 1.0 - math.exp(-dt / 0.11)
                nx_d = rx_dir + dir_a * (ux_t - rx_dir)
                ny_d = ry_dir + dir_a * (uy_t - ry_dir)
                n_m = math.hypot(nx_d, ny_d)
                if n_m > 1e-4:
                    self._vel_ref_dir = (nx_d / n_m, ny_d / n_m)
                else:
                    self._vel_ref_dir = (ux_t, uy_t)
            elif t_spd <= 20.0:
                decay_d = math.exp(-dt / 0.25)
                self._vel_ref_dir = (self._vel_ref_dir[0] * decay_d, self._vel_ref_dir[1] * decay_d)
            in_reversal = now < self._reversal_until

            # B) 内圈极轻低频漫游（半径 5px，周期 1.4~2.8s，不引发绕圈）
            if self.human_aim_drift_px > 0.0:
                if now >= self._drift_next_ts:
                    ang = self.rng.uniform(0.0, math.tau)
                    rad = self.rng.uniform(0.25, 1.0) * self.human_aim_drift_px
                    self._drift_target = [math.cos(ang) * rad, math.sin(ang) * rad]
                    self._drift_next_ts = now + self.rng.uniform(1.4, 2.8)
                da = 1.0 - math.exp(-dt / 1.1)
                self._drift_cur[0] += da * (self._drift_target[0] - self._drift_cur[0])
                self._drift_cur[1] += da * (self._drift_target[1] - self._drift_cur[1])
                drift_ox, drift_oy = self._drift_cur[0], self._drift_cur[1]

            # C) 子运动节律呼吸增益（0.86~1.12 柔和起伏，不削弱稳态锁定）
            if now >= self._pulse_next_ts:
                self._pulse_target = self.rng.uniform(0.86, 1.12)
                self._pulse_next_ts = now + self.rng.uniform(0.32, 0.72)
            pa = 1.0 - math.exp(-dt / 0.14)
            self._pulse_cur += pa * (self._pulse_target - self._pulse_cur)
            pulse_mult = self._pulse_cur

        eff_lead_s = max(0.0, self.feedforward_lead_s * (1.0 - 0.28 * noise_blend) + lat_delta * 0.85)
        lead_scale = (0.25 if in_reversal else 1.0) * (0.30 + 0.70 * ff_coh)
        lead_s = (min(0.020, age) + eff_lead_s) * lead_scale
        # 补偿 α-β 速度估计相位滞后 (~1.45 * target_smooth_s) 与二阶曲率，消除圆周外飘与正弦幅值放大
        vel_est_lag_s = 1.45 * self.target_smooth_s
        acc_pos_gain_s = (vel_est_lag_s + 0.50 * lead_s) * lead_s
        acc_pos_x = sax * acc_pos_gain_s
        acc_pos_y = say * acc_pos_gain_s
        acc_pos_mag = math.hypot(acc_pos_x, acc_pos_y)
        if acc_pos_mag > 26.0:
            sc_ap = 26.0 / acc_pos_mag
            acc_pos_x *= sc_ap
            acc_pos_y *= sc_ap
        lead_dx = svx * lead_s + acc_pos_x
        lead_dy = svy * lead_s + acc_pos_y
        lead_mag = math.hypot(lead_dx, lead_dy)
        if lead_mag > DEFAULT_FEEDFORWARD_MAX_PX:
            sc = DEFAULT_FEEDFORWARD_MAX_PX / lead_mag
            lead_dx *= sc
            lead_dy *= sc
        raw_aim_x = max(8.0, min(fw - 8.0, tx + lead_dx))
        raw_aim_y = max(8.0, min(fh - 8.0, ty + lead_dy))
        if t_bounds is not None:
            raw_aim_x = max(t_bounds[0], min(t_bounds[2], raw_aim_x))
            raw_aim_y = max(t_bounds[1], min(t_bounds[3], raw_aim_y))

        # 真实距离先按无漫游中心计算；偏远(>32px)时自动衰减漫游
        core_dx = raw_aim_x - ex0
        core_dy = raw_aim_y - ey0
        core_dist = math.hypot(core_dx, core_dy)

        # 1.6) 远距赶路（dist > 70px）钟形起步缓冲与末段受控轻过冲（仅 human_pursuit_enabled=True 生效）
        startup_scale = 1.0
        if self.human_pursuit_enabled:
            if core_dist > 70.0 and not self._approach_active:
                ux_c, uy_c = core_dx / core_dist, core_dy / core_dist
                ev_along = evx * ux_c + evy * uy_c
                self._approach_active = True
                self._approach_start_ts = now
                self._approach_u0 = min(0.55, max(0.0, (ev_along - 80.0) / 360.0))
                self._approach_dir = (ux_c, uy_c)
                self._approach_peak_spd = math.hypot(evx, evy)
            if self._approach_active:
                self._approach_peak_spd = max(self._approach_peak_spd, math.hypot(evx, evy))
                if core_dist > 36.0:
                    self._approach_dir = (core_dx / core_dist, core_dy / core_dist)
                if self.human_startup_ramp_s > 0.0:
                    u_ramp = min(
                        1.0,
                        self._approach_u0 + max(0.0, now - self._approach_start_ts) / self.human_startup_ramp_s,
                    )
                    startup_scale = 0.22 + 0.78 * (0.5 - 0.5 * math.cos(math.pi * u_ramp))
                if core_dist <= 22.0:
                    if (
                        self.human_overshoot_px > 0.0
                        and self._approach_peak_spd >= 260.0
                        and now >= self._overshoot_cooldown_until
                    ):
                        ov_amp = min(12.0, self.human_overshoot_px * self.rng.uniform(0.85, 1.25))
                        self._overshoot_vec = [
                            self._approach_dir[0] * ov_amp,
                            self._approach_dir[1] * ov_amp,
                        ]
                        self._overshoot_peak_ts = now + self.rng.uniform(0.085, 0.120)
                        self._overshoot_until = self._overshoot_peak_ts + self.rng.uniform(0.12, 0.18)
                        self._overshoot_cooldown_until = self._overshoot_until + 0.65
                    self._approach_active = False

            if self._overshoot_until > 0.0:
                if now < self._overshoot_until and core_dist < 48.0:
                    if now >= self._overshoot_peak_ts:
                        ov_decay = math.exp(-dt / 0.065)
                        self._overshoot_vec[0] *= ov_decay
                        self._overshoot_vec[1] *= ov_decay
                else:
                    self._overshoot_vec = [0.0, 0.0]
                    self._overshoot_peak_ts = 0.0
                    self._overshoot_until = 0.0
        else:
            self._approach_active = False
            self._overshoot_until = 0.0
            self._overshoot_vec = [0.0, 0.0]

        if drift_ox != 0.0 or drift_oy != 0.0 or self._overshoot_until > 0.0:
            drift_att = max(0.0, min(1.0, (34.0 - core_dist) / 18.0))
            if self.hold_deadband_enabled and self._in_hold:
                drift_att *= max(0.0, min(1.0, (t_spd - 15.0) / max(15.0, self.hold_deadband_max_speed_px_s)))
            aim_x = max(8.0, min(fw - 8.0, raw_aim_x + drift_ox * drift_att + self._overshoot_vec[0]))
            aim_y = max(8.0, min(fh - 8.0, raw_aim_y + drift_oy * drift_att + self._overshoot_vec[1]))
            if t_bounds is not None:
                aim_x = max(t_bounds[0], min(t_bounds[2], aim_x))
                aim_y = max(t_bounds[1], min(t_bounds[3], aim_y))
        else:
            aim_x, aim_y = raw_aim_x, raw_aim_y

        # 1.7) 安全区轻量微停顿（40~80ms + 冷却 + 误差扩大立即打断，对齐 mouse_pause_* 语义）
        if self.human_pursuit_enabled and self.human_pause_enabled and self.human_pause_rate_hz > 0.0:
            in_pause = now < self._pause_until
            if in_pause:
                # 一旦偏出安全区、发生急折返或目标高速逃逸，立即打断微停顿恢复追靶
                if (
                    core_dist > (self.human_pause_max_err_px + 4.0)
                    or in_reversal
                    or t_spd > 340.0
                    or (want_click and clicked != seq)
                ):
                    self._pause_until = 0.0
                    in_pause = False
            elif (
                (not in_reversal)
                and (not self._approach_active)
                and core_dist <= self.human_pause_max_err_px
                and t_spd <= 280.0
                and (not want_click or clicked == seq)
                and now >= self._pause_cooldown_until
            ):
                p_trig = 1.0 - math.exp(-self.human_pause_rate_hz * dt)
                if self.rng.random() < p_trig:
                    dur_s = max(
                        0.040,
                        min(
                            0.080,
                            self.rng.lognormvariate(math.log(self.human_pause_ms / 1000.0), 0.20),
                        ),
                    )
                    self._pause_until = now + dur_s
                    self._pause_cooldown_until = self._pause_until + self.rng.uniform(0.95, 1.80)
                    self._pause_count += 1
                    in_pause = True
            if in_pause:
                self._last_tremor_px_s = 0.0
                self.stats["last_err"] = round(core_dist, 2)
                with self._lock:
                    decay_p = math.exp(-dt / 0.015)
                    self._est_vel[0] *= decay_p
                    self._est_vel[1] *= decay_p
                    self._rem_cnt[0] = 0.0
                    self._rem_cnt[1] = 0.0
                    self._est_history.append(
                        (
                            now,
                            self._est_pos[0],
                            self._est_pos[1],
                            self._cum_cnt[0],
                            self._cum_cnt[1],
                            self._abs_cum_cnt[0],
                            self._abs_cum_cnt[1],
                        )
                    )
                return
        elif self._pause_until > 0.0:
            self._pause_until = 0.0

        # 2) 低频同侧拟人弧度：仅在 dist > 55px 远距大飞时生效，图形内部绝不加垂直切向力（彻底根治画圈！）
        err_x = aim_x - ex0
        err_y = aim_y - ey0
        dist = math.hypot(err_x, err_y)
        self.stats["last_err"] = round(core_dist, 2)

        if self.arc_max_ratio > 0.0:
            if now >= self._arc_next_ts:
                sign = 1.0 if self.rng.random() < 0.5 else -1.0
                self._arc_target = sign * self.rng.uniform(0.35, 1.0) * self.arc_max_ratio
                self._arc_next_ts = now + self.rng.uniform(0.45, 0.70)
            arc_alpha = 1.0 - math.exp(-dt / 0.18)
            self._arc_cur += arc_alpha * (self._arc_target - self._arc_cur)
            if dist > 55.0:
                ramp = min(1.0, (dist - 55.0) / 100.0)
                ux, uy = err_x / dist, err_y / dist
                arc_off = self._arc_cur * min(dist, 180.0) * ramp
                err_x += (-uy) * arc_off
                err_y += ux * arc_off

        # 3) 滞回伴行带（HOLD）+ 滞回死区（2D 冻结 + 低速轴独立冻结，消除抖动框引起的高频抽搐）
        if self._in_hold:
            if core_dist >= self.hold_exit_px:
                self._in_hold = False
        else:
            if core_dist <= self.hold_enter_px:
                self._in_hold = True

        raw_err_x = tx - ex0
        raw_err_y = ty - ey0
        raw_err = math.hypot(raw_err_x, raw_err_y)
        freeze_2d = False
        axis_locked_x = False
        axis_locked_y = False

        if not self._in_hold:
            self._hold_deadband_locked = False
            self._hold_need_relock = False
            self._hold_exit_streak = 0
            self._axis_hold_locked = [False, False]
            self._axis_hold_need_relock = [False, False]
            self._axis_hold_enter_streak = [0, 0]
            self._axis_hold_exit_streak = [0, 0]
        elif self.hold_deadband_enabled and self._overshoot_until <= 0.0 and not (want_click and clicked != seq):
            # 3.1) 2D 滞回死区：进入 3.5px 冻结（退出后需回 <2.0px 再锁），连续 3 拍 >5.0px 或高速逃逸解锁
            if self._hold_deadband_locked:
                if raw_err >= self.hold_exit_px or (
                    t_spd > self.hold_deadband_max_speed_px_s * 1.6 and raw_err > self.hold_deadband_enter_px
                ):
                    self._hold_deadband_locked = False
                    self._hold_need_relock = True
                    self._hold_exit_streak = 0
                elif raw_err > self.hold_deadband_exit_px:
                    self._hold_exit_streak += 1
                    if self._hold_exit_streak >= self.hold_deadband_exit_ticks:
                        self._hold_deadband_locked = False
                        self._hold_need_relock = True
                        self._hold_exit_streak = 0
                else:
                    self._hold_exit_streak = 0
            elif t_spd <= self.hold_deadband_max_speed_px_s:
                enter_th = (
                    self.hold_deadband_reenter_px
                    if self._hold_need_relock
                    else self.hold_deadband_enter_px
                )
                if raw_err <= enter_th:
                    self._hold_deadband_locked = True
                    self._hold_need_relock = False
                    self._hold_exit_streak = 0
                    self._axis_hold_locked = [True, True]
                    self._axis_hold_need_relock = [False, False]
                    self._axis_hold_enter_streak = [0, 0]
                    self._axis_hold_exit_streak = [0, 0]

            freeze_2d = self._hold_deadband_locked

            # 3.2) 分轴低速滞回死区（如 Y 匀速移动而 X 静止带 ±3px 检测框抖动时，单独冻结 X 微调脉冲；
            # 需低加速度且连续驻留，防止圆周象限零速穿越误锁）
            if not freeze_2d:
                ax_errs = (abs(raw_err_x), abs(raw_err_y))
                ax_spds = (abs(svx), abs(svy))
                ax_accs = (abs(ax_t), abs(ay_t))
                for ax in (0, 1):
                    if self._axis_hold_locked[ax]:
                        if ax_errs[ax] >= self.hold_exit_px or (
                            ax_spds[ax] > self.hold_axis_deadband_max_speed_px_s * 1.6
                            and ax_errs[ax] > self.hold_deadband_enter_px
                        ):
                            self._axis_hold_locked[ax] = False
                            self._axis_hold_need_relock[ax] = True
                            self._axis_hold_enter_streak[ax] = 0
                            self._axis_hold_exit_streak[ax] = 0
                        elif ax_errs[ax] > self.hold_deadband_exit_px:
                            self._axis_hold_exit_streak[ax] += 1
                            if self._axis_hold_exit_streak[ax] >= self.hold_deadband_exit_ticks:
                                self._axis_hold_locked[ax] = False
                                self._axis_hold_need_relock[ax] = True
                                self._axis_hold_enter_streak[ax] = 0
                                self._axis_hold_exit_streak[ax] = 0
                        else:
                            self._axis_hold_exit_streak[ax] = 0
                    elif (
                        ax_spds[ax] <= self.hold_axis_deadband_max_speed_px_s
                        and ax_accs[ax] <= 220.0
                    ):
                        enter_th_ax = (
                            self.hold_deadband_reenter_px
                            if self._axis_hold_need_relock[ax]
                            else self.hold_deadband_enter_px
                        )
                        if ax_errs[ax] <= enter_th_ax:
                            self._axis_hold_enter_streak[ax] += 1
                            if self._axis_hold_enter_streak[ax] >= self.hold_deadband_exit_ticks:
                                self._axis_hold_locked[ax] = True
                                self._axis_hold_need_relock[ax] = False
                                self._axis_hold_enter_streak[ax] = 0
                                self._axis_hold_exit_streak[ax] = 0
                        else:
                            self._axis_hold_enter_streak[ax] = 0
                    else:
                        self._axis_hold_enter_streak[ax] = 0
                axis_locked_x, axis_locked_y = self._axis_hold_locked[0], self._axis_hold_locked[1]

        if freeze_2d or (
            (not (self.hold_deadband_enabled and self._in_hold))
            and core_dist <= self.settle_px
            and t_spd < 18.0
            and self._overshoot_until <= 0.0
        ):
            self._last_tremor_px_s = 0.0
            with self._lock:
                decay_hold = math.exp(-dt / 0.015)
                self._est_vel[0] *= decay_hold
                self._est_vel[1] *= decay_hold
                self._rem_cnt[0] = 0.0
                self._rem_cnt[1] = 0.0
                self._est_history.append(
                    (
                        now,
                        self._est_pos[0],
                        self._est_pos[1],
                        self._cum_cnt[0],
                        self._cum_cnt[1],
                        self._abs_cum_cnt[0],
                        self._abs_cum_cnt[1],
                    )
                )
            if want_click and clicked != seq:
                if self.click_at(raw_tx, raw_ty, move=False):
                    with self._lock:
                        self._clicked_seq = seq
                        self._want_click = False
            return

        # 4) 二自由度过阻尼速度律：干净轨迹保留高带宽二阶曲率补偿，实机检测抖动时自动过渡为丝滑阻尼手感
        eff_pulse = pulse_mult if core_dist < 26.0 else 1.0
        kp_base = self.kp * (1.0 - 0.12 * noise_blend)
        kp_eff = (kp_base * 0.82 if self._in_hold else kp_base) * eff_pulse
        if startup_scale < 1.0:
            kp_eff *= 0.40 + 0.60 * startup_scale
        ff_vel_gain = 0.55 + 0.45 * ff_coh
        if in_reversal and core_dist < 26.0:
            kp_eff *= 0.78
            ff_vel_gain = min(ff_vel_gain, 0.45)
        vel_tau_eff = self.vel_tau_s + 0.022 * noise_blend
        acc_vel_t = 1.05 * (lead_s + vel_est_lag_s + vel_tau_eff)
        acc_vel_x = sax * acc_vel_t
        acc_vel_y = say * acc_vel_t
        acc_vel_mag = math.hypot(acc_vel_x, acc_vel_y)
        if acc_vel_mag > 280.0:
            sc_av = 280.0 / acc_vel_mag
            acc_vel_x *= sc_av
            acc_vel_y *= sc_av
        v_des_x = (svx + acc_vel_x) * ff_vel_gain + kp_eff * err_x
        v_des_y = (svy + acc_vel_y) * ff_vel_gain + kp_eff * err_y
        v_mag = math.hypot(v_des_x, v_des_y)
        v_max_eff = self.max_speed_px_s * startup_scale
        if v_mag > v_max_eff:
            sc = v_max_eff / v_mag
            v_des_x *= sc
            v_des_y *= sc

        # 4) 物理手腕惯性平滑（一阶速度滤波，噪声高时自动加大手腕惯性彻底消除 10ms 级高频微抖）
        slew = 1.0 - math.exp(-dt / vel_tau_eff)
        nvx = evx + slew * (v_des_x - evx)
        nvy = evy + slew * (v_des_y - evy)

        # 4.5) 速度耦合生理微抖（仅作用于输出层：平滑非白噪、垂直/斜向慢变；低速/滞回带/近终点严格归零）
        out_vx, out_vy = nvx, nvy
        self._last_tremor_px_s = 0.0
        tremor_dist_lo = max(self.hold_exit_px, self.settle_px + 10.0)
        if (
            self.human_pursuit_enabled
            and self.human_tremor_ratio > 0.0
            and (not self._in_hold)
            and core_dist > tremor_dist_lo
        ):
            out_spd = math.hypot(nvx, nvy)
            if out_spd > 95.0:
                if now >= self._tremor_env_next_ts:
                    self._tremor_env_target = self.rng.uniform(0.55, 1.35)
                    self._tremor_env_next_ts = now + self.rng.uniform(0.25, 0.55)
                env_a = 1.0 - math.exp(-dt / 0.14)
                self._tremor_env += env_a * (self._tremor_env_target - self._tremor_env)
                if now >= self._tremor_oblique_next_ts:
                    self._tremor_oblique_target = self.rng.uniform(-0.35, 0.35)
                    self._tremor_oblique_next_ts = now + self.rng.uniform(0.40, 0.90)
                obl_a = 1.0 - math.exp(-dt / 0.22)
                self._tremor_oblique += obl_a * (self._tremor_oblique_target - self._tremor_oblique)
                self._tremor_phase = (self._tremor_phase + dt * math.tau * 4.4) % math.tau

                spd_ramp = min(1.0, (out_spd - 95.0) / 180.0)
                dist_ramp = min(1.0, (core_dist - tremor_dist_lo) / 18.0)
                gate = spd_ramp * dist_ramp
                ux_v, uy_v = nvx / out_spd, nvy / out_spd
                px_v, py_v = -uy_v, ux_v
                cos_o = math.cos(self._tremor_oblique)
                sin_o = math.sin(self._tremor_oblique)
                tx_dir = px_v * cos_o + ux_v * (0.25 * sin_o)
                ty_dir = py_v * cos_o + uy_v * (0.25 * sin_o)
                tremor_v = (
                    min(18.0, out_spd * self.human_tremor_ratio * self._tremor_env * gate)
                    * math.sin(self._tremor_phase)
                )
                out_vx = nvx + tx_dir * tremor_v
                out_vy = nvy + ty_dir * tremor_v
                self._last_tremor_px_s = abs(tremor_v)

        # 5) 换算为小步长线性 HID 计数 + 小数余量累积（锁死在线性小步区）
        if axis_locked_x:
            out_vx = 0.0
            nvx = evx * math.exp(-dt / 0.015)
        if axis_locked_y:
            out_vy = 0.0
            nvy = evy * math.exp(-dt / 0.015)
        dx_px = out_vx * dt
        dy_px = out_vy * dt
        with self._lock:
            fx = dx_px / gx + self._rem_cnt[0]
            fy = dy_px / gy + self._rem_cnt[1]
            cap = self.max_micro_step_cnt
            ix = 0 if axis_locked_x else max(-cap, min(cap, int(round(fx))))
            iy = 0 if axis_locked_y else max(-cap, min(cap, int(round(fy))))
            self._rem_cnt[0] = 0.0 if axis_locked_x else max(-1.0, min(1.0, fx - ix))
            self._rem_cnt[1] = 0.0 if axis_locked_y else max(-1.0, min(1.0, fy - iy))
            self._est_vel[0] = nvx
            self._est_vel[1] = nvy

        if ix != 0 or iy != 0:
            try:
                self.client.move_rel(ix, iy)
            except Exception:
                return
            with self._lock:
                self._last_move_ts = now
                self._est_pos[0] = max(0.0, min(fw - 1.0, self._est_pos[0] + ix * gx))
                self._est_pos[1] = max(0.0, min(fh - 1.0, self._est_pos[1] + iy * gy))
                self._cum_cnt[0] += ix
                self._cum_cnt[1] += iy
                self._abs_cum_cnt[0] += abs(ix)
                self._abs_cum_cnt[1] += abs(iy)
                self._est_history.append(
                    (
                        now,
                        self._est_pos[0],
                        self._est_pos[1],
                        self._cum_cnt[0],
                        self._cum_cnt[1],
                        self._abs_cum_cnt[0],
                        self._abs_cum_cnt[1],
                    )
                )
            self.stats["moves"] += 1
        else:
            with self._lock:
                self._est_history.append(
                    (
                        now,
                        self._est_pos[0],
                        self._est_pos[1],
                        self._cum_cnt[0],
                        self._cum_cnt[1],
                        self._abs_cum_cnt[0],
                        self._abs_cum_cnt[1],
                    )
                )

    def _next_step_period(self, base_period: float) -> float:
        """发包周期微抖动（打散固定 100 Hz 等间隔机器节律，同时均值严格保持 base_period）。"""
        if not self.human_pursuit_enabled or self.human_cadence_jitter <= 0.0:
            return base_period
        j = self.human_cadence_jitter
        delta = max(-j, min(j, self.rng.gauss(0.0, j * 0.55)))
        return max(0.004, base_period * (1.0 + delta))

    def _motion_worker(self) -> None:
        period = 1.0 / self.output_hz
        hi_res = _winmm_begin_period(1) if period < 0.015 else False
        try:
            last_t = self._clock()
            next_deadline = last_t + self._next_step_period(period)
            while not self._stop.is_set():
                with self._lock:
                    active = self._active and self._target is not None
                if not active:
                    self._wake.wait(0.04)
                    self._wake.clear()
                    last_t = self._clock()
                    next_deadline = last_t + self._next_step_period(period)
                    continue
                now = self._clock()
                dt = max(0.002, min(0.04, now - last_t))
                last_t = now
                self._motion_step(dt)
                next_deadline += self._next_step_period(period)
                sleep_s = next_deadline - self._clock()
                if sleep_s > 0.001:
                    self._stop.wait(sleep_s)
                else:
                    next_deadline = self._clock()
        finally:
            if hi_res:
                _winmm_end_period(1)

    def status(self) -> dict:
        now = self._clock()
        with self._lock:
            obs_age_ms = round((now - self._last_obs_ts) * 1000.0, 1) if self._last_obs_ts is not None else None
            move_age_ms = round((now - self._last_move_ts) * 1000.0, 1) if self._last_move_ts is not None else None
            return {
                "active": self._active,
                "cursor": self.cursor,
                "est_cursor": tuple(round(v, 1) for v in self._est_pos) if self._est_pos is not None else None,
                "target": self._target,
                "obs_age_ms": obs_age_ms,
                "last_move_age_ms": move_age_ms,
                "template": bool(self.templates),
                "templates_count": len(self.templates),
                "damping": self.damping,
                "max_step_px": self.max_step_px,
                "settle_px": self.settle_px,
                "hardware_latency_ms": round(self.hardware_latency_s * 1000.0, 1),
                "target_noise_px": round(self._target_noise_px, 2),
                "in_hold": self._in_hold,
                "in_hold_deadband": self._hold_deadband_locked,
                "axis_hold_locked": list(self._axis_hold_locked),
                "human_pursuit_enabled": self.human_pursuit_enabled,
                "aim_drift_px": round(math.hypot(self._drift_cur[0], self._drift_cur[1]), 1),
                "in_reversal_lag": now < self._reversal_until,
                "in_human_pause": now < self._pause_until,
                "human_pause_count": self._pause_count,
                "last_tremor_px_s": round(self._last_tremor_px_s, 2),
                "pulse_gain": round(self._pulse_cur, 3),
                **self.stats,
            }

    def __enter__(self) -> "RemoteOverrideController":
        self.start()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.end(reason="context_exit")
