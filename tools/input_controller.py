# -*- coding: utf-8 -*-
"""输入控制与热键管理模块。

功能特性：
1. 鼠标跟随控制器 (MouseFollower)：
   - 将小游戏石盘内部检测中心像素映射到物理桌面屏幕坐标 (支持多显示器与 DPI 缩放)。
   - 拟人模式由独立线程以连续速度、轻微弧线和终点收敛跟随目标，不阻塞识别线程。
   - 可关闭拟人模式恢复即时跟随；小游戏结束后取消待执行轨迹并释放鼠标。
   - 全局紧急中断机制：按下中断按键（默认 F7）立即打断鼠标控制，防止用户接管冲突。
2. 自动化即时回放触发器 (ReplayTrigger)：
   - 小游戏结束时，通过 user32.keybd_event 模拟发送 NVIDIA 即时回放保存热键 (默认 Alt + F10)。
   - 支持解析多种按键组合 (如 Alt+F10, Ctrl+F10, F12 等)。
3. 设置持久化管理器 (SettingsManager)：
   - 读写 web_settings.json，统一管理鼠标控制开关、中断按键、录像开关、回放按键等配置。
"""

from __future__ import annotations

import ctypes
from ctypes import wintypes
import json
import math
import os
import random
import threading
import time

from tools.motion_backends import ABCurvesMotion, BezierMotion
from tools.motion_telemetry import MotionTelemetry
from tools.pause_schedule import PauseSchedule

# 设置高 DPI 感知，防止高分屏下坐标虚拟化偏移
try:
    ctypes.windll.shcore.SetProcessDpiAwareness(2)  # PROCESS_PER_MONITOR_DPI_AWARE
except Exception:
    try:
        ctypes.windll.user32.SetProcessDPIAware()
    except Exception:
        pass

u32 = ctypes.windll.user32
_thread_desktop_tls = threading.local()


def ensure_default_desktop() -> None:
    """确保当前线程挂载到交互式桌面 (WinSta0\\Default)，防止后台子线程 Win32 调用失败。"""
    if not hasattr(_thread_desktop_tls, "h_default") or not _thread_desktop_tls.h_default:
        try:
            h_default = u32.OpenDesktopW("Default", 0, False, 0x01FF)
            if h_default:
                u32.SetThreadDesktop(h_default)
                _thread_desktop_tls.h_default = h_default
        except Exception:
            pass


ensure_default_desktop()

# ---------------------------------------------------------------- 输出节拍
# D-035：工作线程从 120 Hz 固定节拍提到 250 Hz（≈4 ms 一次位移），对齐真人 250 Hz
# 录制的中位空档 4.06 ms。Windows 的 wait/sleep 默认只有 15.6 ms 粒度，节拍小于
# 7.5 ms 时必须把系统定时器精度提到 1 ms，否则 4 ms 的等待会被凑成 16 ms。
LEGACY_OUTPUT_HZ = 120.0
DEFAULT_OUTPUT_HZ = 250.0
MIN_OUTPUT_HZ = 60.0
MAX_OUTPUT_HZ = 250.0
_TIMER_RES_MS = 0


def set_timer_resolution(ms: int) -> None:
    """把系统定时器精度设为 ms 毫秒（0 = 交还默认）。重复调用是幂等的。"""
    global _TIMER_RES_MS
    ms = max(0, min(15, int(ms)))
    if ms == _TIMER_RES_MS:
        return
    try:
        winmm = ctypes.windll.winmm
        if _TIMER_RES_MS > 0:
            winmm.timeEndPeriod(_TIMER_RES_MS)
        _TIMER_RES_MS = 0
        if ms > 0:
            winmm.timeBeginPeriod(ms)
            _TIMER_RES_MS = ms
    except Exception:
        _TIMER_RES_MS = 0


# Win32 Virtual Key 映射表
VK_MAP = {
    "ALT": 0x12,
    "MENU": 0x12,
    "CTRL": 0x11,
    "CONTROL": 0x11,
    "SHIFT": 0x10,
    "WIN": 0x5B,
    "ESC": 0x1B,
    "ESCAPE": 0x1B,
    "SPACE": 0x20,
    "ENTER": 0x0D,
    "TAB": 0x09,
    "BACKSPACE": 0x08,
    "F1": 0x70,
    "F2": 0x71,
    "F3": 0x72,
    "F4": 0x73,
    "F5": 0x74,
    "F6": 0x75,
    "F7": 0x76,
    "F8": 0x77,
    "F9": 0x78,
    "F10": 0x79,
    "F11": 0x7A,
    "F12": 0x7B,
}
# 补充字母和数字键
for c in range(ord('A'), ord('Z') + 1):
    VK_MAP[chr(c)] = c
for c in range(ord('0'), ord('9') + 1):
    VK_MAP[chr(c)] = c

KEYEVENTF_KEYUP = 0x0002
u32 = ctypes.windll.user32


def parse_hotkey(hotkey_str: str) -> list[int]:
    """将热键字符串（如 'Alt+F10' 或 'F7'）解析为虚拟键码列表。"""
    if not hotkey_str:
        return []
    parts = [p.strip().upper() for p in hotkey_str.replace(" ", "").split("+") if p.strip()]
    vk_list = []
    for p in parts:
        if p in VK_MAP:
            vk_list.append(VK_MAP[p])
        elif len(p) == 1 and p in VK_MAP:
            vk_list.append(VK_MAP[p])
        else:
            print(f"[InputController] 警告: 未知键名 '{p}'")
    return vk_list


def simulate_hotkey(hotkey_str: str) -> bool:
    """模拟按下并释放一组组合键（用于触发 NVIDIA 即时回放保存等系统功能）。"""
    vk_codes = parse_hotkey(hotkey_str)
    if not vk_codes:
        return False

    try:
        # 按序按下
        for vk in vk_codes:
            u32.keybd_event(vk, 0, 0, 0)
            time.sleep(0.02)
        time.sleep(0.06)
        # 逆序释放
        for vk in reversed(vk_codes):
            u32.keybd_event(vk, 0, KEYEVENTF_KEYUP, 0)
            time.sleep(0.02)
        print(f"[InputController] 成功模拟发送热键: {hotkey_str} ({[hex(k) for k in vk_codes]})")
        return True
    except Exception as e:
        print(f"[InputController] 模拟发送热键失败: {e}")
        return False


class SettingsManager:
    """管理 Web GUI 配置项的加载与保存。"""

    DEFAULT_SETTINGS = {
        "show_detection_boxes": True,
        "show_decoy_boxes": True,
        "mouse_control_enabled": False,
        "mouse_interrupt_hotkey": "F7",
        "mouse_humanized_enabled": True,
        "mouse_motion_backend": "damped",
        "mouse_motion_speed": 1.0,
        "mouse_abcurves_pixels_per_count": 4.0,
        "mouse_abcurves_time_rate": 2.5,
        "mouse_abcurves_catchup_gain": 5.0,
        "mouse_feedforward_enabled": True,
        "mouse_feedforward_lead_ms": 20.0,
        "mouse_error_tier_enabled": False,
        "mouse_target_coast_ms": 80.0,
        "mouse_bezier_settle_px": 3.0,
        # 贴近静默：误差小于 hold_px 停手，涨到 hold_exit_px 恢复（0 = 关闭）。
        "mouse_bezier_hold_px": 0.0,
        "mouse_bezier_hold_exit_px": 0.0,
        "mouse_bezier_hold_max_speed": 150.0,
        "mouse_target_smooth_ms": 40.0,
        # 目标低通（D-050）：对「提交给轨迹后端的目标点」做一阶低通，0 = 关闭。
        # 实测依据（4 局 250 Hz 真人录制 vs 机器人 250 Hz 重放）：真人 40 ms 尺度的
        # 相对速度突变 dv/v 0.31–0.41、>45° 急转占比 0.00–0.02；我们现状（damped 1.8×）
        # 是 0.52 / 0.119。damped + 80 ms 低通 → 0.33 / 0.017，落进真人区间。
        # 代价：对「含检测噪声的目标」的跟随误差 p50 7.0→12.4 px、p90 22.3→29.8 px
        # （对着 80 ms 平滑后的目标当代理真值算，误差 2.9→6.3 px）。默认关闭。
        "mouse_target_filter_ms": 0.0,
        # 真人画像（human_profile.json 路径）。空 = 不启用；只在 bezier 后端生效。
        "mouse_bezier_profile": "",
        # 输出节拍（D-035）：250 Hz ≈ 每 4 ms 一次位移，对齐真人 250 Hz 录制；
        # 120 = 旧行为。降下来可做 A/B（例如 120 看「阶梯感」是否消失）。
        "mouse_output_hz": 250.0,
        # 相对鼠标模式（D-049）：True = 只发 MOUSEEVENTF_MOVE 的相对 dx/dy，
        # 不碰 SetCursorPos / ABSOLUTE。默认 False（沿用绝对坐标），因为相对模式
        # 的落点精度依赖系统「指针精确度」设置，且多屏/DPI 下需要先实机标定。
        "mouse_relative_mode": False,
        # ---- 双机模式（D-055）----
        # 画面从通用共享内存画面输出 LocalKVM_Frame_v1 取（外部本地进程写入的 1366×768 还原帧，供只读订阅），
        # 鼠标不再走本地 Win32，而是通过回环 TCP NDJSON 接管通道（override_server）发
        # start/heartbeat/move_rel/mouse_button/end。默认关闭，本地模式行为完全不变。
        "remote_override_enabled": False,
        "remote_override_host": "127.0.0.1",
        "remote_override_port": 24910,
        # 看门狗租期与续租间隔：对端 TTL 到期会自动归还控制权，所以心跳必须显著快于 TTL。
        "remote_override_ttl_ms": 2000,
        "remote_override_heartbeat_ms": 500,
        "remote_shm_name": "LocalKVM_Frame_v1",
        "remote_frame_width": 1366,
        "remote_frame_height": 768,
        "remote_frame_channels": 3,
        # 游戏指针模板（单文件 / 多路径 / 文件夹，支持 3 通道 BGR 与 4 通道 BGRA 掩码）。
        "remote_cursor_template": "assets/cursors",
        "remote_locate_conf": 0.75,
        "remote_damping": 0.72,
        "remote_max_step_px": 90.0,
        "remote_settle_px": 5.0,
        "remote_settle_delay_s": 0.100,
        "remote_initial_gain": 1.0,
        "remote_feedforward_lead_s": 0.078,
        # ---- 双环 100Hz 连续微步 + Smith 预估器参数 ----
        "remote_output_hz": 100.0,
        "remote_vision_period_s": 0.025,
        "remote_hardware_latency_s": 0.100,
        "remote_kp": 9.0,
        "remote_vel_tau_s": 0.024,
        "remote_max_speed_px_s": 950.0,
        "remote_max_micro_step_cnt": 10,
        "remote_drift_corr_gain": 0.32,
        "remote_hold_enter_px": 8.0,
        "remote_hold_exit_px": 14.0,
        "remote_target_smooth_s": 0.022,
        "remote_arc_max_ratio": 0.025,
        "remote_human_pursuit_enabled": True,
        "remote_human_aim_drift_px": 5.0,
        "remote_human_reversal_lag_s": 0.055,
        "remote_human_cadence_jitter": 0.16,
        "remote_result_esc_enabled": True,
        "remote_result_esc_delay_min_s": 1.15,
        "remote_result_esc_delay_max_s": 1.85,
        "remote_click_enabled": False,
        # 停—动节奏（D-035）：真人连续追踪会「走 ~0.4 s 停 ~80 ms」（λ≈1.5/s、16% 静止）。
        # 默认取保守档 0.4 次/秒 × 60 ms（离线 ≈7–9% 静止，误差 p50 +0.3 px）；
        # 要完全贴人类签名把 rate 拉到 1.5、ms 拉到 80（离线误差 p50 +2.2 px、p90 +7.6 px）。
        "mouse_pause_enabled": True,
        "mouse_pause_rate_hz": 0.4,
        "mouse_pause_ms": 60.0,
        "mouse_pause_sigma": 0.73,
        # 落后超过该误差时不停：追都追不上还故意停手等于放弃跟随。
        "mouse_pause_max_err_px": 25.0,
        "motion_session_log_enabled": True,
        "replay_record_enabled": True,
        "replay_hotkey": "Alt+F10",
    }

    def __init__(self, config_path: str | None = None) -> None:
        if config_path is None:
            config_path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "web_settings.json")
        self.config_path = config_path
        self.lock = threading.Lock()
        self.settings = self.DEFAULT_SETTINGS.copy()
        self.load()

    def load(self) -> dict:
        with self.lock:
            if os.path.exists(self.config_path):
                try:
                    with open(self.config_path, "r", encoding="utf-8") as f:
                        data = json.load(f)
                    for k, v in self.DEFAULT_SETTINGS.items():
                        if k in data:
                            self.settings[k] = data[k]
                except Exception as e:
                    print(f"[SettingsManager] 加载设置失败，使用默认值: {e}")
            return self.settings.copy()

    def save(self, new_settings: dict) -> dict:
        with self.lock:
            for k in self.DEFAULT_SETTINGS:
                if k in new_settings:
                    self.settings[k] = new_settings[k]
            try:
                with open(self.config_path, "w", encoding="utf-8") as f:
                    json.dump(self.settings, f, ensure_ascii=False, indent=2)
            except Exception as e:
                print(f"[SettingsManager] 保存设置失败: {e}")
            return self.settings.copy()

    def get(self, key: str, default=None):
        with self.lock:
            return self.settings.get(key, default)


class HumanizedMotion:
    """带连续速度的二维平滑追踪器；不依赖 Win32，便于独立验证。

    阶段 C/D：目标速度前馈 + 误差分段增益。
    - 前馈：`aim = target + v_target × lead_s`，抵消指数趋近在匀速段的稳态滞后
      （v/k）。目标静止时速度估计衰减为 0，前馈项消失，终点精度不受影响。
    - 分段增益：>32px 全速逼近、8–32px 线性收敛、<8px 微修正，抑制末端抖动。
    - 首次锁定/大改向且目标在动时，用目标速度的 70% 作为初速，减少起步慢半拍。
    """

    # 实验值，待实机标定（见 STATUS 待确认项）
    FEEDFORWARD_MAX_LEAD_PX = 60.0
    FEEDFORWARD_LEAD_DISTANCE_RATIO = 0.9  # 前馈位移不超过剩余距离的该比例，避免过冲
    STATIC_DECAY_S = 0.06          # 目标不再变化后速度估计的衰减时间常数
    STARTUP_SEED_RATIO = 0.7       # 首次锁定时的初速匹配比例
    TIER_FULL_PX = 32.0
    TIER_MICRO_PX = 8.0
    TIER_MICRO_GAIN = 0.55
    # 前馈速度死区：低速/小幅抖动不放大（cycle_00065 这类小目标素材的噪声抑制）。
    FEEDFORWARD_SPEED_FLOOR = 60.0    # 低于该目标速度不施加前馈
    FEEDFORWARD_SPEED_FULL = 140.0    # 达到该目标速度后前馈全量生效

    def __init__(self, start: tuple[float, float], rng: random.Random | None = None) -> None:
        self.x, self.y = float(start[0]), float(start[1])
        self.vx = 0.0
        self.vy = 0.0
        self.target: tuple[float, float] | None = None
        self.rng = rng or random.Random()
        self.arc_distance = 0.0
        self.arc_strength = 0.0
        self.arc_normal = (0.0, 0.0)
        self.response_scale = 1.0
        # 前馈与分段增益状态
        self.target_vx = 0.0
        self.target_vy = 0.0
        self.feedforward_enabled = True
        self.error_tier_enabled = False
        self.lead_s = 0.060
        self._clock = 0.0
        self._target_changed_clock = 0.0

    def configure_feedforward(self, enabled: bool, lead_s: float, error_tier: bool = True) -> None:
        self.feedforward_enabled = bool(enabled)
        self.lead_s = max(0.0, min(float(lead_s), 0.20))
        self.error_tier_enabled = bool(error_tier)

    def set_target_velocity(self, vx: float, vy: float) -> None:
        """由 MouseFollower 提交的目标屏幕速度（px/s）。"""
        try:
            vx, vy = float(vx), float(vy)
        except (TypeError, ValueError):
            return
        if not (math.isfinite(vx) and math.isfinite(vy)):
            return
        self.target_vx, self.target_vy = vx, vy

    @property
    def position(self) -> tuple[float, float]:
        return self.x, self.y

    @property
    def speed(self) -> float:
        return math.hypot(self.vx, self.vy)

    def set_target(self, target: tuple[float, float]) -> None:
        tx, ty = float(target[0]), float(target[1])
        if not math.isfinite(tx) or not math.isfinite(ty):
            raise ValueError("鼠标目标坐标必须是有限数值")
        previous = self.target
        self.target = (tx, ty)
        if previous != self.target:
            self._target_changed_clock = self._clock
        target_shift = math.hypot(tx - previous[0], ty - previous[1]) if previous else math.inf
        dx, dy = tx - self.x, ty - self.y
        distance = math.hypot(dx, dy)

        # 起步前馈：首次锁定/大幅改向且目标在动时，匹配一部分目标速度，避免从零加速。
        if self.feedforward_enabled and distance >= 12.0:
            v_mag = math.hypot(self.target_vx, self.target_vy)
            large_change = previous is None or target_shift >= 18.0
            if large_change and v_mag > 40.0 and math.hypot(self.vx, self.vy) < 0.4 * v_mag:
                seed = min(v_mag, 1200.0) * self.STARTUP_SEED_RATIO / v_mag
                self.vx, self.vy = self.target_vx * seed, self.target_vy * seed

        # 大幅改向时生成一段很浅的弧线；小目标更新保留当前运动状态，避免每帧重新加速。
        if previous is None or target_shift >= 18.0 or distance > self.arc_distance * 1.5:
            self.arc_distance = max(distance, 1.0)
            if distance >= 12.0:
                self.arc_normal = (-dy / distance, dx / distance)
                amplitude = min(12.0, distance * self.rng.uniform(0.012, 0.04))
                self.arc_strength = amplitude * self.rng.choice((-1.0, 1.0))
            else:
                self.arc_normal = (0.0, 0.0)
                self.arc_strength = 0.0
            self.response_scale = self.rng.uniform(0.94, 1.06)

    def step(self, dt: float, speed_scale: float = 1.0) -> bool:
        """推进一个时间步；到达真实目标后吸附到整数事件可表达的精确位置。"""
        if self.target is None:
            return True
        dt = max(0.0005, min(float(dt), 0.05))
        speed_scale = max(0.5, min(float(speed_scale), 2.0))
        self._clock += dt
        # 目标不再变化后速度估计指数衰减，前馈项随之消失，保证静止目标的终点精度。
        if (self._clock - self._target_changed_clock) > 0.05:
            decay_v = math.exp(-dt / self.STATIC_DECAY_S)
            self.target_vx *= decay_v
            self.target_vy *= decay_v
        if math.hypot(self.target_vx, self.target_vy) < 1.0:
            self.target_vx = self.target_vy = 0.0
        tx, ty = self.target
        dx, dy = tx - self.x, ty - self.y
        distance = math.hypot(dx, dy)
        if distance <= 0.75 and self.speed <= 120.0:
            self.x, self.y = tx, ty
            self.vx = self.vy = 0.0
            return True

        # 弧线只影响中间过程，并随剩余距离消失，终点不会被随机偏移污染。
        progress = max(0.0, min(1.0, 1.0 - distance / max(self.arc_distance, 1.0)))
        arc = self.arc_strength * math.sin(math.pi * progress) * min(1.0, distance / 8.0)

        # 速度前馈：沿目标运动方向提前 lead，抵消匀速段的稳态滞后；上限防止过冲。
        lead_x = lead_y = 0.0
        if self.feedforward_enabled and distance > 0.5:
            v_mag = math.hypot(self.target_vx, self.target_vy)
            if v_mag > self.FEEDFORWARD_SPEED_FLOOR:
                ramp = min(1.0, (v_mag - self.FEEDFORWARD_SPEED_FLOOR)
                           / (self.FEEDFORWARD_SPEED_FULL - self.FEEDFORWARD_SPEED_FLOOR))
                lead_x = self.target_vx * self.lead_s * ramp
                lead_y = self.target_vy * self.lead_s * ramp
                lead_mag = math.hypot(lead_x, lead_y)
                cap = min(self.FEEDFORWARD_MAX_LEAD_PX, distance * self.FEEDFORWARD_LEAD_DISTANCE_RATIO)
                if lead_mag > 1e-9:
                    scale = max(0.0, cap) / lead_mag
                    if scale < 1.0:
                        lead_x *= scale
                        lead_y *= scale

        aim_x = tx + lead_x + self.arc_normal[0] * arc
        aim_y = ty + lead_y + self.arc_normal[1] * arc

        # 临界阻尼弹簧的解析解：目标改变时保留速度，且固定目标下不会过冲。
        # 误差分段增益：远距离全速、中距离渐进、贴近时降增益抑制微抖动。
        tier = 1.0
        if self.error_tier_enabled:
            if distance >= self.TIER_FULL_PX:
                tier = 1.0
            elif distance >= self.TIER_MICRO_PX:
                span = self.TIER_FULL_PX - self.TIER_MICRO_PX
                tier = 0.75 + 0.25 * (distance - self.TIER_MICRO_PX) / span
            else:
                tier = self.TIER_MICRO_GAIN + (0.75 - self.TIER_MICRO_GAIN) * max(0.0, distance) / self.TIER_MICRO_PX
        omega = (18.0 + 4.0 * math.log2(1.0 + distance / 80.0)) * self.response_scale * speed_scale * tier
        omega = max(16.0 * tier, min(40.0, omega))
        offset_x, offset_y = self.x - aim_x, self.y - aim_y
        coeff_x, coeff_y = self.vx + omega * offset_x, self.vy + omega * offset_y
        decay = math.exp(-omega * dt)
        self.x = aim_x + (offset_x + coeff_x * dt) * decay
        self.y = aim_y + (offset_y + coeff_y * dt) * decay
        self.vx = (self.vx - omega * coeff_x * dt) * decay
        self.vy = (self.vy - omega * coeff_y * dt) * decay

        remaining = math.hypot(tx - self.x, ty - self.y)
        if remaining <= 0.75 and self.speed <= 120.0:
            self.x, self.y = tx, ty
            self.vx = self.vy = 0.0
            return True
        return False


class MouseFollower:
    """鼠标跟随执行器、拟人轨迹线程与紧急中断监听器。"""

    # 虚拟桌面与鼠标事件常量
    SM_XVIRTUALSCREEN = 76
    SM_YVIRTUALSCREEN = 77
    SM_CXVIRTUALSCREEN = 78
    SM_CYVIRTUALSCREEN = 79
    MOUSEEVENTF_MOVE = 0x0001
    MOUSEEVENTF_ABSOLUTE = 0x8000
    MOUSEEVENTF_VIRTUALDESK = 0x4000
    # 相对模式单步位移上限（px）。250 Hz 下 250 px/tick ≈ 62500 px/s，远超真实
    # 摆臂速度，限幅只用来挡住「极端跳变导致单次 dx/dy 过大」，避免一次
    # mouse_event 把指针甩到屏幕另一端。
    RELATIVE_MAX_STEP_PX = 250
    # 一次 _write_cursor 最多拆几拍。250 px × 16 = 4000 px，够覆盖 4K 虚拟桌面
    # 的整屏跳变（即时跟随路径需要「一次调用就到位」，否则同目标会被去重吞掉）。
    RELATIVE_MAX_STEPS = 16

    # 目标低通（D-050）：单帧目标跳变超过该值视为「换目标/场景切换」，直接重置滤波器，
    # 否则会花 ~3τ 才追上，表现成开局的假滞后。
    TARGET_FILTER_RESET_PX = 60.0
    # 目标停更超过该时长再恢复时同样重置（中间很可能换了目标）。
    TARGET_FILTER_RESET_S = 0.5

    def __init__(self, settings_manager: SettingsManager) -> None:
        self.settings_manager = settings_manager
        self.lock = threading.Lock()
        self.condition = threading.Condition(self.lock)
        self.interrupted = False
        self._interrupt_hotkey_down = False
        self.is_active = False
        self.last_move_time = 0.0
        self.last_target_screen: tuple[int, int] | None = None
        self.move_count = 0
        self.pending_target: tuple[int, int] | None = None
        self.motion_rng = random.Random()
        self.last_worker_error_at = 0.0
        self.last_selected_backend = "damped"
        self.failed_backend: str | None = None
        self.active_motion_backend = "damped"
        self.last_motion_error: str | None = None
        self.motion_cache: dict[str, object] = {}
        # 画像 JSON 缓存：_create_motion 只在初始化/用户拖动时调用，但仍按
        # (路径, mtime, 大小) 缓存，避免反复解析几十 KB 的 JSON。
        self._profile_cache: tuple[tuple, dict | None] | None = None
        # D-035：停—动节奏调度器（None = 停用或尚未初始化）。
        self._pause: PauseSchedule | None = None
        self._pause_key: tuple | None = None
        self._pause_t0 = 0.0
        # D-050：目标低通状态（None = 尚未初始化或已关闭）。
        self._filtered_target: tuple[float, float] | None = None
        self._filter_ts = 0.0
        # 阶段 C：目标速度估计（屏幕 px/s）与短时丢失外推状态。
        self.target_velocity: tuple[float, float] = (0.0, 0.0)
        self._target_change_ts = 0.0
        # 全链路埋点：只记录时间戳与坐标，不参与任何控制决策。
        self.telemetry = MotionTelemetry(
            enabled=bool(settings_manager.get("motion_session_log_enabled", True))
        )
        ensure_default_desktop()
        self.worker_thread = threading.Thread(target=self._motion_loop, daemon=True, name="HumanizedMouseWorker")
        self.worker_thread.start()

    def _motion_speed(self) -> float:
        try:
            return max(0.5, min(float(self.settings_manager.get("mouse_motion_speed", 1.0)), 2.0))
        except (TypeError, ValueError):
            return 1.0

    def _target_filter_s(self) -> float:
        """目标低通时间常数（秒）。0 = 关闭，保持逐帧直给。"""
        try:
            ms = float(self.settings_manager.get("mouse_target_filter_ms", 0.0))
        except (TypeError, ValueError):
            return 0.0
        return max(0.0, min(ms, 300.0)) / 1000.0

    def _filter_target(self, target: tuple[int, int]) -> tuple[int, int]:
        """对目标点做一阶低通（D-050）；关闭或需重置时原样返回。

        存在意义：识别帧率只有 16–50 fps，且框中心逐帧抖动 1–2 px。把每个采样点
        原样交给轨迹后端，输出会在 40 ms 尺度上出现真人不会有的急转（实测 >45°
        急转占比 0.119，真人是 0.00–0.02）。低通之后这两项落进真人区间，代价是
        对「含噪声的目标」的跟随误差变大。
        """
        tau = self._target_filter_s()
        if tau <= 0.0:
            self._filtered_target = None
            return target
        now = time.perf_counter()
        prev = self._filtered_target
        if prev is None:
            self._filtered_target = (float(target[0]), float(target[1]))
            self._filter_ts = now
            return target
        dt = now - self._filter_ts
        if (dt > self.TARGET_FILTER_RESET_S
                or math.hypot(target[0] - prev[0], target[1] - prev[1]) > self.TARGET_FILTER_RESET_PX):
            # 换目标 / 场景切换 / 长时间无目标：直接吸附，不做低通。
            self._filtered_target = (float(target[0]), float(target[1]))
            self._filter_ts = now
            return target
        alpha = dt / (tau + dt)
        fx = prev[0] + (float(target[0]) - prev[0]) * alpha
        fy = prev[1] + (float(target[1]) - prev[1]) * alpha
        self._filtered_target = (fx, fy)
        self._filter_ts = now
        return (int(round(fx)), int(round(fy)))

    def _reset_target_filter(self) -> None:
        self._filtered_target = None
        self._filter_ts = 0.0

    def _output_hz(self) -> float:
        """工作线程的输出节拍（Hz）。120 = D-034 之前的旧行为。"""
        try:
            hz = float(self.settings_manager.get("mouse_output_hz", DEFAULT_OUTPUT_HZ))
        except (TypeError, ValueError):
            hz = DEFAULT_OUTPUT_HZ
        return max(MIN_OUTPUT_HZ, min(MAX_OUTPUT_HZ, hz))

    def _output_period(self) -> float:
        return 1.0 / self._output_hz()

    def _pause_settings(self) -> tuple[bool, float, float, float, float]:
        """停—动节奏参数 (启用, 到达率, 时长中位(s), σ, 最大允许误差)。"""
        try:
            enabled = bool(self.settings_manager.get("mouse_pause_enabled", False))
            rate = max(0.0, min(float(self.settings_manager.get("mouse_pause_rate_hz", 0.4)), 3.0))
            p50 = max(20.0, min(float(self.settings_manager.get("mouse_pause_ms", 60.0)), 300.0)) / 1000.0
            sigma = max(0.0, min(float(self.settings_manager.get("mouse_pause_sigma", 0.73)), 1.2))
            max_err = max(0.0, min(float(self.settings_manager.get("mouse_pause_max_err_px", 25.0)), 400.0))
        except (TypeError, ValueError):
            return False, 0.4, 0.06, 0.73, 25.0
        return enabled, rate, p50, sigma, max_err

    def _reset_pause(self) -> None:
        """丢掉当前停顿时序（新一局 / 目标丢失 / 中断），下次重新抽到达间隔。"""
        if self._pause is not None:
            self._pause.reset()
        self._pause = None
        self._pause_key = None
        self._pause_t0 = 0.0

    def _pause_gate(self, now: float, motion) -> bool:
        """本 tick 是否应冻结输出（真正「手停住」）。

        只在**跟得上**时允许停：误差超过 `mouse_pause_max_err_px` 时不停手，否则就是
        主动放弃跟随（真人也会先追上去再停）。调度器按绝对时间推进，因此停住期间
        目标继续走，恢复后由下一次 set_target 依当前位置重建路径自行追上。
        """
        enabled, rate, p50, sigma, max_err = self._pause_settings()
        if not enabled or rate <= 0.0 or motion is None:
            return False
        target = getattr(motion, "target", None)
        if target is None:
            return False
        if math.hypot(target[0] - motion.x, target[1] - motion.y) > max_err:
            return False
        key = (round(rate, 3), round(p50, 4), round(sigma, 3))
        if self._pause is None or self._pause_key != key:
            self._pause = PauseSchedule(rate_hz=rate, p50_s=p50, sigma=sigma, seed=None)
            self._pause_key = key
            self._pause_t0 = now
        return bool(self._pause(now - self._pause_t0, None))

    def _pace(self, deadline: float | None, period: float) -> float:
        """按绝对截止时间推进节拍，返回下一次的截止时间。

        用绝对时间而不是「每轮 sleep(1/hz)」，是因为目标提交的 `notify_all` 会把
        wait 提前唤醒：若按固定时长睡，唤醒频繁时实际节拍会漂到 30 Hz 并变得不均。
        这里早醒后继续等满剩余时间，保证输出间隔稳定；卡顿超过一个周期则重新对齐，
        不补发欠账（补发等于瞬间甩过去）。
        """
        now = time.perf_counter()
        if deadline is None or deadline < now - period or deadline > now + 4.0 * period:
            deadline = now + period
        with self.condition:
            while True:
                remain = deadline - time.perf_counter()
                if remain <= 0.0:
                    return deadline + period
                self.condition.wait(timeout=remain)

    def _motion_backend(self) -> str:
        selected = str(self.settings_manager.get("mouse_motion_backend", "damped")).strip().lower()
        if selected not in {"damped", "abcurves", "bezier"}:
            selected = "damped"
        if selected != self.last_selected_backend:
            self.last_selected_backend = selected
            self.failed_backend = None
            self.last_motion_error = None
        return "damped" if selected == self.failed_backend else selected

    def _abcurves_pixels_per_count(self) -> float:
        try:
            return max(0.25, min(float(self.settings_manager.get("mouse_abcurves_pixels_per_count", 4.0)), 32.0))
        except (TypeError, ValueError):
            return 4.0

    def _abcurves_time_rate(self) -> float:
        try:
            return max(0.5, min(float(self.settings_manager.get("mouse_abcurves_time_rate", 2.5)), 8.0))
        except (TypeError, ValueError):
            return 2.5

    def _abcurves_catchup_gain(self) -> float:
        try:
            return max(0.0, min(float(self.settings_manager.get("mouse_abcurves_catchup_gain", 5.0)), 20.0))
        except (TypeError, ValueError):
            return 5.0

    def _feedforward_settings(self) -> tuple[bool, float]:
        enabled = bool(self.settings_manager.get("mouse_feedforward_enabled", True))
        try:
            lead_ms = float(self.settings_manager.get("mouse_feedforward_lead_ms", 20.0))
        except (TypeError, ValueError):
            lead_ms = 20.0
        return enabled, max(0.0, min(lead_ms, 200.0)) / 1000.0

    def _error_tier_enabled(self) -> bool:
        return bool(self.settings_manager.get("mouse_error_tier_enabled", False))

    def _coast_seconds(self) -> float:
        try:
            return max(0.0, min(float(self.settings_manager.get("mouse_target_coast_ms", 80.0)), 200.0)) / 1000.0
        except (TypeError, ValueError):
            return 0.08

    def _bezier_target_smooth_s(self) -> float:
        """贝塞尔目标点平滑时间常数（0 表示关闭，退回 D-021 行为）。"""
        try:
            return max(0.0, min(float(self.settings_manager.get("mouse_target_smooth_ms", 40.0)), 200.0)) / 1000.0
        except (TypeError, ValueError):
            return 0.04

    def _bezier_settle_px(self) -> float:
        """贝塞尔贴脸死区半径；0 表示关闭（退回逐帧微修正）。"""
        try:
            return max(0.0, min(float(self.settings_manager.get("mouse_bezier_settle_px", 3.0)), 8.0))
        except (TypeError, ValueError):
            return 3.0

    def _bezier_hold(self) -> tuple[float, float, float]:
        """贴近静默三元组 (保持带, 退出带, 速度上限)；保持带 0 表示关闭。

        退出带小于保持带时按保持带 +2 px 兜底，否则滞回区为空、
        光标会在门槛上每帧开关一次，比不静默更抖。
        """
        try:
            enter = max(0.0, min(float(self.settings_manager.get("mouse_bezier_hold_px", 0.0)), 12.0))
            exit_px = max(0.0, min(float(self.settings_manager.get("mouse_bezier_hold_exit_px", 0.0)), 16.0))
            max_speed = max(0.0, min(float(self.settings_manager.get("mouse_bezier_hold_max_speed", 150.0)), 600.0))
        except (TypeError, ValueError):
            return 0.0, 0.0, 150.0
        if enter <= 0.0:
            return 0.0, 0.0, max_speed
        return enter, (exit_px if exit_px > enter else enter + 2.0), max_speed

    def _bezier_profile(self) -> dict | None:
        """读取并缓存真人画像；路径为空/文件不存在/解析失败一律返回 None（退回旧行为）。"""
        raw = str(self.settings_manager.get("mouse_bezier_profile", "") or "").strip()
        if not raw:
            return None
        path = raw if os.path.isabs(raw) else os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))), raw)
        try:
            stat = os.stat(path)
        except OSError:
            return None
        key = (path, stat.st_mtime_ns, stat.st_size)
        if self._profile_cache is not None and self._profile_cache[0] == key:
            return self._profile_cache[1]
        try:
            with open(path, "r", encoding="utf-8") as fh:
                data = json.load(fh)
        except (OSError, ValueError) as exc:
            print(f"[MouseFollower] 画像读取失败，退回旧轨迹: {exc}")
            data = None
        self._profile_cache = (key, data)
        return data

    def _make_terminal_motion(self, start: tuple[float, float]) -> "HumanizedMotion":
        motion = HumanizedMotion(start, rng=self.motion_rng)
        enabled, lead_s = self._feedforward_settings()
        motion.configure_feedforward(enabled, lead_s, self._error_tier_enabled())
        return motion

    def _motion_params(self) -> dict:
        """当前轨迹参数快照，随会话帧记录，便于离线按同参数复放。"""
        enabled, lead_s = self._feedforward_settings()
        return {
            "speed": self._motion_speed(),
            "humanized": bool(self.settings_manager.get("mouse_humanized_enabled", True)),
            "abcurves_pixels_per_count": self._abcurves_pixels_per_count(),
            "abcurves_time_rate": self._abcurves_time_rate(),
            "abcurves_catchup_gain": self._abcurves_catchup_gain(),
            "feedforward": enabled,
            "feedforward_lead_ms": round(lead_s * 1000.0, 1),
            "error_tier": self._error_tier_enabled(),
            "coast_ms": round(self._coast_seconds() * 1000.0, 1),
            "bezier_settle_px": round(self._bezier_settle_px(), 2),
            "bezier_hold_px": [round(v, 2) for v in self._bezier_hold()],
            "target_smooth_ms": round(self._bezier_target_smooth_s() * 1000.0, 1),
            "bezier_profile": os.path.basename(str(self.settings_manager.get("mouse_bezier_profile", "") or "")),
            "output_hz": round(self._output_hz(), 1),
            "pause": self._pause_snapshot(),
            # D-049：会话日志据此区分本局输出是绝对坐标还是相对位移。
            "relative_mode": self._relative_mode_enabled(),
            # D-050：目标低通时间常数（ms），0 = 关闭。
            "target_filter_ms": round(self._target_filter_s() * 1000.0, 1),
        }

    def _pause_snapshot(self) -> dict:
        enabled, rate, p50, sigma, max_err = self._pause_settings()
        return {
            "enabled": enabled,
            "rate_hz": round(rate, 3),
            "p50_ms": round(p50 * 1000.0, 1),
            "sigma": round(sigma, 3),
            "max_err_px": round(max_err, 1),
        }

    def _create_motion(self, backend: str, actual: tuple[float, float]):
        if backend == "abcurves":
            scale = self._abcurves_pixels_per_count()
            time_rate = self._abcurves_time_rate()
            catchup_gain = self._abcurves_catchup_gain()
            cache_key = f"abcurves:{scale:.4f}:{time_rate:.4f}:{catchup_gain:.4f}"
            cached = self.motion_cache.get(cache_key)
            if cached is not None:
                cached.rebase(actual)
                return cached
            motion = ABCurvesMotion(
                actual,
                terminal_factory=self._make_terminal_motion,
                pixels_per_count=scale,
                time_rate=time_rate,
                catchup_gain=catchup_gain,
            )
            self.motion_cache[cache_key] = motion
            return motion
        if backend == "bezier":
            motion = BezierMotion(actual, rng=self.motion_rng)
            enabled, lead_s = self._feedforward_settings()
            motion.configure_feedforward(enabled, lead_s, self._error_tier_enabled())
            # 贴脸死区可现场标定（0 = 关闭，退回逐帧微修正）。
            motion.SETTLE_PX = self._bezier_settle_px()
            # 目标点平滑可现场标定（0 = 关闭，退回 D-021 的原始检测点）。
            motion.TARGET_SMOOTH_S = self._bezier_target_smooth_s()
            # 贴近静默可现场标定（保持带 0 = 关闭，退回逐 tick 修正）。
            hold_enter, hold_exit, hold_max_speed = self._bezier_hold()
            motion.HOLD_ENTER_PX = hold_enter
            motion.HOLD_EXIT_PX = hold_exit
            motion.HOLD_MAX_TARGET_SPEED = hold_max_speed
            # 阶段 I：真人画像（时长/弧偏/时间曲线）。None 时行为与未挂载完全一致。
            motion.apply_profile(self._bezier_profile())
            return motion
        return self._make_terminal_motion(actual)

    def get_latency_status(self) -> dict:
        """近期 capture→result / submit→cursor 延迟分布（阶段 B 口径）。"""
        return self.telemetry.recent_summary()

    def get_motion_status(self) -> dict:
        with self.lock:
            pause = self._pause
            pause_count = int(getattr(pause, "count", 0) or 0)
            pause_seconds = float(getattr(pause, "total_s", 0.0) or 0.0)
            return {
                "selected": str(self.settings_manager.get("mouse_motion_backend", "damped")),
                "active": self.active_motion_backend,
                "error": self.last_motion_error,
                # D-035：实机 A/B 看「停了多少次、共多少秒」，避免只靠手感判断。
                "output_hz": round(self._output_hz(), 1),
                "pause_enabled": bool(self._pause_settings()[0]),
                "pause_count": pause_count,
                "pause_seconds": round(pause_seconds, 2),
            }

    def _record_motion_failure(self, backend: str, exc: Exception) -> None:
        with self.lock:
            self.last_motion_error = f"{backend}: {type(exc).__name__}: {exc}"
            if backend != "damped":
                self.failed_backend = backend
            self.active_motion_backend = "damped" if backend != "damped" else "error"

    def check_interrupt(self) -> bool:
        """热键每次完整按下切换暂停/恢复；持续按住不会反复切换。"""
        ensure_default_desktop()
        hotkey_str = self.settings_manager.get("mouse_interrupt_hotkey", "F7")
        vks = parse_hotkey(hotkey_str)
        all_down = bool(vks) and all(u32.GetAsyncKeyState(vk) & 0x8000 for vk in vks)
        pressed_edge = False

        with self.condition:
            pressed_edge = all_down and not self._interrupt_hotkey_down
            self._interrupt_hotkey_down = all_down
            if pressed_edge:
                self.interrupted = not self.interrupted
                # 两种切换都丢弃旧目标；恢复后由最新识别帧重新提交，避免追赶暂停前坐标。
                self.last_target_screen = None
                self.pending_target = None
                self.target_velocity = (0.0, 0.0)
                self.condition.notify_all()
            interrupted = self.interrupted

        if pressed_edge:
            if interrupted:
                print(f"\n[MouseFollower] 用户按下了中断键 [{hotkey_str}]，已暂停鼠标控制；松开再按一次恢复。")
            else:
                print(f"\n[MouseFollower] 用户再次按下了中断键 [{hotkey_str}]，已恢复鼠标跟随。")
        return interrupted

    def reset_for_new_game(self) -> None:
        """新小游戏开始时重置中断标志、激活状态与轨迹状态。"""
        with self.condition:
            self.interrupted = False
            self._interrupt_hotkey_down = False
            self.is_active = True
            self.last_target_screen = None
            self.pending_target = None
            self.target_velocity = (0.0, 0.0)
            self._target_change_ts = 0.0
            self._reset_target_filter()
            self.move_count = 0
            self.failed_backend = None
            self.last_motion_error = None
            self.condition.notify_all()
        ensure_default_desktop()

    def on_game_ended(self) -> None:
        """小游戏结束时立即释放鼠标控制权并取消尚未执行的轨迹。"""
        with self.condition:
            self.is_active = False
            self.interrupted = False
            self._interrupt_hotkey_down = False
            self.last_target_screen = None
            self.pending_target = None
            self.target_velocity = (0.0, 0.0)
            self._reset_target_filter()
            self.condition.notify_all()

    def _relative_mode_enabled(self) -> bool:
        """相对鼠标模式开关（D-049）。默认 False = 沿用绝对坐标写入。"""
        try:
            return bool(self.settings_manager.get("mouse_relative_mode", False))
        except Exception:
            return False

    def _remote_mode_enabled(self) -> bool:
        """双机模式开关（D-055）。True 时本地一个 Win32 鼠标 API 都不许调。"""
        try:
            return bool(self.settings_manager.get("remote_override_enabled", False))
        except Exception:
            return False

    def _write_cursor(self, x: int, y: int) -> bool:
        """在物理虚拟桌面坐标中写入一次指针位置。

        返回「是否真的发出了写入」。绝对模式恒为 True（与原实现一致）；
        相对模式在 dx == dy == 0 时不发事件，返回 False。
        """
        if self._remote_mode_enabled():
            # 双机模式：远端光标不在本机坐标系里，SetCursorPos/mouse_event 一律不调。
            return False
        if self._relative_mode_enabled():
            return self._write_cursor_relative(x, y)
        u32.SetCursorPos(x, y)
        vx = u32.GetSystemMetrics(self.SM_XVIRTUALSCREEN)
        vy = u32.GetSystemMetrics(self.SM_YVIRTUALSCREEN)
        vw = u32.GetSystemMetrics(self.SM_CXVIRTUALSCREEN)
        vh = u32.GetSystemMetrics(self.SM_CYVIRTUALSCREEN)
        if vw > 1 and vh > 1:
            norm_x = int(round((x - vx) * 65535.0 / float(vw - 1)))
            norm_y = int(round((y - vy) * 65535.0 / float(vh - 1)))
            flags = self.MOUSEEVENTF_MOVE | self.MOUSEEVENTF_ABSOLUTE | self.MOUSEEVENTF_VIRTUALDESK
            u32.mouse_event(flags, norm_x, norm_y, 0, 0)
        return True

    def _write_cursor_relative(self, x: int, y: int) -> bool:
        """只发相对位移：读真实坐标 → 算 dx/dy → 限幅拆分 → MOUSEEVENTF_MOVE。

        D-049：不调用 SetCursorPos、不带 MOUSEEVENTF_ABSOLUTE。以「读当前真实
        位置再补差」的闭环方式推进，因此不会累积截断误差（dx 被 int() 截成 0
        时，下一次读到的差距会自然变大）。落点精度依赖 Windows「指针精确度」
        关闭 + 指针速度 6/11，否则系统会按加速度曲线放大 dx/dy。

        超过单步上限时**拆成多拍发完**，而不是截断后留给下一拍：即时跟随路径
        对同一目标有去重（`last_target_screen == target` 直接返回），截断会让
        指针永远停在半路。
        """
        point = wintypes.POINT()
        if not u32.GetCursorPos(ctypes.byref(point)):
            raise OSError("GetCursorPos 调用失败")
        dx = int(x - point.x)
        dy = int(y - point.y)
        if dx == 0 and dy == 0:
            return False
        limit = self.RELATIVE_MAX_STEP_PX
        sent = False
        for _ in range(self.RELATIVE_MAX_STEPS):
            if dx == 0 and dy == 0:
                break
            step_x, step_y = dx, dy
            if abs(step_x) > limit or abs(step_y) > limit:
                # 等比缩放，保持方向不变。
                scale = float(limit) / float(max(abs(dx), abs(dy)))
                step_x = int(round(dx * scale))
                step_y = int(round(dy * scale))
                if step_x == 0 and step_y == 0:  # 极小位移被截断，留给下一拍
                    break
            u32.mouse_event(self.MOUSEEVENTF_MOVE, step_x, step_y, 0, 0)
            sent = True
            dx -= step_x
            dy -= step_y
        return sent

    def _record_move(self, target: tuple[int, int]) -> None:
        with self.lock:
            self.move_count += 1
            self.last_move_time = time.time()
            first_move = self.move_count == 1
        if first_move:
            print(f"[MouseFollower] 首次锁定跟随目标准心: 屏幕物理坐标 ({target[0]}, {target[1]})")

    def _motion_loop(self) -> None:
        """按输出节拍（默认 250 Hz ≈4 ms）执行轨迹，识别线程只提交目标、不发生 sleep。

        D-035 相对 120 Hz 旧行为只改了**输出层**：
        - 节拍由 `mouse_output_hz` 决定，控制律公式与后端状态机一字未改（都接受 dt）；
        - 节拍 < 7.5 ms 时把系统定时器精度提到 1 ms，否则 4 ms 的 wait 会被凑成 16 ms；
        - 节拍用绝对截止时间推进，避免目标通知的 `notify_all` 把周期打散。
        """
        ensure_default_desktop()
        motion = None
        backend = "damped"
        last_tick: float | None = None
        last_sent: tuple[int, int] | None = None
        deadline: float | None = None
        while True:
            # 暂停期间识别端可能暂时没有有效目标，工作线程仍需轮询松开/再按恢复。
            if self.interrupted:
                self.check_interrupt()
            with self.condition:
                enabled = bool(self.settings_manager.get("mouse_control_enabled", False))
                humanized = bool(self.settings_manager.get("mouse_humanized_enabled", True))
                requested_backend = self._motion_backend()
                if not enabled or not humanized or not self.is_active or self.interrupted:
                    self.pending_target = None
                    motion = None
                    last_sent = None
                    last_tick = None
                    deadline = None
                    self._reset_pause()
                    self.condition.wait(timeout=0.2)
                    continue
                if self.pending_target is None:
                    motion = None
                    last_sent = None
                    last_tick = None
                    deadline = None
                    self._reset_pause()
                    self.condition.wait(timeout=0.2)
                    continue
                target = self.pending_target
                # 阶段 C：目标停更（短暂丢失/识别空档）时按速度外推，窗口与位移均受限。
                coast_s = self._coast_seconds()
                age = time.perf_counter() - self._target_change_ts
                if coast_s > 0.0 and 0.0 < age <= coast_s:
                    vel_x, vel_y = self.target_velocity
                    if math.hypot(vel_x, vel_y) > 40.0:
                        decay = math.exp(-age / 0.06)
                        extra_x, extra_y = vel_x * age * decay, vel_y * age * decay
                        extra_mag = math.hypot(extra_x, extra_y)
                        if extra_mag > 24.0:
                            extra_x, extra_y = extra_x * 24.0 / extra_mag, extra_y * 24.0 / extra_mag
                        target = (int(round(target[0] + extra_x)), int(round(target[1] + extra_y)))

            period = self._output_period()
            # 4 ms 级节拍必须有 1 ms 定时器精度，否则 wait 会被凑到 15.6 ms（比 120 Hz 还慢）。
            set_timer_resolution(1 if period < 0.0075 else 0)
            if self.check_interrupt():
                deadline = self._pace(deadline, period)
                continue
            now = time.perf_counter()
            dt = period if last_tick is None else (now - last_tick)
            last_tick = now

            try:
                point = wintypes.POINT()
                if not u32.GetCursorPos(ctypes.byref(point)):
                    raise OSError("GetCursorPos 调用失败")
                actual = (float(point.x), float(point.y))
                if motion is None or backend != requested_backend:
                    backend = requested_backend
                    motion = self._create_motion(backend, actual)
                    with self.lock:
                        self.active_motion_backend = backend
                    last_tick = now
                    dt = period
                elif math.hypot(actual[0] - motion.x, actual[1] - motion.y) > 8.0:
                    # 用户直接拖动鼠标时从真实位置重建轨迹，不把指针拉回旧位置。
                    if hasattr(motion, "rebase"):
                        motion.rebase(actual)
                    else:
                        motion = self._create_motion(backend, actual)
                    dt = period

                # D-035 停—动节奏：真正「手停住」的 tick 不推进、不写游标。目标继续走，
                # 误差累积，恢复后由下一次 set_target 依当前位置重建路径自行追上。
                if self._pause_gate(now, motion):
                    deadline = self._pace(deadline, period)
                    continue

                if hasattr(motion, "set_target_velocity"):
                    motion.set_target_velocity(self.target_velocity[0], self.target_velocity[1])
                motion.set_target(target)
                motion.step(dt, self._motion_speed())
                write_ok = not self.check_interrupt()
                if write_ok:
                    with self.lock:
                        write_ok = bool(self.is_active and not self.interrupted
                                        and self.pending_target is not None)
                if write_ok:
                    next_position = (int(round(motion.x)), int(round(motion.y)))
                    # 相对模式（D-049）不能只看「目标点有没有变」：系统加速度会让
                    # 真实落点与 motion.x 有偏差，而轨迹一旦停在同一整数点上，
                    # 这里就会永远跳过写入、把偏差固化。改由 _write_cursor 用真实
                    # 坐标判断 dx==dy==0，等于每个 tick 做一次闭环修正。
                    if next_position != last_sent or self._relative_mode_enabled():
                        if self._write_cursor(*next_position):
                            self.telemetry.note_cursor_write(next_position, backend)
                            self._record_move(target)
                        last_sent = next_position
            except Exception as exc:
                self._record_motion_failure(backend, exc)
                now_wall = time.time()
                if now_wall - self.last_worker_error_at >= 1.0:
                    print(f"[MouseFollower] 轨迹后端 {backend} 执行失败，将回退阻尼模式: {exc}")
                    self.last_worker_error_at = now_wall
                with self.condition:
                    self.pending_target = None
                    self.last_target_screen = None
                if backend == "abcurves":
                    self.motion_cache.clear()
                motion = None
                last_sent = None
                last_tick = None
                self._reset_pause()

            # 新目标通知会提前唤醒，但 `_pace` 会等满剩余时间，保证输出间隔稳定。
            deadline = self._pace(deadline, period)

    def update_position(
        self,
        hwnd: int,
        client_x: float,
        client_y: float,
        frame_width: int,
        frame_height: int,
    ) -> bool:
        """将识别中心映射到屏幕坐标；拟人模式仅提交目标，由后台线程执行。"""
        if not self.settings_manager.get("mouse_control_enabled", False):
            return False

        if self._remote_mode_enabled():
            # 双机模式：目标交给 RemoteOverrideController 走接管通道（视觉闭环 + 相对位移），
            # 这里直接返回，避免任何本地坐标换算与 Win32 调用。
            return False

        if self.check_interrupt():
            return False

        ensure_default_desktop()
        if not u32.IsWindow(hwnd):
            ensure_default_desktop()
            if not u32.IsWindow(hwnd):
                return False
        if u32.IsIconic(hwnd):
            return False

        try:
            client_rect = wintypes.RECT()
            u32.GetClientRect(hwnd, ctypes.byref(client_rect))
            cw = client_rect.right - client_rect.left
            ch = client_rect.bottom - client_rect.top
            if cw <= 0 or ch <= 0:
                return False

            scale_x = cw / float(frame_width) if frame_width > 0 else 1.0
            scale_y = ch / float(frame_height) if frame_height > 0 else 1.0
            target_cx = int(round(client_x * scale_x))
            target_cy = int(round(client_y * scale_y))
            point = wintypes.POINT(target_cx, target_cy)
            u32.ClientToScreen(hwnd, ctypes.byref(point))
            target = (point.x, point.y)
            humanized = bool(self.settings_manager.get("mouse_humanized_enabled", True))
            if humanized:
                # D-050：只在拟人链路上低通。即时跟随（humanized=False）本来就是
                # 「不做拟人」，再滤一遍只会变成凭空滞后。
                target = self._filter_target(target)

            with self.condition:
                if self.last_target_screen == target and (not humanized or self.pending_target is not None):
                    return True
                # 阶段 C：用相邻两次目标提交的位移/时间估计目标屏幕速度（EMA 平滑）。
                previous_target = self.last_target_screen
                now_ts = time.perf_counter()
                if previous_target is not None:
                    dtv = now_ts - self._target_change_ts
                    if dtv > 1e-3:
                        vx = (target[0] - previous_target[0]) / dtv
                        vy = (target[1] - previous_target[1]) / dtv
                        self.target_velocity = (
                            self.target_velocity[0] + (vx - self.target_velocity[0]) * 0.5,
                            self.target_velocity[1] + (vy - self.target_velocity[1]) * 0.5,
                        )
                        self._target_change_ts = now_ts
                else:
                    self.target_velocity = (0.0, 0.0)
                    self._target_change_ts = now_ts
                self.last_target_screen = target
                if humanized:
                    self.pending_target = target
                    self.condition.notify_all()
                    submitted = True
                else:
                    submitted = False

            # 埋点在锁外执行，避免拉长目标提交临界区。
            if submitted:
                self.telemetry.mark_target_submitted(
                    target, self.active_motion_backend, self._motion_params()
                )
                return True

            # 关闭拟人轨迹时保留旧版即时跟随行为。
            sent = self._write_cursor(*target)
            self.telemetry.mark_target_submitted(target, "instant", self._motion_params())
            if sent:
                self.telemetry.note_cursor_write(target, "instant")
                self._record_move(target)
            return True
        except Exception:
            return False
