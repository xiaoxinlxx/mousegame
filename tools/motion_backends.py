# -*- coding: utf-8 -*-
"""可选鼠标轨迹后端；本模块不执行 Win32 输出，也不阻塞识别线程。

BezierMotion 的局部随机数、锚点扰动和补间思路适配自 HumanCursor：
https://github.com/riflosnake/HumanCursor (MIT, Copyright (c) 2023 Flori Batusha)。
适配版使用局部随机数、连续插值和按时间采样，避免修改全局随机状态。
v2 在此基础上扩展为多段三次贝塞尔样条（端点切线 C1 连续）+ 梯形
非线性速度曲线（加速/巡航/减速段比例每次随机），按弧长重采样，
避免曲率变化导致的速度不均。

ABCurvesMotion 懒加载官方 Continuous Planner，不接 Renderer：
https://github.com/optima-manent/ABCurves (MIT, Copyright (c) 2026 Optima Manent)。
"""

from __future__ import annotations

import math
import random
import sys
from pathlib import Path
from typing import Callable

Point = tuple[float, float]


def _load_abcurves():
    """优先使用已安装包；否则加载项目内按提交锁定的最小官方源码包。"""
    try:
        import abcurves  # type: ignore

        return abcurves
    except ImportError:
        vendor_dir = Path(__file__).resolve().parents[1] / "third_party" / "ABCurves"
        if not (vendor_dir / "abcurves" / "__init__.py").is_file():
            raise
        vendor_path = str(vendor_dir)
        if vendor_path not in sys.path:
            sys.path.insert(0, vendor_path)
        import abcurves  # type: ignore

        return abcurves


def _finite_point(point: Point) -> Point:
    x, y = float(point[0]), float(point[1])
    if not math.isfinite(x) or not math.isfinite(y):
        raise ValueError("鼠标坐标必须是有限数值")
    return x, y


def _lerp(a: Point, b: Point, fraction: float) -> Point:
    return a[0] + (b[0] - a[0]) * fraction, a[1] + (b[1] - a[1]) * fraction


class BezierMotion:
    """多段三次贝塞尔样条 + 梯形非线性变速的拟人轨迹。

    路径：按距离分成 1–4 段三次贝塞尔，中间锚点沿运动弦随机侧偏，
    相邻段共享端点切线（C1 连续），曲率比单条高阶贝塞尔更自然可控。
    速度：每次重建随机取加速/减速段占比（0.12–0.30），形成
    “慢起步—巡航—慢停下”的梯形速度曲线，端点速度为 0，速度本身
    连续（不会急推急停）；曲线按弧长重采样，曲率大处不会自动减速。
    目标持续移动时会按估计的目标速度压缩时长，减小动态跟随滞后。
    以上系数均为实验值，待实机标定。
    """

    # 动态跟随时长压缩：目标速度超过 60 px/s 后按 1/(1+speed/900) 压缩。
    DYNAMIC_COMPRESS_MIN = 0.45

    # 阶段 C（贝塞尔）：目标速度前馈，把路径终点放到目标将到达的位置。
    FEEDFORWARD_MAX_LEAD_PX = 60.0
    FEEDFORWARD_LEAD_DISTANCE_RATIO = 0.9
    FEEDFORWARD_SPEED_FLOOR = 60.0
    FEEDFORWARD_SPEED_FULL = 140.0
    # 光标已贴近目标时不施加前馈：小目标素材上的逐帧检测抖动会被前馈放大成左右摆。
    FEEDFORWARD_MIN_DISTANCE_PX = 0.0
    # 前馈方向必须用当前提交速度：滤波速度在换向/圆周运动上滞后（1 Hz 圆周 ≈ 43°/0.12 s），
    # 会让前馈指向错误方向、误差反而放大；抗噪交给门控与死区。保留开关仅供 A/B。
    LEAD_USE_FILTERED_SPEED = False
    # 目标停更超过该时长即视为静止，撤销前馈（否则会停在提前量上，牺牲终点精度）。
    FEEDFORWARD_MAX_AGE_S = 0.12
    # 阶段 F：落点随“测量后经过的时间”继续外推，使同一识别周期内落点仍在移动，
    # 光标不必走到头就停下等下一帧。该值同时是外推的时长上限。
    FF_EXTRAPOLATE_AGE = True
    FEEDFORWARD_MAX_LEAD_TIME_S = 0.08
    PREDICT_USE_FILTERED_SPEED = True
    # 阶段 D（贝塞尔）：paced 递送——沿弧长至少按目标速度推进，避免路径播放落后于目标。
    PACING_ENABLED = True
    # 沿弧长至少按目标速度的该倍数推进：>1 才会真正缩小距离差，1 只能维持不落后。
    PACING_SPEED_MARGIN = 2.0
    # 阶段 D 误差分段：远离目标时按“距离/目标时间”给一个追赶速度下限，>32 px 才生效。
    TIER_FULL_PX = 32.0
    TIER_CATCHUP_S = 0.10
    TIER_MAX_SPEED = 1600.0
    PACING_MAX_STEP_PX = 16.0
    # 阶段 F：递送速度一阶平滑时间常数（0 = 直接用目标速度，旧行为）。
    # 旧实现里递进速度可以在单个 tick 内从 0 跳到 2×目标速度，实测表现为
    # “一顿一冲”；平滑后加速/减速都按指数过渡。
    # 0.08 是实测拐点：再小误差继续降但帧内脉动升到 2× 以上，再大则高速目标
    # （sine）误差明显变差——0.10 时 sine 24.5 px，0.08 为 20.8 px。
    PACE_SLEW_S = 0.08
    # 阶段 F：连续跟随的比例增益（1/s）。前馈负责跟速，比例项负责收残差；
    # 0 = 只跟速不纠偏，>8 会放大检测噪声。
    # 4.0 是在**修正单位制之后**重扫出来的（D-021）：修正前 pace 的速度单位被
    # 速度倍率放大 1.8 倍，等效增益其实是 3.6，当时填 2 才“看着合适”。
    PACE_GAIN = 4.0
    # 阶段 F：递进速度用的目标速度再做一级平滑。默认 **关闭**：`_motion_speed_now()`
    # 已经做了“帧内保持 + 停更才衰减”，再叠一级 EMA 只是纯滞后，
    # 实测 0.08 s 时 sine 24.5→22.4 px、圈速 15.7→15.2 px，且单 tick |Δv| 反而从
    # 240 升到 360（相位滞后让速度修正变钝）。保留常量仅作 A/B 开关。
    PACE_SPEED_SMOOTH_S = 0.0
    # 阶段 F：目标停更后净速度保持时长（s）。帧内不衰减，避免 pace 随
    # “距上次目标更新”塌陷成 21 Hz 脉冲；超过该时长才开始按 VELOCITY_DECAY_S 衰减。
    NET_SPEED_HOLD_S = 0.15
    # 阶段 F：连续跟随总开关（False = 阶段 D 的“2×目标速度 + 追赶下限”旧节奏）。
    CONTINUOUS_PACE = True
    # 阶段 F：路径播完而目标仍在移动时立刻续规划（0 = 旧行为，停在终点等 18 px 门限）。
    # 旧行为下平均路径只有 14 px，走完就静止 ~18 px 的行程（260 px/s 时约 70 ms），
    # 实机 10%–25% 的 tick 完全不动，是“不流畅”的主要来源。
    CONTINUOUS_FOLLOW = True
    # 阶段 F：单 tick 弧长硬上限（含梯形曲线与 dt 尖峰），防止一次卡顿把光标瞬移到终点。
    HARD_STEP_CLAMP = True
    VELOCITY_DECAY_S = 0.06
    # 检测噪声死区：目标累计位移小于该值视为未移动（否则逐帧 ±1–2 px 抖动会一直触发重规划）。
    NOISE_DEADBAND_PX = 1.0
    # 路径终点低通时间常数（0 = 关闭）。实测 0.04 s 就会让路径终点明显滞后、
    # 匀速段误差翻倍，故默认关闭，仅在需要强抗噪且能接受滞后时启用。
    AIM_SMOOTH_S = 0.0
    # 阶段 D：贴脸死区。误差已小于该值且目标基本静止时直接吸附，
    # 不再做 1 px 级追打（整数坐标下会呈现“走 1 px—停—换方向”的颗粒感）。
    SETTLE_PX = 3.0
    SETTLE_MAX_TARGET_SPEED = 45.0
    # 阶段 I：画像模式下单段行程的时长上下限（s）。上限 1.3 s 是真人慢速大位移的
    # 观测上限，超过它通常是「分段瞄准」（先甩到附近再微调），不属于一次菲茨动作。
    PROFILE_MIN_DURATION_S = 0.06
    PROFILE_MAX_DURATION_S = 1.30
    # 弧偏的重新抽样间隔（秒）。0 = 每次重建都重抽（阶段 I 的初版行为，见下面的注释）。
    # 目标持续移动时 `CONTINUOUS_FOLLOW` 会**每 tick 重建**（120 Hz），而每次重建都会
    # 重抽弧偏、进而把路径的初始切向旋转 atan(arc/0.18)。σ=0.163 时那是 ±40°、每秒
    # 120 次的随机转向——真人在同一段追踪里弧是连续的，不会每秒换 120 个弯法。
    ARC_RESAMPLE_S = 0.40
    # 吸附前允许的“平滑点与原始点”残差（px）：平滑器没收敛就吸附会留下静态偏差。
    SETTLE_CONVERGE_PX = 0.5
    # 阶段 H：贴近静默。误差进入 HOLD_ENTER_PX 后停手，不再逐 tick 修正；
    # 涨到 HOLD_EXIT_PX 才恢复跟随。两门限之间是滞回区，防止在门槛上反复开关。
    # 只在目标速度 ≤ HOLD_MAX_TARGET_SPEED 时启用：目标高速移动时静默等于放弃跟随，
    # 一帧就欠 7 px，误差必然爆掉（本机 137 px/s × 51 ms ≈ 7 px/帧）。
    # 0 = 关闭（默认），行为与未实装前逐位一致。
    HOLD_ENTER_PX = 0.0
    HOLD_EXIT_PX = 0.0
    HOLD_MAX_TARGET_SPEED = 45.0
    # 前馈速度滤波时间常数：滤掉逐帧检测抖动（30 fps 下约等于 3–4 帧平均）。
    VELOCITY_FILTER_S = 0.12
    # 目标移动时的重规划门限（目标静止时仍按 18 px 判据，避免放大检测噪声）。
    REBUILD_SHIFT_PX = 18.0
    REBUILD_SHIFT_MOVING_PX = 18.0
    # 阶段 G：目标点平滑（α-β 滤波器）时间常数（s），0 = 关闭（直接用检测点）。
    # 定位依据（D-021 对比）：对方成品程序的 tracker 输出点自身高频偏离 p50 0.80–0.88 px，
    # 我们直接用 YOLO 框中心是 1.67–1.70 px；而对方**光标**比它的目标还平滑（50 ms
    # 转向比值 0.75），我们 0.95–1.43 —— 等于把检测噪声原样透传到光标上。
    # 所以差别前半段在“输入点更平滑”，后半段在“不把噪声透传”。
    TARGET_SMOOTH_S = 0.04  # 40 ms；网页滑块 `mouse_target_smooth_ms` 直接映射到这里
    # 平滑器的群延迟补偿系数：α-β 稳态下对匀速目标**无**滞后（预测项正好抵消），
    # 再乘系数×τ 往前推就是纯过冲：实测 0.5 就让 const200 误差 4.25→9.24 px，
    # 1.0 更差。故默认 0，仅保留作 A/B（曲线目标在 τ 很大时可试 0.2–0.4）。
    TARGET_SMOOTH_LAG_FACTOR = 0.0
    # 新息超过该值时认为是重锁/瞬移（不是平滑运动），直接重置滤波器，避免拖出长尾。
    TARGET_SMOOTH_RESET_PX = 150.0
    # 同一测量值持续超过该时长即认定目标静止并收敛到它（s）。
    # 必须小于一次识别帧间隔的量级才不会误判运动目标，取 0.15 s 约 3 帧。
    TARGET_SMOOTH_STATIC_S = 0.15
    # 平滑器单步 dt 上限：识别卡顿造成 0.3 s 的空档时，按 0.3 s 做一次 α-β 修正
    # 会让速度估计炸掉，这里按 0.1 s 处理（余下的由前馈外推兜住）。
    TARGET_SMOOTH_MAX_DT_S = 0.10
    # 平滑开启时，前馈速度改用**平滑后位置**的差分，而不是原始逐帧差分。
    # 否则“位置走平滑点、速度走原始差分”会自相矛盾：α-β 刚把 ±2 px 的检测抖动
    # 从位置上滤掉，原始差分又把同样的抖动从速度侧灌回前馈，光标仍在摆。
    # 注意不能直接用 α-β 自己的速度状态：19.5 fps 下帧间隔在 33/66 ms 间交替，
    # 按变 dt 计算的 β/dt 会来回过冲（实测 50 ms 转向 51°→67°，比不平滑更差）。
    TARGET_SMOOTH_OWN_VELOCITY = True

    def __init__(self, start: Point, rng: random.Random | None = None) -> None:
        self.x, self.y = _finite_point(start)
        self.rng = rng or random.Random()
        self.target: Point | None = None
        self.path_target: Point | None = None
        self.path: list[Point] = [(self.x, self.y)]
        self.elapsed = 0.0
        self.duration = 0.0
        self.initial_distance = 0.0
        # 梯形速度曲线参数，每次重建随机化。
        self._accel_frac = 0.2
        self._decel_frac = 0.2
        # 目标速度估计（动态时长压缩与 paced 递送）。
        self._clock_s = 0.0
        # 真实时间轴（未乘速度倍率）：目标“测量过去了多久”必须用真实秒，
        # 否则 1.8× 下 staleness 被放大 1.8 倍，外推在 0.08 s 处提前失效。
        self._real_s = 0.0
        self._speed_scale = 1.0
        self._last_target_point: Point | None = None
        self._last_target_clock_s = 0.0
        self._last_target_real_s = 0.0
        self._target_speed = 0.0
        # 最近一次目标更新的**未滤波**速度：EMA 冷启动时从 0 爬升，
        # 会让高速目标在头几帧被误判为“慢”（正是最不该静默的时刻），故用它兜底否决。
        self._raw_target_speed = 0.0
        # 目标速度前馈（由 MouseFollower 每 tick 提交，可选接口）。
        self.feedforward_enabled = True
        self.lead_s = 0.06
        self.error_tier_enabled = False
        self.target_vx = 0.0
        self.target_vy = 0.0
        # 前馈用的慢速滤波速度：滤掉逐帧检测抖动，避免小目标被噪声来回甩。
        self._ff_vx = 0.0
        self._ff_vy = 0.0
        self._velocity_stamp_s = 0.0
        # 弧长索引：paced 递送需要按弧长而不是时间推进。
        self._path_cum: list[float] = [0.0]
        self._path_len = 0.0
        self._s = 0.0
        # 阶段 F：平滑后的递送速度（px/s），跨重建保留，避免每次续规划都把速度清零。
        self._pace_speed = 0.0
        # 阶段 F：平滑后的目标速度（px/s），只用于定 pace，不参与前馈方向。
        self._smooth_speed = 0.0
        # 路径终点的平滑值（aim 低通），抑制检测噪声造成的重建目标点跳变。
        self._aim_point: Point | None = None
        self._aim_stamp_s = 0.0
        # 阶段 G：目标点 α-β 平滑器状态（位置/速度/上次原始测量/上次更新时间）。
        self._smooth_raw: Point | None = None
        self._smooth_x = 0.0
        self._smooth_y = 0.0
        self._smooth_vx = 0.0
        self._smooth_vy = 0.0
        self._smooth_diff_vx = 0.0
        self._smooth_diff_vy = 0.0
        self._smooth_stamp_s = 0.0
        self._smooth_vel_stamp_s = 0.0
        # 最近一次原始检测点（未平滑），供吸附判定使用。
        self._raw_target: Point | None = None
        # 死区判定锚点：累计位移超过死区才认为目标真的移动了。
        self._debounce_anchor: Point | None = None
        # 当前是否处于“贴脸吸附”状态。
        self._settled = False
        # 阶段 H：当前是否处于“贴近静默”状态（位置冻结，不再递送位移）。
        self._holding = False
        # 阶段 I：真人画像（`human_profile.json` 的原始 dict）。
        # 挂上后 `_rebuild` 的时长改由菲茨拟合给出、`_time_warp` 改由实测
        # 时间占比曲线给出、路径侧偏按实测弧偏重新标定；None = 旧行为，逐位一致。
        self._profile: dict | None = None
        self._profile_pooled: dict | None = None
        self._profile_bins: dict[str, dict] = {}
        self._profile_min_bin = 12
        self._profile_hp = None          # tools.human_profile 模块（懒加载）
        self._arc_target: float | None = None
        self._arc_stamp_s = 0.0
        self._warp_fn = None
        self._warp_cache: dict[tuple, object] = {}

    @property
    def position(self) -> Point:
        return self.x, self.y

    def _cubic_point(self, p0: Point, c1: Point, c2: Point, p1: Point, t: float) -> Point:
        u = 1.0 - t
        x = u ** 3 * p0[0] + 3 * u * u * t * c1[0] + 3 * u * t * t * c2[0] + t ** 3 * p1[0]
        y = u ** 3 * p0[1] + 3 * u * u * t * c1[1] + 3 * u * t * t * c2[1] + t ** 3 * p1[1]
        return x, y

    def _time_warp(self, t: float) -> float:
        """梯形速度曲线的积分：加速段 + 巡航段 + 减速段，端点速度为 0。"""
        t = max(0.0, min(1.0, t))
        if self._warp_fn is not None:
            # 阶段 I：画像模式用实测的「时间占比 → 路程占比」曲线替代梯形。
            # 梯形是对称的，真人末端减速比起步加速更拖（head/tail 不等），
            # 对称曲线会显得“太利落”。
            return float(self._warp_fn(t))
        a = self._accel_frac
        d = self._decel_frac
        peak = 1.0 / (1.0 - 0.5 * (a + d))
        if t <= 0.0:
            return 0.0
        if t >= 1.0:
            return 1.0
        if t < a:
            return peak * t * t / (2.0 * a)
        if t < 1.0 - d:
            return peak * (a * 0.5 + (t - a))
        u = (1.0 - t) / d
        return 1.0 - peak * u * u * d * 0.5

    def _sample_controls(self, start: Point, target: Point, distance: float) -> list[tuple[Point, Point, Point, Point]]:
        """生成多段三次贝塞尔控制点；段间共享端点切线，保证一阶连续。"""
        if distance < 12.0:
            return [(start, start, target, target)]
        dx, dy = target[0] - start[0], target[1] - start[1]
        ux, uy = dx / distance, dy / distance
        px, py = -uy, ux  # 弦的垂直方向
        seg_count = 1 if distance < 150.0 else (2 if distance < 400.0 else (3 if distance < 800.0 else 4))
        if self._arc_target is not None:
            # 单段贝塞尔在直线弦上退化成一条直线（弧偏恒为 0），画像模式至少要两段
            # 才有可用的法向自由度。
            seg_count = max(2, seg_count)
        margin = min(90.0, max(6.0, distance * 0.18))
        anchors: list[Point] = [start]
        for index in range(1, seg_count):
            along = distance * index / seg_count + self.rng.uniform(-0.15, 0.15) * (distance / seg_count)
            if self._arc_target is not None:
                # 画像模式：一条单峰侧偏（峰值 = 实测弧偏 × D），不再逐锚点随机撒。
                # 逐点随机撒会让路径出现额外的 S 形——这正是实测曲率 464°/100px
                # 而参照只有 144 的原因（D-030）。
                side = self._arc_target * distance * math.sin(math.pi * index / seg_count)
            else:
                side = self.rng.uniform(-margin, margin)
            anchors.append((start[0] + ux * along + px * side, start[1] + uy * along + py * side))
        anchors.append(target)

        def _tangent(index: int) -> Point:
            if index == 0:
                vx, vy = anchors[1][0] - anchors[0][0], anchors[1][1] - anchors[0][1]
            elif index == len(anchors) - 1:
                vx, vy = anchors[-1][0] - anchors[-2][0], anchors[-1][1] - anchors[-2][1]
            else:
                vx, vy = anchors[index + 1][0] - anchors[index - 1][0], anchors[index + 1][1] - anchors[index - 1][1]
            length = math.hypot(vx, vy)
            if length < 1e-6:
                return ux, uy
            return vx / length, vy / length

        segments = []
        for index in range(len(anchors) - 1):
            p0, p1 = anchors[index], anchors[index + 1]
            seg_len = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
            k0 = self.rng.uniform(0.30, 0.55)
            k1 = self.rng.uniform(0.30, 0.55)
            t0 = _tangent(index)
            t1 = _tangent(index + 1)
            c1 = (p0[0] + t0[0] * seg_len * k0, p0[1] + t0[1] * seg_len * k0)
            c2 = (p1[0] - t1[0] * seg_len * k1, p1[1] - t1[1] * seg_len * k1)
            segments.append((p0, c1, c2, p1))
        return segments

    def _generate_path(self, target: Point) -> list[Point]:
        start = (self.x, self.y)
        distance = max(1e-6, math.hypot(target[0] - start[0], target[1] - start[1]))
        segments = self._sample_controls(start, target, distance)

        # 密采样折线并记录弧长，随后按弧长 + 时间变形重采样，
        # 保证速度曲线只由时间变形决定，不受曲率影响。
        dense: list[Point] = []
        for p0, c1, c2, p1 in segments:
            seg_len = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
            steps = max(8, min(64, int(seg_len)))
            for step in range(steps):
                t = step / steps
                dense.append(self._cubic_point(p0, c1, c2, p1, t))
        dense.append(target)

        cum: list[float] = [0.0]
        for index in range(1, len(dense)):
            cum.append(cum[-1] + math.hypot(dense[index][0] - dense[index - 1][0], dense[index][1] - dense[index - 1][1]))
        total_len = cum[-1]
        if total_len < 1e-6:
            return [start, target]

        point_count = max(12, int(self.duration * 120.0) + 1)
        path: list[Point] = []
        seg_index = 0
        for index in range(point_count):
            t = index / (point_count - 1)
            arc = self._time_warp(t) * total_len
            while seg_index < len(cum) - 2 and cum[seg_index + 1] < arc:
                seg_index += 1
            span = cum[seg_index + 1] - cum[seg_index]
            frac = 0.0 if span < 1e-9 else (arc - cum[seg_index]) / span
            ax, ay = dense[seg_index]
            bx, by = dense[seg_index + 1]
            path.append((ax + (bx - ax) * frac, ay + (by - ay) * frac))
        if self._arc_target is not None:
            path = self._match_arc(path, start, target)
        path[-1] = target
        return path

    def _match_arc(self, path: list[Point], start: Point, target: Point) -> list[Point]:
        """把路径法向偏移整体缩放到 `_arc_target × D`，让「统计弧偏」和「几何弧高」同一个量纲。

        不做这一步会有两个坑：
        1. 侧偏峰值随段数（1–4，由距离决定）变化，3 段时只有 0.87 倍，短距离欠得更多；
        2. `_arc_target` 是**统计量**（最大法向偏移/D），而控制点侧偏是几何量。
        生成后按实测峰值反算缩放比，一次到位，与段数无关。
        """
        dx, dy = target[0] - start[0], target[1] - start[1]
        dist = math.hypot(dx, dy)
        if dist < 1e-6 or len(path) < 3:
            return path
        nx, ny = -dy / dist, dx / dist
        dev = [(px - start[0]) * nx + (py - start[1]) * ny for px, py in path]
        # 必须用**带符号**的峰值反算缩放比：用 |dev| 的话，弧偏为负（往另一侧弯）
        # 会得到负的缩放比，被 clamp 到 0 之后整条路径被拉直。
        idx = max(range(len(dev)), key=lambda i: abs(dev[i]))
        peak = dev[idx]
        if abs(peak) < 1e-9:
            return path
        scale = (self._arc_target * dist) / peak
        scale = max(-20.0, min(20.0, scale))
        if abs(scale - 1.0) < 1e-6:
            return path
        return [(px - nx * v * (1.0 - scale), py - ny * v * (1.0 - scale))
                for (px, py), v in zip(path, dev)]

    def _target_speed_now(self) -> float:
        """当前目标速度估计（px/s，真实时间）——用于“目标是否基本静止”这类物理判断。"""
        speed = math.hypot(self._ff_vx, self._ff_vy)
        if speed <= 1e-6:
            speed = self._target_speed
        if speed <= 1e-6:
            return 0.0
        age = max(0.0, self._real_s - self._last_target_real_s)
        return speed * math.exp(-age / self.VELOCITY_DECAY_S)

    def _motion_speed_now(self) -> float:
        """定 pace 用的目标速度（px/s，真实时间）：帧内不衰减，目标停更后才回落。

        与 `_target_speed_now()` 的区别就在“帧内不衰减”：后者会在两次目标更新之间
        指数掉到一半以下，导致 pace 在同一帧内塌陷、光标走成 21 Hz 的“冲—停”脉冲。
        """
        base = self._target_speed
        if base <= 1e-6:
            base = math.hypot(self._ff_vx, self._ff_vy)
        if base <= 1e-6:
            return 0.0
        age = max(0.0, self._real_s - self._last_target_real_s)
        if age <= self.NET_SPEED_HOLD_S:
            return base
        return base * math.exp(-(age - self.NET_SPEED_HOLD_S) / self.VELOCITY_DECAY_S)

    def _lead_point(self, target: Point) -> Point:
        """落点 = 目标测量值 + 时间外推（预测到当前时刻）+ 额外提前量。

        两部分的门控不同，混在一起会互相干扰：
        - 时间外推只看“目标是否真的在动、测量过去多久”，**与光标离目标多近无关**。
          光标已经贴住目标时若把外推也关掉，落点会停在光标上，光标只能等下一帧
          目标跳变再动 —— 这就是每帧末尾 2–4 个 tick 完全静止、形成 21 Hz 顿挫的原因。
        - 额外提前量才是“防过冲”的量，保留‘不超过剩余距离 90%’的限制。
        """
        if not self.feedforward_enabled:
            return target
        if self.lead_s <= 0.0 and not self.FF_EXTRAPOLATE_AGE:
            return target
        speed_gate = math.hypot(self._ff_vx, self._ff_vy)
        if speed_gate <= self.FEEDFORWARD_SPEED_FLOOR:
            return target
        age = max(0.0, self._real_s - self._last_target_real_s)
        max_age = self.FEEDFORWARD_MAX_LEAD_TIME_S if self.FF_EXTRAPOLATE_AGE else self.FEEDFORWARD_MAX_AGE_S
        if age > max_age:
            return target
        ramp = min(1.0, (speed_gate - self.FEEDFORWARD_SPEED_FLOOR) /
                   max(1e-6, self.FEEDFORWARD_SPEED_FULL - self.FEEDFORWARD_SPEED_FLOOR))
        if self.LEAD_USE_FILTERED_SPEED:
            vx, vy = self._ff_vx, self._ff_vy
        else:
            vx, vy = self.target_vx, self.target_vy
        # 预测项用滤波速度：它只补“测量到现在的位移”，方向滞后几十毫秒无妨，
        # 但能避免逐帧速度噪声把落点甩来甩去。
        if self.PREDICT_USE_FILTERED_SPEED:
            pvx, pvy = self._ff_vx, self._ff_vy
            if math.hypot(pvx, pvy) < 1e-6:
                pvx, pvy = vx, vy
        else:
            pvx, pvy = vx, vy
        predict_s = 0.0
        if self.FF_EXTRAPOLATE_AGE:
            # 外推量只由“测量过去了多久”决定，与额外提前量解耦：
            # 否则把 lead 调大就会挤掉外推，顿挫悄悄回来（lead ≥ 上限时外推直接归零）。
            predict_s = min(age, self.FEEDFORWARD_MAX_LEAD_TIME_S)
        ox, oy = pvx * predict_s, pvy * predict_s
        distance = math.hypot(target[0] - self.x, target[1] - self.y)
        if self.lead_s > 0.0 and distance > max(0.5, self.FEEDFORWARD_MIN_DISTANCE_PX):
            lead_x, lead_y = vx * self.lead_s * ramp, vy * self.lead_s * ramp
            lead_mag = math.hypot(lead_x, lead_y)
            cap = min(self.FEEDFORWARD_MAX_LEAD_PX, distance * self.FEEDFORWARD_LEAD_DISTANCE_RATIO)
            if lead_mag > 1e-9 and lead_mag > cap:
                scale = max(0.0, cap) / lead_mag
                lead_x *= scale
                lead_y *= scale
            ox += lead_x
            oy += lead_y
        total = math.hypot(ox, oy)
        if total > self.FEEDFORWARD_MAX_LEAD_PX and total > 1e-9:
            scale = self.FEEDFORWARD_MAX_LEAD_PX / total
            ox *= scale
            oy *= scale
        return target[0] + ox, target[1] + oy

    def configure_feedforward(self, enabled: bool, lead_s: float, error_tier: bool = False) -> None:
        """与阻尼后端保持同一接口；贝塞尔没有增益分级，error_tier 仅记录不生效。"""
        self.feedforward_enabled = bool(enabled)
        self.lead_s = max(0.0, min(float(lead_s), 0.20))
        self.error_tier_enabled = bool(error_tier)

    def apply_profile(self, profile: dict | None) -> None:
        """挂上真人画像（`human_profile.json` 的原始 dict）。None = 卸下，回到旧行为。

        挂上后只影响三处：重建时长（菲茨拟合）、时间曲线（实测 head/mid/tail 占比）、
        路径侧偏（实测弧偏）。前馈、pacing、吸附、静默全部照旧——那些是**跟随**问题，
        不是**手感**问题，混在一起改就说不清是谁的功劳。
        """
        self._profile = profile or None
        self._profile_bins = {}
        self._warp_cache = {}
        self._warp_fn = None
        self._arc_target = None
        if not profile:
            self._profile_pooled = None
            return
        from tools import human_profile as hp

        self._profile_hp = hp
        self._profile_min_bin = int((profile.get("params") or {}).get("min_bin_n", 12))
        self._profile_pooled = profile.get("generator") or (profile.get("pooled") or {}).get("generator")
        if not self._profile_pooled:
            self._profile = None
            return
        # 样本不足的方向桶不进索引，自动落到全局——与 human_profile._resolve 一致。
        for table in (profile.get("by_direction") or {}, profile.get("by_group") or {}):
            for key, node in table.items():
                if (isinstance(node, dict) and node.get("generator")
                        and int(node.get("n", 0)) >= self._profile_min_bin):
                    self._profile_bins[key] = node["generator"]

    def _profile_gen_for(self, target: Point) -> dict | None:
        """按本次移动方向取参数：方向桶 → 粗分组 → 全局。"""
        if self._profile_pooled is None:
            return None
        hp = self._profile_hp
        if hp is not None and self._profile_bins:
            dx, dy = target[0] - self.x, target[1] - self.y
            if abs(dx) > 1e-6 or abs(dy) > 1e-6:
                key = hp.direction_of(dx, dy)
                for candidate in (key, hp.GROUP_OF[key]):
                    node = self._profile_bins.get(candidate)
                    if node is not None:
                        # 与 human_profile._resolve 一致：样本量不够拟合耗时模型的方向桶，
                        # 沿用全局那条饱和曲线（弧偏/时间曲线仍用本方向的）。
                        if not node.get("duration_model") and not node.get("curve"):
                            node = dict(node)
                            for k in ("duration_model", "curve", "t_log_sigma"):
                                if self._profile_pooled.get(k):
                                    node[k] = self._profile_pooled[k]
                        return node
        return self._profile_pooled

    def _warp_for(self, head: float, mid: float, tail: float):
        """时间曲线按 (head, mid, tail) 缓存：同方向桶内组合固定，不必每次重建都建插值器。"""
        key = (round(head, 2), round(mid, 2), round(tail, 2))
        if key in self._warp_cache:
            return self._warp_cache[key]
        hp = self._profile_hp
        fn = hp._progress_curve(head, mid, tail) if hp is not None else None
        self._warp_cache[key] = fn
        return fn

    def set_target_velocity(self, vx: float, vy: float) -> None:
        """由 MouseFollower 提交的目标屏幕速度（px/s），内部再做慢速滤波。"""
        try:
            vx, vy = float(vx), float(vy)
        except (TypeError, ValueError):
            return
        if not (math.isfinite(vx) and math.isfinite(vy)):
            return
        self.target_vx, self.target_vy = vx, vy
        dt = max(1e-3, min(0.2, self._real_s - self._velocity_stamp_s))
        self._velocity_stamp_s = self._real_s
        alpha = 1.0 - math.exp(-dt / max(1e-3, self.VELOCITY_FILTER_S))
        self._ff_vx += (vx - self._ff_vx) * alpha
        self._ff_vy += (vy - self._ff_vy) * alpha

    def _sync_arc_table(self) -> None:
        cum: list[float] = [0.0]
        for index in range(1, len(self.path)):
            cum.append(cum[-1] + math.hypot(
                self.path[index][0] - self.path[index - 1][0],
                self.path[index][1] - self.path[index - 1][1],
            ))
        self._path_cum = cum
        self._path_len = cum[-1]
        self._s = 0.0

    def _arc_at_progress(self, progress: float) -> float:
        if len(self._path_cum) < 2:
            return 0.0
        index = max(0.0, min(1.0, progress)) * (len(self._path_cum) - 1)
        left = min(int(index), len(self._path_cum) - 2)
        fraction = index - left
        span = self._path_cum[left + 1] - self._path_cum[left]
        return self._path_cum[left] + span * fraction

    def _point_at_arc(self, arc: float) -> Point:
        cum = self._path_cum
        if len(self.path) < 2 or self._path_len <= 1e-9:
            return self.path[-1]
        arc = max(0.0, min(arc, self._path_len))
        low, high = 0, len(cum) - 1
        while low + 1 < high:
            mid = (low + high) // 2
            if cum[mid] <= arc:
                low = mid
            else:
                high = mid
        span = cum[high] - cum[low]
        frac = 0.0 if span < 1e-9 else (arc - cum[low]) / span
        return _lerp(self.path[low], self.path[high], frac)

    def _rebuild(self, target: Point) -> None:
        distance = math.hypot(target[0] - self.x, target[1] - self.y)
        self.initial_distance = distance
        gen = self._profile_gen_for(target)
        if gen is None:
            duration = max(0.12, min(0.85, 0.12 + distance / 1800.0))
        else:
            # 阶段 I：时长按真人画像——优先用「距离→耗时」实测折线，
            # 没有折线才退回 T = a + b·log2(D+1)。两处共用 human_profile.duration_for，
            # 免得离线生成和在线跟随各算一套。
            duration = float(self._profile_hp.duration_for(
                gen, max(1.0, distance), rng=self.rng,
                clamp=(self.PROFILE_MIN_DURATION_S, self.PROFILE_MAX_DURATION_S),
                # 跟随链路每帧重建一次，用真实离散度的 1/4：全量套上去会变成
                # 每帧换一个速度档（实测 D=600 能抽到曲线值的 2.4 倍）。
                jitter_scale=0.25))
        # 目标持续移动时压缩时长，减小动态跟随滞后（实验系数，待实机标定）。
        if self._target_speed > 60.0:
            duration = max(
                duration * self.DYNAMIC_COMPRESS_MIN,
                duration / (1.0 + self._target_speed / 900.0),
            )
        self.duration = duration
        self.elapsed = 0.0
        if gen is None:
            # 每次重建随机化梯形速度曲线的加/减速率占比（总和不超过 0.6）。
            accel = self.rng.uniform(0.12, 0.30)
            decel = self.rng.uniform(0.12, 0.30)
            scale = 0.6 / (accel + decel) if accel + decel > 0.6 else 1.0
            self._accel_frac = accel * scale
            self._decel_frac = decel * scale
            self._arc_target = None
            self._warp_fn = None
        else:
            arc_mean = float(gen.get("arc_mean", 0.0))
            arc_std = max(0.0, float(gen.get("arc_std", 0.0)))
            # 弧偏在两次重建之间保持不变（见 ARC_RESAMPLE_S）：每次重建都重抽，
            # 等于给方向注入 120 Hz 白噪声，游标的曲率/反向率会被自己抬上去。
            due = (
                self.ARC_RESAMPLE_S <= 0.0
                or self._arc_target is None
                or (self._real_s - self._arc_stamp_s) >= self.ARC_RESAMPLE_S
            )
            if due:
                self._arc_target = max(-0.45, min(0.45, self.rng.gauss(arc_mean, arc_std)))
                self._arc_stamp_s = self._real_s
            self._warp_fn = self._warp_for(float(gen.get("head", 0.30)),
                                          float(gen.get("mid", 0.45)),
                                          float(gen.get("tail", 0.25)))
        self.path_target = target
        self.path = self._generate_path(target)
        self._sync_arc_table()
        self._settled = False
        # 重建意味着要动，静默状态必须解除（否则释放时找不到可用路径）。
        self._holding = False
        # 弧长必须从 0 重新开始（新路径起点就是当前光标位置）；
        # 速度连续性靠“重建门限 + 终点平滑”控制重建频率来保证，而不是跳相位。

    def _reset_target_smoother(self, target: Point) -> None:
        self._smooth_raw = target
        self._smooth_x, self._smooth_y = target
        self._smooth_vx = 0.0
        self._smooth_vy = 0.0
        self._smooth_diff_vx = 0.0
        self._smooth_diff_vy = 0.0
        self._smooth_stamp_s = self._real_s

    def _smooth_target(self, target: Point) -> Point:
        """α-β 目标点平滑：把检测点换成滤波后的点（供死区/速度/落点使用）。

        为什么是 α-β 而不是一阶低通：一阶低通只压位置、不带速度状态，匀速段会被压出
        恒定滞后 v×τ；α-β 用“匀速预测 + 新息修正”把速度分离出来，**匀速目标零稳态
        滞后**，滞后只出现在“速度方向要转”的曲线上（circle/sine 变差即来源于此）。
        只在**收到新测量**时更新：实机 120 Hz 的 tick 会重复提交同一个目标点，
        若每次都做 α-β 修正，预测项把点往前推、修正项再拉回，等于自我拉扯。
        """
        if self._smooth_raw is None:
            self._reset_target_smoother(target)
            return target
        dt = self._real_s - self._smooth_stamp_s
        if target == self._smooth_raw or dt <= 0.0:
            if dt >= self.TARGET_SMOOTH_STATIC_S:
                # 同一个测量值持续了这么久：目标确实静止，收敛到它。
                # 否则滤波器会永远停在“目标后方 τ×v”，光标也跟着永久差几像素。
                self._reset_target_smoother(target)
                return target
            return self._smooth_output()
        innovation = math.hypot(target[0] - self._smooth_x, target[1] - self._smooth_y)
        if innovation > self.TARGET_SMOOTH_RESET_PX:
            # 重锁/瞬移：按新位置重置，不让滤波器拖一条 150 px 的长尾巴。
            self._reset_target_smoother(target)
            return target
        self._smooth_raw = target
        self._smooth_stamp_s = self._real_s
        dt = min(dt, self.TARGET_SMOOTH_MAX_DT_S)
        tau = self.TARGET_SMOOTH_S
        alpha = 1.0 - math.exp(-dt / tau)
        # β = α²/(2−α)：临界阻尼的经典 α-β 关系，保证不振荡。
        beta = alpha * alpha / max(1e-6, 2.0 - alpha)
        old_x, old_y = self._smooth_x, self._smooth_y
        px = self._smooth_x + self._smooth_vx * dt
        py = self._smooth_y + self._smooth_vy * dt
        ex = target[0] - px
        ey = target[1] - py
        self._smooth_x = px + alpha * ex
        self._smooth_y = py + alpha * ey
        self._smooth_vx += beta * ex / dt
        self._smooth_vy += beta * ey / dt
        speed = math.hypot(self._smooth_vx, self._smooth_vy)
        if speed > 3000.0:
            k = 3000.0 / speed
            self._smooth_vx *= k
            self._smooth_vy *= k
        # 给前馈用的速度：平滑位置的有限差分（比 α-β 的 v 状态抗变 dt 抖动）。
        self._smooth_diff_vx = (self._smooth_x - old_x) / dt
        self._smooth_diff_vy = (self._smooth_y - old_y) / dt
        return self._smooth_output()

    def _smooth_output(self) -> Point:
        lag = self.TARGET_SMOOTH_LAG_FACTOR * self.TARGET_SMOOTH_S
        return (
            self._smooth_x + self._smooth_vx * lag,
            self._smooth_y + self._smooth_vy * lag,
        )

    def set_target(self, target: Point) -> None:
        target = _finite_point(target)
        # 原始检测值单独留一份：吸附判定要基于**真实**目标，而不是滞后的平滑点。
        self._raw_target = target
        # 平滑必须在死区之前：死区按“相对锚点的累计位移”判定，若先做死区，
        # 平滑器看到的是被 1 px 门限截断的阶梯，反而会在台阶处滞后。
        if self.TARGET_SMOOTH_S > 0.0:
            target = self._smooth_target(target)
            if self.TARGET_SMOOTH_OWN_VELOCITY:
                # 平滑器已把检测抖动滤掉，前馈速度就用平滑位置的差分，
                # 不再让原始逐帧差分经 EMA 二次灌入。
                # 时钟必须独立：`set_target_velocity` 在同一 tick 里已把
                # `_velocity_stamp_s` 推到当前时刻，若复用它这里 dt 恒为 1 ms、
                # 增益只剩 0.8%，平滑速度根本进不了前馈（实测 _ff 卡在 22 px/s）。
                dt_v = max(1e-3, min(0.2, self._real_s - self._smooth_vel_stamp_s))
                self._smooth_vel_stamp_s = self._real_s
                gain = 1.0 - math.exp(-dt_v / max(1e-3, self.VELOCITY_FILTER_S))
                self._ff_vx += (self._smooth_diff_vx - self._ff_vx) * gain
                self._ff_vy += (self._smooth_diff_vy - self._ff_vy) * gain
        previous = self.target
        # 检测噪声死区：相对锚点累计位移不到 1 px 时不当作移动。
        # 否则 30 fps 下 ±1–2 px 的检测抖动会持续触发重规划，前馈再把它放大成可见的摆。
        if previous is None:
            self._debounce_anchor = target
        elif self.NOISE_DEADBAND_PX > 0.0:
            anchor = self._debounce_anchor if self._debounce_anchor is not None else previous
            if math.hypot(target[0] - anchor[0], target[1] - anchor[1]) < self.NOISE_DEADBAND_PX:
                target = previous
            else:
                self._debounce_anchor = target
        # 目标速度估计（EMA），仅在目标真正变化时更新：
        # 旧实现每次 set_target 都刷新计时基准，会把“每 tick 位移”当成“每帧位移”，
        # 速度被高估约 3–4 倍，动态时长压缩因此一直处于 0.45× 下限。
        # 注意必须先更新再算落点：_lead_point 用 `_last_target_clock_s` 推算“测量已经
        # 过去多久”，顺序反了就会拿新测量值再按一帧外推，凭空多推 v×一帧（实测 400 px/s 时 13 px）。
        if previous is not None and target != previous:
            dt_s = max(1e-3, self._real_s - self._last_target_real_s)
            raw_speed = math.hypot(target[0] - previous[0], target[1] - previous[1]) / dt_s
            self._raw_target_speed = min(raw_speed, 3000.0)
            self._target_speed += (min(raw_speed, 3000.0) - self._target_speed) * 0.5
            self._last_target_clock_s = self._clock_s
            self._last_target_real_s = self._real_s
        aim = _finite_point(self._lead_point(target))

        # 终点低通：目标点每帧 ±1–2 px 的检测噪声会直接变成重规划目标的跳变，
        # 光标随之做高频微摆。这里对 aim 做一阶平滑（不等同于对速度方向滤波，
        # 圆周运动的方向滞后只有 tau 量级）。tau=0 即可退回旧行为。
        if self.AIM_SMOOTH_S > 0.0:
            if self._aim_point is None:
                self._aim_point = aim
            else:
                dt_aim = max(1e-3, min(0.2, self._clock_s - self._aim_stamp_s))
                beta = 1.0 - math.exp(-dt_aim / self.AIM_SMOOTH_S)
                self._aim_point = (
                    self._aim_point[0] + (aim[0] - self._aim_point[0]) * beta,
                    self._aim_point[1] + (aim[1] - self._aim_point[1]) * beta,
                )
            self._aim_stamp_s = self._clock_s
            aim = self._aim_point
        self._last_target_point = target

        self.target = target
        target_shift = math.hypot(target[0] - previous[0], target[1] - previous[1]) if previous else math.inf
        aim_shift = math.hypot(aim[0] - self.path_target[0], aim[1] - self.path_target[1]) if self.path_target else math.inf
        distance = math.hypot(aim[0] - self.x, aim[1] - self.y)
        moving = self._motion_speed_now() > self.FEEDFORWARD_SPEED_FLOOR
        shift_threshold = self.REBUILD_SHIFT_MOVING_PX if moving else self.REBUILD_SHIFT_PX
        # 吸附状态下目标只要离开死区就立刻重建，否则缓慢移动的目标会被 18 px 门限拖成台阶。
        settle_exit = max(self.SETTLE_PX * 1.5, 4.0) if self.SETTLE_PX > 0.0 else 0.0
        # 阶段 F：目标仍在移动时每 tick 都按最新落点续规划（路径只有几 px，开销可忽略）。
        # 旧行为是“只有目标/落点移动满 18 px 才重规划”，而一帧内目标只走 5–10 px，
        # 于是每帧都是“先把整段路径走完 → 原地等下一帧”，实测每帧后 2–4 tick 完全不动。
        if (
            not self._holding
            and (
                previous is None
                or (self.CONTINUOUS_FOLLOW and moving)
                or target_shift >= shift_threshold
                or aim_shift >= shift_threshold
                or distance > self.initial_distance * 1.5 + 12.0
                or (self._settled and settle_exit > 0.0 and distance > settle_exit)
                or (self.elapsed >= self.duration and distance > 0.75)
            )
        ):
            self._rebuild(aim)

    def step(self, dt: float, speed_scale: float = 1.0) -> bool:
        if self.target is None or self.path_target is None:
            return True
        dt = max(0.0005, min(float(dt), 0.05))
        speed_scale = max(0.5, min(float(speed_scale), 2.0))
        step_dt = dt * speed_scale
        self._real_s += dt
        self._speed_scale = speed_scale
        self._clock_s += step_dt
        speed_now = self._target_speed_now()
        # 阶段 H：贴近静默。误差小于 HOLD_ENTER_PX 时不再逐 tick 修正——整数坐标下
        # 1 px 级的追打会让光标原地换向，视觉上就是“到了还在小幅来回修”。
        # 误差涨到 HOLD_EXIT_PX 才恢复，中间带滞回，避免在门槛上反复开关。
        # 目标速度超过 HOLD_MAX_TARGET_SPEED 时不静默：那等于放弃跟随，一帧就欠 7 px。
        # 用 EMA 与最近一次原始速度的较大者判定：EMA 冷启动时从 0 爬升，
        # 只看它会让高速目标在头几帧被误判成慢速。
        hold_speed = max(speed_now, self._raw_target_speed)
        if self.HOLD_ENTER_PX > 0.0 and hold_speed <= self.HOLD_MAX_TARGET_SPEED:
            hold_error = math.hypot(self.target[0] - self.x, self.target[1] - self.y)
            if self._holding:
                if hold_error <= self.HOLD_EXIT_PX:
                    # 仍在保持带内：位置冻结，不产生任何位移（上层因此不写游标）。
                    self._settled = False
                    return True
                # 目标已走出保持带：解除静默，并立刻按当前目标重建，
                # 否则会沿“静默前那条旧路径”慢慢爬，看起来像卡顿。
                self._holding = False
                self._rebuild(self.target)
            elif hold_error <= self.HOLD_ENTER_PX:
                self._holding = True
                self._settled = False
                return True
        elif self._holding:
            # 目标加速离开：同样要退出静默并重建，不能留着旧路径。
            self._holding = False
            self._rebuild(self.target)
        # 阶段 D：贴脸死区——已进入目标半径且目标基本不动时直接吸附，
        # 避免整数坐标下 1 px 级的“走一步—停—换方向”颗粒感。
        if self.SETTLE_PX > 0.0 and speed_now <= self.SETTLE_MAX_TARGET_SPEED:
            # 吸附前要求平滑器已经收敛（平滑点≈原始点）：否则光标会在还差 τ×v 的
            # 位置被吸附住、并永久停在那里（死区一旦吸附就不再修正）。
            settled_lag = 0.0
            if self._raw_target is not None and self.TARGET_SMOOTH_S > 0.0:
                # 与**平滑器状态**比，不跟 self.target 比：self.target 可能刚被死区
                # 替换成上一帧的值（差 1 px 是正常行为，不代表滤波器没收敛）。
                settled_lag = math.hypot(self._raw_target[0] - self._smooth_x,
                                         self._raw_target[1] - self._smooth_y)
            if (settled_lag <= self.SETTLE_CONVERGE_PX
                    and math.hypot(self.target[0] - self.x, self.target[1] - self.y) <= self.SETTLE_PX):
                self.x, self.y = self.target
                self._settled = True
                return True
        self.elapsed = min(self.duration, self.elapsed + step_dt)
        progress = self.elapsed / self.duration if self.duration > 0.0 else 1.0

        nominal = self._arc_at_progress(progress)
        # 阶段 F：两种节奏分开。
        #   目标在动 → 连续跟随：v = 目标速度(前馈) + K×剩余弧长(比例)，再一阶平滑。
        #     前馈项抵消“参照点自己在跑”的稳态滞后，比例项只负责收掉残差，
        #     所以 pace 不会像旧实现那样恒为 2×目标速度（冲到终点就停，形成一顿一冲）。
        #   目标基本静止 → 保留完整的人味梯形曲线（慢起步—巡航—慢停）。
        remaining = max(0.0, self._path_len - self._s)
        # 速度统一用**真实 px/s**：`_motion_speed_now()` 走的是真实时间轴，
        # 所以递送的像素增量也必须按真实 dt 算（`pace_speed × dt`），
        # 而不是 `pace_speed × step_dt`——后者在 1.8× 下会把物理速度放大 1.8 倍，
        # 连 PACING_MAX_STEP_PX 的限幅都会变成 28.8 px/tick。
        motion_speed = self._motion_speed_now()
        # 速度大小也做一级平滑：净速度每帧仍会跳 100–300 px/s，
        # 直接用它定 pace 会让单 tick 位移忽大忽小，视觉上就是一顿一冲。
        if self.PACE_SPEED_SMOOTH_S > 0.0:
            sb = 1.0 - math.exp(-dt / self.PACE_SPEED_SMOOTH_S)
            self._smooth_speed += (motion_speed - self._smooth_speed) * sb
            pace_base = self._smooth_speed
        else:
            self._smooth_speed = motion_speed
            pace_base = motion_speed
        moving_for_pace = pace_base > self.FEEDFORWARD_SPEED_FLOOR
        if self.PACING_ENABLED and moving_for_pace and self.CONTINUOUS_PACE:
            desired = min(self.TIER_MAX_SPEED, pace_base + self.PACE_GAIN * remaining)
        elif self.PACING_ENABLED and moving_for_pace:
            desired = pace_base * self.PACING_SPEED_MARGIN
            if remaining > max(0.0, self.TIER_FULL_PX):
                desired = max(desired, min(self.TIER_MAX_SPEED, remaining / max(1e-3, self.TIER_CATCHUP_S)))
        else:
            desired = 0.0
        # 递送速度一阶平滑，跨重建保留：目标速度突变时不再一 tick 内 0→2×。
        beta = 1.0 - math.exp(-dt / self.PACE_SLEW_S) if self.PACE_SLEW_S > 0.0 else 1.0
        self._pace_speed += (desired - self._pace_speed) * beta
        paced = self._s + min(self.PACING_MAX_STEP_PX, self._pace_speed * dt)
        # 连续跟随时不再叠加梯形曲线，否则梯形冲过头又会“到点—等目标”一顿一冲。
        arc = paced if (self.CONTINUOUS_PACE and moving_for_pace) else max(nominal, paced)
        # 任何分支都不允许单 tick 跨过超过 PACING_MAX_STEP_PX 的弧长：
        # 否则一次识别卡顿（dt 尖峰）就会把光标直接“瞬移”到路径终点。
        if self.HARD_STEP_CLAMP:
            arc = min(arc, self._s + self.PACING_MAX_STEP_PX)
        self._s = max(0.0, min(arc, self._path_len))
        self.x, self.y = self._point_at_arc(self._s)

        # 只有弧长真的走完才补到终点；progress 先到 1（时间被压缩或 dt 尖峰）
        # 时仍按 16 px/tick 逼近，否则会变成一次可见的瞬移。
        if self._s >= self._path_len - 1e-6:
            self.x, self.y = self.path_target
            if math.hypot(self.target[0] - self.x, self.target[1] - self.y) <= 0.75:
                self.x, self.y = self.target
                return True
        return False


class ABCurvesMotion:
    """ABCurves Continuous Planner 的屏幕坐标适配与阻尼终点校正。

    官方模型存在固定起步迟滞且整体速度偏慢（实测 25 counts 需 ~0.68s），
    步进输出呈"僵住—爆发—过冲—停顿"形态，不适合直接承担跟踪节奏。
    因此引入多层补偿：
    1. time_rate：加速模型时间，压缩死区（与网页速度滑块叠乘）；
    2. catchup：光标按"上一位置 + 模型位移增量 + 追赶量"累积推进，
       追赶项使误差按指数速度收敛——模型负责轨迹纹理，追赶负责响应
       节奏与终点精度；网页速度滑块同样作用于追赶响应；
    3. 动态终点门限：目标仍在明显移动时不提前切换到终点阻尼，避免
       光标锁住已经滞后的上一帧目标；目标停止后才进入精确终点校正。
    4. 动态模型平滑 + 限幅：快速跟踪阶段对模型位移增量做自适应低通
       （同向保留响应、反向加重平滑），再按目标速度限幅——模型"带路"
       增量不应超过目标本身移动量，否则其高频往返分量会直接打到光标
       上造成左右抖动/过冲。gain=0 时回到纯模型绝对位置，便于对照实验。
    """

    TERMINAL_ENTER_PX = 36.0
    TERMINAL_EXIT_PX = 72.0
    # 目标速度超过该实验阈值时保持动态跟踪；阈值待实机标定。
    TERMINAL_TARGET_SPEED_PX_S = 120.0
    TARGET_VELOCITY_ALPHA = 0.65
    TARGET_STALE_INTERVALS = 1.10
    # 动态跟踪阶段的自适应模型低通系数：同向保留响应，反向加重平滑。
    DYNAMIC_MODEL_FORWARD_ALPHA = 0.40
    DYNAMIC_MODEL_REVERSE_ALPHA = 0.10
    # 动态阶段模型位移限幅：单步增量不超过 目标速度 × dt × 倍率 + 下限，
    # 防止学习模型的爆发/往返输出超出"带路"所需。均为实验值，待实机标定。
    DYNAMIC_MODEL_CAP_SCALE = 1.0
    DYNAMIC_MODEL_CAP_FLOOR_PX = 0.5

    def __init__(
        self,
        start: Point,
        terminal_factory: Callable[[Point], object],
        pixels_per_count: float = 4.0,
        seed: int = 2026,
        time_rate: float = 2.5,
        catchup_gain: float = 5.0,
    ) -> None:
        self.x, self.y = _finite_point(start)
        self.origin = (self.x, self.y)
        self.terminal_factory = terminal_factory
        self.pixels_per_count = max(0.25, min(float(pixels_per_count), 32.0))
        self.seed = int(seed)
        # 模型时间加速倍率：补偿官方模型的起步迟滞与偏慢速度（测量值推导，待实测微调）。
        self.time_rate = max(0.5, min(float(time_rate), 8.0))
        # 一阶追赶增益（1/s）：0 表示关闭追赶（纯模型绝对位置行为）。
        self.catchup_gain = max(0.0, min(float(catchup_gain), 20.0))
        self.target: Point | None = None
        self.model_time_us = 0.0
        self.terminal = None
        self._receipt_target: Point | None = None
        self._samples: list[tuple[float, float, float]] = []
        self._prev_common: Point = (0.0, 0.0)
        # 目标运动估计仅用于动态终点门限，不直接 extrapolate 坐标。
        self._tracking_clock_s = 0.0
        self._target_samples: list[tuple[float, Point]] = []
        self._target_velocity: Point = (0.0, 0.0)
        self._target_speed = 0.0
        self._target_sample_interval_s = 1.0 / 30.0
        self._target_last_update_s = 0.0
        self._dynamic_model_active = False
        self._dynamic_model_vx = 0.0
        self._dynamic_model_vy = 0.0
        self._dynamic_model_raw_vx = 0.0
        self._dynamic_model_raw_vy = 0.0
        self._dynamic_model_has_raw = False

        # 只有显式选中本模式才导入重依赖；缺包不会影响网页端或其他模式。
        abcurves = _load_abcurves()
        self.planner = abcurves.load(seed=self.seed, initial_xy=(0.0, 0.0), prewarm=True)

    @property
    def position(self) -> Point:
        return self.x, self.y

    def _to_common(self, point: Point) -> Point:
        return (
            (point[0] - self.origin[0]) / self.pixels_per_count,
            -(point[1] - self.origin[1]) / self.pixels_per_count,
        )

    def _to_screen(self, point: Point) -> Point:
        return (
            self.origin[0] + float(point[0]) * self.pixels_per_count,
            self.origin[1] - float(point[1]) * self.pixels_per_count,
        )

    def rebase(self, start: Point) -> None:
        """从真实指针位置重建流，清除已提交动作与目标收据。"""
        self.x, self.y = _finite_point(start)
        self.origin = (self.x, self.y)
        self.target = None
        self._receipt_target = None
        self.model_time_us = 0.0
        self.terminal = None
        self._samples.clear()
        self._prev_common = (0.0, 0.0)
        self._tracking_clock_s = 0.0
        self._target_samples.clear()
        self._target_velocity = (0.0, 0.0)
        self._target_speed = 0.0
        self._target_sample_interval_s = 1.0 / 30.0
        self._target_last_update_s = 0.0
        self._dynamic_model_active = False
        self._dynamic_model_vx = 0.0
        self._dynamic_model_vy = 0.0
        self._dynamic_model_raw_vx = 0.0
        self._dynamic_model_raw_vy = 0.0
        self._dynamic_model_has_raw = False
        self.planner.reset(initial_xy=(0.0, 0.0), seed=self.seed)

    def _record_target_motion(self, previous: Point | None, target: Point) -> None:
        """用最近的目标变化速度判断是否处于终点校正阶段。"""
        now = self._tracking_clock_s
        last_update = self._target_last_update_s
        if previous is None:
            self._target_samples = [(now, target)]
            self._target_last_update_s = now
            return

        if target == previous:
            stale_limit = max(
                0.05,
                self._target_sample_interval_s * self.TARGET_STALE_INTERVALS,
            )
            last_change = self._target_samples[-1][0] if self._target_samples else last_update
            if now - last_change > stale_limit:
                self._target_velocity = (0.0, 0.0)
                self._target_speed = 0.0
            self._target_last_update_s = now
            return

        if not self._target_samples:
            self._target_samples = [(now, target)]
            self._target_last_update_s = now
            return
        sample_dt = now - self._target_samples[-1][0]
        self._target_last_update_s = now
        if sample_dt < 0.001:
            return
        raw_vx = (target[0] - previous[0]) / sample_dt
        raw_vy = (target[1] - previous[1]) / sample_dt
        alpha = self.TARGET_VELOCITY_ALPHA
        self._target_velocity = (
            self._target_velocity[0] + (raw_vx - self._target_velocity[0]) * alpha,
            self._target_velocity[1] + (raw_vy - self._target_velocity[1]) * alpha,
        )
        self._target_speed = math.hypot(*self._target_velocity)
        self._target_sample_interval_s = sample_dt
        self._target_samples.append((now, target))
        if len(self._target_samples) > 5:
            self._target_samples.pop(0)

    def set_target(self, target: Point) -> None:
        target = _finite_point(target)
        if self.terminal is not None and math.hypot(target[0] - self.x, target[1] - self.y) > self.TERMINAL_EXIT_PX:
            self.rebase((self.x, self.y))
        previous = self.target
        self._record_target_motion(previous, target)
        self.target = target
        if target != self._receipt_target:
            self.planner.update_target(self._to_common(target), timestamp_us=int(self.model_time_us))
            self._receipt_target = target

    def _step_terminal(self, dt: float, speed_scale: float) -> bool:
        self.terminal.set_target(self.target)
        done = self.terminal.step(dt, speed_scale)
        self.x, self.y = self.terminal.position
        return done

    def _committed_common(self, query_us: float) -> Point:
        """按时间戳在已提交样本间插值；未覆盖时刻保持上一提交位置。"""
        while (
            len(self._samples) >= 2
            and self._samples[1][0] <= query_us
        ):
            self._samples.pop(0)
        if not self._samples or self._samples[0][0] > query_us:
            return self._prev_common
        t0, x0, y0 = self._samples[0]
        if len(self._samples) == 1:
            return x0, y0
        t1, x1, y1 = self._samples[1]
        if t1 <= t0:
            return x0, y0
        fraction = max(0.0, min(1.0, (query_us - t0) / (t1 - t0)))
        return x0 + (x1 - x0) * fraction, y0 + (y1 - y0) * fraction

    def _stabilized_model_delta(self, model_dx: float, model_dy: float, response_dt: float) -> Point:
        """快速跟踪时自适应低通 + 速度限幅模型位移，避免其高频往返输出打到光标。"""
        if self._target_speed <= self.TERMINAL_TARGET_SPEED_PX_S:
            self._dynamic_model_active = False
            self._dynamic_model_vx = 0.0
            self._dynamic_model_vy = 0.0
            self._dynamic_model_has_raw = False
            return model_dx, model_dy

        raw_vx = model_dx / response_dt
        raw_vy = model_dy / response_dt
        if not self._dynamic_model_active:
            self._dynamic_model_active = True
            self._dynamic_model_vx = raw_vx
            self._dynamic_model_vy = raw_vy
            alpha = self.DYNAMIC_MODEL_FORWARD_ALPHA
        else:
            direction_dot = (
                raw_vx * self._dynamic_model_raw_vx
                + raw_vy * self._dynamic_model_raw_vy
            )
            alpha = self.DYNAMIC_MODEL_REVERSE_ALPHA if (
                self._dynamic_model_has_raw and direction_dot < 0.0
            ) else self.DYNAMIC_MODEL_FORWARD_ALPHA
            self._dynamic_model_vx += (raw_vx - self._dynamic_model_vx) * alpha
            self._dynamic_model_vy += (raw_vy - self._dynamic_model_vy) * alpha
        self._dynamic_model_raw_vx = raw_vx
        self._dynamic_model_raw_vy = raw_vy
        self._dynamic_model_has_raw = True
        out_dx = self._dynamic_model_vx * response_dt
        out_dy = self._dynamic_model_vy * response_dt
        # 限幅：模型单步增量不应超过目标自身的移动量（+少量下限），
        # 超出部分来自学习模型的爆发/往返，只会把抖动打到光标上。
        max_step = (
            self._target_speed * response_dt * self.DYNAMIC_MODEL_CAP_SCALE
            + self.DYNAMIC_MODEL_CAP_FLOOR_PX
        )
        step_len = math.hypot(out_dx, out_dy)
        if step_len > max_step > 0.0:
            shrink = max_step / step_len
            out_dx *= shrink
            out_dy *= shrink
        return out_dx, out_dy

    def step(self, dt: float, speed_scale: float = 1.0) -> bool:
        if self.target is None:
            return True
        dt = max(0.0005, min(float(dt), 0.05))
        speed_scale = max(0.5, min(float(speed_scale), 2.0))
        response_dt = dt * speed_scale
        self._tracking_clock_s += response_dt

        if self.terminal is not None:
            if self._target_speed > self.TERMINAL_TARGET_SPEED_PX_S:
                # 终点模式只适合静止/微调的最终吸附；目标重新快速移动时回到动态跟踪。
                self.terminal = None
                self._prev_common = self._committed_common(self.model_time_us)
                self._dynamic_model_active = False
                self._dynamic_model_vx = 0.0
                self._dynamic_model_vy = 0.0
                self._dynamic_model_raw_vx = 0.0
                self._dynamic_model_raw_vy = 0.0
                self._dynamic_model_has_raw = False
            else:
                return self._step_terminal(dt, speed_scale)

        previous = (self.x, self.y)
        self.model_time_us += response_dt * self.time_rate * 1_000_000.0
        result = self.planner.advance(int(self.model_time_us))
        if len(result["xy"]):
            for stamp, point in zip(result["time_us"], result["xy"]):
                self._samples.append((float(stamp), float(point[0]), float(point[1])))
        common = self._committed_common(self.model_time_us)

        if self.catchup_gain > 0.0:
            # 累积推进：模型位移增量叠加一阶追赶，模型死区/停顿不再冻结光标。
            model_dx = (common[0] - self._prev_common[0]) * self.pixels_per_count
            model_dy = -(common[1] - self._prev_common[1]) * self.pixels_per_count
            model_dx, model_dy = self._stabilized_model_delta(model_dx, model_dy, response_dt)
            blend = min(1.0, self.catchup_gain * response_dt)
            self.x += model_dx + (self.target[0] - self.x) * blend
            self.y += model_dy + (self.target[1] - self.y) * blend
        else:
            self.x, self.y = self._to_screen(common)
        self._prev_common = common
        candidate = (self.x, self.y)
        remaining = math.hypot(self.target[0] - candidate[0], self.target[1] - candidate[1])
        if (
            remaining <= self.TERMINAL_ENTER_PX
            and self._target_speed <= self.TERMINAL_TARGET_SPEED_PX_S
        ):
            self.terminal = self.terminal_factory(previous)
            self._dynamic_model_active = False
            self._dynamic_model_vx = 0.0
            self._dynamic_model_vy = 0.0
            self._dynamic_model_raw_vx = 0.0
            self._dynamic_model_raw_vy = 0.0
            self._dynamic_model_has_raw = False
            # 将 Planner 的最后速度交给阻尼校正，避免切换瞬间停顿。
            self.terminal.vx = max(-2400.0, min(2400.0, (candidate[0] - previous[0]) / dt))
            self.terminal.vy = max(-2400.0, min(2400.0, (candidate[1] - previous[1]) / dt))
            return self._step_terminal(dt, speed_scale)

        self.x, self.y = candidate
        return False


__all__ = ["ABCurvesMotion", "BezierMotion"]
