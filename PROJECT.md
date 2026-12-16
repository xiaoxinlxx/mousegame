# PROJECT.md — 项目档案

## 项目目标
- 长期维护并改进当前工作区中的鼠标控制与目标跟踪项目。
- 当前重点：研究现有源代码，评估并优化鼠标移动，使轨迹更自然、拟人，同时保持控制准确性与可停止性。
- 更完整的业务目标与使用场景：待确认。

## 当前需求
1. 在项目根目录长期维护五个档案：`AGENTS.md`、`PROJECT.md`、`STATUS.md`、`DECISIONS.md`、`HANDOFF.md`。
2. 仔细研究源代码，定位鼠标输入和轨迹生成链路。
3. 在理解现有实现后进行拟人轨迹优化，并验证改动。
4. 每完成一项重要工作，同步更新项目档案；不确定信息标注“待确认”。

## 本次实现范围
- `tools/input_controller.py`：新增独立后台轨迹线程、连续速度平滑追踪、轻微随机弧线、目标变向、终点收敛及轨迹后端选择。
- 保留原有窗口坐标缩放、多显示器虚拟桌面、鼠标总开关、游戏结束释放、F7 紧急中断和关闭拟人后的即时跟随路径。
- F7（或用户配置的中断键）采用完整按键边沿切换：第一次按下暂停并清空待执行目标，持续按住不重复切换，松开后再次按下在当前局恢复跟随；恢复后从最新识别目标和真实指针位置重建轨迹。同时保留跨局自动恢复：游戏结束释放控制，下一局 `reset_for_new_game` 自动清除中断状态，无需再按 F7。
- 新增 `mouse_humanized_enabled`（默认开启）、`mouse_motion_backend`（默认 `damped`）与 `mouse_motion_speed`（默认 1.0，范围 0.5–2.0）配置。
- `tools/motion_backends.py`：`BezierMotion` 为多段三次贝塞尔样条 + 梯形非线性变速（D-014，v2），以及 ABCurves Continuous Planner 的屏幕坐标适配、懒加载、缓存复用、reset/rebase 和阻尼终点校正；ABCurves 增加动态终点门限（目标明显移动时不提前锁定旧目标）与速度滑块缩放追赶响应。
- `tools/web_gui_server.py`：在“自动化与热键配置”中加入拟人开关、轨迹测试模式选择、速度滑块及模式运行状态。
- 新增 `.venv` 隔离实验环境（`--system-site-packages`）与 `requirements-abcurves.txt`；核心 YOLO 环境未全局升级。
- `third_party/ABCurves`：仅锁定 Continuous Planner 所需官方 v2.0.0 最小源码与冻结模型，含 MIT 许可、来源和模型哈希。
- 新增 `tools/compare_motion_modes.py`：将 `track_video.py` 导出的目标序列按真实工作线程语义重放三种模式，输出同条件轨迹/误差报告（首个素材 `cycle_00065.avi`）。
- 未修改 YOLO/身份模型、目标识别算法、模型权重、录像热键和既有 `web_settings.json` 用户配置值。
- 产出 `PLAN_跟随效率优化.md`：学习 `UnifiedMonitor`（闭源 exe + 加密 .mxdm 模型，无法提取权重）及其一次成功运行记录（2677 帧）后，解析出量化标杆并制定六阶段跟随效率优化计划（A 埋点与会话记录 → B 链路延迟拆解 → C 连续目标与速度前馈 → D paced 修正与误差分段增益 → E 离线回放 harness → F 推理优化，可选）。该轮仅学习与规划，**未修改任何代码**。
- 按该计划执行阶段 A/B/E 与 C/D（D-015/D-016/D-017）：
  - 新增 `tools/motion_telemetry.py`：逐帧记录 capture→infer→target_submit→cursor_write，`SessionJSONLWriter` 增量写 `outputs/sessions/`；`SessionLogger` schema 3→4 增加 `motion` 字段；`/api/status` 增加 `motion_latency`。
  - 新增 `tools/analyze_session_latency.py`：真实会话的延迟拆解（infer / capture_to_result / submit_to_cursor 的 p50/p95）与同口径跟随误差分段表。
  - 新增 `tools/synthetic_scenes.py` 并升级 `tools/compare_motion_modes.py`：支持读取会话 JSONL、输出与 UnifiedMonitor 同口径指标、回放目标速度 EMA 与外推、A/B 开关与合成工况。
  - `tools/input_controller.py`：`HumanizedMotion` 增加目标速度前馈（默认 lead 60 ms、速度死区 60–140 px/s、位移上限 min(60px, 距离×0.9)、静止后衰减）与起步初速匹配；`MouseFollower` 增加目标速度 EMA、80 ms 停更外推（上限 24 px）及 4 个新配置键；误差分段增益已实现但默认关闭。
  - `tools/web_gui_server.py`：阻尼模式下新增前馈开关、提前量与停更外推滑块。
  - 本轮未改模型权重、识别算法、`MouseFollower.update_position` 契约、F7/取消路径与既有用户配置值。
- 按同一计划把 C/D 落到**贝塞尔后端**（D-018，用户澄清优化对象是 bezier）：
  - `BezierMotion` 新增 `configure_feedforward` / `set_target_velocity`（与阻尼同签名）：前馈终点 `target + v_filtered×lead×ramp`，提交速度 0.12 s 低通后仅作门控，目标 0.12 s 未更新即撤销前馈。
  - 递送改为 paced 弧长推进：`max(自然梯形曲线, 目标速度×2.0×dt)`；剩余 >32 px 且目标在动时叠加追赶下限 `min(1600 px/s, 剩余/0.10 s)`；静止目标仍走完整人味梯形（缓起缓停、随机侧偏、C1 连续均保留）。
  - 修正动态时长压缩用的速度估计基准（旧实现把每 tick 位移当帧位移，高估 3–4 倍）。
  - 网页端在 bezier 下同样显示前馈控件（ABCurves 仍隐藏）；新增 `tests/test_bezier_follow.py`（9 项）。
  - 本轮仍未改模型权重、识别算法、F7/取消路径与既有用户配置值。
- 实机反馈“能跟上但抖动”后补做 PLAN 阶段 D 的**微修正死区**（D-019）：
  - `BezierMotion` 新增 `SETTLE_PX`（默认 3.0，网页滑块 0–8，配置键 `mouse_bezier_settle_px`）与 `SETTLE_MAX_TARGET_SPEED`（45 px/s）：误差进入死区且目标基本静止时直接吸附，离开 `max(1.5×死区, 4 px)` 立即重建，避免 18 px 门限把缓慢目标拖成台阶。
  - 新增目标噪声死区 `NOISE_DEADBAND_PX`（1.0）与默认关闭的终点低通 `AIM_SMOOTH_S`（0）。
  - 效果（离线，真实素材 `cycle_00065`）：p50 2.34→0.62 px、p90 4.70→1.39 px、方向跳变 p90 90°→0°、带噪声静止目标微抖次数 −90%；持续移动场景指标不变。
  - 五项被证伪的抖动假设（paced 速率平滑、前馈用滤波速度、终点平滑、前馈距离门限、提高重规划门限）均已撤销并记录在 D-019；新增 `tests/test_bezier_settle.py`（6 项）。

- 双机硬件模式（D-055）：新增 `tracker/shared_frame_source.py`（通用共享内存画面输出 `LocalKVM_Frame_v1`，供外部本地进程只读订阅；带头/裸帧布局自适应、seq 前后校验防撕裂、双缓冲槽切换）、`tools/override_client.py`（通用外部接管通道 `127.0.0.1:24910`，NDJSON，支持外部进程请求暂停挂机并转发相对控鼠/按键指令至硬件 HID，`start`/`heartbeat`/`move_rel`/`mouse_button`/`click`/`end`，心跳续租、断线补 start、end 幂等且先补 up）、`tools/remote_override.py`（模板 0.85 + 微动帧差定位、阻尼闭环 `move_to`、截断高斯偏移 + 60~120 ms 驻留的 `click_at`）。`SettingsManager` 加 15 个 `remote_*` 键（默认关）；`MouseFollower` 在双机模式下不调用任何本地 Win32 鼠标 API；`web_gui_server` 用 `open_frame_source()` 取图并在 ACTIVE 时交给远程控制器。新增 16 + 32 项测试（含端到端真 TCP）。**本地模式行为与既有配置默认值均未改变。**
- 背景相位对齐 3 通道时序灰度图 + 单类 YOLO11n（D-056，opt-in）：新增 `tracker/temporal_assembler.py`、`tracker/temporal_yolo_tracker.py`、`tools/build_temporal_dataset.py`、`tools/train_temporal_yolo.py`、`tools/bench_temporal_vs_legacy.py` 与 5 项单测；训练产出本地权重 `models/lie_yolo11n_temporal.pt`（5.49 MB / 2.60M 参数，`mAP50=0.994`），网页选择该 `.pt` 或设 `MINIGAME_TRACKER=temporal-yolo11n` 自动启用，既有 `lie_yolo11s.pt` 与 `YoloMotionTracker` 零修改。
- 带延迟视觉伺服基线评测（D-062，tracking-only）：新增 `tools/bench_visual_servo.py` 与 `tests/test_bench_visual_servo.py`（4 项），在确定性 1 ms 延迟植物 `DelayedCursorPlant` 上对 `RemoteOverrideController` 评测 `step` / `ramp` / `sinusoid` / `circle` / `random` / `gain_mismatch` / `latency_mismatch` 七项标准基准，并支持实机 `session_*.jsonl` 对齐屏幕时间轴评测与延迟回放，统一输出 `RMSE / p90 / max / phase_lag_ms / rmse_aligned_px / Smith drift / gain`。
- 双机视觉伺服延迟补偿、分轴 RLS 增益自适应与鲁棒延迟适配优化（D-063，tracking-only）：改造 `tools/remote_override.py` 并同步默认参数至 `web_settings.json` / `tools/input_controller.py` / `tools/web_gui_server.py`：① 临界阻尼 α-β 目标滤波 + 方向一致性门控的 2-DOF 速度/二阶曲率前馈（`remote_feedforward_lead_s=0.078`, `remote_kp=9.0`, `remote_vel_tau_s=0.024`, `remote_target_smooth_s=0.022`, `remote_drift_corr_gain=0.32`），消除匀速与正弦/圆周滞后及幅值放大，同时保持阶跃 `overshoot=0.2%`；② X/Y 独立遗忘因子 RLS 增益估计（支持 `[0.35, 4.5]`、单调运动门控、阶跃方差唤醒 + `[t-L, t]` 在途管线重投影）；③ `[60, 160] ms` 有界慢速分轴去均值归一化互相关在线延迟估计（`≤50 ms/s` 变化率限幅 + 激励检查）与轻量鲁棒 Smith 漂移滤波。七项纯伺服基准与三局实机回放全部达标。
- 清理本地 `abcurves` 与 `damped` 模式 + 时序模型 v3 候选训练与 HTML 自动化靶场（D-064）：
  - 移除 `ABCurvesMotion`、`HumanizedMotion`、`third_party/ABCurves`、`requirements-abcurves.txt` 及相关 Web UI/配置键，本地拟人仅保留 `bezier` 后端（关闭拟人仍走即时跟随，双机远程控鼠不受影响）。
  - 修复并跑通 `tools/harvest_html_sim_dataset.py`（补齐水波纹实际 `dt` 对齐与 `TemporalAssembler` 复用），从 `滑鼠001 (1).html` 采集 3,000 张覆盖全部 70 种官方图形 × 5 难度挡位（重点加权 3/4/5 档）的 3 通道时序样本，与现有 `#0~#64` 真实视频 + `photo1` 合流为 `train/temporal_dataset_v3`（`train=5,858 / val=1,077`，严格排除 `#65~#73` 与 `cycle_00065.avi`）。
  - 从 `weights/yolo11n.pt` 训练 45 轮产出候选权重 `models/lie_yolo11n_temporal_v3.pt`（5.49 MB，未覆盖现役 v2），并升级 `tools/bench_temporal_vs_legacy.py` 支持多权重盲测，新增 `tools/eval_html_sim_range.py`（Headless WebGL2 1~5 挡位自动化靶场评测）及 `tests/test_eval_html_sim_range.py`。
- 双机实机抖动根因修复与抗 UVC 抖动 / 噪声自适应伺服升级（D-065，tracking-only）：
  - 基于 4 局新实机日志（V3 × 2 + V2 × 2）与 D-060 日志深度归因，证实两模型同现抖动均来自 D-063 控制环的两处实机退化：① 短窗口 RLS（`dt ≥ 48 ms`、`r_eff=3.5`、无符号连错计数）在实机 60 fps UVC `±12~16 ms` 帧到达抖动下引发每局 ~270 次增益抽风（`gain` 在 `[0.56, 1.52]` 暴跳、单跳达 `0.67`）；② 临界阻尼 `tau=22 ms` 叠加二阶加速度前馈 `sax/say` 将实机 36 FPS YOLO `±2~3 px` 框抖动放大透传至 100 Hz 鼠标输出（方向反向率由 D-060 的 `4.5%` 升至 `16.4%~17.9%`）。
  - 改造 `tools/remote_override.py` 与 `tools/web_gui_server.py`：① RLS 增益估计改为稳态长窗口（`dt ≥ 145 ms, |dc| ≥ 12`）、速度相关时序抖动方差 `sigma_px = 3.5 + 0.018*v_obs`、带符号连续同向 + Smith 漂移一致性门控（仅确认真增益阶跃时加速收敛）；② `submit_target` 新增二阶差分在线目标噪声底估计 `_target_noise_px`，干净轨迹保留满带宽二阶前馈，实机 YOLO 框抖动时自动门控衰减二阶加速度项并平滑放大滤波/手腕惯性时间常数；③ 在线延迟估计增加增益大跳变期保护与单步 `≤12 ms` 限幅；④ 会话遥测 `motion_params` 新增 `est_latency_ms` 与 `target_noise_px`；`tests/test_bench_visual_servo.py` 新增 UVC 抖动免疫与噪声目标平滑回归单测。
- 双机连续跟靶拟人化完善、连续跟随签名评测与默认视觉权重切换 v3（D-066，tracking-only）：
  - 在不改动 D-065 `submit_target()` / `_update_gain_rls_locked()` / Smith 预估器主干、且保持 `--no-human` 7 项基准零回退前提下，于 `tools/remote_override.py` 新增三项受 `human_pursuit_enabled` 严格门控的拟人机制：① 安全区轻量微停顿（`core_dist ≤ 24 px`、非急折返且目标非高速逃逸时按 `0.40 Hz / 40~80 ms` 触发并附带冷却，误差扩大或急折返即刻打断）；② 远距赶路（`dist > 70 px`）钟形起步缓冲（`95 ms` 余弦 S 曲线）与高速逼近末段单次受控小过冲（`~6.5 px`，回拉收敛且带冷却防震荡）；③ 仅作用于输出层的速度耦合生理微抖（`4.4 Hz` 慢变垂直/斜向平滑相位，低速 `≤95 px/s`、进 `_in_hold` 或靠近 `settle_px` 严格归零）。同步新增 7 个 `remote_human_*` 默认配置至 `web_settings.json`、`tools/input_controller.py`、`tools/web_gui_server.py` 与 `tools/bench_visual_servo.py`。
  - 在 `tools/bench_visual_servo.py` 接入 `tools/human_profile.py::follow_signature()` 与 `<=30px` 命中率统计，支持 `--compare-human` 并排对照纯伺服与拟人模式，并在 `tests/test_remote_override.py` 与 `tests/test_bench_visual_servo.py` 补全专项单测。
  - 将默认视觉模型权重切至 v3（`models/lie_yolo11n_temporal_v3.pt`，保留 `lie_yolo11n_temporal.pt` / `v2` 备份与回退）：同步更新 `启动网页端.cmd`、`tracker/temporal_yolo_tracker.py`（`DEFAULT_TEMPORAL_WEIGHTS`）与 `tools/local_model.py`。
- 共享内存生产端重启自愈与断线重连（D-068）：针对双机模式下 `maple` 退出并重启后 `LocalKVM_Frame_v1` 无法继续抓帧的问题，升级 `tracker/shared_frame_source.py`（`SharedFrameReader` 与 `LocalKVMSharedFrameSource`，仓库中无独立 `LocalKVMShmClient` 类）：① 检测到 `writer_pid == 0`（或关闭后重开遇到全零未初始化段/无效头）时立即释放 `mmap`/只读映射句柄并清空 `latest_frame`，进入等待重连状态，每 `0.5 s`（`reopen_interval_s`）尝试重新打开 `LocalKVM_Frame_v1` 且防止降级为 `"bare"` 裸帧，待 `writer_pid != 0` 且有效宽高与帧数据就绪后自动恢复；② 在 `SharedFrameReader` 与 `LocalKVMSharedFrameSource` 中同时追踪 `last_pid` 与 `last_seq`，任一检测到 `writer_pid` 变化或 `seq < last_seq`（含未经历 `pid=0` 的原地快重启与同 PID `seq` 回退）时自动重置 `last_seq = 0`、更新 `last_pid` 并保持下游 `frame_id` 单调递增，无需重启 `mousegame`；③ `LocalKVMSharedFrameSource` 的 `_pump` / `_open` / `_drop_handle` / `stats` / `wait_new_frame` 统一由 `RLock` 保护，兼顾 `web_gui_server` 与 `RemoteVisionLoop` 双消费者轮询一致性。新增 4 项模拟测试（`ProducerRestartReconnectTests`），全量 412 项单测全绿。
- 双机伺服 `in_hold` 消抖与视觉光标离群跳变门控（D-069，tracking-only）：基于实测日志 `session_20261216_211326_1` 与 `session_20261215_203221_2` 归因升级 `tools/remote_override.py` 并同步配置/遥测到 `tools/input_controller.py`、`tools/web_gui_server.py` 与 `tools/bench_visual_servo.py`：① 在 `submit_target()` 入口新增分轴 One-Euro 自适应滤波 `_OneEuroAxis`（`min_cutoff=1.6, beta=0.18, d_cutoff=1.2`，`>45px` 大阶跃立即重置），低速/静止压制检测框微抖、高速放开零滞后，同时保留原始输入供 D-065 噪声底估计与日志回放；② 在 `_motion_step()` 新增 `in_hold` 滞回死区（2D `<=3.5px` 冻结脉冲、连续 `3` 拍 `>5.0px` 或高速逃逸解锁、追回 `<2.0px` 重锁；静止期衰减 `human_aim_drift`；单轴静止/低加速度轴支持独立冻结 `ix=0`/`iy=0`，移除 `settle_px` 对 `<2.0px` 重锁的提前截断）；③ 抽取 `apply_vision_observation()` 拦截视觉跳变（`>150px` 或 `age>350ms` 且 `>60px`：超时/左上角/外边缘/出框可疑观测需连续 `3` 帧一致、常规内区大跳需连续 `2` 帧一致方重锚，否则严禁覆盖 `cursor`/`_est_pos`），并为 `_home_cursor_to_center()` 增加石盘区内遮挡保护。新增 4 项专项单测（含真实日志离线回放验证），全量 416 项单测与 7 项纯伺服基准红线全部通过。

## 验收标准
### 已明确
- 五个档案位于项目最外层，内容分工符合用户要求。
- 拟人轨迹优化应基于真实源代码，不得只提供概念建议。
- 改动后需进行适当验证，并如实记录结果。
- 项目档案须反映实际完成内容、当前节点与下一步。

### 待确认
- 拟人轨迹的量化验收指标：待确认。本次仿真数据仅用于回归验证，不代表用户已确认验收阈值。
- “流畅度”的量化口径：待确认。用户反复反馈的是“不流畅/抖动”这类主观感受，2026-11-26 起在 `tools/analyze_smoothness.py` 中用空转率（目标在动而光标不动）、帧内脉动（同一识别帧内前/后半段速度比）、50 ms 方向稳定性来度量，并对**插值真值**计算误差；这些指标与其阈值（拟取帧内脉动 ≤2×、空转率 ≤15%、50 ms 转向 p90 ≤15°）均为工程参考值，**是否作为正式验收标准待用户确认**。D-023 起补充：逐 tick 的 |Δv|/高频偏离/加速度在整数像素输出下会被量化噪声淹没（τ 从 0 拉到 120 完全不动），评价平滑改用“单步 ≥2 px 的 tick 方向反向率”。
- 与竞品对标的口径（D-023 起）：同一条真实目标轨迹上回放，比较**帧时刻落点对插值真值**的 p50/mean/≤8 px，以及 19.5 fps 与 30.3 fps 两种喂帧率下的差值（差值即帧率代价）。当前基准：对方 p50 3.37 px；我们 τ=0 @30.3 fps 3.12 px、@19.5 fps 4.30 px、τ=40 @19.5 fps 4.69 px。
- 真实游戏中的跟随精度、手感、延迟以及不同帧率下的表现：待实测。
- 是否必须保持既有配置项、接口和默认手感完全兼容：待确认。当前保留配置开关，默认启用拟人轨迹。
- 目标游戏、分辨率、帧率及硬件环境：目标游戏与显示参数待确认；历史环境记录见下方技术结构。
- 是否采用 `PLAN_跟随效率优化.md` 的对标口径作为正式验收标准（如 0–150 px/s 段 p50 ≤5 px、起步延迟 ≤100 ms、>300 px/s 段不作硬性要求）：待确认。该计划中的阈值目前仅为参照目标，未获用户确认。

## 不能修改的内容
- 用户指定的档案维护规则不得削弱或删除。
- 已有模型权重、身份模型数据与核心业务逻辑是否允许修改：待确认；确认前不主动改动。
- 其他不可修改文件、算法或行为：待确认。

## 技术与结构（随研究更新）
- 主要源码为 Python；`tracker/` 负责抓屏、检测与目标跟踪，`tools/` 负责输入控制、模型选择、网页服务和预览。
- 检测器后端的实测边界（D-028，别再重测；**但「裁剪 256」这条已被 D-031 判为与身份算法冲突**：256 窗里通常只剩 1–2 个框，`DecoyConstellation`/`ratios` 要整盘 ≥3 个框）：同一份 `(1,3,512,768)` 输入，PyTorch-CUDA 裸前向 8.55 ms，ORT-DirectML 8.79 ms（IOBinding 8.67）——**换 DirectML 不提速**。PyTorch **eager 有约 8.3 ms 硬地板、与输入尺寸无关**；**CUDA Graph 或 DirectML 下地板消失**（384×192 可到 2.4～2.9 ms）。全帧降分辨率不可用（384×256 框数归零）。可用的提速形态是「预测位置附近 256×256 裁剪 + CUDA Graph」，端到端 3.63 ms，**尚未实装**。
- 计时常量：`tools/bench_backends.py`（三后端对照，含 DML 假数陷阱注释）、`tools/bench_input_size.py`（输入尺寸 vs 精度/耗时）。
- 行为对照工具（D-029）：`tools/compare_session_paths.py` 只读录制数据比两局游标路径，自动识别本机 `motion.*` 与参照 `shape_track`+`screen_point` 两种格式；曲率与反向密度按路径长度归一化，避免帧率混淆。**读数纪律：`cursor_point` 是读回值、带 `cursor_age` 抖动，绝对反向率跨来源不可比。**
- 目标点噪声预算（D-031）：`tools/analyze_target_point.py` 把「检测框中心 / 实际测量点 / 输出目标」三级分开量，抖动口径为**二次去趋势残差 ÷ 0.505 杠杆增益**（不除会低报一半；三点二阶差分也已否决，因为它把加速度算成抖动）。实测：框中心 6.38/4.28 px → 输出 2.69/3.05 px（衰减 0.42/0.71×）；单极点要达到同等抖动需 τ=76/51 ms，而解码器标称 τ 仅 28 ms，**滤波已到前沿**。同一目标三估计器对照：框中心 1.37 px 且相对形状质心系统性偏 5.28 px、白色质心 0.65 px、梯度质心偏移 8.94 px、亮度掩膜 74/132 帧退化。`tracker/yolo_motion_tracker.py` 的 `identity_diagnostics.center_probe` 逐帧记录三个候选中心（纯读取、零行为变更）。
- 真人画像（D-032 → D-033，**已用真实数据标定并启用**）：
  `tools/record_human_mouse.py`（250 Hz 采流，pynput 钩子优先、ctypes 轮询兜底，**必须先声明 DPI 感知 + timeBeginPeriod(1)**）
  → `tools/human_profile.py build`（切点击 → 在 ≥100 ms 停顿处切成**子动作** → 5 个参数 → 8 方向分桶，样本不足逐级回退）
  → `BezierMotion.apply_profile()`（时长 = 饱和曲线、时间曲线 = 实测 head/mid/tail 的 PCHIP、路径法向偏移经 `_match_arc` 标定）。
  配置键 `mouse_bezier_profile`（默认空 = 关闭，已设为 `outputs/human/human_profile.json`）。
  - **实测值**（116 次点击 → 145 个子动作）：T0=0.050 s / Tinf=0.573 s / D0=143 px；弧偏 −0.022±0.163；
    时间占比 0.18/0.30/0.52；按住 106±18 ms；点前停 119±99 ms；过冲率 7%；抖动 0.29 px。
  - **旧公式 `0.12 + D/1800` 偏快 1.7–1.9 倍**（80/150/300 px），600 px 降到 1.25×，800 px 以上反而偏慢。
  - 三个会让结果**静默错掉**的口径：T 必须止于最后一次移动（否则含 119 ms 点前停留，tail 0.52→0.65）；
    一次点击要按 ≥100 ms 停顿切成子动作（42% 的点击含停顿，不切分时截距 −0.33 s）；
    时长模型用饱和曲线而非菲茨（只给距离不给目标宽度，自由拟合必得负截距）。
  - `trace` 子命令处理**连续拖拽/追踪**录制（真机测谎就是这种）：不做菲茨，只出速度/停顿/抖动，
    并按指定帧率重采样后才算曲率/反向（250 Hz 下每步 2 px，该指标会直接退化成 nan）。
  - **没有点击的录制会自动转连续跟随签名**（D-051）：`build` 一个子动作都切不出时，出 `mode="follow"`
    的运动签名（事件率 / gap p50-p90-p99 / 步长 1-2-3 px 占比 / 32–600 ms 微停顿 / >600 ms 离开 /
    40 ms 尺度 dv-v 与 >45° 急转），`generator` 留空所以**绝不会**被 `apply_profile` 装载。
    粒度是「一次录制一份」，不是每局（录制端没有局号）。40 ms 尺度的口径是「相邻两拍速度都
    100–250 px/s」，改常数会让历史绝对值失效。
  - 弧偏必须跨重建保持（`ARC_RESAMPLE_S=0.40`）：`CONTINUOUS_FOLLOW` 下每 tick 重建一次，
    每 tick 重抽弧偏等于把方向旋转 `atan(arc/0.18)`（±40°）每秒 120 次。

- 目标点噪声预算（D-031）：`tools/analyze_target_point.py` 把「检测框中心 / 实际测量点 / 输出目标」三级分开量，抖动口径为**二次去趋势残差 ÷ 0.505 杠杆增益**（不除会低报一半；三点二阶差分也已否决，因为它把加速度算成抖动）。实测：框中心 6.38/4.28 px → 输出 2.69/3.05 px（衰减 0.42/0.71×）；单极点要达到同等抖动需 τ=76/51 ms，而解码器标称 τ 仅 28 ms，**滤波已到前沿**。同一目标三估计器对照：框中心 1.37 px 且相对形状质心系统性偏 5.28 px、白色质心 0.65 px、梯度质心偏移 8.94 px、亮度掩膜 74/132 帧退化。`tracker/yolo_motion_tracker.py` 的 `identity_diagnostics.center_probe` 逐帧记录三个候选中心（纯读取、零行为变更）。
- 真人画像（D-032）：`tools/record_human_mouse.py`（250 Hz 采流，pynput 钩子优先、ctypes 轮询兜底，**必须先声明 DPI 感知 + timeBeginPeriod(1)**，否则坐标按缩放错、采样被 15.6 ms 定时器拖到 60 Hz） → `tools/human_profile.py`（切 Stroke → 菲茨 a/b/σ_T、弧偏、时间占比、过冲、按住时长；按 8 方向 + 3 粗分组统计，`n<min_bin_n` 逐级回退） → `BezierMotion.apply_profile()`（阶段 I：时长 = 菲茨拟合、时间曲线 = 实测 head/mid/tail 的 PCHIP、路径法向偏移经 `_match_arc` 标定到实测弧偏；`_profile=None` 时逐位保持旧行为）。配置键 `mouse_bezier_profile`（profile JSON 路径，默认空 = 关闭）。
  - **实测对照：旧公式 `0.12 + D/1800` 在 80 px 上是 0.164 s，菲茨是 0.500 s（快 3.0 倍）**；300 px 0.287 vs 0.614。短距离上「不像人」的量级来源就在这。
  - 旧实现在 D<150 时 `seg_count=1`，单段贝塞尔在弦上退化为**直线**，弧偏恒 0；D=300 时随机撒到 0.121。画像模式强制 `seg_count≥2`。
  - 三个会让数据**静默错掉**的口径：T 必须从第一个位移采样算起（否则 a 0.12→0.57、R² 0.81→0.09）；弧偏峰值必须平滑后再取（否则 σ=0.7 px 把 0.05 量成 0.08）；首采样与静止点距离 >60 px 视为传送门并以首采样为起点（否则 20 px 过冲算成 300 px）。
- 贴近静默（D-030）：`BezierMotion.HOLD_ENTER_PX / HOLD_EXIT_PX / HOLD_MAX_TARGET_SPEED`，配置键 `mouse_bezier_hold_px / _exit_px / _max_speed`，**代码默认 0（关闭）**。误差进入保持带即冻结位置、涨到退出带才恢复、释放时重建路径；只对 bezier 生效（ABCurves 是模型驱动，截断输出会让状态与位置脱节）。扫描工具 `tools/sweep_settle_hold.py`（同一条目标时间线回放，含停顿结构与「停顿发生在目标快走时的比例」）。
- 追踪节奏（D-034）：`tools/track_rhythm.py` 把「停顿节奏」从轨迹里单独量出来——记录器只在位置变化时写样本，所以**≥50 ms 的时间空档 = 手真的停住**；停顿率（次/秒）与静止占比与采样率无关，可跨来源比。模拟侧必须先把等间隔 tick 流还原成「位置变了才算一次事件」（`event_stream`），否则等于拿两种记录方式比事件率。`--sim` 把真人轨迹降到 15 Hz、取整后当目标喂给后端做同条件对照；`--fix` 跑三个拟人化补丁（250 Hz 输出插值、停顿模型、两者叠加）。`replay_backend(pause_model=..., tick_hz=...)` 都是可选钩子，默认 `None`/`TICK_HZ` 保持原语义。**注意目标代理**：用真人游标当目标时它比真目标滞后，前馈必然过冲（关前馈反向 7.95%→1.80%），只可用相对量。
- 输出节拍与停—动节奏（D-035）：`MouseFollower._motion_loop` 的节拍由 `mouse_output_hz` 决定（默认 250 Hz ≈ 4 ms，120 = 旧行为）。**节拍 <7.5 ms 时必须 `winmm.timeBeginPeriod(1)`**，否则 Windows 的 wait 粒度 15.6 ms 会把 4 ms 凑成 16 ms（比 120 Hz 还慢）；节拍用绝对截止时间推进（`_pace`），因为目标提交的 `notify_all` 会提前唤醒 wait。停顿由 `tools/pause_schedule.py` 的 `PauseSchedule` 生成（泊松到达 + lognormal 时长），配置键 `mouse_pause_enabled / _rate_hz / _ms / _sigma / _max_err_px`，默认 0.4 次/秒 × 60 ms，**误差 >`_max_err_px`（25 px）时不触发**（追不上还停手＝放弃跟随）。冻结期间不推进、不写游标，恢复后由下一次 `set_target` 依当前位置重建路径。
- 网页端入口为 `启动网页端.cmd` → `tools/web_gui_server.py`；核心算法默认以 60 FPS 抓帧，实际处理速度取决于模型与环境。
- YOLO 的 CUDA Graph 测量（D-038）：`tools/bench_yolo_cudagraph.py` 三条路径对比——`predict`（主链路实况）/ `eager_forward`（自己 preprocess + `model.model(x)`）/ `graph_forward`（同前，forward 换成 CUDA Graph）。**NMS 必须在图外**（`non_max_suppression` 有数据相关形状）。四层口径分开报：端到端 / forward 墙钟 / forward 的 GPU 独占时间（CUDA event）/ CPU launch（不 sync 的提交耗时）——最后两个是关键，**eager 慢不慢取决于 launch 与 GPU 谁更长**：fp32 下 9.11 ≈ 10.55（完全重叠，图无从下手），fp16 下 13.34 > 5.64（CPU 成瓶颈，图省 7 ms）。另注意 `imgsz=768` 走 `rect=True` 是**最小矩形**填充（750×500 → 512×768），图绑定形状、换 arena 要重捕。
- fp16 精度验证（D-039）：`tools/compare_yolo_precision.py` 有四个子命令——`run`（生产的 `YoloMotionTracker` + 状态机整链回放，逐帧记框/选中/`ratios`/白色占比/目标点）、`compare`（框层 + 身份层 + 目标点，含 `DecoyConstellation` 重放与「同量级人工抖动」对照）、`survey` / `compare-survey`（在 `分类/photo1` 真实帧上只比检测框）。**两次运行必须分开进程**：`predict(half=True)` 会改模型内部状态。读图走 `np.fromfile + cv2.imdecode`（`cv2.imread` 读不了中文路径）。判据先定后看数：框数全同、身份一致、可用性一致、目标点 p90 ≤1 px 且 max ≤2 px。
- 鼠标调用链：`GlobalWebEngine._process_loop` 在 ACTIVE 且目标初始化后调用 `MouseFollower.update_position`。
- `MouseFollower.check_interrupt` 使用 `_interrupt_hotkey_down` 记录热键物理按下状态，避免识别线程与鼠标工作线程同时轮询时重复切换；暂停期间工作线程仍轮询热键，因此目标暂时丢失时也可恢复。
- 原实现每次坐标变化直接调用 `SetCursorPos` 与绝对 `mouse_event`，没有连续轨迹；本次仅替换输入执行方式，不改变上游识别输出。
- 新实现由 `HumanizedMotion` 保存位置和速度，以临界阻尼解析步进追踪最新目标；鼠标工作线程约以 120 Hz 执行，识别线程只提交坐标。
- `mouse_motion_backend=damped` 为默认与失败回退；`bezier` 在目标显著变化时重建多段三次贝塞尔样条路径并按梯形曲线非线性变速（D-014）；`abcurves` 仅在显式选择时加载，Planner 实例由鼠标工作线程独占并缓存复用。
- ABCurves 的网页“轨迹速度”同时作用于学习模型时间与追赶响应；“模型时间倍率”只调整学习轨迹纹理播放；“追赶增益”控制当前位置向最新目标的收敛速度。动态终点门限当前固定为 120 px/s（实验值，待实机标定）：目标明显移动时保持动态跟踪，模型位移按同向/反向自适应低通并做速度限幅（不超过 目标速度 × dt × 1.0 + 0.5 px）；目标约 1.1 个采样间隔未变化后进入阻尼终点校正。
- ABCurves 模式暂不接 Renderer；接近且目标基本停止后切换到现有阻尼校正保证精确落点。默认 4 像素/计数只是实验换算，硬件/系统标定与最佳值待实测。
- 随机性只影响中间弧线、贝塞尔控制点和响应速度的小幅变化，不影响最终目标坐标。
- 历史记录显示 Python 3.12 已安装依赖，并于 2026-11-10 验证 RTX 2060 6GB + CUDA 推理；当前服务已用 `.venv` 重启并在 `cuda:0` 加载识别模型，硬件细节待复核。
- 核心依赖仍见 `requirements.txt`；ABCurves 实验依赖单独锁定于 `requirements-abcurves.txt` 与 `.venv`，未升级全局核心环境。
- 全链路埋点（D-015）：`tools/motion_telemetry.py` 只读记录时间戳与坐标，不参与控制；会话 JSONL 每行一帧，含 `infer_ms` / `capture_to_result_ms` / `target_point` / `cursor_point` / 后端与参数快照，footer 汇总 p50/p95 并附对方标杆。停用开关 `motion_session_log_enabled`。
- 阻尼前馈（D-016）：`aim = target + v_target × lead_s × ramp(60→140 px/s)`，位移上限 `min(60 px, 距离×0.9)`；目标静止后速度估计以 0.06 s 常数衰减，终点仍吸附真实目标。目标速度由相邻两次提交的位移/时间做 EMA(0.5) 估计，经可选接口 `set_target_velocity` 传递（abcurves 不消费；bezier 自 D-018 起消费）。
- 贝塞尔跟随（D-018→D-020）：同一 `set_target_velocity` 接口 + 0.12 s 低通门控（只挡噪声，不改方向），前馈终点 `min(60px, 距离×0.9)` 封顶。**D-020 起**：目标在动时每 tick 连续重规划、不叠人味梯形，递送速度 `v = 目标速度 + 2.0 × 剩余弧长`（`PACE_SLEW_S=0.08` 一阶平滑，帧内保持速度、停更 0.15 s 才衰减），落点按“测量已过去多久”外推（上限 0.08 s，与 lead 解耦），单 tick 弧长硬上限 16 px；目标静止时仍走完整梯形曲线并精确落点。旧 D-018 的 `max(2×目标速度, 剩余/0.10 s)` 节奏已由 `CONTINUOUS_PACE=False` 保留为 A/B 分支。
- 贝塞尔贴脸死区（D-019）：误差 ≤ `mouse_bezier_settle_px`（默认 3.0）且目标速度 ≤45 px/s 时直接吸附，离开 `max(1.5×死区, 4 px)` 才重建；另有 1 px 目标噪声死区，避免整数坐标下的 1 px 级追打。
- 流畅度度量（D-020）：`tools/analyze_smoothness.py` 回放真实会话或 5 个合成场景，输出空转率、帧内脉动（21 Hz 冲停）、单 tick |Δv|、换向率、50 ms 方向稳定性，以及**对插值真值**的分速度段误差（用上一帧陈旧目标算误差会把预测罚成“更差”，已修正）。
- 目标点平滑（D-022）：`BezierMotion.TARGET_SMOOTH_S`（网页“目标点平滑”，`mouse_target_smooth_ms`，0–120 ms，默认 40）对检测点做 α-β 滤波（`alpha=1-exp(-dt/τ)`、`beta=alpha²/(2-alpha)`，dt 走真实时间轴）：匀速目标零稳态滞后，曲线上会有 τ 量级的切弯误差。只在**收到新测量**时更新；同一测量值持续 0.15 s 视为静止并收敛（避免永久偏差）；新息 >150 px（重锁/瞬移）直接重置；前馈速度改用平滑位置差分；死区吸附前要求平滑器已收敛（`SETTLE_CONVERGE_PX=0.5`）。**定位是旋钮，不是修复**：40 ms ≈ 抖动 −6%、误差 +0.4 px；80 ms ≈ 抖动 −25%、`circle` 误差 13.4→42 px。
- 时间/速度单位（D-021）：`BezierMotion` 内部速度一律是**真实 px/s**，弧长增量一律按**真实 dt** 计算；`speed_scale`（网页“轨迹速度”）只缩放路径播放时钟与人味曲线，**不再参与**“目标 staleness / 外推量 / pace 物理速度”。目标 staleness 用独立的真实时间轴 `_real_s`。原因：1.8× 下按运动时钟算 staleness，会把真实 51 ms 判成 92 ms 并让外推提前失效。
- 与成品程序对照（D-021）：`tools/compare_with_reference.py` 读对方 JSON schema 5（`frames[*].shape_track` + `input_control.last_follow.screen_point`）与我方 JSONL schema 4，按逐识别帧的插值真值比误差；对方存在恒定瞄准偏移（约 dx+3.9/dy+114.2 px）时自动扣掉中位偏移再比；`--replay` 可把我们的后端喂到对方的真实轨迹上，`--replay-fps` 模拟我方识别帧率，用于分离“帧率差异”与“算法差异”。
- 停更外推（D-016）：`mouse_target_coast_ms`（默认 80 ms）内按速度续推，位移上限 24 px、`exp(-age/0.06)` 衰减；仅在轨迹线程内生效，F7/总开关/结束取消在更早分支返回。
- 误差分段增益（D-016）：>32 px 全速、8–32 px 线性、<8 px 0.55；离线对照显示无收益且略差，**默认关闭**，保留 `mouse_error_tier_enabled` 便于实机复测。
- 推理路径（D-040）：默认 `YoloShapeDetector.detect` 走 ultralytics `predict`（fp32）。`LIE_YOLO_GRAPH=1` 时切到组合路径——自己 letterbox + `to_tensor`，`forward` 用 CUDA Graph replay（只包 forward，NMS 在图外），再 `non_max_suppression` + `scale_boxes`；开关只有 fp32 / fp16+Graph 两态，`LIE_YOLO_HALF=1` 会自动升级成组合。图按 `(H,W,dtype)` 绑定（rect=True 下 512×768 / 544×768），换 arena 自动重捕；构图/replay 异常时本帧 eager 出框、下一帧重建 fp32 回 `predict`。整帧 32.2 → 23.6 ms（离线）。
- 识别耗时构成（D-024/D-025）：单帧跟踪在 751×501 石盘 ROI 上（空闲 GPU、含真 YOLO、14 个候选）为 22.0 ms —— `guard` 1.2、`pre` 2.2、`yolo` 12.9、`reg` 6.6（全分辨率相位配准：dft+idft+mul/divSpectrums+`GaussianBlur`(σ3)）、`assoc` 0.5。**实机同条件为 50.3 ms**：yolo 22.9、reg 13.8、assoc 8.7、pre 2.8、guard 2.1 —— 差值 28 ms 全部是争用与调度，即单帧 56% 不是算法在算。`assoc` 实机那 8.7 ms 是**等待**（p50 5.7 对空载 0.49，19% 的帧 >15 ms 且每 5 帧一次）：`reg` 末尾释放 GIL 的 cv2 调用之后，线程重拿 GIL 的时间被记进了 assoc，因此 `stage_ms` 同时记录 `cpu`（本线程 CPU，取 `QueryThreadCycleTime` 的 TSC 周期；`time.thread_time` 在本机粒度 15.6 ms 不可用）、`wait = total - cpu`、`assoc_cpu`。已排除的三个怀疑：Python 循环 GC、预览 JPEG 编码（4.07 ms/帧）、采集锁 20 fps（`target_fps=60`）。模型层：imgsz 768 是训练分辨率，降到 640 会丢 3/11 个候选。~~FP16 省 12%（`LIE_YOLO_HALF=1`，默认关）~~ → **D-038 实测订正：fp16 单独开是负优化（慢 2.9 ms），只有 `LIE_YOLO_GRAPH=1` 的「fp16+Graph」组合才省**（D-040）。

- 双机模式（D-055）：帧源为通用共享内存画面输出（`LocalKVM_Frame_v1`，供外部本地进程只读订阅），头部 64 字节（magic `LKVM` / version / header_size / width / height / channels / stride / seq / slot / slot_size / flags / data_offset / timestamp），`flags.bit0` = 双缓冲、`bit1` = 写入期 seq 为奇数；**防撕裂判据是「读前读后 seq 相同」**，连续失败达上限就丢帧并计 `tear_drops`。裸帧布局没有任何校验能力，`tear_guard` 如实报 `none`。接管通道是通用外部接管通道（TCP NDJSON，`TCP_NODELAY=1`；支持外部进程请求暂停挂机并转发相对控鼠/按键指令至硬件 HID），`ttl_ms` 默认 2000、心跳 500 ms；`end` 幂等、按住时先补 `up`、`atexit` 兜底。视觉侧远端光标只能靠看：局部 ROI 模板匹配 → 全局模板（0.85）→ `move_rel(24,18)` 微动帧差；**帧差会出现「旧位置消失 + 新位置出现」两团，必须沿位移方向取新团**（取总质心会偏半个位移）。

## 后续路线（执行细节见 HANDOFF.md）
1. **阶段 0—安全场景实机测试**：用户已确认 `滑鼠001 (1).html` 第一档为安全测试场景；以 1.0 倍速度分别测试 damped / bezier / abcurves，并优先验证 F7、总开关、结束取消和用户接管。
2. **阶段 1—统一回归**：扩展固定目标序列、固定随机种子和对比报告，覆盖终点误差、跟踪误差、响应延迟、过冲、修正和取消安全；当前离线测试已覆盖基础安全回归。
3. **阶段 2—调优与参数标定**：优先调稳 damped 回退方案；另行实测 ABCurves 像素/计数换算、终点切换阈值、贝塞尔时长和变向阈值。
4. **阶段 3—实验模式评审**：三种拟人模式在同条件下对比，不比较单次演示；评审安全、精度、延迟、识别 FPS、自然度和维护成本。
5. **阶段 4—可选 Renderer**：仅在 Planner 证明价值后研究真实 256 ms 报告采集和 1 kHz 相对输出；不伪造硬件样本。
6. **阶段 5—收尾**：确定默认策略、依赖检查、异常回退、许可与交接文档。

### 并行的效率优化计划（参考文档，不改变上述顺序）
- 依据：`PLAN_跟随效率优化.md`（详细阶段内容、验收标准与疑点见该文件）。
- 对方标杆（同一会话记录解析，RTX 2060 + DirectML）：链路约 35 fps、推理 mean 24.6 ms、端到端采集→结果 p50 36.6 ms；跟随误差总体 mean 5.5 px / p50 2.8 px / 93.4% ≤8 px，0–300 px/s 段 p50 ≈3 px，>300 px/s 段仅 46.2% ≤8 px。
- 我方现状对比：推理（CUDA 历史实测 12.3 ms/帧）已快于对方，差距主要在**数据基础设施、速度前馈、量化验收**三项。
- 与阶段 0–5 的关系：不替代、不提前。阶段 0 实机测试与 D-006 评审顺序不变；其中 A/B/E（埋点、延迟拆解、回放 harness）可作为阶段 1 的量化基础设施先行落地。
- 现有可复用基础：`tools/record_status.py` 可按间隔采样 `/api/status` 写 JSONL（已产出 `outputs/stage0_damped_status.jsonl`，属粗粒度状态采样，**不含逐帧链路埋点**）。
- 约束沿用红线：不得伪造硬件样本或测试输出；对方记录中恒定约 113 px 的 Y 偏移疑似刻意悬停（待向对方确认），不作为我方验收依据。

### 路线约束
- 三种拟人轨迹模式均已接入，但默认仍是 `damped`；任何实验模式不得自动替换默认方案。
- ABCurves 使用官方 v2.0.0 固定提交的最小 Continuous Planner 运行时，不接 Renderer；缺少实验环境时回退 damped。
- 拟人程度不能优先于 F7、游戏结束取消、跟随精度和识别性能。
- 真实第一档安全场景、各模式量化阈值与最终默认后端：待实测/待确认。
- 量化基础设施（阶段 A/B/E）已落地；阶段 C/D 的收益目前**只在阻尼后端、且只在离线仿真中**得到证明（−39%~−44%，小目标素材持平），不得据此宣称实机已验收。
- 前馈提前量必须按本机实测 capture→result p50 校准，不得直接沿用离线值或对方数值。

## 内置环形缓存录像约定（D-067）

- **只服务双机模式**：录像帧直接引用 `LocalKVM_Frame_v1` 共享内存读取端返回的独立拷贝（`shared_frame_source.py` 的 `_pump()` 每次 `.copy()`）。
  本机 `ThreadedWindowCapture` 是双缓冲复用数组，**不得**把那里的 `latest_frame` 直接塞进环形缓存（会帧别名）；单机模式已明确不在支持范围。
- **缓存窗口 19.0 秒**（所有者指定）：1366×768×3 ≈ 3.0 MB/帧，19s@30fps ≈ 1.7 GB；`max_memory_mb=4096` 只作兜底，不得调高到把识别线程挤爆。
  不做 `max_frames` 上限（时间窗 + 内存上限已足够）。
- **收尾必须非阻塞**：`schedule_save()` 只记 `now + post_roll_s(0.45)`，由主循环 `poll_flush()` 到期冻结快照并投递；**禁止**在游戏结束分支里 `sleep`。
- **写盘只允许一个后台线程**（`queue(maxsize=3)`）：真实 MP4 编码耗时随缓存帧数线性增长，主循环与控鼠线程不得被它拖慢。
- **退出必须结算**：`/api/shutdown` 走 `force_flush()` → `close(wait_timeout=3.0)` → `os._exit(0)`；直接 `os._exit` 会丢掉最后一局。
- **配置键**（`web_settings.json`，全部向后兼容）：`replay_record_enabled` / `replay_record_mode`(`builtin|hotkey`) /
  `replay_buffer_seconds`(19.0) / `replay_post_roll_s`(0.45) / `replay_max_keep`(20) / `replay_hotkey`。
