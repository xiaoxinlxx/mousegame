# STATUS.md — 项目状态

最后更新：2026-12-16

## 已完成
### 本次：One-Euro 目标平滑 + in_hold 滞回死区 + 视觉光标离群跳变门控（D-069，2026-12-16）

- **实测问题复现与根因定位（`session_20261216_211326_1`、`session_20261215_203221_2`、`session_20261215_200721_1`）**：
  1. **`in_hold` 高频锯齿抽搐**：`submit_target()` 缺少低速自适应预平滑，且 `_motion_step()` 在 `_in_hold` 期间仅将 `kp` 乘 `0.82`、无脉冲滞回死区（`settle_px` 支路受 `t_spd < 18.0` 限制，微抖即失效且 `human_aim_drift` 在静止期继续拉偏），导致静止与单轴匀速段跟随目标抖动产生高频反向微步。
  2. **`(26, 74)` 700px 级假瞬移拉偏**：光标在目标上静止/被遮挡后，视觉全图定位超时（`cursor_age_ms = 498~530 ms`）且 `_consec_locate_fail >= 3` 无条件触发 `_home_cursor_to_center()` 甩向左上角，同时 `_vision_step()` 对回传 `obs=(26, 74)` 无离群门控，触发 `drift_mag > 120 -> gain_c=0.75` 直接单帧把 `est_cursor` 拉偏 `534~535 px`；实测日志中 `(26, 74)` 均以 `age > 498 ms` 连续上报 2 次才恢复。
- **核心改动（`tools/remote_override.py`、`tools/input_controller.py`、`tools/web_gui_server.py`、`tools/bench_visual_servo.py`）**：
  1. **One-Euro 目标速度自适应滤波（`_OneEuroAxis` + `submit_target`）**：`min_cutoff=1.6, beta=0.18, d_cutoff=1.2`（`>45px` 大跳/首帧/超时立即重置），静止压制 2~5 px 检测抖动、高速零滞后；原始输入保留用于 D-065 `_target_noise_px` 与日志 `target_point`。
  2. **`in_hold` 滞回死区**：2D 进入 `<= 3.5 px` 冻结脉冲（0 `move_rel`），单拍毛刺抗扰、连续 `3` 拍 `> 5.0 px` 或高速逃逸解锁、追回 `< 2.0 px` 重锁；静止期渐减 `human_aim_drift` 避免拉出死区；低加速度（`<=220 px/s²`）与低速（`<=22 px/s`）单轴支持独立冻结；`in_hold` 期间移除旧 `settle_px` 对 `< 2.0 px` 重锁的提前截断。
  3. **视觉离群跳变门控与石盘区归位保护（`apply_vision_observation` + `_vision_step`）**：单帧跳变 `> 150 px`（或 `age > 350 ms` 且 `> 60 px`）禁止直接覆写 `cursor`/`_est_pos`；超时/左上角（`<120,<120`）/外边缘（`<40px`）/出石盘框（外扩 `60px`）可疑观测需连续 `3` 帧位置一致（`<= 45 px`）方重锚，常规内区大跳需连续 `2` 帧一致方重锚；`_est_pos` 在石盘有效区或目标 `45 px` 内时连续定位失败严禁触发 `_home_cursor_to_center()`。
- **验证结果**：
  - **定向单测**（`tests/test_remote_override.py` + `tests/test_bench_visual_servo.py`，含新增 4 项单测与真实日志离线回放验证）：**64/64 OK（61.241s）**。
  - **纯伺服基准**（`tools/bench_visual_servo.py --no-human --latency-ms 100`）：全 7 项基准均满足验收红线——`step overshoot=0.0% / settle=445.0ms`、`ramp RMSE=4.11px / Lag=+17.6ms`、`sinusoid RMSE=14.95px / p90=29.65px / Lag=+17.7ms`、`circle RMSE=4.87px / p90=7.25px / Lag=+3.6ms / rad=+4.27px`、`random RMSE=17.40px / p90=22.90px / Lag=+15.1ms`、`gain_mismatch p1=[0.27,0.9]s / p2=[0.2,0.3]s / Drift95=4.36px`、`latency_mismatch radial=+5.36px / Drift95=2.27px / Rev=0.00%`；拟人模式（`--latency-ms 100`）动态均值 `Rev% <= 1.47%`、`circle/ramp/latency_mismatch <=30px 100%`。
  - **实测异常日志离线闭环回放 A/B**：
    - `session_20261216_211326_1`：倒计时 `in_hold` X 反向 **`7 → 0`**（步长 `0.287 → 0.104 px`），全程 `in_hold` 反向 **`66 → 42`**（步长 `2.65 → 1.63 px`），`(26, 74)` 拉偏 **`536.8 → 0.0 px`**（`drops=2`），`<=30px 99.4% → 99.7%`。
    - `session_20261215_203221_2`：倒计时 `in_hold` X 反向 **`3 → 0`**（步长 `0.182 → 0.011 px`），全程 `in_hold` 反向 **`40 → 26`**（步长 `3.31 → 2.06 px`），`(26, 74)` 拉偏 **`537.3 → 0.0 px`**（`drops=2`）。
    - `session_20261215_200721_1`：全程 `in_hold` X 反向 **`43 → 29`**（步长 `2.41 → 2.24 px`），反转率 `3.59% → 3.32%`。
  - **全量回归**（沙箱外允许访问 `Ultralytics\settings.json`）：`.venv\Scripts\python.exe -m unittest discover -s tests` → **Ran 416 / OK（65.899s）**。
- **待确认**：真实双机硬件实测开局后，在遮挡场景及长时间 `in_hold` 下确认新固件平滑手感与无左上角甩飞（真机实测待确认）。

### 上轮：LocalKVM_Frame_v1 生产端重启后自动重连与 seq/PID 回退自愈（D-068，2026-12-15）

- **根因定位（`tracker/shared_frame_source.py`）**：
  1. 原 `LocalKVMSharedFrameSource._open()` 未拒绝 `writer_pid == 0` 或刚创建的 LKVM 全零缓冲（`>= HEADER_SIZE_V1 + 2 * LKVM_MIN_SLOT_SIZE`），重开窗口期容易静默降级为 `"bare"`（`seq_policy="none"`）导致彻底丢失 LKVM 头部与 `writer_pid` 校验；同时旧 `_drop_handle()` 未清空 `latest_frame` 且 `_pump()`/`_open()`/`wait_new_frame()` 缺少统一锁与跨重启的 `last_pid` / `last_seq` 状态追踪。
  2. `LocalKVMSharedFrameSource.frame_id` 直接透传原始 `seq`，生产者重启把 `seq` 归零重建后若未同步重置 `last_seq` 并单调推进 `frame_id`，极易与消费者持有的 `last_frame_id` 碰撞或卡死。
- **核心修复（`tracker/shared_frame_source.py`：`SharedFrameReader` + `LocalKVMSharedFrameSource`，说明：仓库中对应类即此二者，无单独 `LocalKVMShmClient` 类）**：
  1. **退出释放句柄 + 0.5 s 轮询重连 + 防裸帧降级**：检测到 `writer_pid == 0` 或头部失效时立即 `_drop_handle(clear_latest=True)` 释放句柄、置 `waiting_reconnect=True`（`capture_mode="LocalKVM-SHM[等待重连]"`），每 `0.5 s`（`reopen_interval_s`）重试 `_open()`；`_open()` 识别 `_seen_lkvm_v1`、全零 LKVM 双缓冲与 `writer_pid == 0` 并主动拒绝关闭临时句柄，直到 `writer_pid != 0` 且有效宽高（`64..MAX_FRAME_DIM`）与帧数据就绪才自动恢复出图。
  2. **PID 切换与 `seq < last_seq` 自动重置**：`SharedFrameReader` 与 `LocalKVMSharedFrameSource` 均追踪 `last_pid` / `last_seq`（及 `restarts` / `restart_count` / `reconnect_count`），当 `writer_pid` 变更或 `0 < seq < last_seq` 时自动将 `last_seq` 重置为 `0` 并更新 `last_pid`；`LocalKVMSharedFrameSource.frame_id` 改为跨重启严格单调自增（同 `seq` 不推进），配合 `RLock` 锁保护确保多消费者（`web_gui_server` + `RemoteVisionLoop`）无缝衔接恢复状态机检测，无需重启 `mousegame`。
- **单测与全量回归（`tests/test_shared_frame_source.py`）**：
  - 新增 `ProducerRestartReconnectTests`（4 项：退出释放句柄+0.5s重连+全零/`pid=0`/占位头过渡恢复、不经过 `pid=0` 的原地换 PID 与 `seq` 复位、`SharedFrameReader`/`LocalKVMSharedFrameSource` 同 PID `seq < last_seq` 回退重置、双消费者跨重启一致性）；
  - 定向单测：`.venv\Scripts\python.exe -m unittest tests/test_shared_frame_source.py -v` → **26/26 OK（0.063s）**；
  - 全量单测（沙箱外允许访问用户目录 `Ultralytics\settings.json`）：`.venv\Scripts\python.exe -m unittest discover -s tests` → **412/412 OK（44.412s）**。
- **待确认**：真实双机环境下关闭并重启 `maple` 后，确认 `mousegame` 网页端与视觉状态机无需重启即可自动恢复出图（真机实测验证待确认）。

### 上轮：内置环形缓存录像（环缓冲直录 MP4，19s 窗 + 非阻塞延迟收尾 + 退出强制结算，D-067，2026-12-11）

- **新模块** `tools/ring_buffer_recorder.py`：`deque + RLock` 环形缓存，**19.0s 时间窗**（所有者指定，非 40s）与 `max_memory_mb=4096` 双淘汰；`schedule_save/poll_flush` **非阻塞** 0.45s 延迟收尾；后台单写盘线程（`queue(maxsize=3)`，daemon）；编码 FPS 按真实时间跨度 `(n-1)/span` 钳 `[10,120]`；`cleanup_old_recordings` 保留最近 20；`status()` 暴露缓存帧数/时长/内存/上次落盘。
- **接线**（`tools/web_gui_server.py`）：`push_frame + poll_flush` 在主循环新帧处（L1032-1033）；`just_exited_active` 时按 `replay_record_mode` 分发（`builtin` → `schedule_save`；`hotkey` → 原 `simulate_hotkey`，L1291-1305）；`/api/status` 合并 `ring_recorder.status()`（L1551-1552）；网页「小游戏结束后自动录像」新增录像方式下拉 + 缓存时长 + 最大保留数（L2017-2032、L2358-2363、L2392-2396）。
- **退出不丢最后一局**：新增 `FrameRingBufferRecorder.force_flush()`，`/api/shutdown` 的 `_delayed_exit` 先 `force_flush()` 再 `close(wait_timeout=3.0)` 才 `os._exit(0)`。
- **验证**：`tests/test_ring_buffer_recorder.py` **6/6 OK**（含真实 MP4 写盘 + `VideoCapture` 读回 44 帧 @30fps；新增 force_flush 用例 10 帧 @30fps）。
- **已知限制（按所有者决定不复用单机）**：本机 `ThreadedWindowCapture` 用双缓冲复用数组（`window_capture.py:591-599`），录像器存引用会**帧别名**；**双机 SHM 模式每次 `.copy()`，无此问题**，后续运行场景全部为双机。
- **环境修复（2026-12-11，本轮）**：`mousegame\.venv` **已重建**（`python -m venv --system-site-packages`，3.12.10；旧 venv 整体移到仓库外 `C:\Users\admin\Desktop\mousegame_venv_broken_20261211` 可回滚）。根因是旧 venv 里 `os.open(...,0o600)` 在 TEMP 返回 EACCES / 卡住，导致 `tempfile.mkdtemp()` 挂死。重建后 `mkdtemp` 恢复正常，torch 2.14.1 / cv2 4.14.0 / ultralytics 8.4.184 / mss 10.2.0 均由 base site-packages 继承、无需联网装包；`unittest discover -s tests` → **Ran 408 / OK（41.9s）**，`tests.test_ring_buffer_recorder` 6/6、`test_shared_frame_source + test_remote_override` 73/73 均为原生通过（不再需要外部解释器代跑）。
- **环境阻塞（非本次改动）**：`mousegame\.venv` 的 `tempfile` 在本机 `os.open(...,0o600)` 报 EACCES/卡住，`unittest discover` 在该 venv 里跑不起来；以上 6 项是借用另一个可用解释器（`maple` 的 venv）跑的。

### 上轮：双机连续跟靶三项拟人化增强 + 连续跟随签名评测 + 默认视觉权重切至 v3（D-066，2026-12-11）
- **三项拟人化增强（`tools/remote_override.py`，全部受 `human_pursuit_enabled` 控制，零改动 D-065 主干）**：
  1. **安全区轻量微停顿**：`core_dist ≤ 24 px`、非急折返、非远距赶路且 `t_spd ≤ 280 px/s` 时按泊松速率（`0.40 Hz / 40~80 ms`，冷却 `0.95~1.80 s`）触发短停顿并维护 `_est_history` 保 Smith 同步；一旦 `core_dist > 28 px`、急折返或目标高速逃逸立即打断恢复追靶。
  2. **远距赶路（`dist > 70 px`）钟形起步缓冲与单次受控小过冲**：余弦 S 曲线 `95 ms` 起步速度/增益斜坡（`0.22× → 1.00×`），避免阶跃第一帧顶满 `max_speed_px_s`；高速逼近（`peak_spd ≥ 260 px/s`）进圈（`≤22 px`）后允许 1 次 `~6.5 px`（上限 `12 px`，冷却 `0.65 s`）受控小过冲再柔和回拉收敛。
  3. **输出层速度耦合生理微抖**：`4.4 Hz` 连续平滑相位 + 慢变包络与斜向角叠加在最终微步输出（`ratio=0.022`，不回写 `_est_vel`），低速（`≤95 px/s`）、进 `_in_hold` 或靠近 `settle_px` 严格归零。
- **配置与默认权重同步**：
  - `web_settings.json`、`tools/input_controller.py`、`tools/web_gui_server.py` 与 `tools/bench_visual_servo.py` 同步新增 7 个 `remote_human_*` 配置项（缺失时兼容回退 `mouse_pause_*`）；
  - 默认视觉权重切换至 v3（`models/lie_yolo11n_temporal_v3.pt`）：更新 `启动网页端.cmd`、`tracker/temporal_yolo_tracker.py`（`DEFAULT_TEMPORAL_WEIGHTS`）与 `tools/local_model.py`（保留磁盘上 `lie_yolo11n_temporal.pt` / `v2` 备份与缺省回退）。
- **连续跟随签名评测与对比（`tools/bench_visual_servo.py` 接入 `tools/human_profile.py::follow_signature()`）**：
  - **纯伺服 `--no-human`（`L=100ms`）**：7 项基准与 D-065 **逐位零回退**（`step 54.87 / 0.0%`、`ramp 3.09 / +13.4ms`、`sinusoid 11.33 / +10.1ms`、`circle 4.00 / +1.5ms`、`random 16.79 / +9.8ms`、`gain_mismatch Drift95=3.48`、`latency_mismatch Drift95=2.50`）；
  - **拟人模式（默认 `L=100ms`）**：`step overshoot=3.4% / settle=455.5ms`；动态场景 `≤30px` 命中率 `ramp 100.0% / sinusoid 96.5% / circle 100.0% / random 92.7% / gain_mismatch 95.1% / latency_mismatch 100.0%`、`Rev% 0.00%~1.45%`；22s 实机轨迹回放（`081033_1`）`≤30px=99.8%`、`Rev%=1.77%`（低于纯伺服 `1.90%`）、触发 `6` 次安全区微停顿、`gap50/90/99=10.0/12.0/31.0ms`、`pause=0.72/s (52.0ms, 5.1%)`、`jit=0.28px`。
- **单测与全量回归**：新增 4 项专项单测（微停顿门控/打断、远距钟形起步与受控小过冲、速度耦合微抖低速/滞回带归零、连续跟随签名与 `--no-human` 对比），`test_remote_override + test_bench_visual_servo + test_temporal_yolo_tracker` **67/67 全绿**，全量 `python -m unittest discover -s tests` → **402/402 全绿（43.7s）**。
- **待确认**：重启 `启动网页端.cmd`（现已自动加载 v3 权重）在真实双机硬件上体验新拟人手感。

### 上轮：根治双机实机高频抖动（抗 UVC 抖动 RLS 增益 + 在线目标噪声自适应滤波与二阶加速度门控，D-065，2026-12-10）
- **根因定位（对比 4 局新实机日志 V3 `224435/224504`、V2 `224706/224735` 与平滑基准 D-060 `140431/140512` 稳态段）**：证实 V3 与 V2 同现抖动均来自 **D-063 控制环的两处实机退化，而非模型本身**（事实上 V3 实机 `conf 0.81/0.81, max 66~73px` 较 V2 第 2 局 `conf 0.61, max 226.6px` 更稳）：
  1. **RLS 增益抽风**：D-063 短窗口（`dt≥48ms, |dc|≥8, r_eff=3.5`）且无符号连错计数在 60 fps UVC `±12~16 ms` 帧到达抖动下触发每局 **`235~279` 次增益跳变**，`gain` 在 **`[0.56, 1.52]`** 剧烈震荡（单跳高达 `0.51~0.68`），同步触发在途重投影瞬移 `_est_pos`，`drf95` 由 `4.3` 恶化至 `7.2~10.1 px`（对比 D-060 `gx=[1.02,1.14]`、仅 18 次更新、单跳 `≤0.021`）。
  2. **二阶加速度前馈与高带宽放大实机 YOLO 框抖动**：`target_smooth_s=22 ms` 在 36 FPS 下 `α=1-θ²=0.92` 几乎透传全部框抖动，叠加 `raw_ax=(new_vx-vx)/dt` 二阶微分注入高频速度噪声，导致即便是干净局 `224706`（`tp_jit=1.96 px`），光标方向反向率仍由 D-060 的 **`4.5%` 飙升至 `16.4%`（3.6×）**。
- **核心修复（`tools/remote_override.py` + `tools/web_gui_server.py` + `tests/test_bench_visual_servo.py`）**：
  1. **抗 UVC 抖动分轴 RLS**：稳态配对窗加长至 `dt≥145 ms, |dc|≥12`（单调比 `≥0.88`、冷却 `105 ms`、稳态步幅 `[0.92, 1.08]`）；引入速度相关 UVC 时序噪声方差 `sigma_px = 3.5 + 0.018*v_obs`；`confirmed_jump` 升级为**带符号连续同向 + 像素残差 `≥6px` + Smith 漂移同向一致性门控**（零均值 UVC 抖动免疫，真增益阶跃仍 `<0.55 s` 极速收敛）；在线延迟估计在增益大跳变后保护 `0.20 s` 且单步 `≤12 ms`。
  2. **在线目标噪声自适应滤波与二阶加速度门控**：`submit_target` 用二阶差分 `d2_px = 0.5*|Δv_raw|*dt` 估计 `_target_noise_px` 并生成 `noise_blend ∈ [0, 1]`——干净轨迹（`≈0`）零退化保留满带宽与二阶曲率补偿；实机 YOLO 框抖动（`→1`）自动按 `(1-noise_blend)²` 归零二阶加速度项，平滑加厚滤波/手腕惯性（`tau +32ms, vel_tau +22ms`）并温和回调前馈/增益（`lead ×0.72, kp ×0.88`）。
  3. **遥测补齐**：`status()` 与 `session_*.jsonl` 的 `motion_params` 新增 `est_latency_ms` 与 `target_noise_px`。
- **同条件 A/B 与全量验证**：
  - **5 局真实日志带 `±12 ms` UVC 抖动回放（D-063 → D-065）**：`V3/224435` `eJit 4.90→2.34 px (-52%)`、`eRev 11.5%→1.9%`、`cRev 9.0%→2.0%`、`max 78.0→63.3 px`、`gx [0.68,1.38]→[0.95,1.03]`；`V2/224706` `eJit 4.54→2.18 px (-52%)`、`eRev 11.0%→1.5%`、`cRev 7.3%→0.9%`、`max 55.9→39.9 px`、`gx [0.70,1.17]→[0.95,1.03]`；极端 27 组压测（最高 `±24 ms` UVC 抖动 + `1.2 px` 模板噪声）全程零增益暴跳（`gx ∈ [0.87, 1.08]`、`cRev 0.1%~1.6%`）。
  - **7 项纯伺服基准（`L=100ms, --no-human`）全部达标且多项更优**：`step overshoot=0.0%`、`ramp 3.09px / +13.4ms`、`sinusoid 11.33px / p90=19.58 / +10.1ms`、`circle 4.00px / +1.5ms`、`random 16.79px / p90=18.60 / +9.8ms`、`gain_mismatch p1=[0.27,0.53]s / p2=[0.33,0.20]s / Drift95=3.48px`、`latency_mismatch radial=+6.02px / Drift95=2.50px / Rev=0.00%`。
  - **全量回归**：`python -m unittest discover -s tests` → **398/398 全绿（32.3s，含新增 D-065 UVC/噪声回归单测）**。
  - **实机复测验收（2026-12-11，V3 `lie_yolo11n_temporal_v3.pt` 连续 3 局，已应用户要求特例入库 `outputs/sessions/session_20261211_081*.jsonl`）**：
    - 第 1 局（`081033_1`）：`conf=0.87`、`err50/90/max=13.9/26.0/40.6 px`（`≤30px 96.6%` / `≤50px 100.0%`）、**`cur_rev=0.6%`**、`drf50/95=1.2/3.5 px`、`gx=[0.96,1.06]`、`gy=[0.94,1.01]`、`est_latency_ms→113.0`、`target_noise_px p50=2.85`；
    - 第 2 局（`081103_2`）：`conf=0.84`、`err50/90/max=14.6/28.5/53.6 px`（`≤30px 91.7%` / `≤50px 99.7%`）、**`cur_rev=1.6%`**、`drf50/95=1.1/3.5 px`、`gx=[0.94,1.03]`、`gy=[0.95,1.05]`、`est_latency_ms→114.5`；
    - 第 3 局（`081147_3`）：`conf=0.88`、`err50/90/max=13.9/27.1/42.4 px`（`≤30px 93.3%` / `≤50px 100.0%`）、**`cur_rev=0.8%`**、`drf50/95=1.1/3.7 px`、`gx=[0.89,1.04]`、`gy=[0.94,1.04]`、`est_latency_ms→120.0`。
    - 对比 D-063 实机 `cur_rev 16.4%~17.9%` 与 `gx [0.56,1.52]` 实现全面根治，各项稳态指标均已优于 D-060。
- **待确认**：是否将表现稳定的 `models/lie_yolo11n_temporal_v3.pt` 设为默认主力权重（替换 `models/lie_yolo11n_temporal.pt`）。

### 上轮：移除 `abcurves` / `damped` 模式 + 3,000 张 HTML 合成合流训练 v3 候选模型 + HTML 自动化靶场评测（D-064，2026-12-10）
- **移除 `abcurves` 与 `damped` 本地模式**：删除 `ABCurvesMotion`、`HumanizedMotion`、`third_party/ABCurves`、`requirements-abcurves.txt` 及相关 Web UI 控件与配置键；`tools/input_controller.py` / `tools/motion_backends.py` / `tools/web_gui_server.py` / `tools/compare_motion_modes.py` 精简为仅保留 `bezier` 拟人后端（关闭拟人仍走即时跟随，双机远程模式完全不受影响）。
- **HTML 合成样本采集与 v3 合流数据集**：修正 `tools/harvest_html_sim_dataset.py` 水波纹实际 `dt` 对齐与 `TemporalAssembler` 复用，从 `滑鼠001 (1).html` 续采补齐至 3,000 张（覆盖全部 70 种官方图形 × 5 挡位，挡位分布 `L1:296 / L2:273 / L3:599 / L4:934 / L5:898`，`skip_reg=0`），与 `#0~#64` 真实视频 + `photo1` 合流为 `train/temporal_dataset_v3`（**`train=5,858 / val=1,077`**，严格排除 `#65~#73` 9 段盲测视频与 `cycle_00065.avi`）。
- **v3 候选模型训练（从头训练 45 轮，不覆盖现役 v2）**：以 `weights/yolo11n.pt` 为起点（`hsv_h=0.0, hsv_s=0.0, cos_lr=True`）在 RTX 2060 训得 `models/lie_yolo11n_temporal_v3.pt`（5.49 MB），1,077 张混合验证集达成 **`P=98.7% / R=99.4% / mAP50=0.994 / mAP50-95=0.857`**。
- **10 段完全未见真实视频盲测（`#65~#73` + `cycle_00065.avi`，`outputs/temporal_v3_blind_bench.json`）**：
  - `legacy`：`TRACK=92.34%`、`jitter=3.46 px`、`26.61 ms (37.6 FPS)`；
  - `v2`（现役）：`TRACK=99.35%`、**`jitter=1.50 px`**、`13.39 ms (74.7 FPS)`；
  - `v3`（候选）：**`TRACK=99.36%`**（难点 `21.52` 由 `95.9% → 96.8%`、`14.02` 由 `99.5% → 100.0%`）、`jitter=2.03 px`、`13.44 ms (74.4 FPS)`。
- **新建 HTML 1~5 挡位自动化靶场（`tools/eval_html_sim_range.py` + `tests/test_eval_html_sim_range.py`，85 局：全 70 图形 + 15 局纯水波纹零目标，`outputs/html_sim_range_v2_vs_v3.json`）**：
  - `v2` OVERALL：`TRACK=96.07%`、`hit@25=86.93%`、`hit@15=75.14%`、`err mean/p50/p90=9.74/5.60/24.15 px`、`FP=38.79%`；
  - `v3` OVERALL：**`TRACK=99.93%`**、**`hit@25=99.57%`**（`+12.64 pp`）、**`hit@15=97.29%`**（`+22.15 pp`）、**`err mean/p50/p90=3.41/2.12/7.47 px`**（误差降 ~65%）、`FP=38.18%`；其中 3 档水波纹 `hit@15` 由 `58.57% → 98.93%`，5 档达成 `TRACK=100% / hit@15=100% / err_p50=1.35 px`。
- **全量回归**：`python -m unittest discover -s tests` → **397/397 全绿（33.6s，零失败、零跳过）**。
- **待确认**：由用户结合「真实盲测抖动 `1.50 vs 2.03 px`」与「70 图形 1~5 挡位命中率 `75.1% vs 97.3%`」权衡，决定是否将 `models/lie_yolo11n_temporal_v3.pt` 替换为默认 `models/lie_yolo11n_temporal.pt`。

### 上轮：视觉伺服延迟补偿、分轴 RLS 增益自适应与有界在线延迟估计优化（D-063，2026-12-10）
- **改动文件**：`tools/remote_override.py`（核心控制律与外环估计器），同步默认参数至 `web_settings.json`、`tools/input_controller.py`、`tools/web_gui_server.py`；扩展 `tests/test_bench_visual_servo.py`（4→7 项，锁定全部验收红线）。
- **核心改进（tracking-only）**：
  1. **2-DOF 延迟补偿**：`submit_target` 升级为临界阻尼 α-β 滤波（双实极点零谐振）+ 低通加速度估计 + 前馈方向一致性门控 `_ff_coherence`（阶跃 `rmag>45px` 清零防超调、急折返/急刹快速降权防甩飞）；内环以 `(p_aim, v_aim)` 对消 `(s+kp)` 零极点并补偿 α-β 速度相位滞后与二阶曲率（`lead=78ms, kp=9.0, vel_tau=24ms, target_smooth=22ms`）。
  2. **分轴 RLS 增益自适应 + 在途重投影**：解除 `0.75` 硬编码下限，恢复 `[0.35, 4.5]` 全范围；X/Y 独立滑动锚点 + 单调运动检查（`abs(dc)/dpath≥0.80`）+ 遗忘因子 RLS（`λ=0.80` + 连续 2 帧大偏差方差唤醒）；增益更新后立即按新增益重投影 `_est_pos` 与 `_est_history` 中 `[t-L, t]` 在途管线计数。
  3. **有界慢速在线延迟估计 + 鲁棒 Smith 滤波**：在 `[60, 160] ms` 内以 5 ms 网格 + 抛物线细化做分轴去均值归一化互相关（天然对增益失配免疫、需满足速度与变向激励门限防匀速/静止误估、变化率限幅 `≤50 ms/s`），叠加一阶鲁棒 Smith 漂移滤波。
- **验收基准 A/B（`L=100ms` 纯伺服 `--no-human`，D-061 基线 → D-063 优化，全部达标）**：
  - `ramp`：`RMSE 26.34 → 3.20 px`（≤8 ✅），`phase_lag +119.7 → +14.0 ms`（≤25 ✅）；
  - `sinusoid`：`RMSE 50.42 → 11.59 px`（≤22 ✅），`p90 70.04 → 19.93 px`（≤32 ✅），`phase_lag +132.3 → +12.6 ms`（≤50 ✅）；
  - `circle`：`RMSE 44.31 → 4.00 px`（≤22 ✅），`p90 45.65 → 4.61 px`（≤32 ✅），`phase_lag +129.7 → +1.4 ms`（≤50 ✅），`radial_bias +8.27 → +3.76 px`；
  - `random`：`RMSE 48.83 → 16.62 px`（≤28 ✅），`p90 71.68 → 18.88 px`（≤45 ✅），`phase_lag +138.0 → +11.8 ms`（≤65 ✅）；
  - `step`：`overshoot 0.0% → 0.2%`（≤8% ✅），无持续震荡；
  - `gain_mismatch`：Phase1 `(1.8,0.7)` 收敛时间 `未收敛 → [0.25, 0.20] s`（≤1.0 ✅），Phase2 `(0.85,1.6)` `3.78/2.90 s → [0.40, 0.22] s`（≤1.0 ✅），`Drift95 17.87 → 5.24 px`（≤6.0 ✅）；
  - `latency_mismatch`（130 vs 100 ms）：`est_lat → 133.0 ms`，`radial_bias +16.20 → +6.16 px`（≤8.0 ✅），`Drift95 4.06 → 2.25 px`（≤3.5 ✅），`Rev% = 0.00%`。
- **三局实机日志同口径延迟回放 A/B（`--replay-session`, `L=100ms`, `--no-human`）**：
  - `140351_1`：`RMSE 24.24 → 20.11 px`、`p90 38.11 → 33.41 px`、`≤30px 75.4 → 86.4%`、`lag 139.3 → 88.2 ms`；
  - `140431_2`：`RMSE 16.02 → 13.30 px`、`p90 25.32 → 22.07 px`、`≤30px 95.1 → 96.3%`、`lag 116.4 → 64.8 ms`；
  - `140512_3`：`RMSE 22.55 → 19.04 px`、`p90 34.15 → 30.14 px`、`max 92.45 → 75.67 px`、`≤30px 84.2 → 89.8%`、`lag 130.9 → 83.1 ms`。
- **验证**：双机与视觉伺服核心 4 模块（`test_remote_override` + `test_bench_visual_servo` + `test_shared_frame_source` + `test_temporal_yolo_tracker`）**84/84 全绿**；全量 `discover -s tests` 400 项在系统 Python 下 **399/400 通过**（唯一失败为既有本地模式 `test_mouse_follower_safety` 的 `abcurves` 子用例，因系统 Python 无 `numba` 且目录迁移后 `.venv` 需重建，与双机改动无关）。**待实测**：重启双机实机链路复核跟手丝滑度与急折返表现。

### 上轮：建立带延迟闭环视觉伺服基准评测脚本并复现 D-061 基线（D-062，2026-12-10）
- **新增模块（tracking-only，未修改控制器代码）**：`tools/bench_visual_servo.py`（确定性 1 ms 延迟植物 `DelayedCursorPlant` + 7 项标准基准 `step/ramp/sinusoid/circle/random/gain_mismatch/latency_mismatch` + 实机 `session_*.jsonl` 对齐时间轴评测与闭环回放）及 `tests/test_bench_visual_servo.py`（4/4 通过）。
- **D-061 纯伺服基线（`--no-human`，`L=100ms, infer=0ms`，`outputs/visual_servo_baseline_pure.json`）**：
  - `step`：`RMSE=56.32 / p90=139.00 / max=160.00 px`，`rise=225.0ms / settle(5%)=415.0ms / overshoot=0.0% / ss_err=5.25px`；
  - `ramp`（220 px/s）：`RMSE=26.34 / p90=27.34 / max=28.00 px`，`phase_lag=+119.7ms`，`rmse_aligned=0.87px`；
  - `sinusoid`（0.50 Hz, ±160 px）：`RMSE=50.42 / p90=70.04 / max=74.53 px`，`phase_lag=+132.3ms`（正交 `132.9ms`），`amp_ratio=1.099`，`rmse_aligned=11.54px`；
  - `circle`（R=130, 0.40 Hz）：`RMSE=44.31 / p90=45.65 / max=46.76 px`，`phase_lag=+129.7ms`，`radial_bias=+8.27px`；
  - `gain_mismatch`（`(1.8,0.7)→(0.85,1.6)`）：`RMSE=55.83 / Drift95=17.87px`，Phase1 `gain_y=0.70` 因硬编码下限 `0.75` 完全停在 `1.000`（误差 `42.9%`），`gain_x` 4 s 仍未进入 ±10%；Phase2 收敛耗时 `3.78s / 2.90s`；
  - `latency_mismatch`（真 130 ms vs 标称 100 ms）：`RMSE=49.66 / phase_lag=+136.1ms / radial_bias=+16.20px / Drift95=4.06px`。
- **实机日志时间轴对齐复核**：`140431_2` `screen RMSE=22.34px / p90=33.22px / phase_lag=170.5ms / rmse_aligned=5.47px`；`140512_3` `screen RMSE=27.68px / p90=40.59px / phase_lag=180.1ms / rmse_aligned=7.05px`（超过 75% 的实机误差来自未补偿的纯相位滞后）。
- **待确认**：用户确认针对各基准的正式验收指标阈值后，进入延迟补偿与增益自适应优化阶段。

### 上轮：修复 54×54 实心准心灰块遮挡真目标 + 临界阻尼平滑抗微抖（D-061，2026-12-10）
- **根因（`140351 / 140431 / 140512` 3 局日志，51~56 FPS，第 2 局已达 `≤50px 99.2% / ≤70px 100%`）**：D-058 将准心屏蔽改为实心 `54×54` 矩形填灰，盖住真目标中心导致部分局 `conf_mean` 跌至 `0.63~0.68`、`tp_rev` 升至 `21~23%`，叠加 D-060 的 `26ms` 激进响应透传给鼠标引起肉眼小幅晃动。
- **修复**：`tracker/temporal_assembler.py` 改为局部像素级绿环掩码（仅涂环线、保留准心空心内部真目标色散，仍零全图 warp）；控鼠调至临界阻尼丝滑平衡点（`kp=7.6 / vel_tau_s=0.036 / target_smooth_s=0.034 / drift_corr_gain=0.30`）。
- **单测**：`test_temporal_yolo_tracker + test_remote_override` 55/55 全绿。同时核实 `滑鼠001 (1).html` 内嵌原版 `2048×2048` 图形图集与 70 种图形 / 5 难度挡位，可作为无光标真值训练集生成源与自动化靶场。

### 上轮：过阻尼消画圈 + 折返冷却 + 低置信飘框阻尼 + 石盘硬围栏（D-060，2026-12-10）
- **实机验证成果（`133841` & `133918` 2 局）**：开局零跑偏（`2-3s` 误差 `5.3/7.7px`）、Smith 漂移 `p50=1.5/1.8px`、增益稳在 `0.95~1.05`、**ESC 自动关闭结算弹窗实机一次生效**；同时定位到图形内画圈（速度相位滞后 + 图形内 arc 切向力 + 无冷却连环 `rev=True`）与偶发偏出框（`conf=0.21~0.35` 飘框）。
- **修复（`tools/remote_override.py`、`tools/web_gui_server.py`、`tools/input_controller.py`、`web_settings.json`）**：切换过阻尼直驱参数（`kp=8.5`, `vel_tau_s=0.026`, `target_smooth_s=0.026`, `0.60×` 速度前馈, `arc` 仅 `dist>55px` 生效）；`in_reversal_lag` 加 `0.85s` 冷却且仅 `dist<26px` 生效；`submit_target` 新增低置信阻尼保护（`conf<0.42`）与石盘 `dialog_roi` 内缩 `14px` 硬围栏。
- **2 局真实目标流 100ms 延迟原盘回放（`t≥1.2s`）**：Run 1 `mean 29.6→8.9px / max 167.8→67.0px / ≤30px 61.8→95.9% / ≤70px 100%`；Run 2 `mean 26.3→10.6px / max 105.8→67.2px / ≤30px 63.6→95.4% / ≤70px 100%`；越框 `0` 帧。
- **单测**：102/102 全绿。**待确认**：重启 `启动网页端.cmd` 后实机肉眼无画圈手感与不偏出框效果。

### 上轮：根治开局吸偏与中途晃动 + 三指针适配 + 双机结算弹窗拟人按 ESC + 临时目录清理（D-059，2026-12-10）
- **实机诊断与修复（基于 `session_20261210_132041_1` 798 帧光标遥测）**：
  - 修复倒计时白点搜索窗把上方“1/开始”发光大字吸进质心导致开局跑偏 317px 的问题（`tracker/temporal_yolo_tracker.py` 锚定初始 `_countdown_anchor` + 半径 `1.35×` + `>28px` 拒收）；
  - 421 点 Smith 延迟扫频拟合真实最低谷 `L=100ms`，全面收敛防晃参数（`hardware_latency_s=0.100`, `vision_period_s=0.025`, `kp=7.2`, `vel_tau_s=0.045`, `feedforward_lead_s=0.025`, `target_smooth_s=0.055`, `drift_corr_gain=0.35`, `human_aim_drift_px=7.0`，增益窗口提至 `≥24 count / EMA=0.12`）；
  - 适配三指针模板目录 `assets/cursors/`（`38×38` 绿准心 `(19,19)`、`28×21` 手掌 `(3,3)`、`18×12` 系统小箭头 `Mobile_cursor_2.png` `(1,1)`）。
- **测谎结束结算弹窗识别 + 拟人按 ESC 关闭**：
  - 拷贝拆包管理员头像至 `assets/confirm_dialog/`，新增 `tracker/result_dialog_detector.py`；
  - 双端打通 `op: "key_tap"`（`外部发布端` `src/net/override_server.py` 转发至 `SerialHidSink.press_key`，已同步 `1af7275`；`本仓库` `tools/override_client.py` + `tools/web_gui_server.py` 测谎结束保留 6.5s 观察窗，检出后截断高斯拟人延迟 `1.15~1.85s` 发硬件 `ESC`，确认消失释放接管）。
- **目录清理**：清除 `本仓库` 根目录 236 个空目录 + 462 个测试遗留 `tmp*.json`。
- **验证**：`本仓库` 101/101 全绿；`外部发布端` 10/10 全绿 + `scan_boundaries.py` 通过。**待确认**：重启 `外部发布端` 与 `本仓库` 后实机测谎的起手/跟手稳度与结算弹窗自动按 ESC 关闭表现。

### 上轮：背景配准提速 2.6× + 起跑防瞬跳 + 双机光标遥测回写 + 真人 6 局标定拟人双环（D-058，2026-12-10）
- **配准提速与起跑门控（`tracker/phase_registration.py`、`tracker/temporal_assembler.py`、`tracker/temporal_yolo_tracker.py`）**：修复 `384×256`（`padded=False`）绕过频谱缓存且原地乘窗污染历史帧的缺陷，新增 `allow_cache_unpadded=True` + `float32` 向量化幅值 + 紧凑 bbox 准心屏蔽（省去重复 resize 及全图 warp/dilate）；倒计时褪色期加 `24px` 近邻白点过滤与 YOLO 连续 2 帧锁定即切出。
  - 基准：`push_and_assemble`（`751×501`）`9.26 → 3.56 ms`；完整真实视频（`cv2_threads=1`, 388 帧）`reg_ms=6.68 ms`（较 11:32 实测 `15.32 ms` 降 56%）、`total_ms=16.10 ms`（`est_fps=62.1 FPS`）、`TRACK` 段 `jumps>25px=0`、`jitter p50=0.92 px`。
- **双机光标日志回写（`tools/web_gui_server.py`、`tools/remote_override.py`）**：双机模式 `session_*.jsonl` 完整记录 `target_point`、`cursor_point`、`cursor_age_ms`、`gain_x/y`、`drift_px`、`est_cursor` 及拟人状态。
- **真人连续跟靶拟人融合（`outputs/human/human_pursuit_profile.json`、`tools/remote_override.py`、`tools/input_controller.py`、`web_settings.json`）**：基于用户 6 份实录（`rec_20261202_200844~201053.jsonl`，88.4s / 6,341 事件）标定并落地 4 项拟人特性：`human_reversal_lag_s=0.085`（>60° 急折返柔和滞后）、`human_aim_drift_px=11.0`（内圈 1.1~2.4s 低频慢漫游）、0.32~0.72s 子运动呼吸增益、`human_cadence_jitter=0.16`（8.4~11.6ms 发包周期抖动）。
  - 80ms 延迟反弹折返仿真：`err mean=14.4 px`、`≤30px=99.9% / ≤50px=100%`、反转率 `0.00%`、发包周期 `p10/p50/p90=8.9/10.0/11.1 ms`。
- **单测**：98/98 全绿。**待确认**：重启 `启动网页端.cmd` 后双机真实测谎下的肉眼拟人手感、实时 FPS 与日志 `cursor_point` 实测误差分布。

### 上轮：双机控鼠 100Hz 连续微步 + 80ms Smith 预估器重构与实机验收（D-057，2026-12-10）
- **核心架构重构（`tools/remote_override.py`）**：拆分为内环 `RemoteMotion100Hz`（100Hz 连续微步 + `timeBeginPeriod(1)` + 32ms 手腕惯性 + 小数余量累积 + `≤10 count` 线性区限幅 + 0.45~0.70s 慢变同侧浅弧 + `10/18px` 滞回伴行带 + α-β 目标滤波）与外环 `RemoteVisionLoop`（~20Hz 异步多模板定位 + 80ms Smith 预估延迟对齐纠偏 + 窗口化线性增益自适应）；修复 38×38 对称准心误用 `(3,3)` 热点的缺陷。
- **资产与全套双机参数重置**：建立 `assets/cursors/`（同时含 `maple_cursor.png` 与 `Mobile_cursor_17.png`），重置 `web_settings.json` / `input_controller.py` / `web_gui_server.py` 全部 `remote_*` 参数；`启动网页端.cmd` 默认切至 `models/lie_yolo11n_temporal.pt`（`imgsz=640`）。
- **游戏机实机压测（`COM3` + UVC 60fps 1366×768，175~225 px/s + 2.2px 噪声 @ 35Hz）**：误差 `mean=16.8px / p50=17.1px / p90=22.5px / max=27.0px`（`≤30px 100%` / `≤50px 100%`），真实输出 `98.5 Hz`（`cnt_p50=2.0 / max=4`），方向反转率 `0.5%`，Smith 漂移 `p50=1.5px`，增益稳定 `(1.029, 1.000)`，模板锁定 `95/95`。
- **单测**：96/96 全绿（含 80ms 延迟 Smith 预估器与 `assets/cursors` 智能热点单测）。**待确认**：重启 `启动网页端.cmd` 后真实双机测谎手感与最终命中率。

### 上轮：背景相位对齐 3 通道时序灰度图 + 单类 YOLO11n 时序模型落地（D-056，2026-12-10）
- **新增核心算法**：`tracker/temporal_assembler.py`（复用 `PhaseRegistration` 亚像素相位对齐，按 `t-100ms / t-50ms / t` 拼装 3 通道时序灰度图，内置绿色准心局域 `TELEA` 修补防外观捷径与三帧交集去拖尾残差）；`tracker/temporal_yolo_tracker.py`（`TemporalYoloTracker`，倒计时沿用白目标锁定，运动期喂单类 `YOLO11n @ 640` + `MotionDecoder` 因果滤波）；`tools/web_gui_server.py` 与 `tools/local_model.py` 支持选入时序 `.pt` 或设 `MINIGAME_TRACKER=temporal-yolo11n` 自动启用，原有 `lie_yolo11s.pt` 路径零改动。
- **数据集与训练工具（v2 全量扩容）**：`tools/build_temporal_dataset.py` 融合 **65 段真实 1080p 录屏（60/30/20/15 FPS 步长）+ `分类/photo1` 352 局（实查为 1.7~1.8 FPS，提取 300 张零准心静态石盘硬负样本 + 300 张零准心同材质独立运动合成硬正样本）**，按视频严格切分生成 `train/temporal_dataset`（**train `3,158` 张 / val `777` 张**，保留 `#65~#74` 共 10 段视频与 `cycle_00065.avi` 盲测）；`tools/train_temporal_yolo.py` 关闭 `hsv_h/hsv_s` + `cos_lr=True`（40 轮）在 RTX 2060 训得 v2 `models/lie_yolo11n_temporal.pt`（5.49 MB，2.60M 参数；v1 备份为 `lie_yolo11n_temporal_v1.pt`），777 张独立验证集 **P=99.0% / R=99.2% / mAP50=0.994 / mAP50-95=0.852**（较 v1 `0.816` 提升 `+3.6%`）。
- **6 段完全未见视频三方盲测（`outputs/temporal_v2_blind_bench.json`，RTX 2060 + `LIE_YOLO_GRAPH=1`）**：
  - 6 视频均值总耗时 `26.5 → 16.5 ms`（`37.7 → 60.7 FPS`，+61%），均值目标点抖动 `3.43 → 1.70 (v1) → 1.48 px (v2)`（降 57%）；
  - 难点视频 `Desktop 2026.11.22 - 21.52`：现役 `TRACK=82.0% / jitter=4.79px` → v2 **`TRACK=95.6% / jitter=1.29px`**；
  - 无准心 `cycle_00065.avi`：现役 `TRACK=56.9%` → v2 **`TRACK=98.3%`**（`14.80 ms / 67.6 FPS`）。
- **单测验证**：`test_temporal_yolo_tracker`（5）+ `test_remote_override`（42）+ `test_shared_frame_source`（22）+ `test_dialog_close_gate`（6）+ `test_unusable_detections`（19）共 **94/94 通过（10.359s）**。
- **待确认**：游戏机实机测谎验收及是否将 `models/lie_yolo11n_temporal.pt` 设为默认权重。

### 上轮：双机模式入口上移（D-055 附，2026-12-09）
- 用户反馈「找不到按钮」：控件在，但排在「自动化与热键配置」卡片第 5 张的中后段。已整块移到「目标窗口选择」卡片（`btn-group` 之后），加分隔标题「或改用双机模式」；纯 DOM 移动，所有 id 不变，`updateRemoteControls`/`loadSettings` 未改。
- 验证：`py_compile` 通过；重启后页面顺序 `window-select`(170) → 标题(177) → `chk-remote-override`(185) → 地址(192) → 阻尼(205) → 画面显示(219)，原位置已清空；`web_gui_server.py` 行尾 2764/2764 全 CRLF。
- 顺手修两个洞：① `open_frame_source` 在「双机 + 共享内存打不开 + hwnd>0」时会回退本地抓屏，违反「全程不抓本机窗口」——改为直接返回 `None`；② 勾选开关后帧源不切换——`update_settings` 检测变化，IDLE 立即重建，追踪中只提示。测试 19 + 34 全绿。

### 上轮：双机硬件模式 —— 共享内存取图 + 24910 NDJSON 接管（D-055）
- 新增 `tracker/shared_frame_source.py`：读 Windows 命名共享内存 `LocalKVM_Frame_v1`（外部发布端写入的 1366×768 还原帧）。布局自适应（magic 头 / 裸帧）、**读前读后 seq 一致**才认（`bit1` 时再要求偶数）防撕裂、双缓冲按 slot 取、`stride` 填充与 4 通道取前 3；接口与 `ThreadedWindowCapture` 对齐（`read`/`wait_new_frame`/`close`/`capture_mode`）。
- 新增 `tools/override_client.py`：`127.0.0.1:24910` NDJSON，`TCP_NODELAY=1`，严格 `op` 协议（`start`/`heartbeat`/`move_rel`/`mouse_button`/`click`/`end`）。心跳 500 ms 续租 2000 ms TTL；断线重连后**先补 start 再发本条**；`end` 幂等、按住时先补 `up`；`atexit` 兜底。
- 新增 `tools/remote_override.py`：`locate_cursor`（局部 ROI → 全局模板 0.85 → 多候选/未命中发 `move_rel(24,18)` 走帧差）、`move_to`（`step=min(err×0.72, 80px)`、法线正态抖动、≤3 px 到位、每步等新帧复测）、`click_at`（±3~5 px 截断高斯 + 60~120 ms 随机驻留）。独立工作线程，`submit_target` 非阻塞。
- 接入：`SettingsManager` 加 15 个 `remote_*` 键（默认全关）；`MouseFollower` 在双机模式下 `update_position`/`_write_cursor` **直接早退，一个 Win32 鼠标 API 都不调**；`web_gui_server.set_target` 改用 `open_frame_source()`，ACTIVE 时把目标交给远程控制器，`/api/status.remote` 暴露状态，网页端加开关 + 地址/端口/模板/阻尼。
- 验证：新增 `tests/test_shared_frame_source.py`（16）与 `tests/test_remote_override.py`（32，含端到端「共享内存缓冲 → 视觉闭环 → 真实 TCP → 远端光标移动 → 点击」），两模块全绿。全量 `discover -s tests` → **Ran 364**，39 项 ERROR **全部**是沙箱禁止删除临时目录（`PermissionError [WinError 5]`，发生在 `TemporaryDirectory` 的 tearDown，测试体本身通过），与改动无关。
- **未闭合**：没有外部发布端可测 —— `LocalKVM_Frame_v1` 真实布局、`override_server.py` 的 `ttl_ms` 语义（续租 vs 绝对截止）、`game_type`/`phase` 合法值**待确认**；光标模板需用户提供 PNG（留空只能靠帧差）；指针加速下收敛步数待实机。
- 本地模式未改动：`remote_override_enabled` 默认 `false`；关闭时 `open_frame_source` 逐字等价于原 `ThreadedWindowCapture(hwnd, client_only=True, target_fps)`。

### 上轮：两局实机 A/B（换 YOLO 权重）—— 差距在帧率与回合，不在模型（D-054）
- **对照**：A＝手选 `shapes_yolo11s_dual_bg_v3_reconstructed.pt`（900×580 窗口，17.5 fps），B＝默认 `lie_yolo11s.pt`（1936×1048，20.8 fps）；同代码、同运动参数（bezier 1.8、pause 0.4/60、target_smooth 20 ms、relative）。
- **准确度**：干净窗口 B 更好 —— 误差 p50 5.7 vs 6.1 px、p90 **11.4 vs 20.0**、>20 px **2% vs 11%**、滞后同为 1 帧（48 vs 57 ms）。
- **但归因不支持换模型**：同款 CUDA Graph 路径下模型自身只差 **0.67 ms**（10.76 vs 10.09）；同一段视频 360 帧近邻关联对比，两者步长/二阶差相同、**A 置信度更高**（0.908 vs 0.854）。A 的误差尾部主要来自「帧率低 → 停顿量化变粗（142 vs 96 ms）+ 停顿期间误差累积」，外加当时环境负载（待确认）。
- **拟人：打平**。参数逐字相同；停顿率 0.61 vs 0.20 次/秒都在配置 0.4 Hz 的抽样噪声内；40 ms 急转 0.127 vs 0.271 按 D-052 测的是目标噪声（A 那局目标侧本身更平滑），不能读成更像人。
- **健康度**：两局均 `fp16-graph armed、fallbacks 0`，**0 帧全零/不可用检测**，无误锁 —— D-048 修复对 ONNX 重建模型同样成立。
- 本轮未改代码。

### 上轮：四份 YOLO 权重对比 —— 只有 ONNX 与 reconstructed.pt 是同一个模型（D-053）
- **同一个**：`shapes_yolo11s_dual_bg_v3.onnx` ≡ `..._reconstructed.pt`（同输入输出相对差 9e-7，同帧 15/15 框一致）。reconstructed 是 BN 折叠后的推理产物，无 ema/optimizer，不适合续训。
- **同架构不同权重**：`lie_yolo11s.pt`（fp16、`objects`、9.4582 M）与上面那份**不是同一份权重**（499 张量仅 1 个逐位相同），但行为极接近（5 帧稳定 14/15 匹配、IoU 0.83–0.90）。它和项目现役 `models/lie_yolo11s.pt` **MD5 相同**。
- **另一个模型**：`lie.pt` 是 yolo11n 级（首层 16 ch、2.5536 M）、`reg_max=1` 无 DFL、类名 `geometry`；同帧检出数是别人的 2 倍、与 A 的框只匹配 0–4/15。
- 副作用已复原：ultralytics 自动装的 `onnxruntime-gpu 1.32.0` 已卸载，`onnxruntime-directml 1.24.4` 自检通过，`pip-*` 临时目录已清。本轮未改代码。

### 上轮：6 局真人录制复核 —— **D-050 的「40 ms 急转率」被证伪是目标噪声伪影**；拟人轨迹已与真人对齐，不改算法（D-052）
- **6 局签名**：事件率 57.8–87.6/s、gap p50 7.7–8.0 ms、1 px 步长 84.2–90.7%、微停顿 2.81–3.97 次/秒、dv/v 0.274–0.342 —— 与 D-050 的 4 局一致。
- **证伪实验 A**：机器人目标加低通，turn>45 从 0.207 → 20 ms 时 0.051 → 40 ms 时 0.016。20 ms 平滑就掉 75%，真急弯不会这样。
- **证伪实验 B**：真人轨迹（19.5 fps）加 2 px 白噪声 → turn 从 0 涨到 0.106–0.228，正好覆盖机器人的 0.207；而 D-031 实测目标抖动 2.69/3.05 px。**等于拿 2–3 px 噪声去比 1 px 量化的手。**
- **排除跳变**：该局帧间位移 max 仅 23.1 px，>20 px 只有 1 帧；110 次急转里只有 1 次邻近有大跳 → 不是换目标，就是低速段噪声把方向读歪。
- **抗噪三测（同目标回放）**：①帧间位移 damped 1.8 = 2.6/8.2 vs 真人 2.8/8.0，逐档重合；②停顿结构 still 0.335、≥100ms 1.08 次/s，已在真人区间（0.235–0.555 / 0.82–1.56）；③速度峰值位置 damped 0.367 vs 真人 0.500，但配对差值符号不一致，不构成系统偏差。
- **结论**：不改运动生成。**撤回** D-050「80 ms 更像人」的建议，`mouse_target_filter_ms` 保留但定位改为「检测噪声抑制」。
- **未改代码**（只改文档），控鼠与追踪算法一行未动；6 份签名已入库。
### 本次：`human_profile` 补「连续跟随」分支——真人录制不再出空画像，每次 Ctrl+C 自动落一份运动签名（D-051）
- **问题**：本游戏全程不点击，`segment_strokes` 切不出 Stroke，4 局录制的 `strokes_used = 0`。菲茨那套没有输入，不是数据坏。
- **改法**：`build_from_strokes(..., events=None)` —— 一个子动作都切不出时改出连续跟随签名（`mode="follow"`）；**有点击时路径完全不变**，不传 `events` 的老调用方也不变。
- **签名内容**：事件率、gap p50/p90/p99、步长 1/2/3 px 占比、32–600 ms 微停顿（次数/s、中位、占时长）、>600 ms 真离开、40 ms 尺度 `dv/v` 与 `>45°` 急转、抖动。
- **口径**：40 ms 尺度只在「相邻两拍速度都在 100–250 px/s」时比较。D-050 的 0.31–0.41 是 first 掩码 median，本轮统一为 both 掩码 mean，同批数据 **0.284–0.357**（已在 D-051 第三节写明订正，不覆盖历史）。
- **安全**：签名里 `generator` 留空，`apply_profile` 见到空生成器会自动卸下；CLI 若判定 follow 且用默认输出名，改写 `follow_signature.json`，不顶掉瞄准画像。控鼠链路一行未改。
- **范围**：只对真人录制出签名，**粒度是一次录制一份**（录制端没有局号，切不出「每局」）；机器人 `session_*.jsonl` 不参与。
- **验证**：新增 19 项测试，**316 项全绿**，`py_compile` 通过；4 份真人录制重出签名，其余量复现 D-050 区间。
### 本次：4 局真人跟随录制分析 —— 唯一稳定差异是「40 ms 急转率」；新增可选目标低通（D-050）
- **4 局录制进不了画像学习器**：`strokes_used = 0`（唯一一段 17 s 被「耗时过长」丢弃）。现有 `human_profile` 只建模「瞄准—点击」，而这个游戏从不点击 —— 这是工具盲区，不是数据问题。
- **真人签名**：事件率 53–74/s、gap p50 5.2–8.0 ms、步长 85.7% 为 1 px、32–600 ms 微停顿 2.50–3.02 次/秒（p50 48–61 ms、占时长 18–26%）。
- **40 ms 尺度（速度匹配后）**：真人 dv/v 0.31–0.41、>45° 急转占比 **0.00–0.02**；我们 damped 1.8× 是 0.52 / **0.119**、bezier 是 0.48 / **0.141**。**急转比人急 6–7 倍是唯一稳定分得开的差异**（步长/gap/停顿/频谱都在真人区间内）。
- **三个方向被证伪**：wiggle 指数（理想圆周在 1 px 量化下本身就 1.16–1.23，是假信号）、速度频谱（无分离）、零相位多项式拟合（poly3 等价于原始，poly4/5 反而更急）。
- **改动**：新增 `mouse_target_filter_ms`（默认 0 = 关闭，行为不变）。拟人链路对目标做一阶低通，大跳/停更自动吸附；只作用于 humanized 路径；`_motion_params()` 增 `target_filter_ms`。
- **标定**：damped 下 0/40/60/80 ms → turn>45 = 0.119/0.055/0.045/**0.017**，err_p50 = 7.0/9.8/11.1/12.4。**80 ms 两项都进真人区间**，代价是跟随误差 +78%。
- **验证**：新增 10 项测试，**297 项全绿**，`py_compile` 通过；默认 0 时 900 帧回放与 D-039 基线逐帧全同。
### 本次：新增可选「相对鼠标模式」（`mouse_relative_mode`，默认关闭，D-049）
- **默认行为未变**：`mouse_relative_mode=false` 时 `_write_cursor` 仍是 `SetCursorPos` + `MOUSEEVENTF_ABSOLUTE | VIRTUALDESK`，一个字节没动；回归 287 项全绿可直接对照。
- **相对路径**：`GetCursorPos` → 算 `dx/dy` → `dx==dy==0` 不发事件 → 否则只发 `MOUSEEVENTF_MOVE`。每拍读真实坐标再补差，`int()` 截断不会累积成永久偏差。
- **限幅拆拍**：单事件上限 250 px、单次调用最多 16 拍（4000 px）。第一版只截断不补发，**即时跟随路径会停在半路**（同目标被 `last_target_screen` 去重，下一帧不补写），已改成同一次调用内拆完。
- **节拍去重**：相对模式不能只按「目标点变了没」判断 —— 系统加速度会让真实落点落后于 `motion.x`，轨迹停住后偏差会被固化。改为每 tick 调 `_write_cursor`，由它用真实坐标判 `dx==dy==0`。
- **埋点**：`_motion_params()` 增 `relative_mode`，会话日志可离线区分绝对/相对输出。
- **前端**：设置面板新增开关，说明里写明需关闭 Windows「提高指针精确度」、指针速度 6/11；`web_settings.json` 已加默认 `false`。
- **验证**：新增 15 项测试（mock user32，不写真实指针），全量 **287 项全绿**，`py_compile` 通过。
### 本次：开局必坏的真因找到了——**异形 eager 重建了 head 的 anchors，而 CUDA Graph 还锚在旧地址**；已修复并复现验证（D-048）
- **07:35 局**：231 帧 / 13.78 s，t=0.00 正常 16 框 → t=0.18 `n=132 usable=0` → t=0.40 `n=137 usable=0` 判死 → t=0.46 起 fp32 正常，整局 213 帧有目标。D-047 的落盘改动生效，**这次拿到两张连续坏帧**。
- **两张图是同一画面**（开局倒计时「2」），`cls_max` 却从 0.9272 变到 0.9302 → 类别分支随画面真实变化，框分支从 75% 零滑到 **100% 零**。
- **坐标系是关键**：正常帧 `box_absmax 766` 是 `dist2bbox` 之后的绝对 xyxy，所以 `absmax 0` 意味着 **distance 和 anchors 同时为 0**。把 DFL 权重清零只能得到 `absmax 764`（只解释一半）。
- **复现**：图绑好 512×768 后，喂**一次** 96×96（`stable_hits=2`，不改绑图）→ 回到 512×768 的第 2 帧起 `absmax=0.0 / zero_frac=1.0`，与现场一模一样。
- **根因**：`Detect.forward` 的 `if self.shape != shape: self.anchors, ... = make_anchors(...)` —— anchors 是普通属性，形状一变就换地址、旧内存被回收；CUDA Graph 捕获的是**旧地址的读**，于是 `dist2bbox` 输出精确 0，框全塌到 (0,0)。类别分支不用 anchors，所以完好。**触发者就是 `tools/local_model.py:53` 每次启动的 96×96 校验探针**（它与主跟踪器共享同一份半精度模型实例）。
- **修法**：`CudaGraphForward._eager` 在 forward 前后保存/恢复 head 的 `(anchors, strides, shape)`，`try/finally`。任何形状的 eager 都不再破坏已绑定的图。
- **验证**：修复前该脚本第 4 次起崩，修复后 5 次全好；`cycle_00065.avi` 连跑 200 帧并在第 60 帧插一次 96×96 探针 → **坏帧 0、未回退、仍 fp16-graph**；**272 项全绿**（新增 3 项）；900 帧回放与 D-039 基线逐帧全同（0.000 px）。
- **连带**：D-047 的「开局前 1 s 走 fp32」让路方案**不再需要**；熔丝与两张落盘都要保留——正是它们把问题从「猜画面」逼到「查内存」。

### 上次：23:25 局——取证文件拿到了，「画面 OOD」被证伪；保险丝第二次在实机生效，整局 161 帧 TRACK 正常（D-047）
- **这局不是失败**：222 帧 / 13.82 s，`COUNTDOWN 36 / TRACK 161 / COAST 18 / ACQUIRE 5 / LOST 1`；候选 p50 **15**、conf p50 0.773，13.6 s 收尾（LOST→ACQUIRE）。
- **保险丝时序**：t=0.00 `fp16-graph` 16/16 可用 → t=0.18 **`n=134 usable=0 finite=134 x/y=[0,0]`** → t=0.28 **`n=120 usable=0`** → 判死落盘回退 → t=0.49 `fp32-eager` 15/15 → 之后全程正常。
- **首次拿到真实现场**：`outputs/diag/audit_20261201_232506_0.png`（635×423）= **开局倒计时画面**（石盘底 + 大号白字「2」+ 白箭头 + 绿点）。
- **猜想证伪**：同一张 PNG 离线跑 fp32 / fp16-eager / fp16-graph（连跑 30 次）**全部 15 个可用框、`box_absmax 766`**；而现场 `cls_max 0.9297` 与离线**四位小数完全一致** → 类别分支是当帧真实计算，框分支退化了。**不是画面 OOD。**
- **又排除三项**：哨兵实验（static_out 填 777 后 replay，40320 元素**全部被改写**）→ 图写入完整；replay+两次 NMS+额外分配后 `equal_ref=True` → 输出不被后续分配覆盖；连续改绑 640/700 形状再切回 512×768 仍 766 → 多图共存无污染。
- **机理坐实**：把真实帧 pred 的 box 前 4 行置 0 再走同参数 NMS → **返回 150 个框**（0 面积框 IoU 恒 0，一个都抑制不掉），与现场 `n=134/120` 同量级。`box_zero_frac 0.75 + box_min -0.0 + box_max 0.008` 说明退化是**常量级**的（DFL softmax 被顶成 one-hot）。
- **改动（纯诊断，零行为影响）**：第一帧坏就先落一张取证图，判死那帧再落一张 —— 这次只留下第二帧，缺的恰是「第一次异常」那张。`DIAG_MAX_DUMPS` 仍为 5。
- **验证**：**269 项全绿**；900 帧离线回放与 D-039 基线**逐帧全同**（box_counts/boxes/identity/availability 全 ✅，目标点 0.000 px）。
- **未闭合**：为何在那两帧输出「框分支常量 + 类别分支正常」。三次故障全在开局 0.18–0.30 s（23:07 是 0.20/0.29），像按时间触发；但离线重放同画面又正常，链条断在实机环境这一环。下一步：两张连续坏帧对比；以及「开局前 1 s 走 fp32」是否可行（待定）。

### 上次：23:07 局——D-045 的保险丝**实机首次生效**：2 帧内自动回退 fp32，168 帧 TRACK 正常跟手；退化框定性为「零面积塌缩」而非 NaN（D-046）
- **这不是一次失败**：226 帧 / 13.83 s，`COUNTDOWN 40 / TRACK 168`，跟手「目标−光标」p50 **10.3 px**，没有锁死。对比 22:49（无审计 → 291 帧 COAST、冻 14 s），保险丝的价值坐实。
- **回退时序（逐帧可查）**：t=0.00 组合路径 16/16 可用 → t=0.20 `n=130 usable=0` → t=0.29 `n=120 usable=0` → 判死回退 → t=0.35 重建 fp32（`yolo 392.6 ms`）→ **14/14 可用** → 之后全正常。
- **D-045 的未闭合项有答案**：两帧的 `dets` 都是 `finite == n`、`x=[0,0]`、`y=[0,0]` —— **不是 NaN/inf，而是所有框塌成 `(0,0,0,0)`**。订正 D-045 的「坐标非有限」措辞：坐标有限但退化。两者被丢弃的下游相同，成因不同（「框分支输出 0 + 类别分支仍有余量」）。
- **订正一个误导字段**：`mode` 由 `_graph is not None` 推出，`_note_graph_failure` 立刻置空图、模型下一帧才重建，于是日志把「待重建」显示成 `fp32-eager`，看着像「fp32 也出垃圾框」。新增 `pending_fp32: true` 区分。
- **新增取证**：审计判死时把该帧 arena 原图存 `outputs/diag/audit_*.png`，同名 JSON 记 `box_absmax / box_zero_frac / cls_max / n_nan` 等原始 pred 统计（单进程最多 5 份，可用 `LIE_YOLO_DIAG_DIR` 覆盖）。下次一图定性：PNG 正常 + `box_absmax 0` → 图 replay；PNG 是过渡画面 → 模型 OOD。
- **验证**：**268 项全绿**（新增 `FaultDumpTest` 4 项）；`py_compile` 通过；离线组合路径（纯色/噪声/真实帧）无回退、无误落盘。
- **未闭合**：组合路径为何对那两帧输出「框分支全 0」的退化结果——离线复现不出来。猜想是**开局过渡画面**（闪白/大号倒计时/开始界面），22:49 的 14 秒僵局可能是「垃圾输出→不点击→仍停在开始界面」的死循环。等下一份 PNG。
- **和 D-042/D-044 完全不是同一个故障**：首帧 `stage_ms.yolo` 只有 **46.6 ms**，`fp16-graph`、`shape [512,768]`、`captures 2`、`fallbacks 0`、`warm_shapes` 两组都在 —— 预热和形状绑定都正常工作。
- **现象**：第 1 帧 16 个候选（白色质心 → COUNTDOWN），**第 2 帧起候选恒为 0**；模式 COUNTDOWN 1 / LOST 1 / ACQUIRE 5 / **COAST 291**；`frames_with_target 1`；目标冻在 `(315.4, 215.1)`。
- **病根**：`decoy_ids` 长度就是当帧检出框数 —— 那 291 帧每帧都有 **92–134 个框**，但全部被 `candidate_snapshot` 丢掉（坐标非有限/退化）。三条独立证据：`usable=0` 而 `n=134`；所有点的 `motion_support` **恒为 6.305e-16**（特征全 NaN → 输出饱和）；`decoy_scores` 全 0、`decoy_ids` 全 null（NaN 比较恒 False，anchor 一个都匹配不上）。于是 `if len(dets): _last_dets_t = t` 被垃圾框一路刷新，`_empty_timeout`（只在 `len(dets)==0` 时才问）**从未生效**。
- **修法 1**：`usable_dets()`（有限 + 边长 ≥1 px + 与 arena 有交集）；检测器逐帧审计，组合档下**连续两帧** `n>0 && usable==0` → 自动回退 fp32 并重建模型；`inference_status()['dets']` 记 `{n, usable, finite, x, y}`，下次出问题日志里直接有证据。`n==0`（闪白）不算故障。
- **修法 2**：`_last_dets_t` 只在**有可用框**时刷新；新增「有框但全不可用 ≥15 帧且 >1.5 s」看门狗 → `_close_frame` 重捕获，而不是永远 COAST。
- **验证**：**264 项全绿**（新 `tests/test_unusable_detections.py` 14 项）；900 帧离线回放与 D-039 fp32 记录逐帧全同（mode 0 帧差、目标点 0.0000 px、框数 0 帧差）。
- **未闭合**：134 个非有限框的**成因未定**。已排除预热/首帧/形状绑定/离线复现（40 帧 0 坏帧）。下一局看 `inference.dets.finite`：=0 就是 NaN/inf 实锤，=n 则是几何越界，两条路不同。

### 上次：21:51 局「卡一下然后锁死」的真凶是**首帧慢触发了「对话框已关闭」误判**——一帧卡顿就把跟踪器 reset 回 ACQUIRE（D-044）
- **三局同一进程**（pid 27064），共用 `warmup_ms 2870.5`；失败局只有 **7 帧**诊断，之后 260 行全是空诊断、`dialog_roi null`、`infer_ms 1.4`（连 YOLO 都不跑）——17 秒鼠标不动就是这个。
- **首帧 `stage_ms.yolo = 3145.5 ms`**（`cpu 2841.6` / `wait 315.9`），第 2 帧时间戳直接跳到 **3.32 s**。旧 `_dialog_closed` 在**检测之前**用 `t - _last_dets_t > 2.5` 判关 → 第 2 帧 LOST、第 3 帧 `reset()` → ACQUIRE。**这一条把「我们自己造成的卡顿」当成了「画面给我们的证据」。** D-042 的 20:55 局（409 帧 ACQUIRE/LOST）是同一个机制。
- **修法 1**：`_dialog_closed` 拆成 `_chrome_changed`（只看标题栏/说明栏内容）+ `_empty_timeout`（时间门），时间门**只在 `len(dets)==0` 时**才允许判；标题栏路径保持「连续两帧」不变。
- **修法 2**：预热补到第二个形状。`WARM_ROIS = ((432,646),(422,636))` → `544×768` 与 `512×768` 都预热（`warm_shapes` 进 `inference_status()`）。三局 arena 都是 `636×422~424` → `512×768`，**正好是原来没预热到的那个**。实测首次 `detect` 636×422 **8.2 ms**（改前 18.3–30.7 且要等第二帧才捕图）。
- **验证**：单测 +6 项（新 `tests/test_dialog_close_gate.py`），全量 **250 项**；900 帧离线回放与 D-039 的 fp32 记录**逐帧比对全同**（mode / 目标点最大差 0.000 px / 框数 0 帧不同）。
- **未闭合**：首帧 3145 ms 本身归因未定——离线隔离测试里预热后首次 512×768 只要 18–31 ms，**形状解释不了 3.1 s**；同进程 `warmup_ms` 也从 1580 涨到 2870，指向开局瞬间整机/GPU 争用。下一局用 `stage_ms.cpu` 复核。

### 上次：12-01 13:11 那局的失败**不是 graph 的锅**——同一份代码、同一个 ROI，但画面里被检出的物体小了 4.4 倍，不是同一个场景（D-043）
- **两局背靠背**（相隔 86 秒、`code_sha256` 相同、权重 sha 相同）：13:10 `rem` 保留 = `fp32-eager` 正常（COUNTDOWN 54 / TRACK 194）；13:11 `rem` 删掉 = `fp16-graph` 失败（**COAST 382 / TRACK 2**）。
- **D-042 预热在实机成立**：全程 401/401 帧 `fp16-graph`，`shape [544,768]`、`captures 1`、`fallbacks 0`、`error null`；`warmup_ms 1580`；**开局第一帧 `yolo` 31.9 ms**（fp32 对照 47.6，20:55 那局是 2822）。
- **速度**：`yolo` **12.56 vs 24.29（1.93×）**、`total` 25.76 vs 48.29、帧率 29.6 vs 19.0。**但两局 `reg` 是 7.31 vs 11.96（不在同一争用状态）**，干净的数仍取 D-042 的同场景 A/B（归一化省 3.42 ms）。
- **失败长什么样**：`selected_id` 96% 为 `null`，目标点靠外推往下一路掉到 `target_y = −525`，光标停在 `(937, 1084)` 9 秒——不是「锁在中间」，是「跑出去再不动」。
- **归因证据**：候选框宽 p50 **136 → 30**（p95 160 → 63、max 179 → 79）、每帧候选 **15 → 5**、`initial_target_coverage.status` 从 `matched` 变 **`unmatched`**（白点被 CPU 检出 71 次、被任一 YOLO 框盖住 **0** 次）。fp16 的框位误差只有 0.11 px（D-039），**不可能把 136 px 变 30 px**；17 局历史全是 14–15 候选 + 103–147 px 框（含 11-30 的四局 `fp16-graph`）；当前代码用 graph 现跑 `cycle_00065.avi` 得 150.2 px。窗口/ROI 两局一字不差，捕获层无 resize。
- **结论**：那局 arena 里显示的不是同一个画面（换图/换视频/播放器缩放，**待用户确认**），**这组日志不能当 A/B，失败也不能记在 graph 头上**。
- **开跑前 30 秒自检**（写进 HANDOFF）：① `inference.mode` 是否目标档位；② `candidates` 框宽中位数是否 ~136 px、~15 个；③ `initial_target_coverage.status` 是否 `matched`——`unmatched` 就是「模型不认识这个画面」的报警。

### 上次：实机 A/B 成立（同机归一化省 **3.42 ms**），但首帧 1.6–2.8 s 会打死整局——已用构造期预热修掉（D-042）
- **三局实机**：21:02 `LIE_YOLO_GRAPH=1`、21:03 fp32 对照、20:55 组合路径（故障局）。档位全部在日志确认（`fp16-graph` / `fp32-eager`）。
- **A/B（p50）**：`yolo` **11.37 → 24.01**（2.11×）；`total` **25.93 → 47.40**。两局差 71 秒、整机不同速（`reg` 纯 CPU 涨 1.62×），用 `reg` 归一化后 fp32 折合 `14.79 ms` → **组合省 3.42 ms**，与 D-040 离线预测的 3.6 吻合（差 5%）。帧率约 **32.8 → 37.0 fps**（归一化）。
- **首帧问题**：组合路径首帧 `yolo` **2822 / 1607 ms**，同机 fp32 只有 44.8 ms。离线复现：构造 5457 → **首帧 1590** → 第二帧 59.5（捕图）→ 9.2。根因是**原实例上的首次 fp16 forward**（`predict` 的预热跑在 deepcopy 实例上，覆盖不到）。
- **20:55 局的死法**：第 1–2 帧正常初始化（`arena_roi=[685,224,645,432]`、16 候选、conf 0.9），第 3 帧起 `observed_phase: none`、`arena_roi: null`、`candidates: 0`，后 **409 帧全 ACQUIRE/LOST**，目标冻在石盘正中 `(320.17, 220.24)`——这就是「鼠标锁在中间」。
- **修复**：构造期 `_warm_graph()` 跑 3 次（dummy 646×432 → 544×768）：首次 eager → 捕图 → replay。首帧 **1590 → 7.6 ms**，稳态 7.7–7.8 ms；构造 5457 → 7713 ms（启动多 ~1.8 s）。
- **顺带修**：`CudaGraphForward.__call__` 原来「形状不符就 release」，`local_model` 的 96×96 探针会把预热好的图白扔；改为**确认要改绑才释放**。探针后第一帧真实画面 **8.7 ms** 直接 replay，`captures` 仍 1、`fallbacks` 0。
- **未解决**：任何**新形状**的首次 eager 也要 1623 ms（一批 fp16 kernel 首次加载，D-038 记 594 个），换窗口分辨率时首帧仍会卡。目前只预热 544×768（实机三局 645/646×432 全落这里）。
- 新测试 3 项，回归 **244 项全绿**，`py_compile` / `node --check` 通过。

### 上次：`motion_params` 埋点本来就有（上轮取样取错了），补 5 项测试锁死 + 修快照拷贝（D-041）
- **订正**：上一轮说「日志盲区、`motion_params` 是 `{}`」是**错的**——我取的是每局最后一帧，而末尾几帧是 COAST/LOST 没有提交目标。实测 19:32 局 **236/313 帧有值**，含 `output_hz: 250.0` 与 `pause{enabled,rate_hz,p50_ms,sigma,max_err_px}`。埋点在 `update_position` 的两条路径（`submitted` 与 `instant`）上**早就传了 `_motion_params()`**，本轮**没有为此改一行主链路**。
- **口径写清**：`motion_params` 只在「真正提交目标」的帧非空；COUNTDOWN/COAST/LOST 帧是 `{}`（键仍在，不是缺键）。以后别拿末帧当代表。
- **唯一的实改动**：`MotionTelemetry.mark_target_submitted` 的快照从浅拷贝改成「浅拷贝 + 复制一层嵌套 `pause`」。原来 `dict(params)` 与调用方共享 `pause` 子 dict，改动参数会污染已落盘的帧。成本 ~0.3 µs/次，只影响埋点内部，**不碰控鼠与追踪**。
- **测试**：`tests/test_output_pacing.py` 新增 `MotionParamsTelemetryTest` 3 项（快照含 `output_hz`+`pause` 全键、跟随设置、`update_position` 端到端非空且字段集与 `_motion_params()` 一致）；`tests/test_motion_telemetry.py` 新增 2 项（快照隔离、无目标帧为 `{}` 且不缺键）。回归 **241 项全绿**，`py_compile` / `node --check` 通过。

### 上次：19:31 / 19:32 两局实机是 **fp32 基线**（开关没开），且整机比 17:25 慢 1.5×，不能当基准
- `runtime.execution.inference` = `{"requested":"fp32","mode":"fp32-eager","graph":null}`：两局同一进程（9568）连跑，**环境变量没生效**。`启动网页端.cmd` 里当时只有被注释的 `LIE_YOLO_HALF`、**没有 `LIE_YOLO_GRAPH` 写法** → 已补上注释开关（含回退说明）。
- **全阶段同步变慢**：`total` 35.27 → 53.09 / 51.64 ms；`yolo` 19.05 → 27.13 / 27.15；`reg` 7.62 → 11.93 / 11.37；`assoc` 5.10 → 9.04 / 8.23；连纯 CPU 的 `guard` 1.40 → 2.39 / 2.29（**+70%**），`cpu`(TSC) 32.81 → 48.63（**1.48×**），`wait` 占比仍 8%（不是抢 GIL）。离线同代码 `profile_tracker_frame --yolo` = **25.34 ms**、`detect` p50 **14.16 ms**（D-040 记 15.06）→ **不是代码回归，是整机状态**。所以这两局的 18.7 / 19.2 fps 不能用来评估 D-040 收益；A/B 必须**同一时段交替跑**。
- **日志盲区（已订正，见上一条）**：当时判成「`motion_params` 是 `{}`、`output_hz`/`pause` 查不到」是**取样错误**——埋点其实一直都有，只是我取了末帧。真正的缺口只是「没有测试锁住这两个字段」，本轮已补。
- 质量面正常：`false_lock` 空、`warnings` 空；候选框 14.65 / 14.89（17:25 是 14.45）；目标点帧间步长 p50 4.76 / 3.31 px（17:25 4.21）。

### 上次：fp16+Graph 接入主链路（默认关，`LIE_YOLO_GRAPH=1` 开）——整帧 32.2 → 23.6 ms，精度与 D-039 同构（D-040）
- 新 `tracker/yolo_graph.py`；改 `tracker/yolo_tracker.py`（`YoloConfig.graph`、缓存键带精度档、`detect` 两条实现、`_rebuild_fp32`、`inference_status`）、`tracker/yolo_motion_tracker.py`、`tools/local_model.py`、`tools/runtime_identity.py`、两个离线工具加 `--graph`。**默认行为（fp32 `predict`）一行未改。**
- **开关只有两态**：fp32 / fp16+Graph。`LIE_YOLO_GRAPH=1` 开；`LIE_YOLO_HALF=1` 自动升级成组合（单独半精度是负优化，D-038）；`LIE_YOLO_GRAPH=0` 强制 fp32。**代码里已没有「fp16 eager」这一档。**
- **为什么不能替换 `forward`**：`BasePredictor.setup_model` 每帧 `deepcopy(model)`，图绑定的权重指针跨帧就是悬空的。组合路径自己复刻 `predict` 的 letterbox + NMS（D-038 验过 fp32 0.0001 px）。
- **耗时**：整帧 `_track` **32.22 → 23.62 ms（−8.60，−26.7%）**；单次 `detect`（646×432）**15.06 → 10.89 ms**。注意整帧差额含「跳过 predict 每帧 deepcopy」，不全是图——真机看 `stage_ms["yolo"]`。
- **精度**（900 帧 / 132 初始化）：框中心 Δ p50 0.114 / p90 0.271 / max 0.853；真身选中 **0 分歧**；`ratios` argmax **0/132**；**目标点 p50/p90 0.000、max 0.250 px**；框数 899/900（仍是第 107 帧 `conf=0.1508` 的贴线框）。
- **保护**：同形状连续 2 帧才捕图 → 换 arena 自动重捕（累计 4 次封顶）→ 构图/replay/预算异常则**本帧 eager 出框**（实测 26.3 ms、框数正确）、**下一帧重建 fp32**（221 ms）并记录 `error`。一次性构图成本 **61–71 ms**（开局第 2 帧），显存 **+72 MiB**（140/196 MiB）。
- **诊断**：逐帧 `identity_diagnostics` 新增 `inference`（原有 12 键一字未动，单测锁死）；会话 `runtime.execution.inference` 记开局档位。离线整链实跑确认 132 帧全带、`shape=[512,768]`、`fallbacks=0`。
- 新 `tests/test_yolo_graph.py` 22 项，回归 **236 项全绿**；`py_compile`、`node --check` 通过。
- **待验**：实机 `stage_ms["yolo"]` 的真实增益、身份层 A/B、70 ms 构图抖动是否可接受。

### 上次：fp16 的「1 px」验完——典型只有 0.09 px、无系统偏移，对 2.7 px 预算只加 0.2%；身份层需实机 A/B（D-039）
- 新建 `tools/compare_yolo_precision.py`（`run` / `compare` / `survey` / `compare-survey`），**主链路一行未动**。
- **确定性基线**：同配置 fp32 跑两遍，900 帧、1829 个框对，框中心/目标点/诱饵 offset 全部 **0.000**——整链逐位确定，后面量到的差异只能来自 fp16。
- **真实视频整链**（`cycle_00065.avi`，132 帧初始化）：框中心 Δ p50 **0.089** / p90 0.241 / max 1.134；选中框（真身）**分歧 0/132**；`ratios` 逐框 |Δ| p90 0.0060、argmax **0/132 分歧**；白色占比 |Δ| **0.0000**；**目标点 p50 0.000 / p90 0.000 / max 0.273 px**。
- **框数**：视频里 131/132 帧相同，唯一差异是第 107 帧丢了一个 `conf=0.1508`（阈值 0.15）的贴线框，选中框未变。
- **真实游戏帧普查**（`分类/photo1` 抽样 320 帧 / 4944 框对）：**框数 320/320 帧完全一致**；Δ p50 0.092 / p90 0.245 / max 2.507；系统偏移 **0.001 px**、尺度误差 **0.006‰**（r 0.01）→ 纯随机；随机分量 0.165 px；与 conf / 尺寸几乎无关（r 0.013 / 0.063）。**D-024 那个「1/33 帧框数不同」在 320 帧里没复现。**
- **D-038 的 0.9963 px 是最坏情况**，不是典型值：对应到本轮就是「每帧最大框 Δ」的尾巴（p90 0.478、极值 1.13–2.51）。
- **身份层的洞**：这段素材只到倒计时（实心白目标），`MotionDecoder` / `MotionRanker` 从未 step。诱饵星座重放看似分歧大（offset p90 3.5 px、末帧 22 px、26/132 帧锚点数不同），但**把 fp32 框随手抖 0.1 px 的对照几乎一样（3.03 / 22.6 / 26 帧）**→ 是模块+素材的混沌，不是 fp16 特有。
- 新增 26 项测试，回归 **214 项全绿**；`py_compile` 通过。
- **建议**：可以上「fp16 + Graph」，但**按开关上、不设默认**，首局实机对比 `identity_diagnostics` 收口身份层。

### 上次：CUDA Graph 实测完，**fp32 不达标（0.5–0.9 ms）**，fp16+Graph 才达标（6.5–7.0 ms），且 fp16 单独开是负优化（D-038）
- 新 `tools/bench_yolo_cudagraph.py`：三条路径（`predict` / `eager` / `graph`）× 四层口径（端到端 / forward 墙钟 / forward GPU / CPU launch），**没动主链路**。
- **先纠正一个前提**：`imgsz=768` 不是正方形——`rect=True` 走最小矩形填充，750×500 → **512×768**、646×432 → **544×768**。图绑定形状，换 arena 要重捕（实测只要 12–14 ms）。
- **一致性满分**：graph vs eager **40/40 帧框数全同、逐框 0.0000 px、框中心 0.0000 px**，逐位相同。eager vs predict 在 fp32 下 0.0001 px（证明预处理复刻正确）。
- **fp32 空载只省 0.54 ms、负载 0.87 ms**。原因：eager 的 CPU launch（9.11）≈ GPU（10.55），完全重叠，没有空隙可省。
- **fp16 下省 6.47 / 7.03 ms**。原因：fp16 的 kernel 数 594 vs fp32 的 361（+65%，多出 NCHW↔NHWC 与 Half 版 batchnorm），CPU launch 13.34 **>** GPU 5.64，CPU 成瓶颈；图把 launch 压到 0.46。
- **坑**：`LIE_YOLO_HALF=1` 单独开会让 yolo **慢 2.9 ms**（端到端 17.27 vs fp32 14.37）。fp16 必须配 Graph 才合算。
- **建议**：不单独加 `LIE_YOLO_GRAPH`；要上就上「fp16+Graph」，但先过 fp16 的 ~1 px 框位偏移（最近邻 0.9963 px）那关，得单独 A/B 一局。

### 上次：关标签对照跑完——预览只值 0.9 ms/帧；D-036 对 reg 的收益高估已订正（D-037）
- **同 arena、同代码、相隔 3.5 小时**：13:50 开标签 646×431 = 27.0 fps，17:25 关标签 646×432 = **26.8 fps**。只有 `guard`（1.78→1.33）和 `pre`（2.38→1.99）真降了，合计 **−0.84 ms**；`yolo` 17.80→18.00、`reg` 7.65→7.58、`assoc` 3.40→3.97、`wait` 2.75→2.46。**预览最多值 0.9 ms/帧（2.7%），削自己没有下一刀了。**
- 13:45 的 1.8× 现在有三条独立证据：`yolo`（与面积无关）1.81×、`reg` 面积归一化后 1.80×、本线程 `cpu`（TSC 周期）**1.76×**。第三条最关键——只是被抢核的话 `cpu` 不该涨，它真涨了 → 整机执行速度降 1.8×（降频或 GPU 同步变慢，这份日志区分不了）。
- **订正 D-036**：`reg` 7.58 ms 里 FFT 只有 ~2.6 ms（实机同尺寸 646×432 实测 2.58，半分辨率 0.52），剩下 ~5 ms 是 warp/absdiff/dilate/subtract/blur 这些**全尺寸** pass。所以半分辨率只值 **2.0 ms（+6% → 28.4 fps）**，不是「7.44→2.3 / 32 fps」。
- 附带一条口径：同一份 `correlate` 在 750×500 上 6.93 ms、646×432 上 2.58 ms——面积差 1.35×，耗时差 2.7×。**FFT 耗时不能按面积外推。**
- 算 fps 必须**分段**：13:45 那局前 40.9 s 是 11.8 fps 的 full 帧、后 11.9 s 是 30 fps 的空转早退帧；837 帧 / 266 s = 3.1 fps 是错的。
- 修工具 bug：`analyze_stage_profile.py` 里 assoc 的结论原本是**固定文案**（无条件打印「是等不是算」），本局实测等待只占 6%，被它写反；改成按占比三档分支。

### 上次：12.6 fps vs 27.9 fps 是**同一份代码**——1.35× 面积 + 1.7× 整机争用（D-036，未改主链路）
- 手里两组实机日志（`code_sha256` 相同、相隔 5 分钟）：13:45 绑游戏窗口 12.6 fps、13:50 绑播放器 27.9/27.3 fps。`LIE_TRACK_PROFILE=1` 全程有 `stage_ms`。
- 拆账：`yolo` 输入尺寸完全相同（imgsz=768）却慢 **1.78×** —— 最干净的一条，说明不是算法退化而是整机在抢资源；`reg` 归一化后慢 1.72×、`pre` 慢 1.27×；`wait`（线程没拿到 CPU）2.56 → **15.57 ms**（占整帧 28.7%）。**不是尖峰**：`reg` 的 p10 就有 16.08 ms，`total>1.8×中位数` 仅 19 帧（4%）。
- `reg` 半分辨率 FFT 实测（`cycle_00065.avi` 60 帧）：6.93 → **1.76 ms（3.9×）**，`response>=0.3` 判定 57/57 一致，位移差 p50 1.16 / max 1.47 px。**风险不在精度而在门限**：`MIN_SHIFT_RESPONSE` 是按全分辨率峰值定的，换分辨率必须先重标定。预期 28→32 fps（常态）/ 12.6→14.7 fps（争用态）——拿到 fps，改变不了量级。
- 整盘 CUDA Graph 可行但**只能包 forward**（`non_max_suppression` 有数据相关形状，进图会错），上限估计 `yolo` 18.3 → 10–12 ms，**需实测**，先写独立测量脚本再考虑加 `LIE_YOLO_GRAPH` 开关。
- 预览：已解耦到独立线程，本机 1936×1048→720p + JPEG q65 实测 **4.4 ms/帧**（28 fps 下约 12% 一个核），**不是** 47 ms 的主犯；关标签的 30 秒对照仍值得做，用来把「我们的预览」和「游戏」分开。
- 目标点：`smooth=40 ms` 是 α-β（匀速段零稳态滞后），急转等效圆角 ≈ v×τ（200 px/s → 8 px）；`hold=2.0` 急转时最多切角 4 px。两者叠加量级 8–12 px，部分被 20 ms 前馈抵掉。**要动就单变量 A/B**。

### 上次：250 Hz 输出节拍 + 保守档停顿节奏上线，都能一键回退（D-035）
- **输出节拍 120 → 250 Hz**（默认开）：真人中位空档 4.06 ms，120 Hz tick 的下界是 8.33 ms。离线同目标对照：事件 111.3 → **196.5 /s**、空档 8.33 → **4.00 ms**，误差 p50 9.8 → 10.3 px、p90 26.6 → 27.0（噪声量级）。实机假游标实测 **250.0 tick/s**（120 档 119.5）——前提是节拍 <7.5 ms 时把系统定时器提到 1 ms，否则 4 ms 的 wait 会被凑成 16 ms。
- **停—动节奏默认开、但取保守档**：0.4 次/秒 × 60 ms（休眠占比 ≈7–9%，跟随误差 p50 +0.3 px、p90 +3 px）。实测人类签名 1.5 次/秒 × 80 ms 的代价是 p50 +2.2 px、p90 +7.6 px、17.5% 时间完全不动，**没敢直接上**。硬守卫：落后 >25 px 时不触发停顿（追不上还停手＝放弃跟随）。
- `PauseSchedule` 抽到 `tools/pause_schedule.py`（无 numpy 依赖），`track_rhythm` 转出口，测试锁死是同一个类。节拍用绝对截止时间推进（目标提交的 `notify_all` 会把 wait 提前唤醒，固定 sleep 会漂到 15–30 Hz 且不均）。
- 新配置键：`mouse_output_hz` / `mouse_pause_enabled` / `mouse_pause_rate_hz` / `mouse_pause_ms` / `mouse_pause_sigma` / `mouse_pause_max_err_px`；网页端新增「输出节拍」滑块与「停—动节奏」开关 + 两滑块，状态行显示节拍与累计停顿次数。
- 新增 `tests/test_output_pacing.py` 8 项，回归 **176 项全绿**；`py_compile`、`node --check`（页面 JS）通过。
- **实机未 A/B**。回退：`mouse_output_hz=120`、`mouse_pause_enabled=false`。

### 上次：两局新测谎是「纯追踪」样本——画像不能重算，但量出了跟随器的节奏差距（D-034）
- 数据事实：两局各只有 4 次点击，且全是 UI 点击（开局原地点击 + 结尾 (1272,1063) 收尾），切段后 **0 条可用 Stroke**。价值在连续追踪：134.0 s / 122.2 s、250 Hz（空档 p50 4.06 ms），补上了上一局被轮询率卡住的采样率。
- 三局节奏签名一致（两局新数据差异 <12%）：停顿 **1.50 / 1.51 次/秒**、停顿时长中位 80/86 ms、静止占比 **16.4% / 18.1%**、反向 1.92/1.71%、曲率 55/47。停顿到达近似泊松（IOI p50 466 ms、均值 667 ms），时长 lognormal（中位 80、p90 205、max 448）——两个参数就能复现。
- 同目标模拟（目标 = 真人轨迹降到 15 Hz 取整）暴露三条**结构性**差距：① 事件节拍 8.3 vs 4.1 ms（120 Hz tick 决定，输出插值到 250 Hz 可修）；② 停顿 0.25 vs 1.50 次/秒、静止 2.4% vs 16.4%（连续伺服不会停）；③ 反向 8% vs 1.9%、曲率 85 vs 55（动作层自加）。
- 补丁实测：250 Hz 输出 → 事件 183.8/s、空档 4.3 ms，代价 0；停顿模型 → 1.54 次/s、17.6%，代价跟随误差 +1.9 px；两者叠加最接近（164.9/4.3/1.54/17.6 vs 真人 143.7/4.1/1.50/16.4）。**都还没上线**。
- 口径警告：目标代理 = 真人游标（比真目标滞后），前馈在这套代理上必然过冲——关掉前馈反向从 7.95% 掉到 1.80%，**不能**据此判定该关前馈。
- 修 2 个 bug：`PauseSchedule` 判定顺序写反（冻结只维持 1 个 tick，计划 181 次只剩 34 段）；`simulate` 误差统计用 mask 后下标配 mask 前索引。新增 `tools/track_rhythm.py` + 11 项测试，回归 **168 项全绿**。
- **代码已托管**：<https://github.com/xiaoxinlxx/mousegame>（142 个文件 / 1.6 MB，公开仓库）。只收代码、文档、记忆与轻量日志；`分类/`(14 GB)、`train/`、`models/`、`weights/`、`outputs/sessions/`、`*.avi|mp4|pt|onnx` 由 `.gitignore` 排除。推送需系统代理 `127.0.0.1:7897`（已写进 `.git/config`），或双击 `同步到GitHub.cmd`。**以后每次修改都要同步**（已写进 `AGENTS.md` 工作流程第 6 条）。

### 上次：真人画像三段式落地并启用（D-033）
- 用户跑了 2 局「鼠标点击」+ 1 局真机测谎：116 次点击 → 145 个子动作，画像首次有实测数据（时长饱和曲线 T0=0.050 / Tinf=0.573 / D0=143 px、弧偏 −0.022±0.163、时间占比 0.18/0.30/0.52、按住 106±18 ms、点前停 119±99 ms、过冲 7%、抖动 0.29 px）。`web_settings.json` 已启用 `outputs/human/human_profile.json`。
- 修 4 个度量/模型错误：T 的起点要止于最后一次位移（`move_duration`，点前停留单列 119±99 ms）；弧偏峰值未平滑（0.05→0.08）；传送门 20 px 过冲被算成 300 px；PAVA 把中段压平（200 px 少算 40%）→ 换 3 参数饱和曲线。
- 修 2 个真 bug：`_match_arc` 把缩放 clamp 到 ≥0，负弧偏被拉直；弧偏/时长按 tick 重抽（120 Hz 每帧换一个弯法，±40°）→ `ARC_RESAMPLE_S=0.40`、`jitter_scale=0.25`。
- 揭示读回噪声混淆：日志 `cursor_point` 带 ~2 px/帧误差，同一算法日志 12.50%/254 vs 模拟 3.60%/515——D-029/D-030 的曲率结论约 2/3 来自读回。回归 157 项全绿。

### 上次：贴近静默已实装——反向 −47%、曲率 −27%，代价 +1.2 px 系统性滞后（D-030）
- 需求来自 D-029 的判断「参照贴近后会停住，我们在原地来回修」。实现：`BezierMotion` 新增 `HOLD_ENTER_PX` / `HOLD_EXIT_PX` / `HOLD_MAX_TARGET_SPEED`（**代码默认 0 = 关闭**）。误差进入保持带即**冻结位置**（上层因此不写游标，真静默），涨到退出带才恢复，两带之间滞回；释放时立即重建路径，避免沿旧路径爬。
- **顺带推翻了一条成因判断（比改动本身重要）**：把「游标 = 目标」的理想跟随也量了一遍——bezier 的目标路径曲率 **464.7** 比游标 **277.8** 还高，说明后端已把输入抖动削掉约 40%；参照那边目标 144.5 → 游标 128.9 只削 11%，因为**它的目标点本来就干净**。**「原地来回修」的主因是目标点估计，不是动作层。**
- 离线回放（`tools/sweep_settle_hold.py`，settle=4.5 对齐实机；回放器自检：关闭时误差 p50 7.81 vs 实测 7.81）：2/4 档在局一拿到反向 10.41→**5.32%**、曲率 310.2→**217.6**、方向一致性 49.6°→**37.4°**、静止帧 0.9%→7.9%、写游标 88.8%→69.7%；代价误差 p50 7.81→**9.06**、≤8 px 51.0%→42.5%。局二复核同向：反向 8.72→4.81、曲率 255.3→186.1、方向 42.4°→29.7°、误差 7.71→8.94。
- 误差 p90 基本不变（18.87 vs 19.10）——代价是**系统性 1.2 px 滞后，不是偶发尖峰**，不会造成脱靶尖峰。
- 停顿结构：2/4 在局一产生 171 次停顿，p50 **33 ms**、p90 75 ms，仅 **4.9%** 发生在目标 >100 px/s 时——是分段微动作，不是卡顿。
- 冷启动坑：速度门限只看 EMA 会让高速目标在开机头几帧被误判成慢（实测 4 次误静默全在 t≈0），改为 `max(EMA, 最近一次原始速度)`。
- 实机配置已置 `mouse_bezier_hold_px=2.0 / exit=4.0 / max_speed=150`；**关闭只需把 hold_px 改回 0**。后端已从 `abcurves`（上次 A/B 残留）切回 `bezier`——静默只对 bezier 生效，`ABCurvesMotion` 是模型驱动，截断输出会让状态与位置脱节。
- 回归 **84 项全绿**（新增 `tests/test_bezier_hold.py` 8 项）。未做真机 A/B。

### 上次：两局实机对照（bezier vs abcurves）——同族不同调，bezier 更接近参照；abcurves 冷启动有硬伤（D-029）
- 数据：`session_20261129_225546_1`（bezier 385/419 帧）与 `session_20261129_225628_2`（abcurves 342/381 帧），其余参数完全一致。**顶层 `requested_algorithm` 两局相同，模式要看逐帧 `motion.motion_backend`。**
- 新增 `tools/compare_session_paths.py`（自动识别本机 `motion.*` 与参照 `shape_track`+`screen_point` 两种格式；曲率、反向密度做长度归一化，避免帧率混淆）+ `tests/test_compare_session_paths.py`（6 项），回归 **76 项全绿**。
- 先排除三个混淆：① 初始条件不同（贝塞尔开场就在目标上，ABCurves 从 276 px 外冷启动），全程路径不可比；② 帧率 17.5 vs 18.3 vs 参照 27–32 fps，按帧的转向角不可横比；③ `cursor_point` 带 `cursor_age` 抖动，把参照的光滑路径按同抖动重采，反向率 1.77%→**7.52%**——**绝对反向率跨来源不可比**。
- 稳态（跳过前 3 s，同采集流程）：反向率 **10.2% vs 13.4%**（+31%）、曲率 **259.7 vs 333.9 °/100px**（+29%）、速度 p90 318 vs 390、静止帧 1.8% vs 0.3%、误差 p50 **7.81 vs 9.14 px**、≤8 px 52% vs 39%。宏观一致（增益都≈1.0，路径倍数 1.05 vs 1.13），细纹理 ABCurves 系统性更躁。
- **ABCurves 冷启动是缺陷不是风格**：误差 277 px 持续约 1.3 s，单帧最大位移 **481 px**（9251 px/s），8 帧 >50 px。根因 `motion_backends.py:922`——`_stabilized_model_delta` 只在目标速度 >120 px/s 时限幅，冷启动目标静止则不设限；且实际喂给模型 276/4 ≈ **69 counts**，而类注释自己写了实测只到 **25 counts**。离线同参数复现：误差降到 45 px 后爆到 168 px（单步 124 px）。
- 与参照轨迹（按我方采样条件重采后）：方向一致性 **参照 9.6°/10.1° vs 我们 36.2°/39.9°**，曲率 **94/116 vs 260/334**，0.3 s 绕行比 **1.03/1.04 vs 1.35/1.28**。**两后端之间的差距远小于与参照的差距——换后端不是主要矛盾。**
- 待确认：参照日志的 `screen_point` 可能是意图点/滤波输出而非读回的真实指针；若如此，其 1% 反向率有一部分是日志口径差异，现有数据无法判定。

### 上次：换 ORT 不提速，但 eager 地板被 CUDA Graph 打掉——裁剪 256 把 yolo 从 11.2 压到 3.6 ms（D-028）
- 背景是分析 `UnifiedMonitor`（ONNX Runtime + DirectML）后，我曾推断「9.5 ms 地板是 PyTorch 的，换后端能到 30 fps」。**实测证伪一半。**
- 三后端同输入 `512×768` 裸前向（独立进程）：PyTorch-CUDA **8.55**、ORT-DML(numpy) **8.79**、ORT-DML(IOBinding+同步) **8.67**、ORT-CPU 59.07。**DirectML 不快。** 计时陷阱：`run_with_iobinding` 返回≠算完，不拷回输出会量出 1.51 ms 的假数。
- 但尺寸扫描揭示了真因：**PyTorch eager 有约 8.3 ms 硬地板，与输入尺寸无关**（384×192 仍 8.42）；**CUDA Graph 后降到 2.94**、**DirectML 无地板（2.43）**。地板是「每层一次 kernel dispatch」，不是算力、不是后端。
- 连带修正两条旧结论：**D-026「矩形输入省 12%」前提错误**（`imgsz=768` 本来就喂 `512×768`，auto-letterbox 已按比例裁剪，钩子实测确认）；**D-027「缩输入不省」只在 eager 下成立**。
- 全帧降分辨率**彻底关闭**：384×256 框中位数 **0**、命中 7.9%；288×192 命中 **0%**。目标太小，模型按 768 训的。
- 唯一可行路径已离线验证：**预测位置附近取 256×256 裁剪、1:1 尺度送检 + CUDA Graph**。精度 60 帧解码空帧 0、中心偏差 p50 **0.61 px**、**max 1.29 px**（比全帧更好）；端到端（预处理+前向+解码+NMS+同步）**3.63 ms**。对照：同裁剪走 `predict()` 8.62、全帧 `predict()` 11.17。**净收益 −7.5 ms。**
- 不选 ORT 的理由：256 档 DML 2.54 vs Graph 2.92 基本同档，但换 ORT 要自写 letterbox/解码/NMS，Graph 只替前向一段。
- **未实装**：需要「目标离开裁剪窗 / 刚出现无预测位置 / 诱饵抢窗」的处理逻辑，属结构性改动。
- 下一步：实机 `yolo` 22.92 ms 里离线只解释得了 11.17，**约 11.8 ms 是争用/等待**。裁剪后争用占比会升到 76%，必须先把争用定性（关网页标签跑 30 秒看 assoc 尖峰是否消失）。

### 上次：重训不可行——前向有 8.5-9.5 ms 固定地板（D-027，局部已被 D-028 修正）
- 用户判定 `train/` 不是想要的结果，并问「重训能达到 30 帧率吗」。**答：不能。** 本轮把「模型能省多少」量到了地板。
- 方法：绕过 `model.predict()` 全部包装（无 letterbox/NMS/Results），裸 `net(tensor)` + `cuda.synchronize()`，8 预热 + 20 取样取 p50，单进程单模型。

  | 模型 | 参数量 | 768×512 | 320×256 |
  |---|---|---|---|
  | `lie_yolo11s`（现役） | 9.4M | 9.48 ms | 8.54 ms |
  | `yolo11n` | 2.6M | 8.67 ms | 9.06 ms |
  | `yolo26n` | 2.6M | 12.16 ms | 12.59 ms |

- 三条硬结论：①参数砍 3.6 倍只省 **0.81 ms**；②输入缩到 1/6 像素**不省反而变慢**（固定开销主导，非 FLOPs）；③`yolo26n` 比现役 `11s` **慢 28%**——YOLO26 结构在本卡不友好，这也解释了之前从 `yolo26n` 微调出来的权重为何要 9.67 ms，**用户「train 不是想要的结果」的判断在硬件层面成立**。
- 顺带量出 `predict()` 包装价码：裸前向 9.48 vs 完整 11.55–11.83，**约 +2.1 ms**（letterbox + NMS + 结果对象）。
- 30 fps 的账（33.3 vs 实机 50.28，缺 17 ms）：`reg` 13.81→约 8（半分辨率 FFT，省 6）、`assoc` 8.72→约 1（纯等待，省 7.7）、`yolo` 22.92 里裸前向只占 9（其余是包装 2 + 争用 12）。**前两笔做完 ≈ 27 fps，三笔都做完才谈 30+。**
- **换权重这条路已收线**：数据集、权重、训练脚本全部清理，默认权重仍是 `models/lie_yolo11s.pt`，`train/` 恢复原样未被引用。
- 另有一条与帧率无关但值得留的实测：在留出集（226 帧 / 58 cycle，与训练集 cycle 零交集）上，曾训出的权重把「每帧框数 15→1、中心误差 4.22→0.50 px」——精度收益是真的，但不改变帧率结论。

- 整帧层面同样无收益：合成 ROI `_track` 21.97→20.75 ms（−1.2 ms），实机约 48 ms ≈ 20.8 fps。**换模型值 +1.5 fps，到不了 30。**
- **局部修正（见 D-028）**：本条测出的「8.3 ms 地板」只在 eager 执行下成立，CUDA Graph 或 DirectML 下地板消失（384×192 可到 2.4–2.9 ms）。「换更小架构只省 0.81 ms」在地板消失后不再适用；「缩输入不省」也只在 eager 下成立。

### 上次：识别提速第二步——50 ms 里有 28 ms 不是我们的代码（D-025）
- 用户重启后带 `LIE_TRACK_PROFILE=1` 打了一局（`session_20261127_133600`，1224 帧 / 63.9 s）。**本局实际跑的是平滑 120 ms**（`web_settings.json` 里是上一轮的 120，不是约定的 40），已改回 40。
- 实机：`infer p50 48.91 / p90 63.60`，`c2r p50 49.35`，20.1 fps（`target_fps=60`，采集不是瓶颈）。逐阶段：guard 2.08 / pre 2.76 / **yolo 22.92** / **reg 13.81** / **assoc 8.72** = 50.28。
- 空载（同 ROI、真 YOLO、14 候选、单线程）：1.20 / 2.16 / **12.87** / **6.60** / **0.49** = 21.98（44.7 fps）。**差值 +28.3 ms = 单帧 56% 的争用与调度**。
- `assoc` 的 8.72 是**等待不是计算**：p50 5.70（空载 0.49），19.0% 的帧 >15 ms 且**严格每 5 帧（≈264 ms）一次**，与候选数无关（13/16/18 框分别是 7.91/9.08/9.23）。`reg` 末尾释放 GIL 的 cv2 调用之后，线程重拿 GIL 的时间被记进了 assoc。
- 已证伪：**GC**（模拟等量分配，gen0/1/2 = 602/54/5 次，assoc 不变、无尖峰）、**预览编码**（copy+绘制+resize720p+JPEG q65 = 4.07 ms/帧，仅占单核 8%）、**采集 20 fps 硬上限**（不存在）。
- 新增 `cpu` / `wait` / `assoc_cpu` 计时（本线程 CPU 取 `QueryThreadCycleTime` 的 TSC 周期；`time.thread_time` 在本机粒度 15.6 ms，不可用）与 `analyze_stage_profile.py` 的「等待 vs 计算」一节；回归 **70 项全部通过**。

### 上次：识别提速第一步——把 47 ms 拆开（D-024）
- 用户定「先按 40 来，后面走识别提速」。目标 19.5 → 30 fps，即每帧 51 → 33 ms。本轮**只测量、只加观测手段，没改任何默认值**（未移动真实鼠标）。
- 新增 `tools/profile_tracker_frame.py`：用与实测石盘同尺寸（751×501）的合成 ROI 把 tracker 置成 ACTIVE，重复跑 `_track`，给出逐阶段耗时 + cProfile 明细。空闲 GPU 下：`guard` 1.0 / `pre` 1.9 / `yolo` 13.3 / `reg` 6.5 / `assoc` 0.5 = **22.9 ms**（理论上限 44 fps）。
- 检测器扫描（真实帧，11 个检出）：768/fp32 11.29 ms 11 框；768/fp16 10.55 ms 11 框（中心偏差 ≤0.2 px）；**640/fp32 8.24 ms 但只剩 8 框（丢 3 个）**；640/fp16 10.13 ms 8 框。33 帧复核：fp16 相对 fp32 −12%，1/33 帧框数不同，中心偏差 p95 0.28 px。
- 结论：**imgsz 640 不能用**（模型按 768 训练，直接丢候选）；**FP16 只值 12%**，做成开关 `LIE_YOLO_HALF=1` 不设默认（1/33 帧框数变化，对 beam 身份判别有风险）。
- 关键发现：**实机 47 ms 与离线 23 ms 差 24 ms，不在这条跟踪路径里**。旁证：同进程两个 YOLO 实例交替推理，单次从 11.5 ms 涨到 85 ms——GPU 争用能把推理放大一个量级，实机是边跑游戏边推理（待实机数据确认）。
- 新增 `LIE_TRACK_PROFILE=1` 逐阶段计时（写入 `motion.stage_ms`）+ `tools/analyze_stage_profile.py`（含“栈外 = infer − total”归因）；`启动网页端.cmd` 已默认打开该开关，排查完注释掉即可。`execution` 快照新增 `half` / `track_profile`。回归 **69 项全部通过**（新增 2 项计时开关测试）。

### 上次：目标点平滑三档实机验收（D-023）
- 用户用 40 / 80 / 120 ms 各跑一段（`session_20261126_163846`，58 MB / 10019 帧）。本轮**纯离线分析**，未移动真实鼠标。
- 先把一次会话切成 4 段（`--split-param target_smooth_ms`）：40 ms 167.6 s → 80 ms 99.3 s → 40 ms 46.8 s → 120 ms 140.1 s。**第一段 40 ms 其实是站街**（目标速度 p90 19.8 px/s、误差恒为 5 px 死区半径），真正的 40 ms 证据只有 46.8 s 那段；三段工况（目标速度 p50 79.7 / 123.1 / 151.3 px/s）不同，直接比总均值不可靠。
- 新增 `tools/sweep_target_smooth.py`：同一条真实轨迹上只改 τ 回放，帧层 + tick 层一起出数。三份轨迹（我方全段、对方慢局、对方快局）的帧误差 p50 分别为 τ=0：6.00 / 3.41 / 3.45；τ=40：6.32 / 4.30 / 4.47；τ=80：7.07 / 5.64 / 5.98；τ=120：7.28 / 6.32 / 7.31。tick 层“单步 ≥2 px 的反向率”对应 23.29→17.53→13.52→12.06%（我方素材）。
- **度量口径修正**：真实输出是整数像素，低速时逐 tick 高频偏离 / `|Δv|` / 加速度全是量化噪声——τ 从 0 拉到 120 它们一动不动（p50 恒 0.411、p95 恒 148.3）。改用“单步 ≥2 px 的方向反向率”才看得见差异。
- 关键分解（对方慢局轨迹，同一口径）：对方本色 p50 3.37；我们 **τ=0 @30.3 fps 3.12**（mean 4.41 vs 对方 16.38）；τ=40 @30.3 fps 3.98；**τ=0 @19.5 fps 4.30**；τ=40 @19.5 fps 4.69。即：**同帧率下我们不做平滑就已优于对方**；帧率单项 1.18 px，比 40 ms 平滑的 0.86 px 更大。
- 结论：40 ms 是拐点（反向率 −25%），80/120 只再降 4 个百分点却多花 1.4–3 px；**滑块到此为止，剩下的差距只能在识别链上找**。回归 **67 项全部通过**（新增 `tests/test_compare_split.py` 4 项）。

### 上次：贝塞尔目标点平滑（α-β）+ 网页滑块（D-022）
- 用户选择“先走 3”：先做低强度目标点平滑，实机跑两局再评估是否改识别帧率。本轮**只做离线回放，未移动真实鼠标**。
- 实现（`tools/motion_backends.py::BezierMotion`）：α-β 临界阻尼滤波（`alpha=1-exp(-dt/τ)`、`beta=alpha²/(2-alpha)`），`dt` 走真实时间轴；只在收到新测量时更新；同一测量值持续 0.15 s 视为静止并收敛（否则永久停在目标后方 τ×v）；新息 >150 px 视为重锁直接重置；前馈速度改用平滑位置差分；死区吸附前要求平滑器已收敛。
- 顺带修掉一个时钟 bug：前馈速度 EMA 复用了 `_velocity_stamp_s`，而同 tick 的 `set_target_velocity` 已推进它，导致增益只剩 0.8%、`_ff` 卡在 22 px/s（200 px/s 的目标被误判静止而提前吸附）。改用独立时钟。
- 结果（慢局 154058 / 快局 154756，1.8×、lead 20 ms，旧值 = 平滑关）：50 ms 转向 p90 **14.0°→12.5° / 12.5°→11.3°**；换向率 5.2%→4.3% / 5.0%→4.1%；tick 级高频偏离 p50 1.414→**1.333** / 1.667→**1.491**；代价是误差 mean 5.17→5.54 / 5.92→6.25 px。
- 强度扫描：40 ms 抖动 −6%；80 ms 抖动 −25% 但 `circle` 误差 13.4→**42.0 px**；120 ms 抖动 −29%、`circle` →69.6 px。结论：**这是旋钮不是修复**，越平滑越切弯；真正差距仍是帧率（同一轨迹 30 fps p50 3.22，19.5 fps 4.60–4.99）。
- 证伪并撤销：滞后补偿系数、α-β-γ、外推带加速度、最小步长透传门控、路径形状参数复用（实测 81% 的重建路径 <12 px 走直线，零影响）、用 α-β 的 v 状态做前馈。
- 验证：`py_compile`、网页内嵌 JS `node --check` 通过；**63 项 unittest 全部通过**（新增 5 项 `tests/test_bezier_target_smooth.py`）。

### 上次：与对方成品程序同口径对比 + 修正贝塞尔被“轨迹速度”污染的单位（D-021）
- 用户用慢/快目标各跑一局（`154058` 慢、`154756` 快），又用对方成品程序跑了两局（`155504` 慢、`155237` 快），反馈对方“效果很好”。本轮**纯离线分析**（未移动真实鼠标），新增 `tools/compare_with_reference.py` 把四份会话放到同一把尺子上。
- 关键结论：**跟随算法不输，差距在输入帧率。** 把我们自己的贝塞尔喂到对方同一条真实轨迹上：30 fps 下 p50 **3.22 px / ≤8 px 81.6%**（对方 3.66 / 87.4%）；降到我们的 19.5 fps 后 p50 变为 5.74（K=2）／4.60（K=4）。链路对比：我方 19.2–19.7 fps、推理 p50 50–51 ms；对方 30.3 fps、处理 p50 31 ms、采集→结果 39 ms。
- 顺带查出并修掉一个真 bug（D-021）：`speed_scale`（网页“轨迹速度”）污染了物理单位——staleness 用运动时钟（1.8× 下 51 ms 被算成 92 ms），越过 0.08 s 门限后**外推被整段关掉**，落点退回陈旧目标；外推位移多推 80%；pace 的物理速度被放大 1.8 倍（`PACING_MAX_STEP_PX=16` 实际成了 28.8 px/tick）。改为“内部速度=真实 px/s、位移=speed×真实 dt”，并把 `PACE_GAIN` 由 2.0 重扫到 **4.0**（旧值 2.0 的等效增益其实是 3.6）。
- 效果（同一条对方轨迹）：19.5 Hz 下 p50 **9.09→4.60 px**、≤8 px **41.2%→69.4%**；30 Hz 下 3.30→3.22。我方两局重放：慢 6.32→**5.66**、快 6.32→**6.00**（我方目标流本身抖动更大）。合成场景（K=4）：const200 4.97/3.00、const400 9.26/8.00、circle 13.44/13.16、sine 19.13/15.35、steps 16.63/0.00，空转 0.0–1.5%、帧内脉动 1.0–1.8×。
- 对比中量到的两个次级差异：①对方 `shape_track` 目标点自身高频偏离 p50 0.80–0.88 px，我方 1.67–1.70 px（对方 tracker 输出更平滑）；②对方光标比其目标更平滑（50 ms 转向比值 0.75），我方 0.95–1.43（检测抖动被透传到光标）。α-β 目标点平滑实测能把这比值压到 0.44–0.55，但误差 +1 px，**默认不启用**（D-021 已记录）。
- 验证：`py_compile` 通过；**58 项 unittest 全部通过**（新增 3 项 `tests/test_bezier_units.py`，在旧语义下会有 2 项失败，确属有效回归）；对比结果落盘 `outputs/reference_vs_ours.json`。

### 上次：贝塞尔消除 21 Hz 顿挫——逐 tick 连续重规划 + 双前馈递送（D-020）
- 用户贴出实机会话 `outputs/sessions/session_20261126_150011_3_20261126_150011_22764.jsonl`（`bezier`、1.8×、前馈 75 ms、外推 100 ms、死区 4.5 px），反馈“**还是有点不流畅**”。本轮**只做离线回放，未移动真实鼠标**，实机手感待确认。
- 定位：不是“跟不上”，而是**每识别帧一顿一冲**（该会话约 21 Hz）。旧实现每帧把整条路径规划到一个冻结落点，光标 2–3 个 tick（约 20 ms）走完、剩余约 26 ms 站着不动；再叠上 `_target_speed_now()` 的速度在帧内线性衰减，形成第二个脉冲源。实测该日志：空转 35.5%、帧内脉动 **11.8×**、|Δv| p95 379 px/s/tick、换向率 21.5%、50 ms 转向 p90 17.1°。
- 修复（`tools/motion_backends.py::BezierMotion`，D-020，6 个开关均可单独回退，`--legacy` 一键回退）：①目标在动时每 tick 重规划（`CONTINUOUS_FOLLOW`）；②目标在动时不再叠梯形曲线，按“速度前馈 + 误差比例”递送（`CONTINUOUS_PACE`，`PACE_GAIN=2`）；③递送速度 `PACE_SLEW_S=0.08` 一阶平滑；④帧内保持速度、停更 0.15 s 才衰减（`NET_SPEED_HOLD_S`）；⑤落点按“测量已过去多久”外推且与 lead 解耦（`FF_EXTRAPOLATE_AGE`，上限 0.08 s）；⑥单 tick 弧长硬上限 16 px（`HARD_STEP_CLAMP`），删掉 `progress>=1` 瞬移分支。
- 结果（离线回放同一份日志，lead 20 ms，旧值 = `--legacy`）：

  | 指标 | 旧（D-019） | 新（D-020） |
  |---|---|---|
  | 空转率（目标动、光标不动） | 35.5% | **10.1%** |
  | 帧内脉动 | 11.8× | **1.8×** |
  | 单 tick \|Δv\| p95 | 379 px/s | **240 px/s** |
  | 换向率 | 21.5% | **9.4%** |
  | 50 ms 转向 p90 | 17.1° | **12.9°** |
  | 跟随误差 mean | 3.03 px | 5.09 px |

- 残余空转已核实是“死区吸附”：剩余 10.1% 里 70% 发生在误差 <5 px，误差 >10 px 的真停顿只剩移动 tick 的 1%。
- 合成场景（lead 20 ms，空转% / 帧内脉动 / \|Δv\| p95 / 误差 mean）：const200 49.1→**4.0** / 1.0→1.3 / 480→**240** / 5.62→**4.01**；const400 48.2→**0.2** / 1.0→1.2 / 840→**240** / 6.52→8.50；circle 26.2→**0.0** / 107.4→**1.0** / 1565→**132** / 10.52→15.04；sine 41.5→**2.3** / 3.1→**1.1** / 1320→**360** / 7.59→20.82；steps 14.8→**0.0** / 1.4→2.0 / 639→**360** / 0.29→6.91。
- 前馈提前量重扫（新代码）：lead 0/20/40/60/80 → 用户日志误差 4.89/5.09/5.21/5.30/5.30，帧内脉动 2.3/1.8/1.8/1.7/1.6。外推已与 lead 解耦，lead 不再买精度、只买平滑；**代码默认 60→20 ms**，`web_settings.json` 同步为 20（用户其余设置 1.8× / 外推 100 ms / 死区 4.5 px 保留）。
- 十项已证伪的假设已写入 D-020（pursuit 追赶、加速度限幅、落点平滑、只降 lead、净位移速度窗口、误差项二次平滑、加大前馈位移上限、`PACE_GAIN` 4/6/8、递送速度二次 EMA 等），**不要重复尝试**。
- 新增工具 `tools/analyze_smoothness.py`：空转率、帧内脉动、单 tick |Δv|、换向率、50 ms 方向稳定性、对**插值真值**的分速度段误差（避免用上一帧陈旧目标算误差而误判预测有害）。
- 验证（2026-11-26，纯离线）：`py_compile` 通过；**55 项 unittest 全部通过**（既有 49 + 新增 6 项 `tests/test_bezier_continuity.py`，5.4 s）；新增测试断言：移动目标零空转、帧内脉动 <2×、不重复外推、停车过冲 <15%、`--legacy` 复现顿挫、静止目标不外推。
- 已知取舍：持续高速曲线误差比旧版大（sine 7.6→20.8、circle 10.5→15.0、const400 6.5→8.5、steps 0.3→6.9 px）；旧值低是“冲到滞后落点后站住”换来的（circle 旧版帧内脉动 107×）。本轮明确**流畅优先**，是否接受待用户实机判断。

### 上次：贝塞尔贴脸死区——消除实机抖动（D-019）
- 用户实机反馈（D-018 版本）：**“能跟上了，但是抖动还是存在”**。本轮只在离线侧定位并修复，**未移动真实鼠标**，实机效果待确认。
- 定位：在真实素材 `cycle_00065`（60 fps、目标中位位移 0.33 px/帧）上，光标进入目标附近后出现 **35% 输出 tick 位移为 0、相邻 tick 方向变化 p90 = 90°** 的“走 1 px—停—换方向”颗粒；根因是整数坐标下的贴脸逐帧追打，对应 PLAN 阶段 D 写明但贝塞尔侧漏做的“<8 px 微修正死区”。
- 修复（`tools/motion_backends.py::BezierMotion`，D-019）：新增 `SETTLE_PX`（默认 3.0）与 `SETTLE_MAX_TARGET_SPEED`（45 px/s）——误差 ≤ 死区且目标基本静止时直接吸附，离开 `max(1.5×死区, 4 px)` 立即重建；另加 1 px 目标噪声死区 `NOISE_DEADBAND_PX`。
- 结果（离线，旧值 = `outputs/code_backup_20261126_b/` 回放）：
  - `cycle_00065` 1.0×：mean 17.39→**15.86**，p50 2.34→**0.62 px**，p90 4.70→**1.39 px**，末端 2.29→**0.67 px**，方向变化 p50/p90 **90°/90°→0°/0°**；1.5×（用户实机倍率）mean 13.44→**12.64**，p50 1.51→**0.62**。
  - 静止目标 + 1.5 px 检测抖动：光标位置变化次数 **452→43（−90%）**；2.5 px 幅度 563→73。
  - 持续移动场景（const200/const400/circle/sine/steps）指标**完全不变**（目标速度 >45 px/s 不触发吸附）。边界：静止目标吸附后 0 次移动、终点误差 0.0 px；慢速 30 px/s 平均误差 0.38 px 无台阶；200 px/s 不被吸附。
- 五项已证伪的抖动假设已记录在 D-019（paced 速率平滑、前馈用滤波速度、终点平滑、前馈距离门限、提高重规划门限），均已撤销/默认关闭，避免重复尝试。
- 网页端：`bezier` 模式下新增“贝塞尔贴脸死区”滑块（0–8 px，默认 3.0，配置键 `mouse_bezier_settle_px`），damped/abcurves 下隐藏。
- 验证（2026-11-26，纯离线）：`py_compile`（motion_backends / input_controller / web_gui_server）通过；内嵌 JS `node --check` 通过；**49 项 unittest 全部通过**（既有 43 + 新增 6 项 `tests/test_bezier_settle.py`，约 5.5 s）；设置读写与范围钳制（3.0 / 5.5 / 99→8 / −1→0）实测通过。
- 备份：本轮修改前源文件已复制到 `outputs/code_backup_20261126_b/`。

### 上次：贝塞尔后端接入速度前馈 + paced 弧长递送（D-018）
- 用户澄清：要按 `PLAN_跟随效率优化.md` 优化的是**贝塞尔模式**（上一轮 C/D 的优化落在阻尼后端）。本轮只改 `BezierMotion`，未改阻尼与 ABCurves 的行为，**全部离线验证，未移动真实鼠标**。
- 改动（`tools/motion_backends.py`）：①速度前馈 `aim = target + v_filtered×lead(60ms)×ramp`，上限 min(60px, 距离×0.9)；②提交速度先过 0.12 s 低通并只做门控，目标 0.12 s 未更新即撤销前馈；③按弧长 paced 递送 `max(自然时间曲线, 目标速度×2.0×dt)`，静止目标保留 D-014 的梯形缓起缓停；④剩余 >32 px 且目标在动时给追赶下限 `min(1600 px/s, 剩余/0.10 s)`；⑤修正速度估计基准（仅目标变化时刷新，旧实现高估 3–4 倍、时长长期卡在 0.45× 下限）。
- 结果（离线，bezier mean px，旧值由 `outputs/code_backup_20261126/motion_backends.py` 回放）：const200 21.89→**13.57（−38.0%）**、const400 29.87→**11.52（−61.4%）**、circle 40.19→**16.49（−59.0%）**、sine 26.30→**18.72（−28.8%）**、cycle_00065 20.88→**17.39（−16.7%）**；≤8px 分别 6.2→**90.6%**、0→**87.5%**、0→**45.8%**、18.3→**37.0%**、83.3→**91.5%**。
- 分段达标：const200 150–300 段 −45.9%、const400 >300 段 −70.2%、circle >300 段 −61.6%、sine 150–300 段 −30.8%。
- 退化项（如实记录）：`steps`（0.5 s 瞬移 150 px）18.46→**27.15（+47.1%）**，原因是旧的 0.09 s 瞬移来自被高估 3–4 倍的速度压缩；修正后按人味梯形走 0.20 s。是否要为大位移另开快速档：**待确认**。
- 未达标项：PLAN 阶段 D 的“0–150 px/s 段 p50 ≤5 px”在 `sine` 上为 7.34 px（0–50 段）/5.10 px（50–150 段），**未全部达成**，其余场景（steps 0.00、cycle 0–50 段 2.33）达标。
- 验证（2026-11-26，纯离线）：`py_compile` 通过（motion_backends / input_controller / web_gui_server）；网页内嵌 JS `node --check` 通过；**43 项 unittest 全部通过**（既有 34 + 新增 9 项 `tests/test_bezier_follow.py`，约 5.2 s）。
- 网页端：贝塞尔模式下也显示“速度前馈 / 前馈提前量 / 目标停更外推”（ABCurves 仍隐藏）；`_create_motion` 为 bezier 传入同一套前馈配置。
- 报告：`outputs/motion_mode_comparison_*.html/.metrics.json` 已用新默认值重跑 6 份（5 个合成场景 + cycle_00065）。

### 上次：按 PLAN 执行阶段 A/B（埋点+延迟拆解）、E（harness）、C/D（前馈+外推）
- 用户要求按 `PLAN_跟随效率优化.md` 继续优化。本轮完成 A/B/E 全链路段与 C/D 的阻尼后端优化；**全部为离线验证，未移动真实鼠标，实机验收待做**。
- 阶段 A（新增 `tools/motion_telemetry.py`，D-015）：`MotionTelemetry` 记录 capture → infer_done → target_submit → cursor_write；`SessionJSONLWriter` 以每帧一行写入 `outputs/sessions/`，30 帧或 0.5 s flush，`end_session` 写 footer 并 close，`atexit` 兜底。`SessionLogger` schema 3→4，新增 `motion` 字段，写盘在会话锁外；`MouseFollower` 新增 `get_latency_status()`，`/api/status` 增加 `motion_latency`。
- 阶段 B（新增 `tools/analyze_session_latency.py`）：输出 infer / capture_to_result / submit_to_cursor 的 n/mean/p50/p95/max，并与对方 p50 36.6 / p95 49.1 / infer 24.6 ms 对照；同时给出 overall 与分段跟随误差。用合成会话（明确标注非实机）跑通：481 帧、capture_to_result p50=35.0、submit_to_cursor p50=5.0 ms。
- 阶段 E（D-017）：`compare_motion_modes.py` 可直接读会话 JSONL、输出 UnifiedMonitor 同口径指标（mean/p50/p90/≤8px/≤16px + 速度分段）、回放语义补齐目标速度 EMA 与 coast；新增 `tools/synthetic_scenes.py`（const200/const400/circle/steps/sine）补齐大位移工况。`--disable-feedforward` 精确复现旧基线（cycle 11.05、const200 23.28），确认口径未漂移。
- 阶段 C（D-016）：`HumanizedMotion` 增加目标速度前馈（lead 默认 60 ms、速度死区 60–140 px/s、位移上限 min(60px, 距离×0.9)、静止后 0.06 s 衰减）与起步初速匹配；`MouseFollower` 增加目标速度 EMA 估计、80 ms 停更外推（上限 24 px）以及 4 个新配置键。F7/总开关/结束取消路径未被改动。
- 阶段 D：误差分段增益已实现（>32 px 全速 / 8–32 px 线性 / <8 px 0.55）但**默认关闭**——对照实验显示其全面略差（const200 16.8 vs 14.2；steps 保持抖动 25.11 vs 23.89）。
- 网页端：阻尼模式下新增“速度前馈”开关、“前馈提前量”与“目标停更外推”滑块；切到 bezier/abcurves 时自动隐藏并禁用（两者不消费目标速度）。
- 结果（damped、30 fps 目标采样、120 Hz 步进、种子 2026、速度 1.0×）：
  - const200 23.28→**14.13（−39.3%）**；const400 39.63→**22.37（−43.6%）**；circle 64.09→**39.06（−39.1%）**；sine 40.59→**23.86（−41.2%）**；steps 26.53→25.67（−3.2%，p50 4.47→3.00）。
  - 分段：const200 的 150–300 px/s 段 **21.27→11.38（−46.5%）**；const400 的 >300 px/s 段 **37.76→19.76（−47.7%）**，均超过计划“≥30%”目标。
  - `cycle_00065`（小目标素材）：11.05→**11.11（+0.5%，持平）**，p50 2.15→2.16，≤8px 90.5%→90.0%，终点 1.80→**1.50 px**。四组归因显示退化来自前馈（+0.06 px），外推单独使用反而更优（10.86）。
- 验证（2026-11-26，纯离线/模拟，未移动真实鼠标）：`py_compile` 通过（input_controller / motion_backends / web_gui_server / compare_motion_modes / motion_telemetry / analyze_session_latency / synthetic_scenes）；网页内嵌 JavaScript `node --check` 通过；**34 项 unittest 全部通过**（既有 19 + 埋点 10 + 前馈/外推/时间线 5，约 5.0 s）。
- 备份：修改前的四个源文件已复制到 `outputs/code_backup_20261126/`（项目无版本控制）。

### 上次：档案补齐——PROJECT.md 收录跟随效率优化计划
- 用户指出 `PLAN_跟随效率优化.md` 只在 `STATUS.md` 有记录、`PROJECT.md` 未收录，要求先补齐档案再继续实机测试。
- 修改 `PROJECT.md` 三处（仅文档，未改代码）：①「本次实现范围」新增该文档的产出说明与“仅学习与规划、未修改任何代码”；②「后续路线」新增子节「并行的效率优化计划」，记录对方标杆数据、我方对比结论、与阶段 0–5 的从属关系（不替代、不提前，A/B/E 可作为阶段 1 的量化基础设施）及现有可复用的 `tools/record_status.py`；③「验收标准—待确认」新增“是否采用该计划的对标口径作为正式验收标准”。
- 核实：`outputs/stage0_damped_status.jsonl`（53937 条）确为 0.25 s 间隔的粗粒度 `/api/status` 采样，不含逐帧链路埋点，与 `PLAN` 阶段 A 的判断一致。
- 未修改 `DECISIONS.md`（本次无新的技术决定，只是档案同步）与 `HANDOFF.md` 的当前状态（下一步仍为 `bezier` 实机首测）。

### 上次：学习 UnifiedMonitor 并制定跟随效率优化计划
- 用户提供 `C:\Users\admin\Desktop\maple\UnifiedMonitor`（闭源 exe + 加密 .mxdm 模型）与其成功运行记录 `D:\Downloads\session_20261126_101937_...json`（真假图形，2677 帧），要求学习并提出优化计划（执行可由他人完成）。
- 量化标杆（从记录解析）：链路 ~35 fps、推理 mean 24.6 ms、端到端采集→结果 p50 36.6 ms；spin-orbit 连续跟踪 2676/2677 帧零 >60 px 跳变；HumanPursuitFilter 60 Hz×2 子步递送；跟随误差 mean 5.5 px / p50 2.8 px / 93.4%≤8 px，其中 0–300 px/s 段 p50 ≈3 px，>300 px/s 段降至 46.2%≤8 px（共同薄弱段）。记录含恒定 ~113 px Y 偏移（疑似刻意悬停，待向对方确认）。
- 结论：我们推理（CUDA 12.3 ms）已快于对方，差距在数据基础设施（无全链路埋点/会话记录/量化验收）、速度前馈与递送策略。计划分六阶段：A 埋点与会话记录 → B 延迟拆解 → C 连续目标+速度前馈 → D paced 修正+误差分段增益 → E 离线回放 harness（与对方同口径指标）→ F 推理优化（ROI/FP16/分阶段，可选）。
- 产出 `PLAN_跟随效率优化.md`（含各阶段验收标准、疑点风险）；未改任何代码。

### 上次：贝塞尔模式升级为多段样条 + 非线性变速（D-014）
- 用户要求暂停 ABCurves 抖动调优（挂起，配置与抑振措施保留），转而改进贝塞尔模式；确认需求为“多阶贝塞尔 + 非线性变速”。
- 修改 `tools/motion_backends.py` 的 `BezierMotion`：单条贝塞尔 + 二次 ease 升级为——多段三次贝塞尔样条（按距离 1–4 段，锚点随机侧偏，端点切线 C1 连续）+ 梯形速度曲线（加/减速段占比每次随机 0.12–0.30，慢起步—巡航—慢停下，速度连续）+ 弧长重采样（速度不受曲率影响）+ 目标移动时时长压缩（>60 px/s 按 `1/(1+speed/900)`，下限 0.45×）。
- 接口完全不变（`BezierMotion(start, rng)`），`MouseFollower` 与网页端无需改动；`web_settings.json` 未变。段数阈值、margin、时长公式、压缩系数均为实验值，待实机标定。
- 新增 2 项测试：非线性速度曲线端部缓行（起步/收尾 < 峰值 40%、峰值 > 均值 1.2×）、长距离多段曲率；并把路径点数断言改为兼容 12 点下限。
- 纯离线动态仿真（30 fps 采样、速度 1.5×，未移动真实鼠标）：中速摆动 mean 16.8 px、高速反向 1 次、停止 0.1 s 残余 0 px；1 Hz 圆周 mean 48.2 px（快速绕圈响应仍有限，待实机评估）；`cycle_00065` 上 bezier mean 19.62→21.28 px，无实质退化。
- 验证（2026-11-26）：`py_compile` 通过；19 项 unittest 全部通过，耗时 4.981 s。
- 当前网页服务是否已加载本轮代码：待确认；需用 `启动网页端.cmd` 重启并重新绑定窗口后，切换到 `bezier` 模式实测。

### 上次：ABCurves 抖动追加限幅修正（D-013）
- 用户反馈 D-012 后光标仍有左右抖动。离线对比确认仅低通（0.50/0.15）时模型爆发段单步增量可远超目标自身移动量，往返分量仍穿透到光标；完全禁用动态模型位移虽零抖动但跟随误差不可接受（1 Hz 圆周 52 px）。
- 修改 `tools/motion_backends.py`：动态跟踪阶段在自适应低通后追加单步限幅——模型位移增量不得超过 `目标速度 × dt × 1.0 + 0.5 px`；低通系数收紧为同向 0.40 / 反向 0.10。限幅只在动态段生效，终点/静止路径不受影响，精确落点逻辑未改。
- 修改 `tests/test_motion_backends.py`：抑振对照的 raw 实例同时关闭限幅，隔离验证低通效果。
- 纯离线动态仿真（用户当前 1.5× / 2.5× / 5.0；30 fps 目标采样；未移动真实鼠标）：1 Hz 圆周平均加速度 95,992→22,640 px/s²、高速反向 1 次；中速摆动高速反向 17→8 次、平均加速度 30,871→13,139 px/s²、停止 0.1 s 残余 11.6→5.1 px；快速摆动平均加速度 49,089→30,010 px/s²、停止残余 10.5→2.8 px。作为代价，三段移动平均误差分别变为 27.7 / 29.4 / 53.4 px，待实机确认取舍。
- `cycle_00065.avi` 同条件离线重跑无退化：`abcurves` 平均误差仍为 15.52 px（damped 11.05 px），报告和指标 JSON 已更新。
- 验证（2026-11-26，模拟 Win32/纯数学仿真，未移动真实鼠标）：Python 语法检查通过；17 项 unittest 全部通过，最新耗时 5.102 s。
- 当前网页服务是否已加载本轮代码：待确认；需用 `启动网页端.cmd` 重启并重新绑定窗口后实测。若仍抖动，优先降低“模型时间倍率”；若稳定但偏慢，再小幅提高“轨迹速度”。

### 上次：ABCurves 动态抖动 / 过冲抑制
- 用户将网页端三项拉到上限（轨迹速度 2.0×、模型时间倍率 8.0×、追赶增益 20.0）后，实机仍感觉跟不上持续变化的图形。参数含义：轨迹速度=全局响应倍率；模型时间倍率=学习模型轨迹纹理播放速度；追赶增益=当前位置向最新识别目标的指数收敛速度。
- 定位到两个瓶颈：原实现在距离最新识别目标 36 px 时无条件下切换到终点阻尼，目标持续移动时会把光标锁在已经滞后的上一帧目标附近；原追赶公式未乘网页速度，速度滑块不能加速追赶本身。
- 修改 `tools/motion_backends.py`：ABCurves 记录最近目标变化速度；目标速度 > 120 px/s 时不进入/会退出终点校正，保持“模型纹理 + 追赶”的动态跟踪；目标停止后才进入阻尼终点吸附。追赶项改用 `catchup_gain × dt × 网页速度`，使速度滑块同时作用于模型与追赶。120 px/s 为实验阈值，待实机标定。
- 修改 `tools/web_gui_server.py`：补充三项参数说明，明确速度滑块同时作用于模型播放与追赶、追赶增益过高可能过冲或抖动。
- 修改 `tools/compare_motion_modes.py` 报告说明：ABCurves 只有目标基本停止且接近后才由阻尼校正接管。
- 新增 2 项回归：`test_moving_target_stays_in_dynamic_tracking_until_it_stops`（快速移动中不进入终点锁定，停止后仍精确吸附）与 `test_speed_scale_also_accelerates_catchup_response`。
- 纯离线动态仿真（当前三项上限；移动目标按 30/60 fps 采样，未移动真实鼠标）：移动段平均误差相对优化前约下降 22%–69%。示例：30 fps 1 Hz 圆周 61.9→25.6 px，30 fps 快速直线 59.3→25.0 px；60 fps 快速直线 60.0→18.8 px。停止 0.1 s 后残余误差在测试路径上为 0–8.2 px。
- `cycle_00065.avi` 同条件离线重跑无退化：`abcurves` 平均误差仍为 15.52 px（优化前一轮同为 15.52 px），`damped` 11.05 px；报告与 `outputs/motion_mode_comparison_cycle_00065.metrics.json` 已更新。
- 验证（2026-11-26，模拟 Win32/纯数学仿真，未移动真实鼠标）：Python 语法、网页内嵌 JavaScript `node --check` 通过；16 项 unittest 全部通过，最新耗时 4.905 s。
- 当前网页服务是否已加载本轮代码：待确认；需用 `启动网页端.cmd` 重启并重新绑定窗口后实测。

### 上次：F7 同一局内暂停 / 恢复
- 用户反馈第一次 F7 停止后，第二次 F7 无法恢复。定位为旧 `check_interrupt` 只将 `interrupted` 置为 `True`，正常清除仅发生在 `reset_for_new_game`，并非识别或轨迹后端故障。
- 修改 `tools/input_controller.py`：新增 `_interrupt_hotkey_down`，在按下边沿切换暂停/恢复；持续按住不重复切换。暂停和恢复都清空旧目标，恢复后等待最新识别目标并从真实指针位置重建轨迹；暂停期间工作线程继续轮询热键。
- 修改 `tools/web_gui_server.py`：热键说明及状态标签明确“松开再按一次恢复”。未修改 `web_settings.json`、识别算法或模型。
- 新增 `test_f7_second_press_resumes_current_game`：验证第一次按下停止且无残留输出、持续按住不自动恢复、松开再按恢复并到达目标、恢复后持续按住不反复暂停。
- 用户补充要求保留“第二局自动恢复”。确认原有 `on_game_ended` / `reset_for_new_game` 清除中断的路径未被破坏，并新增 `test_new_game_automatically_resumes_after_f7` 覆盖“第一局 F7 暂停 → 结束无残留 → 第二局无需按键自动跟随”。
- 验证（2026-11-26，模拟 Win32，未移动真实鼠标）：`py_compile` 通过；网页内嵌 JavaScript `node --check` 通过；14 项 unittest 全部通过，最新复跑耗时 4.562 s。
- 当前服务是否已加载新代码：待确认；若仍是旧进程，需用 `启动网页端.cmd` 重启并重新绑定窗口。真实 F7 手感待用户实测。

### 上次：ABCurves 模式响应优化（解决实机"慢半拍"反馈）
- 用户在 `滑鼠001 (1).html` 第一档实机测试 ABCurves 1.5× 速度后反馈"总是慢半拍"。
- 测量定位（`abcurves.load(seed=2026)`，目标 25/100/200 counts）：模型有 ~300 ms 模型时间死区（期间输出恒为原点），随后爆发式跳动、过冲、中途停顿；25 counts（约 100 px）到达 98% 需 ~0.68 s。每次 `advance` 仅提交 1 个样本。
- 结论：Continuous Planner 的绝对位置输出不适合直接承担跟踪节奏，确定"模型负责轨迹纹理、追赶负责响应节奏"的混合设计（见 DECISIONS D-009）。
- 修改 `tools/motion_backends.py`：`ABCurvesMotion` 新增 `time_rate`（默认 2.5，模型时间加速，与速度滑块叠乘）与 `catchup_gain`（默认 5.0 1/s）；光标改为"上一位置 + 模型位移增量 + 一阶追赶量"累积推进；提交样本按时间戳插值。`catchup_gain=0` 回到纯模型行为便于对照。
- 修改 `tools/input_controller.py`：新增 `mouse_abcurves_time_rate`、`mouse_abcurves_catchup_gain` 配置（含读取、缓存键）。
- 修改 `tools/web_gui_server.py`：ABCurves 选中时显示两个新滑块（模型时间倍率 0.5–8.0、追赶增益 0–20）。
- 优化后离线对比（cycle_00065，同条件重跑）：`abcurves` 平均误差 52.94 → 15.52 px，≤5px 占比 70.5% → 84.1%，收敛 0.35 s（原窗口内不收敛），终点最大误差 8.85 → 2.87 px，保持抖动 50.4 → 10.4 px；仍略逊于 `damped`（11.05 px / 89.4%），差距主要在末端阻尼阶段均摊。
- 大距离实测（静态 600 px）：纯模型 2.4 s 才接近目标（中途漫游/过冲），混合模式 0.63 s 完成。
- 验证：`py_compile`、`node --check` 通过；12 项 unittest 全部通过（含新增"追赶加速收敛""死区期间输出连续"两项）。
- 网页服务已用新代码重启并重新绑定游戏窗口；服务随会话结束会退出，重启用项目内 `启动网页端.cmd`。

### 上次：cycle_00065.avi 三种模式同条件离线对比
- 用户确认 `cycle_00065.avi`（900 帧 @60 fps，750×500）为离线测试素材；该视频无标定真值文件，准确率口径统一为“光标到识别目标的距离”，三种模式接收完全相同的目标序列。
- 先用现有管线 `tools/track_video.py` 导出 `outputs/cycle_00065_session.json`（132/900 帧识别激活，目标活动范围约 26 px，无大跳变）。
- 新增 `tools/compare_motion_modes.py`：按真实 `MouseFollower` 工作线程语义（120 Hz、1.0×、种子 2026、目标丢失丢弃 motion、ABCurves 缓存 rebase）重放同一目标序列，输出 HTML 报告（轨迹/误差曲线 + 汇总表）到 `outputs/motion_mode_comparison_cycle_00065.html`。
- 对比结果（离线仿真，未移动真实鼠标）：
  - `damped`：平均误差 11.05 px / RMS 40.46 px / ≤5px 占比 89.4%；接近响应 75 ms、收敛 233 ms；段末终点误差均值 1.80 px（最大 2.87）。
  - `bezier`：平均 19.62 px / RMS 57.63 px / ≤5px 82.6%；响应 150 ms、收敛 383 ms；终点 2.26 px（最大 3.79）；保持抖动 14.3 px。
  - `abcurves`：平均 52.94 px / RMS 115.83 px / ≤5px 70.5%；接近响应 392 ms 且窗口内未收敛；终点 3.56 px（最大 8.85）；保持抖动 50.4 px。
- 初步结论：该素材（小幅度快速修正场景）下 `damped` 精度与延迟明显最优；`abcurves` 在当前 4 px/计数实验初值下不适合小目标修正，像素/计数标定与实机评审待做；素材不含大位移/大弧线场景，贝塞尔与 ABCurves 的长距离自然度尚无法据此评判。

### 上次：三种轨迹测试模式
- 用户确认 `滑鼠001 (1).html` 第一档为安全测试场景。
- 修改 `tools/input_controller.py`：新增 `mouse_motion_backend` 选择、实验后端状态与失败回退；默认仍为 `damped`。
- 新增 `tools/motion_backends.py`：`bezier` 模式适配 HumanCursor 的 MIT 贝塞尔算法；`abcurves` 模式接入官方 Continuous Planner 并加入阻尼终点校正。
- 修改 `tools/web_gui_server.py`：新增三种轨迹模式选择、运行状态显示，保留拟人总开关与速度滑块。
- 新增 `.venv` 隔离实验环境、`requirements-abcurves.txt` 与 `third_party/ABCurves` 固定提交最小运行时；核心识别环境未改动。
- 新增 `tests/test_motion_backends.py` 与 `tests/test_mouse_follower_safety.py`；未改动模型权重、识别算法及既有用户配置值。

### 历史工作（来自项目工作日志）
- 2026-11-05：修复网页启动脚本选错 Python 和浏览器过早打开的问题，新增服务就绪后打开浏览器。
- 2026-11-10：在 Python 3.12 环境切换至 CUDA 推理，历史实测 RTX 2060 上 GPU 推理约 12.3 ms/帧。

## 正在进行
- **真人画像（D-032 → D-033）**：录制 → 学习 → 复现三段已落地并有真人数据。三份录制（250 Hz，249 Hz 实测达成）：
  两局点击（37 + 85 次）→ `outputs/human/human_profile.json`；一局 111 s 连续拖拽（真机测谎）→ `trace` 子命令。
  **画像已启用**（`mouse_bezier_profile`），参数全部来自实测：时长饱和曲线 T0=0.050 s / Tinf=0.573 s / D0=143 px、
  弧偏 −0.022±0.163、时间占比 0.18/0.30/0.52、按住 106±18 ms、点前停 119±99 ms、过冲率 7%、抖动 0.29 px。
  旧公式 `0.12+D/1800` 在 150 px 上偏快 **1.9 倍**、800 px 以上反而偏慢（D-032 的「3 倍」是示例参数算的，已订正）。
- **目标点噪声预算（D-031）**：`tools/analyze_target_point.py` 把「框中心 / 实际测量 / 输出」三级分开量。两局实测 6.38→2.69 px、4.28→3.05 px；滤波已达前沿（等价比 τ=76/51 ms，标称 τ 仅 28 ms）。同一目标对照：框中心抖动 1.37 px 且相对形状质心有 **5.28 px 系统性偏差**，白色质心 0.65 px。→ 目标点的下一步只能靠**分割掩膜**，动作层/滤波层到此为止。
- 贝塞尔后端：D-018“能跟上了”→ D-019 贴脸死区 → D-020 消除 21 Hz 顿挫 → D-021 单位修正 + `PACE_GAIN=4` → D-022 目标点平滑（可调旋钮），五轮均为离线验证。**瓶颈已确认换位到识别链**（D-023/D-024/D-025 三轮量化）：跟随算法同帧率下已优于对方，差距全在帧率与推理成本。
- 用户实机配置（`web_settings.json`）：`bezier` + 速度 **1.8×** + 前馈提前量 **20 ms** + 目标停更外推 **100 ms** + 贝塞尔死区 **4.5 px**（用户自调）+ **目标点平滑 40 ms**（D-022 新增滑块）；`mouse_abcurves_time_rate=1`（与档案早期记录的 2.5 不同，来源仍待确认）。
- 阻尼模式前馈（D-016）已离线验证，待实机手感确认；ABCurves 抖动调优按用户要求挂起（D-012/D-013 措施保留）。

## 当前节点
- 阶段：阶段 0 实机测试中 + 阶段 1 量化基础设施已落地（A/B/E）。damped 完成一轮实机基线；bezier 已完成“跟上”（D-018）、“抗抖”（D-019）、“消除顿挫”（D-020）、“单位修正+增益重扫”（D-021）、“目标点平滑”（D-022）五轮改造，D-023 实机三档验收后平滑定在 40 ms；**现在在第三轮识别提速（D-024 拆项 → D-025 定量争用）**。
- 网页服务：用户已重启并跑过一局（`session_20261127_133600`），`LIE_TRACK_PROFILE=1` 生效，`execution.track_profile=true`；8088 常驻，改代码后仍需重启加载。
- 验证结果（2026-11-26，均未移动真实鼠标）：
  - `py_compile` 通过：`tools/input_controller.py`、`tools/motion_backends.py`、`tools/web_gui_server.py`、`tools/compare_motion_modes.py`、`tools/compare_with_reference.py`、`tools/motion_telemetry.py`、`tools/analyze_session_latency.py`、`tools/analyze_smoothness.py`、`tools/synthetic_scenes.py`。
  - `node --check` 通过：网页内嵌 JavaScript（抽取 script 块校验）。
  - `.venv\Scripts\python.exe -m unittest discover -s tests`：**70 项全部通过**（约 10 s；含流畅度不变量 6 项、单位一致性 3 项、目标点平滑 5 项、会话切段 4 项、计时开关 3 项）。
  - 五套度量工具：`tools/analyze_smoothness.py`（内部 120 Hz tick 视角）、`tools/compare_with_reference.py`（与对方同口径 + `--replay` + `--split-param`）、`tools/sweep_target_smooth.py`（同轨迹扫平滑强度）、`tools/profile_tracker_frame.py`（单帧逐阶段耗时 + cProfile，可 `--sweep` 扫 imgsz/精度）、`tools/analyze_stage_profile.py`（汇总会话里的 `motion.stage_ms` 并算「栈外」开销）。
  - 官方 ABCurves v2.0.0 最小运行时加载与模型哈希校验通过。
- 代码默认：`mouse_feedforward_enabled=true`、`mouse_feedforward_lead_ms=20`、`mouse_error_tier_enabled=false`、`mouse_target_coast_ms=80`、`mouse_bezier_settle_px=3.0`、`mouse_target_smooth_ms=40`（D-022）、`motion_session_log_enabled=true`；贝塞尔内部常量 `PACE_GAIN=4.0`（D-021 重扫）、`PACE_SLEW_S=0.08`、`PACE_SPEED_SMOOTH_S=0`、`NET_SPEED_HOLD_S=0.15`、`FEEDFORWARD_MAX_LEAD_TIME_S=0.08`、`PACING_MAX_STEP_PX=16`、`TIER_MAX_SPEED=1600`、`VELOCITY_FILTER_S=0.12`、`SETTLE_PX=3.0`、`SETTLE_MAX_TARGET_SPEED=45`、`SETTLE_CONVERGE_PX=0.5`、`NOISE_DEADBAND_PX=1.0`、`AIM_SMOOTH_S=0`、`TARGET_SMOOTH_S=0.04`、`TARGET_SMOOTH_STATIC_S=0.15`、`TARGET_SMOOTH_RESET_PX=150`、`TARGET_SMOOTH_LAG_FACTOR=0`（均为实验值）。
- 对比数据已落盘：`outputs/reference_vs_ours.json`（四份会话的帧率/误差/方向/死帧）、`outputs/sweep_smooth_163846.json`（τ=0…120 的帧层 + tick 层扫描，D-023）。
- `tools/compare_motion_modes.py` 的报告仍是 D-019 时重跑的 6 份（`outputs/motion_mode_comparison_*`），**D-020 之后尚未重跑**；需要引用时先重跑。
- 实机手感、真实延迟分布与量化阈值：待确认；离线结果不能替代实机验收。

## 下一步
0. **真人画像已启用，第一次实机看的是三件事**（不是手感，是硬指标）：
   ① **脱靶次数**——时长从 0.287 s 拉到 0.509 s（300 px），跟随平均慢 20 ms 量级，短距修正变慢；若脱靶明显上升，
   把 `mouse_bezier_profile` 清空即可回到旧轨迹，是单键回退。
   ② **有无「每帧换一个弯法」的抽动**——D-033 把弧偏改成 0.40 s 保持，回放反向率 3.57→3.03%，需实机确认观感。
   ③ `stage_ms` 是否变化（不应变，画像只在动作层）。
   想看纯参数对照的话，`python tools/human_profile.py sim --profile outputs/human/human_profile.json --from x,y --to x,y`
   可以离线出一条轨迹，与旧公式逐点比。
0a. **节奏差距已补上（D-035，已上线，待实机 A/B）**：
   - **250 Hz 输出节拍**：控制律按 250 Hz（4 ms）推进，不是插值——插值会把每 tick 最后一笔推迟到 tick 末尾（平均 +4 ms 延迟），离线对照看不见这 4 ms。节拍 <7.5 ms 时自动 `timeBeginPeriod(1)`，否则 4 ms 的 wait 会被凑成 16 ms（比 120 Hz 还慢）。假游标实测 250.0 tick/s。**回退：`mouse_output_hz=120`。**
   - **停顿模型**：已上线但取保守档 0.4 次/秒 × 60 ms（≈7–9% 静止、误差 p50 +0.3 px），**不是**人类签名的 1.5 × 80 ms（那是 17.5% 静止、p50 +2.2 / p90 +7.6 px）。落后 >25 px 时不触发。**回退：`mouse_pause_enabled=false`。**
   - 实机要看：① 阶梯感是否消失；② 脱靶次数是否上升（停顿会让恢复后欠账）；③ `stage_ms` 是否变化（不应变）。
   - **反向/曲率（8% vs 1.9%）不单独立项**：它主要是前馈在「代理目标」上的过冲，换真目标未必成立，先不动。
0b. **先裁决 D-031 的两条模型级路线**（其余所有优化都建立在目标点不改善的前提下）：
   - **A. 分割模型**（YOLO-seg）：掩膜→质心，同时拿到「抖动 −2 倍」和「消 5.3 px 系统偏差」，但要标注、训练、重标定身份评分 36 维特征。
   - **B. 不做模型**：接受 2.7–3.0 px 输出抖动，把剩下的功夫放在手感与真机 A/B 上（D-030 那条）。
   - 原「裁剪 256 + CUDA Graph」**不能按原计划做**：256 裁剪里通常只剩 1–2 个框，`DecoyConstellation`/`ratios` 要整盘 ≥3 个框，诱饵身份会直接失效。
1. ~~对照跑一局~~ **已做完（D-037）**：关标签 26.8 fps vs 开标签 27.0 fps，预览只值 0.9 ms/帧（`guard` −0.45、`pre` −0.39、`wait` −0.3）。**争用来自游戏本身，削预览到此为止。**
2. **削自己（按 D-037/D-038 重排）**：~~`yolo` CUDA Graph~~ **已测完，单独上不达标**（fp32 只省 0.5–0.9 ms）。要动 yolo 只能是「**fp16 + Graph 一起上**」（端到端 14.4 → 10.8，省 3.6 ms），且先要验 fp16 的 ~1 px 框位偏移对目标点的影响 > `pre` 复用灰度（2.8+2.1→约 2.5）> `reg` 半分辨率 FFT（**已降级**：实机只省 2.0 ms / +6%）。注意：`imgsz` 矩形输入那条已撤销（D-028），不要再试；「按面积外推 FFT 耗时」也已在 D-037 证否；`LIE_YOLO_HALF=1` 单独开是负优化（D-038）。
3. **30 fps 的天花板要说清楚**：yolo 单项在争用下 23 ms，33 ms 预算装不下；要 30 fps 只能换推理成本更低的模型（重训 11n / TensorRT 导出），属另一个量级的工程，**待用户决定是否投**。重训**不改算法**（D-026）：接口 `detect() -> N×5` 之后的链路一行不用动，但候选集稳定性 / 框中心精度 / 置信度标定三项必须用 33 帧对照重测；且仓库内**无数据集、无标注、无训练脚本**，真实代价在数据侧。
4. 平滑档位仍是 **40 ms**（D-023）；本局因设置残留跑成了 120，已改回。80/120 不必再试。
5. 每局都留日志并跑 `python tools/analyze_stage_profile.py` + `tools/compare_with_reference.py`；用新默认值重跑 6 份 `compare_motion_modes` 报告（替换 D-019 时期）。

## 阻塞与待确认
- **整盘 CUDA Graph 已实测（D-038）：单独上不值得。** fp32 下只省 0.5–0.9 ms（eager 的 CPU launch 9.11 ≈ GPU 10.55，完全重叠，没有空隙）；**fp16 + Graph 才省 6.5–7.0 ms**（fp16 的 kernel 数 594 vs 361，launch 13.34 反超 GPU 5.64）。D-028 里「裁剪 256 + Graph → 3.63 ms」不能拆开算成 Graph 的功劳——那是**裁剪**把计算量砍掉的。整盘（512×768）就是 GPU 10.5 ms 的硬成本。
- **`LIE_YOLO_HALF=1` 单独开是负优化（D-038）**：端到端 17.27 vs fp32 的 14.37，**慢 2.9 ms**。fp16 把 GPU 砍到 5.6 却把 CPU launch 抬到 13.3，eager 下等于「算得快但喂不快」。只有配 CUDA Graph 才变成 10.80 ms。
- **那 11.8 ms 争用已定性（D-036/D-037）**：是「游戏在跑」导致的整机执行速度下降约 1.8×（`yolo` 面积无关却慢 1.81×、`reg` 面积归一化后 1.80×、本线程 `cpu` 1.76×），不是预览（关标签只省 0.9 ms），也不是某段代码退化。**所以别再往「削争用方」上花时间。**
- **主瓶颈：识别帧率 + 推理延迟**。我方 19.5 fps / infer p50 47 ms / capture→result 51 ms，对方 30.3 fps / 31 / 39 ms。同一条真实轨迹上，我们 τ=0 在 30.3 fps 下 p50 3.12 px（优于对方 3.37），降到 19.5 fps 就是 4.30 px——**帧率单项 1.18 px，比 40 ms 平滑的 0.86 px 更大**。
- **47 ms 里有 ≈24 ms 不在跟踪器内，待实机数据定性（D-024）**：离线整条 `_track`（751×501 ROI、空闲 GPU、含真 YOLO）只有 22.9 ms——yolo 13.3 / reg 6.5 / pre 1.9 / guard 1.0 / assoc 0.5；实机却是 47.1。旁证：同进程两个 YOLO 实例交替推理，单次从 11.5 ms 涨到 85 ms，GPU 争用足以放大一个数量级。已上线 `LIE_TRACK_PROFILE=1` + `analyze_stage_profile.py`，等一局带 `stage_ms` 的日志即可判定是 GPU 争用、CPU 争用还是线程排队。**在拿到这份数据前不要动默认值。**
- **imgsz 640 已证伪（D-024）**：真实帧上 640 只检出 8/11 个框，目标候选所在那批框丢失。**模型按 768 训练**，不要再尝试降分辨率换速度——D-028 进一步确认：全帧降到 384×256 框中位数归零、288×192 命中 0%。~~FP16（`LIE_YOLO_HALF=1`，−12%）仍可用但默认关~~ → **D-038 实测：fp16 单独开是负优化（慢 2.9 ms），只有在 CUDA Graph 下才划算**，见上。
- **矩形输入这条已撤销（D-028）**：`imgsz=768` 本来就按长宽比喂 `(1,3,512,768)`，D-026 的「省 12%」前提是错的，不要再实装 `imgsz=(512,768)`。
- **目标点平滑档位：数据已给完，只差一句实机手感（D-023）**。同轨迹扫描（我方全段 + 对方两局轨迹）显示 τ 的收益在 40 ms 饱和、代价单调上升：40 ms 反向率 −25%（23.29→17.53%）、p50 +0.32 px；80 ms +1.07 px 只再降 4 个百分点；120 ms p50 7.28、≤8 px 剩 53.5%。同帧率下我们 τ=0 的 p50 3.12 px 已优于对方 3.37，**说明跟随算法不再是差距来源**。默认 40 ms 的理由是命中框 30–60 px、亚像素级误差不影响命中；若用户对 40 无感，应设 0/20。
- **逐 tick 抖动指标在整数输出下失效（D-023）**：高频偏离 p50、`|Δv|` p95、加速度在 τ=0…120 上**完全不动**（整数量化的 1,0,1,0 交错把它们淹没）。评价平滑只能用“单步 ≥2 px 的方向反向率”或 50 ms 尺度转向；`analyze_smoothness.py` 里的 `reversal_pct` / `dir50` 也应按此口径解读，别拿它跟 D-022 之前的 hf 数值横比。
- **`steps`（150 px 瞬移）mean 16.63 px**：单位修正后 16 px/tick 的硬限幅才真正生效（以前是 28.8），150 px 需 10 个 tick（≈83 ms）。是否为大位移单独放宽上限待确认，不要直接改默认。
- **流畅度 vs 精度取舍（D-020 遗留）**：持续高速曲线误差仍大于旧版（sine 19.13 vs 旧 7.59），旧值低是“冲到滞后落点后站住”换来的（circle 旧版帧内脉动 107×）。当前口径为流畅优先。
- **流畅度 vs 精度取舍：待用户确认**。D-020 在用户日志上把顿挫指标改善 3–4 倍，但持续高速曲线误差变大（sine 7.6→20.8、circle 10.5→15.0、const400 6.5→8.5、steps 0.3→6.9 px）。若用户认为“跟得紧”更重要，应回调 `PACE_GAIN`/`PACE_SLEW_S` 并接受脉动上升；两个目标无法同时最优，需要一次实机裁决。
- 流畅度的量化验收阈值（帧内脉动 ≤2×、空转率 ≤15%、50 ms 转向 p90 ≤15°）是本轮自定的**工程参考值**，未获用户确认；PLAN 里原有的“0–150 px/s 段 p50 ≤5 px”口径与流畅度指标不同源，不要混用。
- **真人画像（D-033）的三个已知边界**：① 过冲只看得见「冲过头又拉回」，冲到哪点在哪点算 0（固有盲区，别当绝对值）；
  ② 方向分桶样本极不均（E 62 / W 35 / NW 15 / SW 12 / 垂直只有 8），垂直桶的弧偏 0.011±0.195 **不可用**，已回退全局；
  ③ 录制没有按住左键（111 s 里只有两次 90 ms 点击），所以这段是「光标悬空追踪」，是否与真实拖拽手感一致**待确认**。
  `pynput` 仍未装（pip 超时），走 250 Hz 轮询——会漏掉采样点之间的微过冲，过冲检测偏保守。
- **日志游标含约 2 px/帧的位置误差（D-033）**：同一个算法，日志读回是反向 12.50% / 曲率 254，离散模拟只有 3.60% / 515；
  给真人轨迹注入 σ=2 px 噪声就能复现到 10.2% / 233 / 转角 25.8°。**所以 D-029/D-030 里「我方曲率是参照 2 倍、反向 9 倍」
  这类结论要打折重读**，其中约 2/3 可能来自读回而不是动作层。要把这条钉死，需要在同一帧里读两次 `cursor_point` 或直接记录
  `SetCursorPos` 的调用参数（待定，成本很低）。
- **停—动节奏（D-035）的已知代价**：离线单调——0.3/60 → 0.4/60 → 0.6/60 → 1.5/80 的静止占比 6.0/7.1/8.7/17.5%，跟随误差 p50 +0.3/+0.3/+1.3/+2.2 px。真实测谎局里目标是持续移动的，静止的那段时间是**纯欠账**；判负就关（`mouse_pause_enabled=false`），别调 `max_err`。
- **250 Hz 的实机开销未测**：`_write_cursor` 每次是 `SetCursorPos` + `mouse_event` 两条调用，250 Hz 下 500 次/秒（旧 240 次）。离线假游标只能证明节拍达标（250.0 tick/s），不能证明游戏里不卡。卡顿就先把 `mouse_output_hz` 降回 120。
- **贴近静默（D-030）待真机 A/B**：离线两局一致（反向 −47%、曲率 −27%、方向一致性 −12°，误差 +1.2 px 系统性滞后）。要看的不是手感，是三项硬指标：脱靶次数、`stage_ms` 有无变化、以及是否有「追着追着冻住」的观感。**关闭方式：`mouse_bezier_hold_px` 改回 0。**
- **模拟的「目标」是代理，不是真目标（D-034）**：`track_rhythm --sim` 把真人游标当目标，而真目标比真游标超前（人手滞后 50–100 ms）。后果：
  ① 前馈在这套代理上必然过冲（关掉前馈反向 7.95%→1.80%），**不能**据此判定该关前馈；② `damped` 在这套代理上「最像人」（反向 1.68%）只是因为它把真人轨迹又低通了一遍。
  **可用的是相对量**（同一目标下不同后端的排序、补丁的相对收益），**不可用的是绝对判决**。要把这条钉死，得有一份「真目标 + 真游标」同时存在的录制（检测器日志 + 鼠标录制对齐）。
- **目标点瓶颈已定量（D-031，取代 D-030 那条的估算）**：检测框中心抖动 6.38/4.28 px，解码器输出 2.69/3.05 px（衰减 0.42/0.71×）。滤波器没有余量——要达到同等抖动，单极点需要 τ=76/51 ms，而解码器标称 τ 只有 28 ms，波束平均已经白送了 2–3 倍。**再调 ω/α/β 都是负收益**，原计划里的「α-β 重标定」与「框中心亚像素加权」两条**均已否决**：α-β 重标定在 19.5 fps 下只会加滞后；亚像素加权要靠掩膜，颜色无关的廉价替代实测全部失败（梯度质心偏移 8.9 px、亮度掩膜 132 帧里 74 帧退化）。
- **贴脸死区 `SETTLE_PX=3.0` 与低速门限 `SETTLE_MAX_TARGET_SPEED=45 px/s`：离线取值，实机最佳值待标定**。已知权衡：死区越大越稳、但瞄准越粗；门限过高会让慢速移动目标被吸附成台阶（30 px/s 已验证误差 <0.75 px 无台阶，更低速未测）。注意**实机 `web_settings.json` 里长期是 4.5**，不是代码默认的 3.0。
- 抖动归属：离线只能证明“贴脸 1 px 追打”这一类抖动被压制（真实素材 p50 2.34→0.62 px、方向跳变 90°→0°）；用户实机感知的抖动是否全部属于这一类，**待实机确认**。若加死区后仍抖，需用真实会话日志区分“跟随顿挫”与“检测噪声放大”两类。
- 贝塞尔 `PACE_GAIN=4.0`（D-021 单位修正后重扫）、`PACE_SLEW_S=0.08`、`PACING_MAX_STEP_PX=16`、`TIER_MAX_SPEED=1600`：均为离线扫描值，**实机是否“过快/过冲/跟不上高速目标”待确认**；手感不对时优先调这几个 pacing 常量，不要改路径形状（D-014 的样条与锚点侧偏已实机接受）。
- 贝塞尔 `steps` 场景（150 px 瞬移）：D-018 时 18.46→27.15（+47%），D-020 后 0.29→6.91 px —— 数值前后不可比，但结论一致：大位移不再走“0.09 s 瞬移”，而是按人味梯形 + 16 px/tick 上限走完，瞬移响应比旧版慢；是否要为瞬移目标单独开快档**待确认**。
- PLAN 阶段 D 的“0–150 px/s 段 p50 ≤5 px”在 D-020 下：sine 的 0–50 段 p50 20.34 px、50–150 段 19.35 px（1.8× 高幅正弦，属最难工况，D-018 时是 7.34 / 5.10），其它场景达标；该口径本身未获用户确认，是否放宽待定。
- 前馈提前量：代码默认 20 ms（D-020），用户实机 20 ms；**应以实机 capture→result p50 校准**（D-015 未验收）。
- 停更外推 80 ms / 24 px 上限：实验值，需确认在“目标真正消失（换局/结束）”时不会产生多余位移（当前逻辑依赖 `is_active`/`interrupted` 提前取消，未改这些路径）。
- 识别链内部“预处理/推理/tracker”细分耗时：需改 tracker，本轮未做，待确认是否值得。
- ABCurves 参数（4 px/计数、time_rate、catchup_gain、120 px/s 门限、0.40/0.10 低通、1.0 限幅）与贝塞尔 v2 系数仍为实验值，待实机标定；ABCurves 实机抖动调优挂起。
- 可修改与不可修改的详细文件边界：待确认；本轮未触碰模型权重与识别算法。
