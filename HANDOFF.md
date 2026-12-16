# HANDOFF.md — 新 AI 接手说明

最后更新：2026-12-16（D-069）

> **仓库隔离（2026-12-10）**：本仓库已从 C:\Users\admin\Desktop\maple\mouse games 平移到 C:\Users\admin\Desktop\mousegame，与挂机端仓库互不嵌套、互不引用路径。文档与注释里的外部协作者已统一为中立表述——「通用共享内存画面输出（LocalKVM_Frame_v1，供外部本地进程只读订阅）」与「通用外部接管通道（127.0.0.1:24910，支持外部进程请求暂停挂机并转发相对控鼠/按键指令至硬件 HID）」。协议字段、端口默认值、web_settings.json 与配置结构均未改动；全量单测 416 项全绿。

> **D-069 速览（`in_hold` 消抖死区 + One-Euro 目标平滑 + 视觉光标离群跳变门控，2026-12-16）**：
> 基于 `session_20261216_211326_1` / `session_20261215_203221_2` 等实测异常日志完成三项闭环抗抖/防拉偏升级（主要改动 `tools/remote_override.py`）：
> 1. `submit_target()` 入口加分轴 One-Euro 自适应滤波（`min_cutoff=1.6, beta=0.18, d_cutoff=1.2`，`>45px` 阶跃重置）；
> 2. `_motion_step()` `in_hold` 加滞回死区（`<=3.5px` 冻结脉冲、连续 `3` 拍 `>5.0px` 解锁、追回 `<2.0px` 重锁；静止衰减 `human_aim_drift`；低加速低速分轴独立冻结）；
> 3. 抽取 `apply_vision_observation()` 拦截离群跳变（`>150px` 或 `age>350ms` & `>60px`：超时/左上角/外边缘/出框观测需连续 `3` 帧一致方重锚，否则零改写 `est_cursor`）+ 石盘区内禁止误触发 `_home_cursor_to_center()`。
> 4. 新增 4 项单测（含实测日志回放）：定向 64/64 OK，全量 416/416 OK，7 项 `--no-human` 基准全达标，回放验证倒计时 `in_hold` X 反向归 0 且 `(26, 74)` 拉偏归 `0.0 px`。

> **D-068 速览（`LocalKVM_Frame_v1` 生产端重启自动重连与 seq/PID 自愈，2026-12-15）**：
> 修复了 `maple` 退出（`writer_pid == 0`）并重启后 `mousegame` 无法继续抓帧的问题（`tracker/shared_frame_source.py` 中对应类为 `SharedFrameReader` 与 `LocalKVMSharedFrameSource`）：
> 1. 检测到 `writer_pid == 0` 或 LKVM 头失效/清零时释放句柄并清空 `latest_frame`，进入等待重连状态，每 `0.5 s`（`reopen_interval_s`）尝试重开 `LocalKVM_Frame_v1` 且防止误降级为 `"bare"` 裸帧，待 `writer_pid != 0` 且有效尺寸与帧数据就绪自动恢复；
> 2. 在 `SharedFrameReader` 与 `LocalKVMSharedFrameSource` 中追踪 `last_pid` / `last_seq`，检测到 `writer_pid` 变更或 `seq < last_seq` 时自动将 `last_seq` 重置为 `0`、更新 `last_pid`，并使 `frame_id` 跨重启严格单调递增，以 `RLock` 保证多消费者稳定恢复出图与状态机检测。
> 3. 新增 `ProducerRestartReconnectTests` 4 项用例：`tests/test_shared_frame_source.py` **26/26 OK**，全量 `unittest discover -s tests` **412/412 OK（44.412s）**（`.venv` 已可用）。

> **D-067 速览（内置环形缓存录像，2026-12-11）**：新增 `tools/ring_buffer_recorder.py`（19s 环形缓存 + 非阻塞 0.45s 收尾 + 后台异步 MP4 + 保留最近 20 个）；
> 接入 `tools/web_gui_server.py` 主循环与 `/api/status`，网页新增「录像方式（内置/外部热键）」下拉与缓存时长/保留数控件；
> 新增 `force_flush()`：`/api/shutdown` 退出前先结算已预约的一局再 `os._exit`。单测 `tests/test_ring_buffer_recorder.py` **6/6 OK**。（2026-12-11 已重建 `.venv`，全量 `unittest discover` 408/OK；旧 venv 备份在 `Desktop\mousegame_venv_broken_20261211`）
> **只保证双机模式**：本机 WGC 双缓冲复用数组会让存引用产生帧别名，后续运行场景全部为双机（SHM 每次 `.copy()`）。

## 推荐阅读顺序
1. `HANDOFF.md`：先看当前状态和接手后的第一步。
2. `AGENTS.md`：阅读沟通方式、工作流程、长期规则和红线。
3. `PROJECT.md`：确认目标、需求、验收标准和不可修改边界。
4. `STATUS.md`：了解已完成、进行中、当前节点、验证结果和下一步。
5. `DECISIONS.md`：理解 D-006 ~ D-020 等技术决定及原因；**D-019 含五项、D-020 含十项已证伪的抖动/顿挫假设，改跟随节奏前必读，避免重复尝试**。
6. 阅读 `tools/input_controller.py` 的 `MouseFollower`，再读 `tools/motion_backends.py` 的 `BezierMotion`、`ABCurvesMotion`；需要排查网页配置时看 `tools/web_gui_server.py` 的设置面板和 `/api/settings`。
7. 需要了解更早工作时，再读 `.workbuddy/memory/2026-11-05.md` 与 `2026-11-25.md`。

## 代码托管
- 仓库：<https://github.com/xiaoxinlxx/mousegame>（`main` 分支，**公开**）。
- 只入库：代码（`tracker/` `tools/` `tests/` `third_party/`）、文档（`*.md`）、记忆（`.workbuddy/memory/`）、轻量日志与产物（`outputs/human/*.json|jsonl`、`outputs/*.metrics.json|html`、`web_settings.json`）。
- 不入库：`分类/`（14 GB 数据集）、`train/`、`models/`、`weights/`、`outputs/sessions/`、`*.avi|mp4|pt|onnx`。改 `.gitignore` 前先想清楚体积；单文件不要超过 50 MB。
- 推送需要系统代理（`http.proxy=127.0.0.1:7897`，已写进 `.git/config`）；沙箱内无法直连，必须在允许外网的条件下执行，或由用户双击 `同步到GitHub.cmd`。
- 规则：**每次修改完成都要同步**（`AGENTS.md` 工作流程第 6 条），提交信息写清改了什么、验证了什么。

## 当前状态
- **本轮（2026-12-16，D-069）：完成 `in_hold` One-Euro 目标平滑 + 滞回死区冻结与视觉 `(26, 74)` 离群跳变门控优化，定向 64/64 与全量 416/416 单测全绿，7 项纯伺服基准与 3 份实测异常日志离线回放验证通过。**
  - **改动范围**：`tools/remote_override.py`、`tools/input_controller.py`、`tools/web_gui_server.py`、`tools/bench_visual_servo.py`、`tests/test_remote_override.py`。
  - **关键验收**：`tests/test_remote_override.py + tests/test_bench_visual_servo.py` **64/64 OK**；全量 `.venv\Scripts\python.exe -m unittest discover -s tests` **416/416 OK（65.899s）**；`--no-human` 7 项基准红线全达标；实测异常日志回放中 `session_20261216_211326_1` / `session_20261215_203221_2` 倒计时 `in_hold` X 反向归 `0`、`(26, 74)` 最大拉偏由 `536.8/537.3 px` 降至 `0.0 px`（`drops=2`）。
  - **接手第一步**：在真实双机硬件环境下新跑 1~2 局验证实机开局 `in_hold` 静止稳定性与遮挡后无左上角甩飞（真机实测结果待确认）。
- **上轮（2026-12-15，D-068）：修复双机共享内存 `LocalKVM_Frame_v1` 在生产端（`maple`）退出并重启后无法继续抓帧的问题，新增 4 项模拟单测，全量 412/412 全绿。**
  - **改动范围**：`tracker/shared_frame_source.py`（`SharedFrameReader` + `LocalKVMSharedFrameSource`）、`tests/test_shared_frame_source.py`（`ProducerRestartReconnectTests`）。
  - **关键验收**：`tests/test_shared_frame_source.py` **26/26 OK**；全量 `.venv\Scripts\python.exe -m unittest discover -s tests` **412/412 OK（44.412s）**。
  - **接手第一步**：在真实双机环境下启动 `mousegame` 与 `maple`，中途关闭并重启 `maple`，验证 `mousegame` 无需重启即可自动从 `LocalKVM_Frame_v1` 恢复出图与状态机检测（实机联调待确认）。
- **上轮（2026-12-11，D-066）：在零改动 D-065 主干前提下补全双机连续跟靶三项拟人特征（安全区轻量微停顿、远距钟形起步缓冲与单次受控小过冲、输出层速度耦合生理微抖），于 `tools/bench_visual_servo.py` 接入 `human_profile.follow_signature()` 连续跟随签名评测，并将默认视觉权重切换至 v3（`models/lie_yolo11n_temporal_v3.pt`），全量单测 402/402 全绿。**
  - **改动范围**：`tools/remote_override.py`、`tools/bench_visual_servo.py`、`web_settings.json`、`tools/input_controller.py`、`tools/web_gui_server.py`、`启动网页端.cmd`、`tracker/temporal_yolo_tracker.py`、`tools/local_model.py`、`tests/test_remote_override.py`、`tests/test_bench_visual_servo.py`。
  - **关键验收**：`--no-human` 7 项基准与 D-065 逐位零回退；默认拟人模式 `step overshoot=3.4%`、动态 6 场景 `≤30px` 命中率 `92.7%~100.0%`、`Rev% 0.00%~1.45%`；22s 实机轨迹回放（`081033_1`）`≤30px=99.8%`、`Rev%=1.77%`、`pauses=6`、`gap50/90/99=10.0/12.0/31.0ms`、`jit=0.28px`；默认模型已验证解析到 `models/lie_yolo11n_temporal_v3.pt`（保留 v2 磁盘备份）；全量单测 **402/402 全绿（43.7s）**。
  - **接手第一步**：重启 `启动网页端.cmd`（无需再手动选模型，自动加载 v3）在真实双机硬件上跑 1~2 局验证 D-066 拟人手感（微停顿、远距起步/轻过冲与微抖），如有偏好可微调 `web_settings.json` 中的 `remote_human_*` 参数。
- **上轮（2026-12-10，D-065）：深度剖析 4 局新实机日志（V3 × 2 + V2 × 2）定位并根治“较 D-060 明显发抖”问题，完成抗 UVC 抖动分轴 RLS 与在线目标噪声自适应伺服升级，398/398 全量单测与 7 项纯伺服基准全绿。**
  - **核心归因**：抖动并非模型退化（同条件 V3 实机 `conf 0.81/0.81, max 66~73px` 反而比 V2 第 2 局 `conf 0.61, max 226.6px` 更稳），而是 D-063 控制环两处实机退化叠加：① 短窗口 RLS（`dt≥48ms, r_eff=3.5` + 无符号连错）在 60 fps UVC `±12~16ms` 帧到达抖动下每局触发 ~270 次增益暴跳（`gx/gy ∈ [0.56, 1.52]`、单跳 `0.67`）；② 临界阻尼 `tau=22ms` + 二阶加速度前馈 `sax/say` 放大实机 36 FPS YOLO 框抖动（`cur_rev` 从 D-060 的 `4.5%` 飙至 `16.4%~17.9%`）。
  - **改动范围**：`tools/remote_override.py`（稳态长窗 `≥145ms` + 速度相关方差 + 带符号同向 Smith 漂移一致阶跃确认的 RLS；二阶差分在线噪声底 `_target_noise_px` 驱动二阶加速度衰减与滤波/惯性自适应；延迟估计大跳变保护与 `≤12ms` 单步限幅）、`tools/web_gui_server.py`（`motion_params` 补录 `est_latency_ms` / `target_noise_px`）、`tests/test_bench_visual_servo.py`（新增 UVC 抖动免疫与噪声目标平滑回归单测）。
  - **实测/回放结果**：5 局真实目标流带 `±12ms` UVC 抖动回放中，`V3/224435` `eJit 4.90→2.34px`、`cRev 9.0%→2.0%`、`gx [0.68,1.38]→[0.95,1.03]`；`V2/224706` `eJit 4.54→2.18px`、`cRev 7.3%→0.9%`、`gx [0.70,1.17]→[0.95,1.03]`；27 组最高 `±24ms` 极端压测零增益暴跳；7 项纯伺服基准全部通过（`gain_mismatch Drift95=3.48px`、`latency_mismatch Drift95=2.50px`）；全量单测 **398/398 全绿（32.3s）**。
  - **实机复测验收（2026-12-11，V3 连续 3 局，已应用户要求入库 `outputs/sessions/session_20261211_081*.jsonl`）**：3 局稳态段 `err50/90/max` 为 **`13.9~14.6 / 26.0~28.5 / 40.6~53.6 px`**（`≤30px 91.7%~96.6%`，`≤50px 99.7%~100.0%`）、**`cur_rev` 从 `16.4%~17.9%` 降至 `0.6%~1.6%`**、`drf95 3.5~3.7 px`、`gx/gy` 稳锁 `[0.89, 1.06]`、`est_latency_ms` 自动收敛至 `113~120 ms`、`target_noise_px p50=2.71~2.94`，丝滑度与精度均优于 D-060。
  - **接手第一步**：等用户确认是否将 `models/lie_yolo11n_temporal_v3.pt` 替换为默认主力权重 `models/lie_yolo11n_temporal.pt`，或基于这 3 局日志做进一步细调。
- **上轮（2026-12-10，D-064）：移除 `abcurves` 与 `damped` 本地模式 + 采满 3,000 张 HTML 合成样本合流训出 `models/lie_yolo11n_temporal_v3.pt` + 建成 HTML 1~5 档 70 图形自动化靶场 `tools/eval_html_sim_range.py`，全量单测 397/397 全绿。**
  - **本地模式清理**：删除 `ABCurvesMotion`、`HumanizedMotion`、`third_party/ABCurves`、`requirements-abcurves.txt` 与对应 UI/配置键，本地拟人仅保留 `bezier`，全量单测不再受缺 `numba` 阻塞（**397/397 全绿**）。
  - **v2 vs v3 核心对照（均未覆盖现役 `models/lie_yolo11n_temporal.pt`）**：
    - **10 段真实盲测视频（`#65~#73` + `cycle_00065.avi`）**：`v2` `TRACK=99.35% / jitter=1.50px / 74.7 FPS` vs `v3` `TRACK=99.36% / jitter=2.03px / 74.4 FPS`（均远超 `legacy` 的 `92.34% / 3.46px / 37.6 FPS`）。
    - **HTML 1~5 挡位全 70 图形靶场（1,400 正样本帧 + 165 纯水波纹负样本帧）**：`v2` `TRACK=96.07% / hit@25=86.93% / hit@15=75.14% / err_mean=9.74px` vs `v3` **`TRACK=99.93% / hit@25=99.57% / hit@15=97.29% / err_mean=3.41px`**（3 档水波纹 `hit@15` `58.6%→98.9%`，5 档 `100% / err_p50=1.35px`）；纯水波纹低阈值（`conf=0.20`）误报率两者相近（`38.8% vs 38.2%`）。
  - **接手第一步**：等用户确认是否将 `models/lie_yolo11n_temporal_v3.pt` 替换为默认主力权重 `models/lie_yolo11n_temporal.pt`（或先在网页端手选 `lie_yolo11n_temporal_v3.pt` 实机试跑对比）；如需进一步压低真实视频抖动或空盘水波纹低置信误报，可做真实样本上采样微调或提高 `LIE_TEMPORAL_CONF` 门槛。
- **上轮（2026-12-10，D-063）：完成双机视觉伺服 2-DOF 延迟补偿、分轴 RLS 增益自适应与 `[60, 160] ms` 有界在线延迟估计优化，用户指定的全部基准红线一次性达标。**
  - **改动范围**：`tools/remote_override.py` + 同步默认参数至 `web_settings.json` / `tools/input_controller.py` / `tools/web_gui_server.py`（`remote_feedforward_lead_s=0.078`, `remote_kp=9.0`, `remote_vel_tau_s=0.024`, `remote_target_smooth_s=0.022`, `remote_drift_corr_gain=0.32`）；`tests/test_bench_visual_servo.py` 新增 3 项验收红线测试（共 7 项）。
  - **基准 A/B（`L=100ms` 纯伺服，`outputs/visual_servo_baseline_pure.json` → `outputs/visual_servo_opt_pure.json`）**：
    - `ramp` `26.34 → 3.20 px / +119.7 → +14.0 ms`；`sinusoid` `50.42 → 11.59 px / +132.3 → +12.6 ms`；`circle` `44.31 → 4.00 px / +129.7 → +1.4 ms`；`random` `48.83 → 16.62 px / +138.0 → +11.8 ms`；`step` `overshoot=0.2%`；
    - `gain_mismatch` 两阶段收敛时间 `[0.25, 0.20]s` & `[0.40, 0.22]s`、`Drift95=5.24 px`；
    - `latency_mismatch`（130 vs 100 ms）`est_lat=133.0 ms`、`radial_bias=+6.16 px`、`Drift95=2.25 px`、`Rev%=0.00%`。
    - 3 局实机目标轨迹 100 ms 延迟回放 `RMSE` 均下降 `15.6%~17.0%`，`phase_lag` 均缩短 `48~52 ms`。
  - **测试**：双机与伺服核心 4 模块 **84/84 全绿**；全量 `discover -s tests` 在系统 Python 下 **399/400**（唯一失败为既有本地模式 `test_mouse_follower_safety` 的 `abcurves` 子用例，因系统 Python 无 `numba` 且搬迁后 `.venv` 待重建）。
  - **接手第一步**：重启 `启动网页端.cmd` 在真实双机硬件上跑 1~2 局验证实机跟手与急折返手感，采集新 `session_*.jsonl` 用 `python tools/bench_visual_servo.py --scenarios none --session <log>` 复核实机相位滞后与 `est_latency_ms` / `gain_x/y`。
- **上轮（2026-12-10，D-062）：建立带延迟闭环视觉伺服基准评测脚本 `tools/bench_visual_servo.py`（tracking-only）并复现 D-061 量化基线与根因诊断，尚未修改控制器代码。**
  - **脚本与单测**：`tools/bench_visual_servo.py` + `tests/test_bench_visual_servo.py`（**4/4 全绿**）；基线报告见 `outputs/visual_servo_baseline_pure.json` 与 `outputs/visual_servo_baseline_d061.json`。
  - **关键量化发现**：
    1. **延迟补偿缺口**：Smith 预估器目前只做反馈稳定，未补偿前向通道的 ~100 ms 纯滞后，叠加 `ff_vel_gain=0.60` 与仅 `25 ms`（上限 `18 px`）前馈，导致 `ramp` 相位滞后 `+119.7 ms`（`RMSE=26.34 px` 而去滞后残差仅 `0.87 px`）、`sinusoid` `+132.3 ms`（`RMSE=50.42 px`，`amp_ratio=1.099`）、实机日志 `140431/140512` 对齐屏幕时间轴后滞后 `170.5 / 180.1 ms`（去滞后残差仅 `5.47 / 7.05 px`）。
    2. **增益自适应三处缺陷**：`_vision_step` 硬编码下限 `0.75` 拒收 `<0.75` 增益（`0.70` 永远停在 `1.000`）；X/Y 共享 `_gain_ref` 互相清零且 `ema=0.12` + `≥24 count` 窗口导致收敛需 `3~4+ s`；增益更新后未重算 `_est_history` 在途管线位移，引入 Smith 漂移尖峰（`Drift95=17.87 px`）。
  - **接手第一步**：等用户确认视觉伺服基准的正式验收阈值（RMSE / p90 / max / phase_lag_ms / 增益收敛时间），再按诊断结果分步优化延迟补偿与增益自适应并用 `bench_visual_servo.py` 做同条件 A/B。
- **上轮（2026-12-10，D-061）：修复 `54×54` 实心准心灰块遮挡真目标中心导致置信度掉帧与检测微抖的退化，并微调临界阻尼平滑参数（`kp=7.6 / vel_tau_s=0.036 / target_smooth_s=0.034 / drift_corr_gain=0.30`）；同时核实 `滑鼠001 (1).html` 内嵌原版 `2048×2048` 图集与 70 种图形 / 5 挡位，可直接用于无光标全图形训练扩容与自动化靶场。**
  - **测试**：`test_temporal_yolo_tracker + test_remote_override` **55/55 全绿**。
  - **接手第一步**：重启 `启动网页端.cmd` 检验修复准心掩码后的实机丝滑度；若确认要冲刺 70 图形全覆盖，直接基于 `滑鼠001 (1).html` 搭建自动录帧/无光标真值生成器与 5 挡位压测靶场。
- **上轮（2026-12-10，D-060）：基于 2 局实机日志彻底消除图形内画圈与低置信偏出测谎框（过阻尼直驱 + 折返冷却 + 低置信阻尼 + 石盘硬围栏）。**
  - **2 局实机原盘 100ms 延迟回放验证（`t≥1.2s`）**：`mean` 由 `29.6 / 26.3 px` 降至 **`8.9 / 10.6 px`**、`max` 由 `167.8 / 105.8 px` 降至 **`67.0 / 67.2 px`**、`≤30px` 由 `61.8% / 63.6%` 跃升至 **`95.9% / 95.4%`**、`≤70px` **`100.0%`**、`out_of_roi=0`。
  - **测试**：5 模块 **102/102 全绿**。
  - **接手第一步**：重启 `启动网页端.cmd` 跑 1~2 局真实双机测谎，复核无画圈、零出框手感。
- **上轮（2026-12-10，D-059）：基于 `13:20` 真实光标遥测根治开局吸偏与中途晃动 + 接入三指针模板 + 打通双机结算弹窗识别与拟人延迟按 ESC 关闭 + 清理 698 个测试垃圾（ESC 自动关闭实机已生效）。**
  - **开局跑偏与中途晃动修复**：`temporal_yolo_tracker.py` 倒计时白点搜索锚定 `_countdown_anchor`（防上方“1/开始”白字吸偏 317px）；`remote_override.py` 实机 421 点延迟对齐 `hardware_latency_s=0.100`、`vision_period_s=0.025`、`kp=7.2`、`vel_tau_s=0.045`、`feedforward_lead_s=0.025`、`target_smooth_s=0.055`、`drift_corr_gain=0.35`、`human_aim_drift_px=7.0` + 稳健增益窗口；`assets/cursors/` 三张指针分热点（含 `Mobile_cursor_2.png` `18×12` 取 `(1,1)`）。
  - **结算弹窗自动按 ESC**：新增 `tracker/result_dialog_detector.py`（基于 `assets/confirm_dialog/UIAdmin*.png`），双端打通 `key_tap`（`外部发布端` `override_server.py` 已同步 `1af7275`），测谎结束后非阻塞观察 6.5s，检出弹窗后拟人延迟 `1.15~1.85s` 发硬件 `ESC` 关闭并释放接管。
  - **测试**：`本仓库` 5 模块 **101/101 全绿**；`外部发布端` `test_c309 + test_c313` **10/10 全绿** + `scan_boundaries.py` 通过。
  - **接手第一步**：重启 `外部发布端`与 `启动网页端.cmd` 跑一局真实双机测谎，核验开局零跑偏、跟手防晃效果及结算弹窗拟人按 ESC 自动关闭。
- **上轮（2026-12-10，D-058）：识别提速至 62 FPS（修复 384×256 相位零缓存退化）+ 起跑防瞬跳 + 双机光标遥测回写 + 基于 6 份真人轨迹标定的双环拟人模型落地。**
  - **配准提速 & 起跑门控**：`PhaseRegistration` 新增 `allow_cache_unpadded=True` + `float32` 向量化，`TemporalAssembler` 省去重复 resize 与全图 green mask warp/dilate；`751×501` 下 `push_and_assemble` 从 `9.26 → 3.56 ms`，完整真实视频（`cv2_threads=1`）`reg_ms=6.68 ms`、`total_ms=16.10 ms`（`est_fps=62.1 FPS`）、`jumps>25px=0`、`jitter p50=0.92 px`。
  - **双机光标日志回写**：`web_gui_server.py` 将 `RemoteOverrideController` 的实时 `cursor`/`est_cursor`/`obs_age_ms`/`gain`/`drift_px` 回写至 `session_*.jsonl`。
  - **真人标定拟人双环**：由 6 份 `12-02` 实录提取 `outputs/human/human_pursuit_profile.json` 并接入 `RemoteOverrideController`（`human_reversal_lag_s=0.085`、`human_aim_drift_px=11.0`、0.32~0.72s 子运动呼吸增益、`human_cadence_jitter=0.16`）；80ms 延迟折返仿真 `err mean=14.4 px`、`≤30px=99.9%`、反转率 `0.00%`、发包间隔 `8.9~11.1 ms`。
  - **测试**：5 模块共 **98/98 全绿**。
  - **接手第一步**：重启 `启动网页端.cmd` 跑一局真实双机测谎，核验实时帧率、拟人手感及新 `session_*.jsonl` 中的 `cursor_point` 实测端到端误差。
- **上轮（2026-12-10，D-057）：双机远程控鼠全面重构为「100 Hz 连续微步平滑输出 + 80 ms Smith 预估器视觉闭环」双环架构并实机压测验收通过，推倒重置全部双机参数。**
  - **改造要点**（`tools/remote_override.py` + `tools/web_gui_server.py` + `tools/input_controller.py` + `web_settings.json` + `启动网页端.cmd`）：
    - **双环解耦**：内环 `RemoteMotion100Hz`（100 Hz / 10 ms 节拍 + `timeBeginPeriod(1)`）维护带 32 ms 手腕惯性（`vel_tau_s=0.032`）与小数余量累积的连续速度轨迹，单包锁死 `≤10 count`（实测 `cnt_p50=2.0 / max_cnt=4`），直接把游戏机 Windows 指针曲线从 `2.25×~4.5×` EPP 暴冲压回 **`1.00×` 纯线性区**；外环 `RemoteVisionLoop`（~20 Hz）用 **80 ms Smith 预估器** 将观测光标 `obs(t)` 与 `t - 80ms` 历史预测作差，温和融合漂移并做窗口化线性增益自适应。
    - **拟人化去晃**：删掉逐拍白噪声法线抖动，改为 `0.45~0.70 s` 慢变同侧浅弧（`arc_max_ratio=0.045`，`≤32px` 归零）+ 滞回伴行带（`hold_enter_px=10 / hold_exit_px=18`）+ α-β 目标滤波（`target_smooth_s=0.032`）。
    - **多指针资产与热点修复**：新建 `assets/cursors/`（同时放齐 28×21 手掌 `maple_cursor.png` 与 38×38 绿准心 `Mobile_cursor_17.png`）；修复此前对 38×38 对称准心误套 `(3,3)` 指尖偏移的缺陷（现对称准心自动取中心 `(19,19)`、非对称手掌取指尖 `(3,3)`）。
    - **启动入口**：`启动网页端.cmd` 默认启用 `models\lie_yolo11n_temporal.pt`（`imgsz=640` + `fp16-graph`）。
  - **游戏机实机压测（`COM3` + UVC 60fps 1366×768，175~225 px/s 圆周目标 + 2.2 px 模拟检测噪声 @ 35 Hz）**：
    - `kp=9.5 / tau=30ms / lead=55ms`：端到端误差 **`mean=16.8 px / p50=17.1 px / p90=22.5 px / max=27.0 px`**，**`≤30px: 100%` / `≤50px: 100%` / `≤70px: 100%`**；
    - 流畅度：**真实输出 `98.5 Hz`**（旧版 `16.5 Hz`）、单包 `p50=2.0 / max=4 count`、**方向反转率仅 `0.5%`**、Smith 预估漂移中位数 **`1.5 px`**、在线增益收敛 **`(1.029, 1.000)`**、模板命中 **`95/95`（100%）**。
  - **测试**：`test_remote_override`（44）+ `test_temporal_yolo_tracker`（5）+ `test_shared_frame_source`（22）+ `test_dialog_close_gate`（6）+ `test_unusable_detections`（19）共 **96/96 全绿**。
  - **接手第一步**：重启 `启动网页端.cmd` 跑一局真实双机测谎，复核新双环架构在真实测谎对话窗中的跟手顺滑度与命中率。
- **上轮（2026-12-10，D-056）：落地「背景相位对齐 + 3 通道时序灰度图」范式 + 单类 `YOLO11n` 时序模型 `models/lie_yolo11n_temporal.pt`（5.49 MB / 2.60M 参数），在完全未见真实视频与无准心视频上实现速度提升 1.66~2.09×、抖动下降 35%~58%、无准心盘面跟踪率从 56.9% 跃升至 97.8%。**
  - **新增模块**：
    - `tracker/temporal_assembler.py`（`TemporalAssembler`）：按真实毫秒跨度（`100ms / 50ms`，天然跨 15/20/30/60 FPS 自适应）复用 `PhaseRegistration`（支持 `cache_size` 可配）做亚像素背景对齐，拼出 `[aligned(t-100ms), aligned(t-50ms), gray(t)]` 3 通道张量（同步对绿色准心做局域 `TELEA` 修补并三通道中性灰化，消除准心外观捷径与假色散）；另提供去拖尾三帧交集残差 `min(|I(t)-I_50|, |I(t)-I_100|)`。
    - `tracker/temporal_yolo_tracker.py`（`TemporalYoloTracker`，`temporal-yolo11n-v1`）：继承 `YoloStartupTracker`（保留倒计时白色实体目标锁定），运动期直接喂 3 通道时序图给单类 `YOLO11n`（`imgsz=640` + 复用 `CudaGraphForward`）并经 `MotionDecoder` 因果滤波；`tools/web_gui_server.py` 支持通过网页「选择模型」选中 `models/lie_yolo11n_temporal.pt`（或设 `MINIGAME_TRACKER=temporal-yolo11n`）自动切到时序追踪器，**默认 `lie_yolo11s.pt` 路径与既有配置零破坏**。
    - `tools/build_temporal_dataset.py` + `tools/train_temporal_yolo.py` + `tools/bench_temporal_vs_legacy.py`：v2 扩容至 **65 段真实 1080p 录屏（60/30/20/15 FPS 步长）+ `分类/photo1` 352 局（确认其全部为 1.7~1.8 FPS，故用于产出 300 张零准心静态石盘硬负样本 + 300 张零准心同材质独立运动合成硬正样本）**，严格按视频切分为 **train `3,158` 张 / val `777` 张**，保留 `#65~#74` 共 10 段视频与 `cycle_00065.avi` 盲测；在 RTX 2060（40 轮 + `cos_lr=True` + 关闭 `hsv_h/hsv_s`）训得 `models/lie_yolo11n_temporal.pt`（v2，5.49 MB，旧 v1 备份为 `lie_yolo11n_temporal_v1.pt`），777 张独立验证集达成 **P=99.0% / R=99.2% / mAP50=0.994 / mAP50-95=0.852**（较 v1 的 `0.816` 提升 `+3.6%`）。
  - **6 段完全未见盲测视频三方实测（`outputs/temporal_v2_blind_bench.json`，RTX 2060 + `LIE_YOLO_GRAPH=1`）**：
    - 均值总耗时：`26.5 ms (37.7 FPS)` → **`16.5 ms (60.7 FPS)`**（**+61% FPS**）；
    - 6 视频均值目标点抖动（D-031 口径）：`3.43 px`（现役）→ `1.70 px`（v1）→ **`1.48 px`（v2，较现役降 57%、较 v1 再降 13%）**；
    - 难点视频 `Desktop 2026.11.22 - 21.52`：现役 `TRACK=82.0% / jitter=4.79px` → v2 **`TRACK=95.6% / jitter=1.29px`**（抖动降 73%）；
    - 无准心 `cycle_00065.avi`：现役 `TRACK=56.9%` → v1 `97.8%` → v2 **`98.3%`**（`14.80 ms / 67.6 FPS`）。
  - **测试**：新增 `tests/test_temporal_yolo_tracker.py`（5 项），与 `test_remote_override` / `test_shared_frame_source` / `test_dialog_close_gate` / `test_unusable_detections` 联合回归 **94/94 全绿（10.359s）**。
  - **接手第一步**：在网页端「选择模型」切到 `models/lie_yolo11n_temporal.pt`（或在 `启动网页端.cmd` 中设 `MINIGAME_TRACKER=temporal-yolo11n`）做一局游戏机实机测谎验收，确认是否将其设为默认主力模型。
- **本轮（2026-12-09，D-055 附）：双机模式入口从「自动化与热键配置」移到「目标窗口选择」卡片。**
  纯 DOM 移动（id 全不变），加分隔标题「或改用双机模式」；原因是原位置在第 5 张卡片中后段，用户找不到。
  `web_gui_server.py` 纯 CRLF，用二进制搬运，行尾复核全 CRLF。改动后需重启网页端才生效。
- **上轮（2026-12-08，D-055）：双机硬件模式落地 —— 共享内存取图 + 24910 NDJSON 接管，全程不碰本地 Win32 鼠标。**
  - 三个新文件：`tracker/shared_frame_source.py`（`LocalKVM_Frame_v1`，布局自适应 + seq 防撕裂）、
    `tools/override_client.py`（op 协议、心跳续租、断线补 start、end 幂等 + 先补 up）、
    `tools/remote_override.py`（模板/帧差定位 + 阻尼闭环 + 截断高斯点击）。
  - 接入只有两处半：`SettingsManager` 加 15 个 `remote_*` 键（默认关）；`MouseFollower` 双机模式早退；
    `web_gui_server` 换 `open_frame_source()` 并把目标交给 `RemoteOverrideController`。
  - **接手第一件事**：确认外部发布端实际布局与 `ttl_ms` 语义（当前按「收到 heartbeat 就把 TTL 重置」实现）；
    把光标模板 PNG 路径填进 `remote_cursor_template`；然后跑一局看 `/api/status.remote` 的
    `frame_source.tear_guard`、`controller.locate_ok/fail`、`client.move_rel`。
  - **本地模式零改动**（开关默认 false，取图工厂关闭时逐字等价原路径）。
  - 测试：新模块 16 + 32 全绿（含端到端真 TCP）；全量 364，39 项 ERROR 是沙箱 rmtree 权限，非代码。
- **上轮（2026-12-07，D-054）：两局实机 A/B（手选重建模型 vs 默认权重）—— 差距在帧率与回合，不在模型。**
  - A＝`shapes_yolo11s_dual_bg_v3_reconstructed.pt`（900×580，17.5 fps），B＝`models/lie_yolo11s.pt`（1936×1048，20.8 fps）。
  - 精度：B 更好（误差 p90 11.4 vs 20.0、>20 px 2% vs 11%、滞后 48 vs 57 ms），**但同款 graph 路径下模型自身只差 0.67 ms**，
    同视频 360 帧对比两者检测质量相当、A 置信度更高 → **不能把差距归给权重**。A 的尾部误差来自「帧率低 → 停顿量化变粗 + 停顿期间累积」。
  - 拟人：**打平**（运动参数逐字相同；停顿率差异在 0.4 Hz 抽样噪声内；40 ms 急转按 D-052 测的是目标噪声）。
  - 两局 0 坏帧、graph 不回退 → **D-048 的修复对 ONNX 重建模型同样成立**。
  - **要做能判定的对比**：同一回合背靠背 A/B，或用 `tools/bench_yolo_cudagraph.py --weights` + 全链路离线回放。
- **本轮（2026-12-07，D-053）：四份 YOLO 权重的关系核对（只做分析，未改代码）。**
  - `shapes_yolo11s_dual_bg_v3.onnx` ≡ `shapes_yolo11s_dual_bg_v3_reconstructed.pt`：同一模型，
    输出相对差 9e-7，同帧 15/15 框一致；reconstructed 是 **BN 折叠后的推理产物**（无 ema/optimizer，外层 `nc` 为 None），别当续训起点。
  - `lie_yolo11s.pt` 与上面那份**不是同一份权重**（499 张量仅 1 个逐位相同，折 BN 后仍不对齐），
    但同任务同架构、行为极近（14/15 匹配、IoU 0.83–0.90）。它 = 项目现役 `models/lie_yolo11s.pt`（MD5 相同）。
  - `lie.pt` 是**另一个模型**：yolo11n 级 16 ch、2.5536 M、`reg_max=1`（无 DFL）、类名 `geometry`，
    检出数约 2 倍、框近正方，与 A 只匹配 0–4/15。**别把 ONNX 当现役权重的导出**，换过去等于换模型。
  - 副作用：ultralytics 自动装的 `onnxruntime-gpu 1.32.0` 已卸载，`onnxruntime-directml 1.24.4` 复原并自检通过。
- **本轮（2026-12-02，D-052）：6 局真人录制复核 —— 40 ms 急转率被证伪，拟人轨迹已对齐，本轮不改算法。**
  - **别再拿「40 ms >45° 急转占比」当拟人指标**：给机器人目标加 20 ms 低通就掉 75%，
    给真人加 2 px 白噪声就从 0 涨到 0.11–0.23 —— 它测的是目标点噪声（实测 2.7–3.1 px），不是轨迹。
  - **D-050 的「damped + 80 ms 更像人」已撤回**；`mouse_target_filter_ms` 留着，但它是「检测噪声抑制」，不是拟人。
  - 抗噪三维度全部落在真人区间：帧间位移 damped 2.6/8.2 vs 真人 2.8/8.0；停顿 still 0.335、
    ≥100ms 1.08 次/s（真人 0.82–1.56）；速度峰值位置 0.367 vs 0.500 但配对差值符号不一致。
  - 唯一弱候选：`bezier` 的峰值位置 0.427 更接近真人 0.500，代价路径多绕 15–19%。**要攒更多局才能验**。
  - 6 份签名已入库；本轮未改代码（只改文档）。
- **本轮（2026-12-02，D-051）：`human_profile` 补「连续跟随」分支，真人录制不再出空画像。**
  - 本游戏不点击 → `segment_strokes` 切不出 Stroke → 现在自动转 `mode="follow"` 的运动签名。
  - 每次 `record_human_mouse.py` Ctrl+C 收尾自动落一份（先按点击切，切不出再转跟随）。
  - 指标：事件率、gap p50/p90/p99、步长 1/2/3 px 占比、32–600 ms 微停顿、>600 ms 离开、40 ms 尺度 `dv/v` 与 `>45°` 急转。
  - **口径**：40 ms 尺度只在相邻两拍速度都 100–250 px/s 时比较；D-050 的 0.31–0.41 = first 掩码 median，本轮 both 掩码 mean = 0.284–0.357（同批数据，D-051 第三节有订正说明）。
  - **粒度是一次录制一份，不是每局一份**（录制端没有局号）；机器人 `session_*.jsonl` 不参与。
  - **安全**：`generator` 留空 → `apply_profile` 自动卸下；CLI 默认输出名会改写到 `follow_signature.json`。
  - 316 项全绿；控鼠与追踪算法一行未改。
- **本轮（2026-12-02，D-050）：4 局真人跟随录制分析 + 新增可选目标低通 `mouse_target_filter_ms`（默认 0 = 关闭）。**
  - ⚠ 该轮的「急转率」结论已由 D-052 证伪为噪声伪影，低通建议已撤回；标定表本身有效（它就是「滤噪声的代价」）。
  - 唯一稳定差异：40 ms 尺度 >45° 急转占比，真人 0.00–0.02，我们 damped 0.119 / bezier 0.141。
  - `damped + 80 ms` → 0.017（进真人区间），代价 err_p50 7.0→12.4 px。想更像人就开，想更准就关。
  - 只作用于拟人链路；大跳 >60 px 或停更 >0.5 s 直接吸附；会话日志 `motion_params.target_filter_ms` 可分辨。
  - **别再拿 wiggle 指数当差异**（理想圆周在 1 px 量化下就是 1.16–1.23，见 D-050 第四节）。
  - 297 项全绿；默认 0 时 900 帧回放与 D-039 基线逐帧全同。
  - ~~待确认：`human_profile.build` 缺「连续跟随」分支，导致这类录制 `strokes_used = 0`。~~ → D-051 已解决。
- **本轮（2026-12-02，D-049）：新增可选「相对鼠标模式」`mouse_relative_mode`，默认关闭。**
  - 关（默认）：`SetCursorPos` + `MOUSEEVENTF_ABSOLUTE | VIRTUALDESK`，与旧实现完全一致。
  - 开：只发 `MOUSEEVENTF_MOVE(dx, dy)`，单事件限幅 250 px、单次调用拆到 16 拍走完。
  - 会话日志 `motion_params.relative_mode` 可区分两种输出；网页端已加开关与系统指针设置提示。
  - 287 项全绿，控鼠算法（轨迹/增益/节拍）一行未改。
  - **待实机确认**：相对模式的落点误差（取决于「提高指针精确度」是否关闭）、是否需要单独标定 rebase 阈值。
- **本轮（2026-12-02，D-048）：开局必坏的真因找到并修复——异形 eager 重建了 head 的 anchors，CUDA Graph 仍锚在旧地址。**
  - **现象**：07:35 局 t=0.18 `n=132 usable=0`（box 75% 零）、t=0.40 `n=137 usable=0`（box 100% 零），`cls_max` 两帧不同（0.9272 / 0.9302）→ 类别分支真实、框分支恒 0。两张 PNG 是同一画面（开局倒计时「2」）。
  - **坐标系的坑**：正常帧 `box_absmax 766` 是 `dist2bbox` 后的绝对 xyxy，不是 DFL 的 ltrb。所以 `absmax 0` ⇒ **distance 与 anchors 同时为 0**。（只把 DFL 权重清零只能得到 `absmax 764`，只解释一半。）
  - **复现**：图绑好 512×768 后喂**一次** 96×96（不改绑图）→ 回到 512×768 第 2 帧起 `absmax=0.0 / zero_frac=1.0`。
  - **根因**：`Detect.forward` 形状变化时 `self.anchors, self.strides = make_anchors(...)` 换地址，旧内存被 allocator 回收；图捕获的是旧地址的读 → `dist2bbox` 全 0。**触发者：`tools/local_model.py:53` 每次启动的 96×96 校验探针**（与主跟踪器共用同一份半精度模型实例）。
  - **修法**：`CudaGraphForward._eager` 前后保存/恢复 head 的 `(anchors, strides, shape)`（`try/finally`）。**坑**：不能用 `isinstance(net.model,(list,tuple))` 判 head，它真实是 `nn.Sequential`；判错会让修复静默失效，现象变成 `absmax=8928`（anchors 长度不匹配广播）。
  - **验证**：修复后同一脚本 5 次全好；200 帧真实链路中途插 96×96 探针 → 坏帧 0、未回退、仍 fp16-graph；**272 项全绿**；900 帧回放与 D-039 基线逐帧全同。
  - **接手第一件事**：跑一局 `LIE_YOLO_GRAPH=1`，确认 `identity_info.inference` **全程**都是 `fp16-graph`、`error` 为 null、开局第 1 帧起 `dets.usable > 0`。若还有判死，`outputs/diag/` 会留两张图，按 D-047 的方法比画面。
- **上轮（2026-12-01，D-047）：23:25 局——取证文件拿到了，「画面 OOD」被证伪；保险丝第二次实机生效，整局 161 帧 TRACK 正常。**
  - **这局不是失败**：222 帧 / 13.82 s，`COUNTDOWN 36 / TRACK 161 / COAST 18 / ACQUIRE 5 / LOST 1`；候选 p50 15、conf p50 0.773。t=0.18 `n=134 usable=0` → t=0.28 `n=120 usable=0` → 判死 → t=0.49 已是 fp32 且 15/15 可用 → 之后全程正常。
  - **首次拿到真实现场**：`outputs/diag/audit_20261201_232506_0.png` 是**开局倒计时**（石盘底 + 大号白字「2」+ 白箭头 + 绿点）。
  - **证伪**：同一张 PNG 离线跑 fp32 / fp16-eager / fp16-graph（连跑 30 次）**全部 15 个可用框、`box_absmax 766`**；现场 `cls_max 0.9297` 与离线完全一致 → **类别分支真实、框分支退化，不是画面让模型 OOD**。
  - **又排除**：哨兵填 777 后 replay（40320 元素全被改写，图写入完整）；replay+两次 NMS+额外分配后 `equal_ref=True`（输出不被覆盖）；连续改绑 640/700 再切回（多图共存无污染）。
  - **机理坐实**：真实帧 pred 的 box 置 0 后走同参数 NMS → **150 个框**（0 面积框抑制不掉），与现场 134/120 同量级；`zero_frac 0.75 + box_min -0.0` 说明退化是**常量级**（DFL softmax 顶成 one-hot）。
  - **本轮改动（纯诊断）**：第一帧坏就落一张取证图，判死那帧再落一张（上次只留下第二帧，缺的正是第一次异常那张）。
  - **验证**：**269 项全绿**；900 帧离线回放与 D-039 基线逐帧全同（四项 ✅，0.000 px）。
  - **接手第一件事**：再跑一局。若再触发，`outputs/diag/` 会有**两张** PNG —— 直接看画面：两张一样 ⇒ 输入无关（图/权重状态）；不一样 ⇒ 找两帧的共性。另有一个待定方案：「开局前 1 s 走 fp32、之后再启用组合路径」，先看两张图再决定，别盲目改。
- **上轮（2026-12-01，D-046）：23:07 局——D-045 的保险丝实机首次生效（2 帧内自动回退 fp32，168 帧 TRACK 正常跟手）；退化框定性为「零面积塌缩」，不是 NaN。**
  - **这局不是失败**：226 帧 / 13.83 s，`COUNTDOWN 40 / TRACK 168`，跟手「目标−光标」p50 **10.3 px**。t=0.20 与 t=0.29 两帧 `n=130/120, usable=0` → 判死 → t=0.35 重建 fp32（`yolo 392.6 ms`）→ 立刻 14/14 可用。
  - **新证据**：两帧 `dets` 都是 `finite == n`、`x=[0,0]`、`y=[0,0]` —— **不是 NaN，是所有框塌成 `(0,0,0,0)`**。订正 D-045 的说法：坐标有限但退化（「框分支输出 0 + 类别分支仍有余量」）。
  - **字段订正**：`mode` 由 `_graph is not None` 推出，判死后模型要下一帧才重建，日志会把「待重建」显示成 `fp32-eager`（看着像 fp32 也出垃圾）。新增 **`pending_fp32`**。
  - **新增取证**：判死时把该帧 arena 原图存 `outputs/diag/audit_*.png` + 同名 JSON（`box_absmax/box_zero_frac/cls_max/n_nan`），单进程上限 5 份。判定规则：PNG 正常 + `box_absmax == 0` ⇒ 图 replay 出错；PNG 是过渡画面 ⇒ 模型 OOD。
  - **验证**：**268 项全绿**（新 `FaultDumpTest` 4 项）；`py_compile` 通过。
  - **接手第一件事**：再跑一局，若 `inference.error` 出现「检出全部不可用」，去 `outputs/diag/` 看那张 PNG 和 JSON —— 这一图就能定性，不用再逐帧猜。
- **上轮（2026-12-01，D-045）：22:49 局「还是锁死」——不是首帧慢，而是每帧 92–134 个不可用的检出框把「空检出」时间门顶住了，跟踪器永远停在 COAST。**
  - **这次和 D-042/D-044 不是同一个故障**：首帧 `stage_ms.yolo` 只有 **46.6 ms**，`fp16-graph`、`shape [512,768]`、`captures 2`、`fallbacks 0`、两组 `warm_shapes` 全在 —— 预热与形状绑定都正常。
  - **现象**：第 1 帧 16 候选（白色质心 → COUNTDOWN），第 2 帧起候选恒 0；COUNTDOWN 1 / LOST 1 / ACQUIRE 5 / **COAST 291**；`frames_with_target 1`；目标冻在 `(315.4, 215.1)` 14 秒。
  - **病根（三条独立证据）**：`decoy_ids` 长度 = 当帧检出框数 → 每帧 **92–134 个框**，但全被 `candidate_snapshot` 丢掉；所有点 `motion_support` **恒为 6.305e-16**（特征全 NaN → 输出饱和）；`decoy_scores` 全 0、`decoy_ids` 全 null。于是 `if len(dets): _last_dets_t = t` 被垃圾框一路刷新，**只在 `len(dets)==0` 时才问的 `_empty_timeout` 从未生效** → 永远 `_associate` 里 `best['j'] is None` → COAST。
  - **修法**：① `usable_dets()`（有限 + 边长 ≥1 px + 与 arena 交集）；② 检测器逐帧审计，组合档下连续两帧 `n>0 && usable==0` → **自动回退 fp32**，并把 `{n,usable,finite,x,y}` 写进 `inference_status()['dets']`；③ `_last_dets_t` 只认可用框，新增「全不可用 ≥15 帧且 >1.5 s」看门狗 → 重捕获。
  - **验证**：**264 项全绿**（新 `tests/test_unusable_detections.py` 14 项）；900 帧离线回放与 D-039 fp32 记录逐帧全同（0 帧模式差、0.0000 px、0 帧框数差）。
  - **接手第一件事**：再跑一局 `LIE_YOLO_GRAPH=1`，看 `identity_info.inference` 两个字段——`mode` 有没有从 `fp16-graph` 变成 `fp32-eager`（变了就是组合路径输出垃圾，`error` 会写「检出全部不可用」），以及 `dets` 的 `{n, usable, finite, x, y}`。**`finite=0` ⇒ NaN/inf 实锤；`finite=n` ⇒ 几何越界**，两条路下一步不同。
- **上轮（2026-12-01，D-044）：21:51 局「卡一下然后锁死」的真凶不是首帧慢本身，而是「首帧慢 → 被判成对话框已关闭 → reset 回 ACQUIRE」。已修，并补了第二个预热形状。**
  - **三局事实**：同一进程（pid 27064），全部 `fp16-graph`、`fallbacks 0`。失败局只留下 **7 帧**诊断，之后 260 行空诊断、`dialog_roi null`、`infer_ms 1.4`（连 YOLO 都不跑），17 秒鼠标不动；另两局正常（COUNTDOWN 158/TRACK 199、COUNTDOWN 59/TRACK 229）。
  - **病根（可复现于日志）**：首帧 `stage_ms.yolo 3145.5 ms`（`cpu 2841.6`），第 2 帧时间戳 3.32 s。旧 `_dialog_closed` 在**检测之前**判 `t - _last_dets_t > 2.5 s` → 第 2 帧 LOST、第 3 帧 `reset()` → ACQUIRE。**一帧卡顿就自毁。D-042 的 20:55 局是同一个机制。**
  - **修法**：① `_dialog_closed` 拆成 `_chrome_changed`（内容证据）+ `_empty_timeout`（时间门），时间门只在 `len(dets)==0` 时才判，空检出路径 `need_frames=1`；② `WARM_ROIS = ((432,646),(422,636))` 两个形状都预热（`warm_shapes` 进 `inference_status()`）——三局 arena 都是 636×422~424 → **512×768，正是原来漏掉的那个**。
  - **验证**：单测 +6 项（`tests/test_dialog_close_gate.py`），全量 **250 项**（唯一失败是 `test_250hz_ticks` 这类满载抖动，单独重跑 3 次全绿）；900 帧离线回放与 D-039 fp32 记录**逐帧全同**（目标点最大差 0.000 px）。
  - **未闭合**：3145 ms 本身归因未定（离线预热后首次 512×768 只要 18–31 ms，形状解释不了；同进程 `warmup_ms` 也从 1580 涨到 2870，指向开局 GPU/整机争用）——下一局看 `stage_ms.cpu` 占比即可分辨。
  - **接手第一件事**：跑一局 `LIE_YOLO_GRAPH=1`，确认 `inference.warm_shapes` 含 `[512,768]`、`fallbacks 0`，且**开局第一帧 `yolo` 是个位数 ms**；万一又出现「一帧 2–3 s」，这局应该继续跟手（不再锁死），把日志给我复核归因。
- **上轮（2026-12-01，D-043）：13:11 那局的失败不是 graph 的锅——画面不是同一个场景（物体小了 4.4 倍）；D-042 预热实机确认生效。**
  - **预热有效**：13:11 局全程 401/401 帧 `fp16-graph`、`captures 1`、`fallbacks 0`、`warmup_ms 1580`，**开局第一帧 `yolo` 31.9 ms**（fp32 47.6，20:55 那局 2822）。D-042 的 `_warm_graph()` 可以结案。
  - **速度（带口径）**：`yolo` 12.56 vs 24.29（1.93×）、`total` 25.76 vs 48.29、帧率 29.6 vs 19.0。但两局 `reg` 7.31 vs 11.96 说明整机争用状态不同，**报性能仍用 D-042 同场景 A/B 的 3.42 ms**。
  - **失败现场**：`COAST 382 / TRACK 2`，`selected_id` 96% 为 `null`，目标点外推掉到 `target_y −525`，光标停在 `(937,1084)`——「跑出去再不动」。
  - **关键判据（以后先看这个）**：候选框宽 p50 **136 → 30**、每帧候选 **15 → 5**、`initial_target_coverage.status` **`matched` → `unmatched`**（白点被 CPU 检出 71 次、被 YOLO 框盖住 0 次）。fp16 只改 0.11 px 框位，改不了这个量级；17 局历史全是 14–15 候选 + 103–147 px。**⇒ 那局 arena 里是另一个画面（换图/换视频/缩放，待用户确认），不能当 A/B。**
  - **接手第一件事**：再跑一局 `LIE_YOLO_GRAPH=1`，开跑 30 秒内核对三个字段——`inference.mode == "fp16-graph"`、`candidates` 框宽中位数 ~136 px 且 ~15 个、`initial_target_coverage.status == "matched"`。对上之后才比 `stage_ms.yolo`。
- **上轮（2026-11-30，D-042）：实机 A/B 成立（同机归一化省 3.42 ms），首帧 1.6–2.8 s 已用构造期预热修掉。**
  - **收益**：`yolo` 11.37（fp16+Graph）vs 24.01（fp32），`total` 25.93 vs 47.40。用纯 CPU 的 `reg` 归一化整机漂移（1.62×）后**省 3.42 ms**，与 D-040 离线预测 3.6 吻合。
  - **踩的坑（必读）**：组合路径首帧 `yolo` **1.6–2.8 秒**——`_load_model` 的 `predict` 预热跑在 `deepcopy` 实例上，覆盖不到组合路径。20:55 那局因此第 3 帧起 `arena_roi: null`、后 409 帧全 ACQUIRE/LOST、目标冻在石盘正中。**新增任何「首次执行」路径都要问一遍：这笔开销落在构造期还是开局第一帧？**
  - **修法**：`_warm_graph()` 在构造期用 dummy 646×432 跑 3 次（eager → 捕图 → replay），首帧 **1590 → 7.6 ms**，构造 5.5 → 7.7 s。
  - **顺带修**：`CudaGraphForward.__call__` 改为「确认要改绑才 release」，否则 `local_model` 的 96×96 探针会白扔预热好的图。
  - **仍未解决**：新形状（换窗口分辨率）的首次 eager 也要 1.6 s（fp16 kernel 首次加载）。只预热了 544×768。
- **上轮（2026-11-30，D-041）：`motion_params` 埋点一直在，上轮「日志盲区」是取样取错（末帧）；补测试锁死 + 修快照拷贝。**
  - 事实：`MouseFollower.update_position` 的两条提交路径早就传 `_motion_params()`，19:32 局 **236/313 帧有值**（含 `output_hz: 250.0`、`pause{...}`）。**主链路一行未改。**
  - **读日志的口径**：`motion.motion_params` 只在「真正提交目标」的帧非空；COUNTDOWN/COAST/LOST 帧是 `{}`（键在，不缺）。**别拿每局末帧当代表**——上一轮就是这么错判的。
  - 唯一实改动：`MotionTelemetry.mark_target_submitted` 的 `pause` 子 dict 由共享改成复制一层（防污染已落盘帧）。
  - 测试：`test_output_pacing.MotionParamsTelemetryTest` 3 项（含 `update_position` 端到端）、`test_motion_telemetry` 2 项；回归 **241 项全绿**。
  - **对 A/B 的意义**：以后确认「250 Hz / 停顿是否生效」直接读 `motion_params.output_hz` / `.pause.enabled`，不用问人。
- **上轮（2026-11-30，D-040）：fp16+Graph 已接进主链路，默认关、`LIE_YOLO_GRAPH=1` 开。**
  - 新 `tracker/yolo_graph.py`（`resolve_mode` / `GraphPolicy` / `CudaGraphForward` / letterbox+NMS），改 `YoloShapeDetector`（`YoloConfig.graph`、缓存键带精度档、`detect` 两条实现、`_rebuild_fp32`、`inference_status`）、`identity_diagnostics`（新增 `inference`）、`runtime_identity`（`execution.inference`）、`local_model.forget`、两个离线工具加 `--graph`。**默认 fp32 `predict` 一行未改。**
  - **开关只有两态**：`LIE_YOLO_GRAPH=1` → fp16+Graph；`LIE_YOLO_HALF=1` → 自动升级成组合；`LIE_YOLO_GRAPH=0` → 强制 fp32。**「fp16 eager」这一档已从代码里删掉**（D-038 证过是负优化）。
  - **必须知道的实现前提**：`BasePredictor.setup_model` 每帧 `deepcopy(model)`，所以**不能**替换 `forward` 挂图。组合路径自己复刻 `predict` 的 letterbox + NMS（D-038 验过 fp32 0.0001 px），`predict` 只作为默认/回退路径。也正因如此，整帧省的 8.6 ms 里有一部分是「跳过 predict 的每帧包装」，不全是图。
  - **实测**：整帧 `_track` 32.22 → **23.62 ms**（−26.7%）；单次 `detect` 15.06 → **10.89 ms**；900 帧整链精度与 D-039 的 fp16 同构（**目标点 p90 0.000 / max 0.250 px**、真身选中 0 分歧、框数 899/900 仍是那个 `conf=0.1508` 的贴线框）。
  - **保护机制**：同形状连续 2 帧才捕图（避开 96×96 校验探针）→ 换 arena 释放旧图重捕（4 次封顶）→ 构图/replay/预算异常时**本帧 eager 出框**（实测 26.3 ms、框数正确）+ **下一帧重建 fp32**（221 ms）+ `error` 落盘；非 CUDA / grad / batch>1 直接 eager。一次性构图 **61–71 ms**（开局第 2 帧），显存 **+72 MiB**。
  - **接手第一步**：让用户开 `LIE_YOLO_GRAPH=1` 打一局，看三件事——① 日志 `stage_ms["yolo"]` 是否从 ~18.3 掉到 ~11–12（若只掉 4 ms，说明 predict 包装那部分在真机被别的线程盖住了）；② 会话 `runtime.execution.inference` 是否 `fp16-graph`、逐帧 `identity_diagnostics.inference.graph.fallbacks` 是否为 0；③ 首帧 `identity_diagnostics` 的 12 个老键是否与 fp32 局同构（别只看新加的 `inference`）。异常就 `LIE_YOLO_GRAPH=0` 一键回退。
  - 已知未验：身份层 A/B（素材仍只到倒计时）、capture 的 70 ms 抖动（落在倒计时阶段，理论无害）。
- **上一轮（2026-11-30，D-039）：fp16 的「1 px」验完了——典型只有 0.09 px，可以上「fp16+Graph」，但要按开关上。**
  - 新工具 `tools/compare_yolo_precision.py`（`run` / `compare` / `survey` / `compare-survey`），**没动主链路**。跑法：
    `run --json a.json`、`run --half --json b.json`、`compare a.json b.json`、`survey --count 320`、`compare-survey`。
    **必须两个独立进程**：`predict(half=True)` 会改模型内部状态，同进程连着跑会让「fp32 参照」失真。
  - **确定性基线先立住**：同配置 fp32 跑两遍，框中心 / 目标点 / 诱饵 offset 全 **0.000**。整链逐位确定。
  - **真实视频整链**（`cycle_00065.avi` 132 帧）：框中心 Δ p50 **0.089** / p90 0.241 / max 1.134；真身选中 **0 分歧**；`ratios` argmax **0/132**；**目标点 p50 0.000 / p90 0.000 / max 0.273 px**。
  - **真实帧普查**（`分类/photo1` 抽样 320 帧 / 4944 框对）：**框数 320/320 全同**；系统偏移 0.001 px、尺度误差 0.006‰ → 纯随机 0.165 px。叠加到 2.69 px 预算只 **+0.2%**。
  - **D-038 的 0.9963 px 是最坏情况**，不是典型值——它对应「每帧最大框 Δ」的尾巴（本轮 p90 0.478、极值 2.51）。
  - **身份层还差一步**：素材只到倒计时，`MotionDecoder`/`MotionRanker` 从未 step。诱饵星座重放的分歧（末帧 22 px）用「fp32 框随手抖 0.1 px」对照**同样出现**，所以不是 fp16 的锅，但也没验到身份判别。**实机首局要对比 `identity_diagnostics`。**
  - **接手第一步**：要么实装 `LIE_YOLO_GRAPH`（配合已有的 `LIE_YOLO_HALF`），要么先要一局实机 A/B。实装时注意图绑定输入形状（`rect=True` 最小矩形，750×500→512×768、646×432→544×768），换 arena 要重捕（12–14 ms）。
- **上一轮（2026-11-30，D-038）：CUDA Graph 测完了，结论是「单独上不值得」。**
  - 新脚本 `tools/bench_yolo_cudagraph.py`（三条路径 × 四层口径，**没动主链路**）。跑法：`python tools/bench_yolo_cudagraph.py --frames 40 --load --half --json out.json`。
  - **fp32 只省 0.5–0.9 ms**：eager 的 CPU launch 9.11 ≈ GPU 10.55，完全重叠，没有空隙可省。**「8.3 ms dispatch 地板」在 512×768 下不存在。**
  - **fp16 省 6.5–7.0 ms**：fp16 的 kernel 数 594 vs 361（+65%，多出 NCHW↔NHWC 与 Half 版 batchnorm），launch 13.34 **反超** GPU 5.64 → CPU 成瓶颈，图把 launch 压到 0.46。
  - **`LIE_YOLO_HALF=1` 单独开是负优化**（慢 2.9 ms）。fp16 必须配 Graph。
  - 一致性满分：graph vs eager **40/40 框数全同、逐框 0.0000 px**；fp16 相对 fp32 有 **~1 px 框位偏移**（最近邻 0.9963），上之前要单独 A/B。
  - **纠正**：`imgsz=768` 不是正方形，`rect=True` 给 750×500 → **512×768**、646×432 → **544×768**。图绑定形状，换 arena 要重捕（12–14 ms，很便宜）。
  - **接手第一步**：如果要做 yolo，只能做「fp16+Graph」组合，且第一件事是验 fp16 的 1 px 对框中心（目标点）的影响；不要单独加 `LIE_YOLO_GRAPH`。
- **上一轮（2026-11-30，D-037）：关标签对照跑完，帧率这条线的结论定型了。**
  - 关标签 26.8 fps vs 开标签 27.0 fps（同 arena、同代码）→ **预览只值 0.9 ms/帧（2.7%）**，`yolo`/`reg` 一分不动。**别再优化预览。**
  - 13:45 的慢 = 1.35× 面积 × 1.8× 整机执行速度下降（`yolo` 面积无关却慢 1.81×、`reg` 归一化 1.80×、本线程 `cpu` 1.76×）。**不要按「削争用方」去修。**
  - **订正 D-036**：`reg` 7.58 ms 里 FFT 只 ~2.6 ms，半分辨率只省 **2.0 ms（+6% → 28.4 fps）**，不是 32 fps。那条推算的口径错了（把整段按 FFT 加速比缩放）。附带：FFT 耗时对尺寸高度非线性（750×500 = 6.93 ms，646×432 = 2.58 ms），**不能按面积外推**。
  - **帧率只剩 yolo 一个真目标**（19.05 ms / 占 54%，比 guard+pre+reg+assoc 之合还多）→ CUDA Graph，预估 19 → 10–12 → 33 fps 上下。**接手第一步就是写独立测量脚本**（不动主链路，要求逐框 ≤0.1 px、框数完全相同、真省 ≥4 ms 才加 `LIE_YOLO_GRAPH`）。
  - 顺手修了 `analyze_stage_profile.py` 里 assoc 结论的**固定文案**（原来无条件打印「是等不是算」，本局实际等待只占 6%，被写反，D-036 的判断就是被它带偏的）。
  - 算 fps 必须**分段**：13:45 那局前 40.9 s 是 11.8 fps 的 full 帧、后 11.9 s 是 30 fps 的空转早退帧；`837 帧 / 266 s = 3.1 fps` 是错的。
- **同轮诊断（2026-11-30，D-036）：12.6 fps 与 27.9 fps 是同一份代码——1.35× 面积 + 1.7× 整机争用。**
  - 证据：`yolo` 输入尺寸完全相同（imgsz=768）却慢 1.78×；`wait`（没拿到 CPU）2.56 → 15.57 ms；`reg` 归一化后 1.72×。
  - 慢是**均匀**的（`reg` p10 就 16.08 ms），别按「5 帧 assoc 尖峰」去修。
  - 已实测：`reg` 半分辨率 FFT **6.93→1.76 ms（3.9×）**，门限判定 57/57 一致、位移差 p50 1.16 px；**风险是 `MIN_SHIFT_RESPONSE` 要按新分辨率重标定**。⚠️ 这条的**收益换算已被 D-037 订正**（只值 2.0 ms，不是 5.2）。
  - 整盘 CUDA Graph 只能包 forward（NMS 有数据相关形状，进图会错）。~~上限 18.3→10–12 ms~~ → **D-038 实测：fp32 只省 0.5–0.9 ms（eager 的 launch 与 GPU 完全重叠），不是 8 ms**；fp16+Graph 才有 6.5–7.0 ms。
  - 预览 720p+JPEG 只有 4.4 ms/帧，不是 47 ms 的主犯；「关标签跑 30 秒」那条对照**已做完（D-037）**，只值 0.9 ms。
  - **接手第一步**：见上面 D-038 —— 不要单独上 Graph；要做只能做 fp16+Graph 组合，先验 1 px 框位偏移。
- **本轮（2026-11-30，D-035）：D-034 的两个节奏补丁上线，都能一键回退。**
  - **输出节拍 120 → 250 Hz**（`mouse_output_hz`，默认 250）：控制律每 4 ms 算一次，不是输出层插值——插值会把每 tick
    最后一笔推到 tick 末尾，平均多 4 ms 延迟，而离线对照只比 tick 时刻的误差，看不见这 4 ms。离线：事件 111.3→**196.5 /s**、
    空档 8.33→**4.00 ms**、误差 p50 9.8→10.3 px。假游标实测 **250.0 tick/s**（120 档 119.5）。
  - **关键坑（下一个接手的人一定会踩）**：Windows `wait/sleep` 默认 15.6 ms 粒度，`wait(0.004)` 会被凑成 ~16 ms。
    `_motion_loop` 里节拍 <7.5 ms 时调 `winmm.timeBeginPeriod(1)`，≥7.5 ms 时 `timeEndPeriod`。**别把这段优化掉。**
    另外节拍用绝对截止时间推进（`_pace`），因为目标提交的 `notify_all` 会提前唤醒 wait。
  - **停—动节奏**（`mouse_pause_enabled`，默认开）：保守档 **0.4 次/秒 × 60 ms**（≈7–9% 静止，误差 p50 +0.3 px）。
    实测人类签名 1.5 × 80 ms 的代价是 17.5% 静止、p50 +2.2 / p90 +7.6 px，**故意没默认上**。落后 >25 px 时不触发停顿。
    `PauseSchedule` 在 `tools/pause_schedule.py`（`track_rhythm` 只是转出口，测试锁死同一个类）。
  - 网页端设置面板新增「输出节拍」滑块（60–250）与「停—动节奏」开关 + 停顿频率/时长；状态行显示 `节拍 250 Hz；停顿 N 次 / X s`。
  - 回归 **176 项全绿**；`py_compile`、`node --check`（`gui_check.js` 由页面 JS 抽取）通过。
  - **接手第一步**：等用户实机 A/B。只看三件事——阶梯感是否消失、脱靶次数是否上升、`stage_ms` 是否变化（不应变）。
    回退：`mouse_output_hz=120`、`mouse_pause_enabled=false`。若游戏里卡顿，先怀疑 250 Hz 下每秒 500 次 Win32 调用。
- **上轮（2026-11-30，D-034）：又两局测谎，是「纯追踪」样本——画像不能重算，但量出了跟随器的节奏差距。**
  - 两局各 4 次点击**全是 UI 点击**（开局原地 + 结尾 (1272,1063)），`clicks_used=0`，`human_profile.json` **不要**重算。
  - 有价值的是 250 Hz 连续追踪（134 s / 122 s，空档 p50 4.06 ms）。三局签名一致：停顿 **1.5 次/秒**、停顿 80–86 ms、
    静止 **16–18%**、反向 1.7–1.9%、曲率 47–55。停顿到达近似泊松（IOI p50 466 / 均值 667 ms），时长 lognormal(80 ms, σ0.73)。
  - 同一目标对照：我们的事件节拍 **8.3 vs 4.1 ms**、停顿 **0.25 vs 1.50 次/秒**、静止 **2.4% vs 16.4%**、反向 **8% vs 1.9%**。
    前两条是机制差（120 Hz tick / 连续伺服），第三条主要是前馈在「代理目标」上的过冲。
  - 两个补丁在模拟里已验证：**250 Hz 输出插值**（代价 0，事件 183.8/s、空档 4.3 ms）、**停顿模型**（1.54 次/秒、17.6%，代价 +1.9 px 误差）。
    **都还没上线**，等裁决。（→ D-035 已上线，见本节顶部）
  - 新工具 `tools/track_rhythm.py`（`--sim` 看同目标对照、`--fix` 看三个补丁变体）+ 11 项测试，回归 168 项全绿。
  - **接手第一步**：先看 `STATUS.md` 的「下一步 0a」，用户要先决定补不补节奏。另外 `track_rhythm --sim` 的目标是**代理**（真人游标比真目标滞后），
    只可用相对量，别拿它做绝对判决——这条写在 `STATUS.md` 的待确认里。
- **上轮（2026-11-30，D-033）：真人数据到手，画像从「合成验证」变成「实测并已启用」。**
  - 三份录制：两局点击（116 次）→ `outputs/human/human_profile.json`；一局 111 s 连续拖拽 → `human_profile.py trace`。
  - **画像参数（全部实测）**：时长饱和曲线 T0=0.050 s / Tinf=0.573 s / D0=143 px；弧偏 −0.022±0.163；时间占比 0.18/0.30/0.52；
    按住 106±18 ms；点前停 119±99 ms；过冲率 7%；抖动 0.29 px。连续追踪：均值 195 px/s、p99 1708、**14% 的时间完全不动**。
  - **修掉 4 个度量/模型错误**（都是上一轮埋的）：① T 算到「按下」而非「停住」，含 119 ms 停留，tail 被抬到 0.65；
    ② 一次点击混了多个子动作（42% 含 >50 ms 停顿，16% 含 ≥2 个），不切分时菲茨截距被压到 −0.33 s；
    ③ 菲茨只给距离不给宽度是欠定的，改**饱和曲线**；④ PAVA 会把中段压平（114–310 px 全并成 0.264 s），已弃用。
  - **修掉 1 个真行为 bug**：弧偏原本**每 tick 重抽**（`CONTINUOUS_FOLLOW` 下 120 Hz），把路径初始切向旋转 `atan(arc/0.18)`，
    σ=0.163 时是 ±40°、每秒 120 次。改成 `ARC_RESAMPLE_S=0.40` 保持，回放反向 3.57→3.03%，代价 +0.3 px 误差。
  - **订正**：D-032 的「旧公式快 3 倍」是拿需求示例参数 `a=0.12,b=0.06` 算的；实测是 **1.2–1.9 倍**（150 px 最差 1.92×），800 px 以上反而偏慢。
  - **一个新发现的混淆**：日志里的游标含约 2 px/帧位置误差（同算法日志反向 12.50% vs 离散模拟 3.60%）。
    **D-029/D-030 里基于日志游标曲率/反向率的判断都要打折**，约 2/3 可能来自读回。
  - **接手第一步**：画像已经启用，实机只需看三项——脱靶次数、有无「每帧换弯法」的抽动、`stage_ms` 是否变化。
    回退是单键的：`web_settings.json` 的 `mouse_bezier_profile` 清空即回到旧轨迹。
- **本轮（2026-11-30，D-032）：真人画像三段式落地，动作层第一次有了「实测手感」参数。**
  - 三个模块：`tools/record_human_mouse.py`（250 Hz 录制，JSONL 流式落盘）→ `tools/human_profile.py build`（切 Stroke、算 5 个参数、按 8 方向分桶）→ `human_profile.sample_move()` / `BezierMotion.apply_profile()`（离线生成 / 在线接入）。
  - **量出一个硬结论：旧时长公式在 80 px 上比真人快 3.0 倍**（0.164 s vs 菲茨 0.500 s），300 px 快 2.1 倍；且 D<150 px 时单段贝塞尔退化成直线，弧偏恒为 0。所以「看着不像人」不只是抖动问题，**速度曲线本身就不是人的**。
  - 学习端能还原真值：a 0.110/0.120、b 0.0608/0.060、σ_T 0.023/0.025、弧偏 0.054/0.050、按住 85.0/85 ms。三个口径坑（T 起点、弧偏峰值平滑、传送门守卫）各自都有合成数据印证，别以为是可选优化。
  - `BezierMotion` 阶段 I 只在 `apply_profile()` 之后生效，**`_profile=None` 时逐位保持旧行为**（既有 41 项动作层测试全过）。配置键 `mouse_bezier_profile`（默认空）。
  - **接手第一步：先录一局真的。** 参数目前**没有一个来自真人**，全是合成数据验证。跑 `python tools/record_human_mouse.py --countdown 3`，玩 2 局 Ctrl+C，看 `pooled.fitts` 的 R²（<0.35 说明混了追移动靶与点静止靶，要分开录）和 `by_direction` 的弧偏（左右手不对称是最值得复现的部分）。然后再谈 A/B。
- **本轮（2026-11-29，D-031）：目标点噪声预算量清了，结论是「滤波到顶、只能换掩膜」。**
  - 新增 `tools/analyze_target_point.py`（13 项测试）：把「检测框中心 → 喂给解码器的测量点 → 输出目标」三级分开量；抖动口径用「二次去趋势残差 ÷ 0.505」，那个 0.505 是 σ=3 px 白噪声仿真标定的杠杆补偿，**不除会低报一半**。
  - 实测两局：框中心 **6.38 / 4.28 px**，输出 **2.69 / 3.05 px**（衰减 0.42 / 0.71×）。把单极点作用在框中心上，要达到同等抖动需要 τ≈**76 / 51 ms**，而解码器标称 τ 只有 28 ms——**波束平均已经白送 2–3 倍降噪，滤波器没有余量了**。
  - 同一目标三估计器对照（`cycle_00065.avi` 的 132 个倒计时帧）：框中心 1.37 px **且相对形状质心系统性偏 5.28 px**；白色质心 0.65 px；梯度质心 1.25 px 但偏移 8.94 px；亮度掩膜 132 帧里 74 帧退化。**颜色无关的廉价亚像素估计全部失败。**
  - `tracker/yolo_motion_tracker.py` 新增 `identity_diagnostics.center_probe`（框中心 / 残差质心 / 白色质心 / 本帧实际用哪个），**纯读取、零行为变更**，两条返回路径都埋了。回归 97 项全绿。
  - **接手第一步：先裁决要不要上分割模型。** 分割掩膜是唯一能同时吃到「抖动 −2 倍」和「消 5.3 px 系统偏差」的路；不做的话目标点就停在 2.7–3.0 px，动作层再做都是边际。原「裁剪 256 + CUDA Graph」**不能按原计划做**：256 窗里通常只剩 1–2 个框，`DecoyConstellation`/`ratios` 需要整盘 ≥3 个框，诱饵身份会直接失效。
- **最新的十轮（D-023 ~ D-033）先读 `STATUS.md` 顶部十节**，本节下半部分是更早的 D-021/D-022 记录，条理上落后于 STATUS。
- **本轮（2026-11-29，D-030）：贴近静默已实装，代码默认关闭、实机配置已开。**
  - 实现：`BezierMotion.HOLD_ENTER_PX / HOLD_EXIT_PX / HOLD_MAX_TARGET_SPEED`。误差进入保持带即冻结位置（上层不写游标＝真静默），涨到退出带才恢复；释放时立即重建路径。速度门限取 `max(EMA, 最近一次原始速度)`——只看 EMA 会在冷启动把高速目标误判成慢（实测 4 次误静默全在 t≈0）。
  - 离线（`tools/sweep_settle_hold.py`，回放自检误差 p50 7.81 vs 实测 7.81）：2/4 档两局一致，反向 −47%/−45%、曲率 −30%/−27%、方向一致性 −12°/−13°，静止帧 1%→8%，代价误差 p50 +1.2 px（p90 不变，是系统性滞后而非尖峰）。停顿 p50 33 ms，仅 4.9% 落在目标 >100 px/s 时。
  - **实机配置 `web_settings.json` 已置 `hold_px=2.0 / exit=4.0 / max_speed=150`，并把后端从 `abcurves`（上次 A/B 残留）切回 `bezier`**——静默只对 bezier 生效。关闭只需把 `mouse_bezier_hold_px` 改回 0。
  - **接手第一步：真机 A/B。** 看脱靶次数、`stage_ms`、有无「追着追着冻住」的观感。没验过之前不要加大保持带（3/6 只多降 6% 曲率，误差再涨 0.8 px）。
  - **同时记下一个更重要的事实**：bezier 的目标路径曲率 464.7 > 游标 277.8，后端已在替输入做平滑；参照的目标点本身只有 144.5。**曲率的主要来源是目标点估计，不是动作层**——下一步要动的是目标点估计（见 D-031：α-β 重标定与亚像素加权两条已否决）。
- **上一轮（2026-11-29，D-029）：两局实机对照 bezier vs abcurves。** 用户给了两局测谎录制（`session_20261129_225546_1` = bezier、`..._225628_2` = abcurves），问行为是否一致、哪个更拟人。
  - 新增只读对照工具 `tools/compare_session_paths.py`（自动识别本机 / 参照两种日志格式，曲率与反向密度做长度归一化），配 6 项测试。
  - **结论：同一族、不同调；按「接近已被接受的参照行为」口径，bezier 更拟人。** 稳态反向率 10.2% vs 13.4%、曲率 260 vs 334 °/100px、误差 p50 7.8 vs 9.1 px、静止帧 1.8% vs 0.3%。
  - **ABCurves 冷启动有缺陷**（不是拟人取舍）：误差 277 px 持续 ~1.3 s，单帧最大 481 px。根因是 `motion_backends.py:_stabilized_model_delta` 只在目标速度 >120 px/s 时限幅，冷启动目标静止则模型增量原样输出；且 276 px ÷ 4 = 69 counts 远超该类注释里实测的 25 counts。
  - **最大的差距不在两后端之间**：与参照轨迹同条件重采后比，方向一致性我们 36–40° 而参照 10°，曲率是它的 2.3–2.9 倍。想更像人，该动的是「沿目标方向走」这件事，不是换后端。
  - 读数纪律：`cursor_point` 是读回值、带 `cursor_age` 抖动；把参照光滑路径按同抖动重采会让反向率从 1.77% 涨到 7.52%。**绝对反向率跨来源不可比，只能在同一条采集流程内比。**
- **本轮（2026-11-27，D-028）：真正的提速路径量出来了——裁剪 + CUDA Graph，不是换后端。** 上一版我推断「9.5 ms 地板是 PyTorch 的，换 ONNX Runtime 能到 30 fps」，**实测一半被证伪**：
  - 同输入 `512×768` 裸前向：PyTorch-CUDA **8.55**、ORT-DML **8.79**（IOBinding 8.67）、ORT-CPU 59.07。**DirectML 不快。** 装的是 `onnxruntime-directml`（只有 DML+CPU EP，无 CUDA EP）。
  - 计时坑：`run_with_iobinding()` 返回≠算完，不 `copy_outputs_to_cpu()` 会量出 **1.51 ms** 假数。
  - 真因是**执行模式**：PyTorch eager 有约 **8.3 ms 硬地板，与输入尺寸无关**（384×192 仍 8.42）；**CUDA Graph 降到 2.94**；DirectML 无地板（2.43）。地板是 101 层逐 layer dispatch，不是算力、不是后端。
  - **D-026「矩形输入省 12%」错了**：`imgsz=768` 本来就 auto-letterbox 成 `(1,3,512,768)`（前置钩子实测），那条实装建议作废。**D-027「缩输入不省」只在 eager 下成立**。
  - **全帧降分辨率彻底关闭**：384×256 框中位数 0、命中 7.9%；288×192 命中 0%。
  - **唯一可行路径（已离线验证、未实装）**：预测位置附近取 256×256 裁剪、1:1 尺度送检 + CUDA Graph → 端到端（预处理+前向+解码+NMS+同步）**3.63 ms**，中心偏差 p50 0.61 px、max 1.29 px、解码空帧 0。对照：同裁剪走 `predict()` 8.62、全帧 11.17。**净收益 −7.5 ms。**
  - 接手第一步：**不要直接改 tracker**。要先补三条保护——目标离开裁剪窗、目标刚出现无预测位置、诱饵把窗抢走；这三条不解决，裁剪版会比现在更容易丢目标。
- **重训这条路已关闭（D-027）**：用户判定 `train/` 不是想要的结果；且 eager 下参数砍 3.6 倍只省 0.81 ms。数据集、权重、训练脚本均已清理，`train/` 恢复原样未被引用；默认权重仍是 `models/lie_yolo11s.pt`。
- 五份根目录项目档案已同步；三种拟人轨迹测试模式，默认仍为 `damped`。
- **本轮新增（2026-11-26，D-022）：贝塞尔目标点平滑（α-β）+ 网页滑块**。用户选定“先走 3”——先做低强度目标点平滑、实机跑两局再决定是否动识别帧率。
  - `BezierMotion` 新增 `TARGET_SMOOTH_S`（默认 0.04 = 40 ms，网页“目标点平滑”滑块 0–120 ms，配置键 `mouse_target_smooth_ms`，仅 `bezier` 显示）：α-β 临界阻尼滤波（`alpha=1-exp(-dt/τ)`、`beta=alpha²/(2-alpha)`），`dt` 走**真实时间轴**；只在收到新测量时更新；同一测量值持续 0.15 s 视为静止并收敛；新息 >150 px 视为重锁直接重置。
  - 配套：前馈速度改用**平滑位置差分**（否则位置走平滑点、速度走原始差分，抖动从速度侧又灌回来）；死区吸附前要求平滑器已收敛（`SETTLE_CONVERGE_PX=0.5`，否则光标永久停在目标后方 τ×v）；`_motion_params` 快照新增 `target_smooth_ms` / `bezier_settle_px`。
  - 修掉的 bug：前馈速度 EMA 复用了 `_velocity_stamp_s`，而同 tick 的 `set_target_velocity` 已推进它 → dt 恒为 1 ms、增益 0.8%，平滑速度进不了前馈（`_ff` 卡在 22 px/s，200 px/s 的目标被误判静止而提前吸附）。改用独立时钟 `_smooth_vel_stamp_s`。
  - 效果（慢局 154058 / 快局 154756，1.8×、lead 20 ms）：50 ms 转向 p90 **14.0°→12.5° / 12.5°→11.3°**、换向率 5.2%→4.3% / 5.0%→4.1%、tick 级高频偏离 p50 1.414→**1.333** / 1.667→**1.491**；代价：误差 mean 5.17→5.54 / 5.92→6.25 px。合成：const200 4.97→**4.11**（变好），circle 13.44→**19.32**、sine 19.13→21.22、steps 16.63→19.92（曲线/大位移变差）。
  - **强度曲线**（滑块）：40 ms 抖动 −6%；80 ms −25% 但 `circle` 42.0 px；120 ms `circle` 69.6 px。结论：**旋钮而非修复**，越平滑越切弯；真正差距仍是帧率（同轨迹 30 fps p50 3.22、19.5 fps 4.60–4.99）。
  - 六项被证伪并撤销：滞后补偿系数、α-β-γ、外推带加速度、最小步长透传门控、路径形状参数复用（实测 81% 重建路径 <12 px 走直线，零影响）、用 α-β 的 v 状态做前馈。已写入 D-022，**不要重复尝试**。
  - 回归：**63 项 unittest 全部通过**（新增 `tests/test_bezier_target_smooth.py` 5 项）；`py_compile`、`node --check` 通过。
  - **实机未验证**：40 ms 是否“顺”得出来、弯道是否明显“抄近路”，均待用户实测。
- **上一轮（2026-11-26，D-021）：与对方成品程序同口径对比 + 修掉被“轨迹速度”污染的单位**。用户跑了慢/快两局（`154058`/`154756`），又用对方程序跑了慢/快两局（`155504`/`155237`），反馈对方“效果很好”。
  - 新工具 `tools/compare_with_reference.py`：把双方会话放到同一把尺子上（逐识别帧的目标点/光标点/时间戳 + 对插值真值的误差）。对方光标**恒停在目标下方 114.2 px**（IQR 4 px，属刻意瞄准偏移），故比较“扣掉中位偏移后的残差”；`--replay` 能把我们的后端喂到对方的真实轨迹上，`--replay-fps` 用来模拟我方帧率。
  - **核心结论：跟随算法不输，差距在输入帧率。** 同一条对方轨迹：30 fps 喂我们 → p50 **3.22 px / ≤8 px 81.6%**（对方 3.66 / 87.4%）；19.5 fps 喂 → 4.60 / 69.4%。链路：我方 19.2–19.7 fps、推理 p50 50–51 ms；对方 30.3 fps、处理 31 ms。
  - 修掉的 bug：`speed_scale` 污染物理单位——staleness 用运动时钟（1.8× 下 51 ms 算成 92 ms）→ 越过 0.08 s 门限后外推被整段关掉、落点退回陈旧目标；外推位移多推 80%；pace 物理速度被放大 1.8 倍（`PACING_MAX_STEP_PX=16` 实际 28.8 px/tick）。改为「内部速度=真实 px/s，位移=speed×真实 dt」，`PACE_GAIN` 由 2.0 重扫到 **4.0**。
  - 效果：19.5 Hz 下 p50 **9.09→4.60**、≤8 px **41.2%→69.4%**；30 Hz 下 3.30→3.22。我方两局重放：慢 6.32→5.66、快 6.32→6.00。
  - 次级差异（已量化未处理）：对方目标点自身高频偏离 0.80–0.88 px（我方 1.67–1.70）；对方光标比其目标更平滑（50 ms 转向比值 0.75，我方 0.95–1.43）。α-β 平滑能补但误差 +1 px，默认不启用。
  - 回归：**58 项 unittest 全部通过**（后由 D-022 增至 63 项；`tests/test_bezier_units.py` 3 项，旧语义下有 2 项会 FAIL）。
  - **实机未验证**：D-020/D-021/D-022 均待用户实测。
- **上一轮（2026-11-26，D-020）：贝塞尔消除 21 Hz 顿挫（连续重规划 + 双前馈递送）**。用户贴出实机会话 `outputs/sessions/session_20261126_150011_3_...jsonl`（`bezier`、1.8×、21 Hz 识别）反馈“**还是有点不流畅**”。定位结论：**不是跟不上，是每识别帧一顿一冲** —— 旧实现每帧把整条路径规划到冻结落点，光标 2–3 tick（~20 ms）走完、剩下 ~26 ms 站着不动。
  - `BezierMotion` 新增 6 个可单独回退的开关：`CONTINUOUS_FOLLOW`（目标在动时每 tick 重规划）、`CONTINUOUS_PACE`（目标在动时不叠梯形曲线）、`PACE_GAIN=4.0`（`v = v_target + K×剩余弧长`，取代旧 `max(2×v_target, 剩余/0.10s)`）、`PACE_SLEW_S=0.08`、`NET_SPEED_HOLD_S=0.15`（帧内不衰减速度）、`FF_EXTRAPOLATE_AGE`（落点按“测量已过去多久”外推，与 lead 解耦）、`HARD_STEP_CLAMP`（单 tick ≤16 px，删掉 `progress>=1` 瞬移分支）。`PACE_SPEED_SMOOTH_S` 默认改为 **0**（实测是纯滞后）。
  - 结果（离线回放同一份用户日志，lead 20 ms，旧值 = `analyze_smoothness.py --legacy`）：空转 **35.5%→10.1%**、帧内脉动 **11.8×→1.8×**、单 tick |Δv| p95 **379→240**、换向率 **21.5%→9.4%**、50 ms 转向 p90 **17.1°→12.9°**、误差 3.03→5.09 px。剩余空转中 70% 是误差 <5 px 的死区吸附（有意），真停顿只剩移动 tick 的 1%。
  - 合成场景（lead 20 ms，空转% / |Δv| / 误差）：const200 49.1→4.0 / 480→240 / 5.62→4.01；const400 48.2→0.2 / 840→240 / 6.52→8.50；circle 26.2→0.0 / 1565→132 / 10.52→15.04（旧版帧内脉动 107×）；sine 41.5→2.3 / 1320→360 / 7.59→20.82；steps 14.8→0.0 / 639→360 / 0.29→6.91。
  - **唯一代价**：持续高速曲线误差变大（sine 与 steps 最明显），旧值低是因为“冲到滞后落点后站住”。本轮明确**流畅优先**，是否接受待实机裁决；觉得高速跟得松就调 `PACE_GAIN` 到 3–4 或提前量 40–60 ms。
  - 十项被证伪的假设已写入 D-020（pursuit 追赶、加速度限幅、落点平滑、只降 lead、净位移窗口、误差项二次平滑、加大前馈上限、`PACE_GAIN` 4/6/8、递送速度二次 EMA 等），**不要重复尝试**。
  - 回归：**55 项 unittest 全部通过**（新增 6 项 `tests/test_bezier_continuity.py`）；`py_compile` 通过。新工具 `tools/analyze_smoothness.py` 是本轮的唯一可信判据。
  - **实机未验证**：顿挫是否消失、高速目标是否跟得够紧，均待用户实测。
- **上一轮（2026-11-26，D-019）：贝塞尔贴脸死区（抗抖）**。用户实机反馈 D-018 版本“**能跟上了**，但抖动还是存在”；定位到真实素材上“进入目标附近后 35% 输出 tick 位移为 0、相邻 tick 方向变化 p90=90°”的 1 px 级追打，按 PLAN 阶段 D 补上微修正死区。
  - `BezierMotion.SETTLE_PX`（默认 3.0，网页滑块 0–8，配置键 `mouse_bezier_settle_px`）+ `SETTLE_MAX_TARGET_SPEED`（45 px/s）：误差 ≤ 死区且目标基本静止时直接吸附；离开 `max(1.5×死区, 4 px)` 立即重建（防止 18 px 门限把慢速目标拖成台阶）。
  - 另加 `NOISE_DEADBAND_PX`（1.0，<1 px 位移视为噪声）与默认关闭的 `AIM_SMOOTH_S`（0）。
  - 结果（离线，`cycle_00065` 1.0×）：p50 2.34→**0.62 px**、p90 4.70→**1.39 px**、末端 2.29→**0.67 px**、方向跳变 p90 **90°→0°**；1.5× 下 p50 1.51→0.62；带 1.5 px 检测噪声的静止目标微抖次数 **452→43（−90%）**。持续移动场景（const200/400、circle、sine、steps）指标**完全不变**。
  - 五项被证伪的抖动假设（paced 速率 EMA、前馈用滤波速度、终点 AIM 平滑、`FEEDFORWARD_MIN_DISTANCE_PX=10`、重规划门限 24）均已撤销并写入 D-019，**不要重复尝试**。其中“前馈用滤波速度”会让 circle 误差 16.03→49.70（1 Hz 圆周下滤波造成约 43° 方向滞后）。
  - 回归：**49 项 unittest 全部通过**（新增 6 项 `tests/test_bezier_settle.py`）；`py_compile`、`node --check` 通过。
  - **实机效果未验证**：3.0 px 是否合适、抖动是否全部消除，均待用户实测。
- **上一轮新增（2026-11-26，D-018）**：用户澄清“按 PLAN 优化的是贝塞尔模式”，已把阶段 C/D 落到 `BezierMotion`；该版本经用户实机确认“能跟上”，抖动问题由 D-019 处理。
  - 前馈：`set_target_velocity` 提交速度先过 0.12 s 低通，只用于门控（滤波后 >60 px/s 才生效），前馈点仍用原始速度方向；`lead` 复用 `mouse_feedforward_lead_ms`（60 ms），上限 `min(60px, 距离×0.9)`；目标 0.12 s 未更新即撤销前馈，终点仍落回真实目标。
  - 递送：改按弧长 `s` 推进，`s += max(自然梯形曲线, 目标速度×2.0×dt)`；目标在动且剩余 >32 px 时再加 `min(1600 px/s, 剩余/0.10 s)` 追赶下限；静止目标不加速，仍走完整人味梯形。
  - 修复：动态时长压缩用的速度估计从“每 tick 位移”改回“每帧位移”（旧实现高估 3–4 倍，时长长期卡在 0.45× 下限）。
  - 结果（bezier mean px，旧值由 `outputs/code_backup_20261126/motion_backends.py` 回放）：const200 21.89→13.57、const400 29.87→11.52、circle 40.19→16.49、sine 26.30→18.72、cycle_00065 20.88→17.39；≤8px 6.2→90.6%、0→87.5%、0→45.8%、18.3→37.0%、83.3→91.5%。150–300 />300 段降幅 −45.9% / −70.2%。
  - 已知退化：`steps`（0.5 s 瞬移 150 px）18.46→27.15（+47%），旧的 0.09 s 瞬移来自速度高估；现按人味梯形走 0.20 s。是否为大位移开快档：待确认。
  - 未达标：PLAN 阶段 D 的“0–150 px/s 段 p50 ≤5 px”在 `sine` 上为 7.34 / 5.10 px。
  - 回归：**43 项 unittest 全部通过**（新增 9 项 `tests/test_bezier_follow.py`）；`py_compile`、`node --check` 通过。
- **上一轮（D-015/D-016/D-017）**：按 `PLAN_跟随效率优化.md` 完成阶段 A/B/E 与 C/D 的阻尼后端优化，全部离线验证。
  - 埋点：`tools/motion_telemetry.py` + `SessionLogger` schema 4，逐帧写 `outputs/sessions/*.jsonl`；`/api/status` 增加 `motion_latency`；开关 `motion_session_log_enabled`。
  - 分析：`tools/analyze_session_latency.py` 输出 infer / capture_to_result / submit_to_cursor 的 p50/p95 与分段跟随误差。
  - 前馈：`HumanizedMotion` 目标速度前馈（默认 lead 60 ms、速度死区 60–140 px/s、上限 min(60px, 距离×0.9)、静止衰减），起步初速匹配；`MouseFollower` 目标速度 EMA + 80 ms 停更外推（≤24 px）。
  - 误差分段增益已实现但**默认关闭**（离线对照显示略差）。
  - 结果：const200 23.28→14.13、const400 39.63→22.37、circle 64.09→39.06、sine 40.59→23.86（−39%~−44%）；steps 26.53→25.67；`cycle_00065` 11.05→11.11（持平，终点 1.80→1.50 px）。150–300 与 >300 px/s 段降幅 −46.5% / −47.7%。
- 贝塞尔模式 v2 已上线（D-014）：多段三次贝塞尔样条（1–4 段、锚点随机侧偏、C1 连续）+ 梯形非线性变速（加/减速占比每次随机、端点速度为 0、速度连续）+ 弧长重采样 + 目标移动时时长压缩。接口不变，19 项回归全部通过。ABCurves 少量抖动问题按用户要求挂起。
- F7 恢复问题已修复（D-010）：第一次按下暂停并取消旧目标，持续按住不反复切换，松开后再次按下在当前局恢复；暂停期间工作线程仍轮询热键，目标暂时丢失也可恢复。另一种恢复方式是跨局自动恢复：本局结束释放控制，第二局 `reset_for_new_game` 自动清除中断，无需再按 F7。网页状态会提示同局恢复方法。需重启服务加载新代码，真实按键行为待实测。
- 阶段 0 实机进行中：`damped` 已完成一轮基线（F7 中断、游戏结束自动取消验证通过）；用户先反馈 `abcurves` 1.5× "总是慢半拍"（D-009），再反馈三参数拉满仍跟不上持续变化图形（D-011），随后反馈动态阶段左右抖动/过冲（D-012），D-012 后反馈仍有左右抖动（D-013）。
- ABCurves 现为混合推进 + 动态终点门限 + 自适应模型平滑 + 模型位移限幅：`time_rate`（默认 2.5）压缩模型死区 + `catchup_gain`（默认 5.0 1/s）一阶追赶保证响应节奏；目标速度 >120 px/s 时保持动态跟踪，模型输出同向按 0.40、反向按 0.10 低通，且单步位移限幅为 `目标速度 × dt × 1.0 + 0.5 px`，目标停止后才由阻尼终点校正精确吸附（D-011/D-012/D-013）。轨迹速度滑块同时作用于模型时间与追赶响应。离线 cycle_00065 上 abcurves 平均误差 52.94 → 15.52 px（damped 11.05 px）。
- 新配置：`mouse_humanized_enabled` 默认开启；`mouse_motion_backend` 默认 `damped`；`mouse_motion_speed` 默认 1.0（0.5–2.0），现同时缩放模型播放与追赶；`mouse_abcurves_pixels_per_count` 实验初值 4.0（未标定）；`mouse_abcurves_time_rate` 默认 2.5（0.5–8.0）；`mouse_abcurves_catchup_gain` 默认 5.0（0–20）；新增 `mouse_feedforward_enabled`（true）、`mouse_feedforward_lead_ms`（**20**，0–150）、`mouse_error_tier_enabled`（false）、`mouse_target_coast_ms`（80，0–200）、`mouse_bezier_settle_px`（3.0，0–8）、`motion_session_log_enabled`（true）。
- **注意**：当前 `web_settings.json` 为 `mouse_motion_backend=bezier`、`mouse_motion_speed=1.8`、`mouse_feedforward_lead_ms=20`（D-020 起代码默认 20，已同步）、`mouse_target_coast_ms=100`、`mouse_bezier_settle_px=4.5`（用户自调）、`mouse_abcurves_time_rate=1`、`mouse_abcurves_catchup_gain=5`，与本档早期记录的“1.5× / 60 ms / 80 ms / 2.5”不一致。前馈自 D-018 起同时作用于 `damped` 与 `bezier`，`abcurves` 仍不消费目标速度、控件隐藏；“贝塞尔贴脸死区”滑块只在 `bezier` 下显示。
- 网页服务运行于 `http://127.0.0.1:8088`（`.venv` 隔离环境）；上一轮进程已退出（pid 文件陈旧），必须用项目内 `启动网页端.cmd` 重启并重新绑定游戏窗口（`/api/bind`，窗口标题含"滑鼠 · 谎言探测仪"）。
- 未修改模型权重、识别算法或既有用户配置值。
- **69 项离线/模拟 Win32 回归全部通过**（既有 19 + 埋点 10 + 前馈/外推 5 + 贝塞尔跟随 9 + 贝塞尔死区 6 + 贝塞尔流畅度 6 + 贝塞尔单位一致性 3 + 目标点平滑 5 + 会话切段 4 + 逐阶段计时 3；用 `.venv\Scripts\python.exe`，系统自带的 WorkBuddy Python 缺 numpy 会让 abcurves 用例失败）；真实手感、真实延迟分布、真实 F7 行为与量化标准待实测。

## 接手后的第一步
- 先确认 D-025 的结论是否已被下一条日志推翻/确认：实机一局（`session_20261127_133600`）已证明 **单帧 50 ms 里只有 22 ms 是我们的代码**，yolo 22.92 / reg 13.81 / assoc 8.72，空载同条件为 12.87 / 6.60 / 0.49。
- **待办第一项是一次对照跑**：关掉网页标签打 30 秒，用新加的 `assoc_cpu`（本线程 CPU，TSC 周期）判断那 ~8 ms 是「等」还是「真在算」——`assoc` 段没有并行工作，`assoc wall − assoc_cpu` 就是纯等待。`python tools/analyze_stage_profile.py <log>` 会直接打印这一项。
- 若 `assoc` 的等待占大头 → 削同进程争用（预览 8–10 fps、HUD 只在有客户端时绘制、`/api/status` 轮询 300 ms→1 s）；若 `assoc_cpu` 接近 wall → 说明关联代码本身在变重，得看 `_associate`/`_challenge` 的候选数敏感性。
- 注意整帧 `wait` 混着 torch/cv2 并行 worker 的时间，只能同配置横向比，别拿绝对值说事。
- **30 fps 不会靠调参达成**：yolo 单项实机 23 ms，33 ms 预算装不下。要 30 fps 得换推理成本更低的模型（重训 768 小模型 / TensorRT），先让用户拍板再动。
- 保持用户现有实机配置（**1.8× / 前馈 20 ms / 外推 100 ms / 死区 4.5 px / 平滑 40 ms**）。D-023 已用实机日志 + 同轨迹扫描验收完平滑滑块，**不要再调平滑值**：
  1) 21 Hz 一顿一冲已消失（帧内脉动 1.05–1.07×，D-020）；
  2) 贴脸 5 px 死区半径是设计值，不是抖动（2.2%–3.8% 的空转 tick 属整数量化，无解也不必解）；
  3) 方向已比 D-021 稳（tick 50 ms 转向 14.0°→12.5°、单步 ≥2 px 的反向率 23.3%→17.5%）；
  4) 弯道代价已量化：40 ms 使对方轨迹上 p50 3.12→3.98 px。
- **平滑滑块的最终结论（D-023）**：40 ms 是拐点，80/120 不划算。0 是合法档位，若用户对 40 无感就设 0 或 20 把精度换回来（p50 回 3.12 px）。**不要再用“高频偏离/|Δv|/加速度”评价平滑——整数输出下这些指标对 τ 完全不敏感。**
- **剩下的差距全在识别链（D-024 已开工）**：同一条对方轨迹上，τ=0 @30.3 fps 我们 p50 3.12 px（优于对方 3.37），@19.5 fps 掉到 4.30 px；实机再叠加 51 ms 链路延迟（前馈只补 20 ms）。
- **识别提速的正确入口是 `tools/analyze_stage_profile.py`，不是改 imgsz**。`启动网页端.cmd` 默认设了 `LIE_TRACK_PROFILE=1`，日志每帧带 `motion.stage_ms`（guard/pre/yolo/reg/assoc/total + cpu/wait/assoc_cpu）。
- **别再怀疑这三件事（D-025 已用数据排除）**：①Python 循环 GC（模拟等量分配，gen0/1/2 回收 602/54/5 次，assoc 一点不变）；②预览 JPEG 编码吃掉 CPU（copy+绘制+resize720p+q65 合计 4.07 ms/帧，只占单核 8%）；③采集把帧率锁在 20 fps（`target_fps=60`，49.8 ms 只是「每帧取最新画面」的结果）。
- **不要降 imgsz**：真实帧上 640 只剩 8/11 个候选（D-024 实测），模型是按 768 训练的。
- 想单独量跟踪器：`python tools/profile_tracker_frame.py`（逐阶段 + cProfile，`--yolo` 带真模型、`--sweep` 扫 imgsz/精度），它在合成 ROI 上跑，不动真实鼠标。
- 调参（一次只改一项，先改网页上有的）：高速跟不上 → 前馈提前量 40–60 ms；仍不够 → 改类常量 `PACE_GAIN`（现在 4.0，别超过 6）；贴脸太粘 → 死区 2–3 px；明显跟不上整体 → 先升“轨迹速度”再动 pacing。**注意 D-021 之后 `PACE_GAIN` 是真的 1/s 增益，不再是旧单位制下等效 3.6 的那个“2.0”。**
- 用户再报“不流畅”时，**不要盲调常量**：先要一局 `outputs/sessions/*.jsonl`，跑 `python tools/analyze_smoothness.py <log> --lead-ms <滑块值>`（内部 tick 视角）与 `python tools/compare_with_reference.py <log>`（与对方同口径）。判据：空转率 >15%、帧内脉动 >2×、50 ms 转向 p90 >15°、死帧 >5%。
- 打一局产生真实日志后执行：`python tools/analyze_session_latency.py outputs/sessions/<id>.jsonl`，记录本项目 infer / capture_to_result / submit_to_cursor 的 p50/p95，并与对方 31 / 39 ms 对照；用实测 capture→result p50 校准 `mouse_feedforward_lead_ms`。这一步是 D-015 的验收条件，未做前不得写“已验收”。
- 再用同一份日志跑 `python tools/compare_motion_modes.py outputs/sessions/<id>.jsonl`，得到三模式在同口径下的分段误差，作为默认模式评审依据；D-020/D-021 后**尚未重跑** `outputs/motion_mode_comparison_*` 6 份报告，引用前先重跑。
- 若实机仍嫌“瞬移/大位移目标追得慢”（离线 steps 场景 mean 16.63 px，16 px/tick 限幅生效后需 ≈83 ms 走完 150 px），先记录位移大小与耗时，再决定是否放宽 `PACING_MAX_STEP_PX`（待确认，不要直接改默认）。
- 贝塞尔的关键实验系数在 `tools/motion_backends.py` 的 `BezierMotion`：段数阈值 150/400/800 px、锚点侧偏 ≤ 距离×0.18（≤90 px）、时长 `0.12 + 距离/1800`（0.12–0.85 s）、`PACE_GAIN=4.0`、`PACE_SLEW_S=0.08`、`PACE_SPEED_SMOOTH_S=0`、`NET_SPEED_HOLD_S=0.15`、`FEEDFORWARD_MAX_LEAD_TIME_S=0.08`、`PACING_MAX_STEP_PX=16`、`TIER_MAX_SPEED=1600`、`VELOCITY_FILTER_S=0.12`、`SETTLE_PX=3.0`、`SETTLE_MAX_TARGET_SPEED=45`、`SETTLE_CONVERGE_PX=0.5`、`NOISE_DEADBAND_PX=1.0`、`AIM_SMOOTH_S=0`（关闭）、`TARGET_SMOOTH_S=0.04`（D-022，0 = 关闭）、`TARGET_SMOOTH_STATIC_S=0.15`、`TARGET_SMOOTH_RESET_PX=150`、`TARGET_SMOOTH_LAG_FACTOR=0`；六个阶段 F 开关（`CONTINUOUS_FOLLOW` / `CONTINUOUS_PACE` / `FF_EXTRAPOLATE_AGE` / `HARD_STEP_CLAMP` 等）置 False 即回到 D-019 的“逐帧冲停”行为，`analyze_smoothness.py --legacy` 就是这套组合。
- 若首测合格，按原计划补 `damped` 基线与 `bezier`/`abcurves` 同条件对比；ABCurves 少量抖动问题挂起（D-012/D-013 措施与 1.5×/2.5×/5.0 配置保留），日后再复测。
- 继续确认：第一次 F7 停止且无残留移动，持续按住不恢复，松开再按恢复；目标暂时丢失后的恢复、第三次按下再次暂停，以及第一局 F7 暂停后第二局无需按键自动恢复。
- 每次切换模式后先看网页"轨迹测试模式"下方状态；若显示实验模式失败，应已自动回退 `damped`，不要继续使用实验模式。
- 若用户反馈具体故障，记录模式、速度、两个 ABCurves 滑块值、目标移动方式、分辨率、DPI、Windows 指针设置和复现步骤，再检查 `tools/motion_backends.py` 的 `ABCurvesMotion.step` 与 `MouseFollower._motion_loop`；不要先改识别模型。
- 任何建议数值阈值在未获用户确认前均标注"待确认"。

## 后续执行计划

### 阶段 0：安全场景实机测试（当前优先）
- 场景：`滑鼠001 (1).html` 第一档；速度先固定 1.0。
- 顺序：`damped` → `bezier` → `abcurves`；每次先确认网页模式状态无错误。
- 必测：静止、小距离修正、中距离移动、平滑移动、突然变向、目标丢失后重现；每模式验证 F7 第一次暂停、松开再按恢复、第三次再暂停、鼠标总开关、游戏结束和关闭拟人后的即时模式。
- 必记环境：日期、代码/服务版本、游戏窗口、分辨率、DPI、Windows 指针速度及“提高指针精确度”状态、实际处理 FPS、模式和速度。
- 必记结果：手感、滞后/抖动/过冲、终点是否居中、用户接管冲突、异常日志。
- 完成标准：安全用例全部通过并形成原始记录；量化合格阈值待确认，不得写成“已验收”。

### 阶段 1：统一回归与参数标定
- 使用固定目标序列和固定随机种子，扩展 `tests/` 或新增报告工具，比较 `damped` / `bezier` / `abcurves`。
- 指标：终点误差、持续跟踪误差、首次进入耗时、最大过冲、路径长度、速度/加速度突变、响应延迟、输出空档、算法耗时、异常次数及取消后残留输出。
- 标定实验值：ABCurves 像素/计数换算、36/72 px 终点进出阈值、贝塞尔时长、18 px 变向重建阈值。
- 完成标准：离线报告可重复；任何参数调整前后均有同一数据集对比。

### 阶段 2：同条件评审
- 不以单次“像人”或演示视频替换默认；按安全取消 → 精度/延迟 → 识别 FPS → 手感/自然度 → 维护成本评审。
- 若某模式只适用于部分场景，可研究显式手动选择，不自动切换；自动切换规则待确认。
- 评审结论必须写入 `DECISIONS.md`：采用、保留实验、混合使用或放弃，并写明原因。

### 阶段 3：可选 Renderer
- 仅当 Continuous Planner 在实机评审中证明有价值后再研究。
- 必须采集真实 256 ms 硬件报告，不能用 `GetCursorPos` 伪造；输出路径与当前绝对坐标写入分开。
- Renderer profile/stream 按官方生命周期复用；收益不明显或影响终点精度时停止。

### 阶段 4：收尾
- 更新依赖锁、启动检查、网页说明与回退提示；重跑离线测试、模拟 Win32 测试和实机安全测试。
- 保留 ABCurves 与 HumanCursor 的 MIT 许可/署名；更新四份动态档案。
- 未完成的实验必须明确标注，不得留下默认开启但未验收的后端。

## 每个阶段完成时的交接格式
1. 当前阶段及完成比例。
2. 修改文件、配置键和依赖变化。
3. 实际执行的测试命令、数据位置与结果。
4. 与上一基线相比改善和退化的指标。
5. 未解决问题、用户待确认项和唯一下一步。
6. 是否影响默认行为，以及如何一键回退。

## 代码修改边界
- 未获确认前不修改 YOLO/身份模型、目标选择算法和模型权重。
- 不破坏 `MouseFollower.update_position` 调用契约、F7、游戏结束释放、鼠标总开关和关闭拟人的即时回退。
- 实验依赖必须可选、懒加载、失败可见并回退 `damped`；不能让网页服务因缺少实验包无法启动。
- ABCurves Planner 只能由鼠标工作线程独占；开始、结束、F7、用户接管和错误时必须 reset/rebase。
- 真实鼠标测试前先使用数学仿真和模拟 Win32；实机测试从已确认的第一档开始。
- 埋点只读：`MotionTelemetry` 不得参与任何控制决策；写盘失败只跳过本帧，不得让识别/控制线程抛错；JSONL 写盘必须在会话锁外执行。
- 前馈与外推的默认值属实验值，改动须同时更新 `PROJECT.md`/`STATUS.md`/`DECISIONS.md` 并保留 A/B 证据（阻尼侧 `--disable-feedforward` 可复现旧行为；贝塞尔侧因同时修正了速度估计基准，`--disable-feedforward` **不能**精确复现旧基线，对照需用 `outputs/code_backup_20261126/motion_backends.py`）。
- 会话日志含屏幕坐标与用户操作时序，属本机数据，不得外传或提交到外部服务。

## 本次工作摘要
- 初始化长期项目协作档案，并将旧版“识别帧驱动瞬移”改为“识别线程提交目标 + 后台连续轨迹执行”。
- 网页端加入拟人开关、速度控制及三种轨迹测试模式；默认 `damped`，实验模式失败自动回退。
- 接入 HumanCursor MIT 贝塞尔算法适配和 ABCurves 官方 v2.0.0 最小 Continuous Planner 运行时；建立 `.venv` 隔离实验环境。
- 完成三轮 ABCurves 响应优化：一阶追赶混合推进（D-009）、动态终点门限/速度缩放追赶（D-011）、动态模型反向自适应低通（D-012）。
- 完成 Python/JS 语法检查、官方模型哈希校验、纯轨迹测试和模拟 Win32 安全回归；网页服务需重启后才会加载最新代码。
- 按 `PLAN_跟随效率优化.md` 落地量化基础设施（埋点/分析/harness）与阻尼前馈，离线降幅 −39%~−44%，实机验收待做（D-015/D-016/D-017）。
- 把阶段 C/D 落到贝塞尔后端（D-018）：速度前馈 + 0.12 s 低通门控 + paced 弧长递送 + 目标在动时的追赶下限，并修正速度估计基准；离线 const200/const400/circle/sine/cycle 全部改善，`steps` 瞬移场景如实退化并记录原因。实机首测待做。

## 交接提醒
- 每完成重要工作，同步更新 `PROJECT.md`、`STATUS.md`、`DECISIONS.md`、`HANDOFF.md`。
- 只有工作规则变化时才更新 `AGENTS.md`。
- 任何不确定信息必须标注“待确认”。
