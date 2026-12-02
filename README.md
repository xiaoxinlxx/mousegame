# mousegame

冒险岛挂机工具的「鼠标控制 + 轨迹拟人化」子项目：从游戏画面里跟住移动靶，输出的鼠标轨迹要像人。

本仓库只放代码、分析工具、决策记录与实测日志；数据集（`分类/`，14 GB）、训练输出（`train/`）、
模型权重（`models/`、`weights/`）和逐帧会话日志（`outputs/sessions/`）不入库，见 `.gitignore`。

## 目录

| 路径 | 内容 |
| --- | --- |
| `tracker/` | 画面识别：YOLO 检测 + 目标身份跟踪（诱饵混淆）+ 目标点解码 |
| `tools/` | 输入执行、运动后端、离线分析工具、网页端 |
| `tests/` | unittest 回归（`python -m unittest discover -s tests`） |
| `third_party/ABCurves/` | vendored 的 AB 曲线后端（MIT，含 2.6 MB 推理模型） |
| `outputs/human/` | 真人鼠标录制（250 Hz JSONL）与由此学到的画像 |
| `*.md` | 项目文档：目标 / 状态 / 决策 / 交接 |

## 文档

- `PROJECT.md` — 目标、需求、验收标准、不可修改边界
- `STATUS.md` — 已完成 / 下一步 / 阻塞与待确认
- `DECISIONS.md` — D-006 ~ D-034 的技术决定与**已证伪的假设**（改跟随节奏前必读）
- `HANDOFF.md` — 新接手的人先读这份
- `AGENTS.md` — 协作方式与工作流

## 运行

```bash
python -m pip install -r requirements.txt
python -m unittest discover -s tests        # 回归
python tools/web_gui_server.py              # 网页端
python tools/record_human_mouse.py --countdown 3   # 录一局真人轨迹
python tools/human_profile.py report outputs/human/human_profile.json
```

录制结束会顺手算画像：有鼠标点击 → 瞄准画像（菲茨那套）；**本游戏不点击 → 自动出连续跟随签名**
（事件率 / gap / 步长 / 微停顿 / 40 ms 尺度急转率，D-051）。后者不能喂给控鼠，只用于和机器人对照。

离线分析不移动真实鼠标：

```bash
python tools/human_profile.py trace outputs/human/rec_20261130_123227.jsonl
python tools/track_rhythm.py outputs/human/rec_20261130_123227.jsonl \
    --sim outputs/human/human_profile.json --fix
python tools/compare_motion_modes.py outputs/cycle_00065_session.json
```

## 一些实测结论（细节见 `DECISIONS.md`）

- 目标点噪声预算：框中心 6.4/4.3 px → 输出 2.7/3.0 px，单极点滤波已到前沿；再降抖动只能换掩膜（D-031）。
- 真人手感画像：时长饱和曲线 T0=0.050 / Tinf=0.573 s / D0=143 px、弧偏 −0.022±0.163、按住 106±18 ms（D-033）。
- 真人连续追踪是「走走停停」的：1.5 次/秒、每次 80 ms、合计 16% 时间完全静止；我们是连续伺服，一次都不停（D-034）。
