# MEMORY.md — 项目长期记忆（精简）

- **项目根目录**：`C:\Users\admin\Desktop\mousegame`（2026-12-18 确认；旧路径
  `C:\Users\admin\Desktop\maple\mouse games` 已清空废弃，不要再往那里读写）。
- **Git 远端**：https://github.com/xiaoxinlxx/mousegame ，`main` 分支；推送走系统代理
  `127.0.0.1:7897`（见 `.git/config` / `AGENTS.md`）。
- **Python 解释器**：`./.venv/Scripts/python.exe`（3.12.10，cv2 / numpy / scipy / ultralytics）。
- **全量单测**：`./.venv/Scripts/python.exe -m unittest discover -s tests`
  （2026-12-16 D-069 时基线 416 项 OK；部分用例 tearDown 有沙箱 rmdir PermissionError，测试体本身通过）。
- **入口文档**：`HANDOFF.md` → `AGENTS.md` → `PROJECT.md` → `STATUS.md` → `DECISIONS.md`。
- **运行时配置** `web_settings.json` 会在本地变动（用户设置），未确认前不要覆盖或提交。
- **工作规则**：改动前先读 HANDOFF/PROJECT/STATUS/DECISIONS；改完同步四文档并推送；
  不确定的信息标「待确认」；不伪造测试结果；控鼠/追踪算法非明确要求不动。
