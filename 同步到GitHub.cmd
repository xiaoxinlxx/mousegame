@echo off
chcp 65001 >nul
cd /d "%~dp0"
echo ================================
echo  同步到 github.com/xiaoxinlxx/mousegame
echo ================================
git add -A
git commit -m "sync: %date% %time%"
if errorlevel 1 echo [提示] 没有需要提交的改动，直接尝试推送。
echo.
echo ---- 推送中（走系统代理 127.0.0.1:7897）----
git push
if errorlevel 1 (
  echo.
  echo [失败] 推送没成功。常见原因：
  echo   1^) 代理没开（Clash 等），端口应与 git config http.proxy 一致；
  echo   2^) 首次使用需要在弹出的窗口里登录 GitHub。
) else (
  echo.
  echo [完成] 已同步。
)
pause
