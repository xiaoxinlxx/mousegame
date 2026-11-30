@echo off
chcp 65001 >nul
setlocal
cd /d "%~dp0"
set "PY=python"
if exist "%~dp0.venv\Scripts\python.exe" set "PY=%~dp0.venv\Scripts\python.exe"
if exist "%~dp0venv\Scripts\python.exe" set "PY=%~dp0venv\Scripts\python.exe"
echo ========================================================
echo   正在安全停止 Web GUI 监控中心...
echo   (精准仅针对 web_gui_server 进程，绝不影响 QQ/Steam 等)
echo ========================================================
echo.
"%PY%" tools\stop_web_gui.py %*
echo.
echo [完成] 服务已停止。
ping 127.0.0.1 -n 3 >nul
