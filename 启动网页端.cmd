@echo off
chcp 65001 >nul
setlocal
cd /d "%~dp0"
set "MINIGAME_TRACKER=temporal-yolo11n"
if exist "%~dp0models\lie_yolo11n_temporal_v3.pt" (
    set "LIE_YOLO_WEIGHTS=models\lie_yolo11n_temporal_v3.pt"
    set "LIE_YOLO_IMGSZ=640"
) else if exist "%~dp0models\lie_yolo11n_temporal.pt" (
    set "LIE_YOLO_WEIGHTS=models\lie_yolo11n_temporal.pt"
    set "LIE_YOLO_IMGSZ=640"
)
set "PORT=8088"
set "URL=http://127.0.0.1:8088"
rem 识别提速排查：打开后每帧把 guard/pre/yolo/reg/assoc 耗时写进会话日志（stage_ms）
rem 只多 5 次 perf_counter，不影响帧率；排查完把下面这行注释掉即可
set "LIE_TRACK_PROFILE=1"

rem 推理加速开关（默认关，两档：fp32 predict / fp16+CUDA Graph）
rem D-038 实测：fp16 单独开是负优化（慢 2.9 ms），必须和 CUDA Graph 组合才有收益。
rem 打开下面这行 = fp16+Graph（D-040：离线整帧 32.2 -> 23.6 ms）。
rem 打完一局先看日志 runtime.execution.inference.mode 是否为 "fp16-graph"，
rem 再比 stage_ms.yolo（口径最干净）；回退只要把这行注释掉。
set "LIE_YOLO_GRAPH=1"
rem 旧的 LIE_YOLO_HALF=1 仍可用，但已被自动升级成同一个组合档（不再存在 fp16 eager 这一档）。

rem ============================================================
rem  1. 挑一个真正装了依赖的 Python（拿错解释器就会 No module named cv2）
rem ============================================================
set "PY="
call :pick "%~dp0.venv\Scripts\python.exe"
call :pick "%~dp0venv\Scripts\python.exe"
for /f "delims=" %%P in ('where python 2^>nul') do call :pick "%%P"
for /f "delims=" %%P in ('where python3 2^>nul') do call :pick "%%P"
call :pick "%LOCALAPPDATA%\Programs\Python\Python312\python.exe"
call :pick "%LOCALAPPDATA%\Programs\Python\Python313\python.exe"
call :pick "%LOCALAPPDATA%\Programs\Python\Python311\python.exe"
call :pick "%ProgramFiles%\Python312\python.exe"
if not defined PY goto :no_python

echo ======================================================================
echo           测谎仪图形识别与追踪 - Web GUI 监控中心 (yolo-identity-v2-cpu3-startup-v2.7)
echo ======================================================================
echo Python  : %PY%
echo 访问地址: %URL%
echo 提示    : 启动时要加载模型，约 5-15 秒后浏览器会自动打开
echo ======================================================================

"%PY%" tools\stop_web_gui.py --quiet --port %PORT% >nul 2>nul
start "" /b "%PY%" tools\open_when_ready.py "%URL%"
"%PY%" tools\web_gui_server.py --port %PORT% %*
set "RC=%ERRORLEVEL%"
pause
exit /b %RC%

rem ------------------------------------------------------------
rem  候选解释器探测：能 import 依赖才算合格
rem  （跳过 WindowsApps 下的应用商店占位符，免得弹出微软商店）
rem ------------------------------------------------------------
:pick
if defined PY goto :eof
if not exist "%~1" goto :eof
set "CAND=%~1"
if not "%CAND:WindowsApps=%"=="%CAND%" goto :eof
"%CAND%" -c "import cv2, numpy, mss, psutil, scipy" >nul 2>nul
if errorlevel 1 goto :eof
set "PY=%CAND%"
goto :eof

:no_python
echo [错误] 没有找到装好依赖的 Python 解释器。
echo.
echo 请先双击运行「一键安装环境.cmd」完成安装，再重新打开本脚本。
echo 若已安装过，请确认安装时勾选了 "Add Python to PATH"。
pause
exit /b 1
