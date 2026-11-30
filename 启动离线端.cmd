@echo off
chcp 65001 >nul
setlocal
cd /d "%~dp0"
set "MINIGAME_TRACKER=yolo-identity-v2-cpu3"
set "PY=python"
if exist "%~dp0.venv\Scripts\python.exe" set "PY=%~dp0.venv\Scripts\python.exe"
if exist "%~dp0venv\Scripts\python.exe" set "PY=%~dp0venv\Scripts\python.exe"
"%PY%" tools\track_video.py %*
set "RC=%ERRORLEVEL%"
pause
exit /b %RC%
