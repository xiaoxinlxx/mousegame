@echo off
chcp 65001 >nul
setlocal
cd /d "%~dp0"
set "PY=python"
if exist "%~dp0.venv\Scripts\python.exe" set "PY=%~dp0.venv\Scripts\python.exe"
if exist "%~dp0venv\Scripts\python.exe" set "PY=%~dp0venv\Scripts\python.exe"
echo ========================================================
echo           一键安装 Python 运行环境与依赖
echo ========================================================
echo 使用与网页端、离线端启动脚本相同的 Python 环境。
echo.
"%PY%" -m pip install -r requirements.txt
set "RC=%ERRORLEVEL%"
if not "%RC%"=="0" goto install_failed
echo.
echo 检查 PyTorch、TorchVision 和 CUDA 状态：
"%PY%" -c "import torch, torchvision, ultralytics; print('PyTorch:', torch.__version__); print('TorchVision:', torchvision.__version__); print('Ultralytics:', ultralytics.__version__); print('CUDA runtime:', torch.version.cuda or 'CPU-only build'); print('CUDA available:', torch.cuda.is_available()); print('Device:', torch.cuda.get_device_name(0) if torch.cuda.is_available() else 'CPU'); print('GPU not enabled: install a compatible CUDA PyTorch build if GPU inference is required.' if not torch.cuda.is_available() else 'GPU inference is available.')"
set "RC=%ERRORLEVEL%"
if not "%RC%"=="0" goto check_failed
echo.
echo 依赖安装与导入检查通过。请查看上方 CUDA available 和 Device。
echo CUDA 为 False 时，当前使用 CPU；需要 GPU 时请安装与显卡驱动匹配的 CUDA 版 PyTorch。
pause
exit /b 0

:install_failed
echo.
echo 依赖安装失败，请查看上方 pip 的错误信息。
pause
exit /b %RC%

:check_failed
echo.
echo 依赖导入检查失败，请查看上方错误信息，核对 torch 与 torchvision 是否匹配。
pause
exit /b %RC%
