@echo off
chcp 65001 >nul
cd /d "%~dp0"
python -c "import serial" 2>nul
if errorlevel 1 (
  echo 请先安装串口依赖：python -m pip install -r requirements.txt
  pause
  exit /b 1
)
python server.py
pause
