@echo off
chcp 65001 >nul
setlocal
set "PY=%~dp0..\..\..\.venv-arm-debug\Scripts\python.exe"
if not exist "%PY%" set "PY=python"
"%PY%" -B "%~dp0arm_debug.py" %*
endlocal
pause
