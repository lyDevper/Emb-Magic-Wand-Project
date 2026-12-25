@echo off
cd /d "%~dp0"
if exist "..\.deps\PySide6" set "PYTHONPATH=%CD%\..\.deps"
if exist ".venv\Scripts\python.exe" (
  ".venv\Scripts\python.exe" -m theater_stage %*
) else (
  python -m theater_stage %*
)
if errorlevel 1 pause
