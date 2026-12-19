@echo off
chcp 65001 >nul
title Ball Balancing PID v66
cd /d "%~dp0"
if exist ".venv\Scripts\python.exe" (
    ".venv\Scripts\python.exe" ballbalancing.py
) else (
    where py >nul 2>&1 && (py -3 ballbalancing.py) || (python ballbalancing.py)
)
if errorlevel 1 pause
