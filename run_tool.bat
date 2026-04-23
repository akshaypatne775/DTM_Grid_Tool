@echo off
title Droid Survair Master Tool
color 0B

:: Check Venv
if not exist venv (
    color 0C
    echo [ERROR] Installation missing! 'install.bat' run karein.
    pause
    exit /b
)

:: Run Launcher
venv\Scripts\python launcher.py

echo.
echo Closing...