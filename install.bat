@echo off
setlocal
title DTM INSTALLER (Ultimate Edition)
color 0B

echo =================================================================
echo.
echo      DTM GRID CONVERTER - INSTALLATION SETUP
echo      (Running in Pro Mode...)
echo.
echo =================================================================
echo.

:: --- STEP 1: Find Python 3.13 ---
echo [SEARCHING] Looking for Python 3.13...
py -3.13 --version > nul 2>&1
IF %ERRORLEVEL% EQU 0 (
    echo [OK] Python 3.13 Found via Launcher.
    set PY_CMD=py -3.13
    goto :CREATE_VENV
)

python --version 2>nul | findstr /C:"3.13" >nul
IF %ERRORLEVEL% EQU 0 (
    echo [OK] Python 3.13 Found via Command.
    set PY_CMD=python
    goto :CREATE_VENV
)

color 0C
echo [ERROR] Python 3.13 NOT FOUND!
echo Please install Python 3.13 from python.org
pause
exit /b

:CREATE_VENV
echo.
echo [SETUP] Creating Virtual Environment...
if exist venv ( rmdir /s /q venv )
%PY_CMD% -m venv venv
echo [DONE] Venv is ready.

:: --- STEP 2: Install Libraries ---
echo.
echo [INSTALL] Downloading Modules (Colorama, Tqdm, Rasterio)...
echo          This might take a minute...
echo.

call venv\Scripts\activate
python -m pip install --upgrade pip >nul
pip install -r requirements.txt

IF %ERRORLEVEL% NEQ 0 (
    color 0C
    echo.
    echo [FAILED] Installation Error. Check Internet.
    pause
    exit /b
)

color 0A
echo.
echo =================================================================
echo      INSTALLATION COMPLETE - READY TO ROCK!
echo =================================================================
echo.
pause