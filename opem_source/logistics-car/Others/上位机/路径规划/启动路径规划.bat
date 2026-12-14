@echo off
setlocal
title Logistics Car - Path Planner

set "PLANNER_DIR=%~dp0"

if not exist "%PLANNER_DIR%main.py" (
    echo [ERROR] Path planner entrypoint main.py was not found.
    pause
    exit /b 1
)

where python >nul 2>&1
if errorlevel 1 (
    echo [ERROR] Python was not found on PATH. Install Python 3.10 or newer.
    pause
    exit /b 1
)

pushd "%PLANNER_DIR%"
if errorlevel 1 (
    echo [ERROR] Could not enter the path planner directory.
    pause
    exit /b 1
)

echo Starting path planner...
python main.py
set "EXIT_CODE=%ERRORLEVEL%"
popd

if not "%EXIT_CODE%"=="0" (
    echo [ERROR] Path planner exited with code %EXIT_CODE%.
    pause
    exit /b %EXIT_CODE%
)

echo Path planner exited.
endlocal
