@echo off
cd /d "%~dp0"
python point_test.py
if errorlevel 1 pause
