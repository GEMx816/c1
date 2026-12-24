@echo off
setlocal
cd /d "%~dp0"
chcp 65001 >nul
Campus.exe %*
if errorlevel 1 pause
