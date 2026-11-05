@echo off
setlocal
call "%~dp0..\.vscode\msvc-qt-env.cmd"
if errorlevel 1 exit /b 1
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0run-imagingoptimization.ps1"
exit /b %ERRORLEVEL%
