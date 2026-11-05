@echo off
setlocal
call "%~dp0..\.vscode\msvc-qt-env.cmd"
if errorlevel 1 exit /b 1
set "probeOutput=%~1"
if not defined probeOutput set "probeOutput=%~dp0..\build\arc-benchmark"
set "probeMarker=%~2"
if not defined probeMarker set "probeMarker=%~dp0..\build\vscode\Debug\modules\marker\marker.lib"
set "probeWorkflow=%~3"
if not defined probeWorkflow set "probeWorkflow=%~dp0..\build\vscode\Debug\modules\workflow\workflow.lib"
set "probeRepeats=%~4"
if not defined probeRepeats set "probeRepeats=6"
if not exist "%probeOutput%" mkdir "%probeOutput%"
if errorlevel 1 exit /b 1
cl /nologo /EHsc /std:c++17 /utf-8 /MDd /Od /DNOMINMAX /I"%~dp0..\modules\workflow" /I"%~dp0..\modules\marker" /I"D:\opencv\install\include" /I"D:\QT\5.15.2\msvc2019_64\include" /I"D:\QT\5.15.2\msvc2019_64\include\QtCore" /I"D:\QT\5.15.2\msvc2019_64\include\QtGui" /I"D:\src\vcpkg\installed\x64-windows\include\eigen3" "%~dp0arc_reconnect_benchmark.cpp" /Fo"%probeOutput%\benchmark.obj" /Fe"%probeOutput%\benchmark.exe" /link "%probeWorkflow%" "%probeMarker%" "D:\opencv\install\x64\vc17\lib\opencv_world4100d.lib" "D:\cudaprogram\lib\x64\cudart.lib" "D:\QT\5.15.2\msvc2019_64\lib\Qt5Cored.lib" "D:\QT\5.15.2\msvc2019_64\lib\Qt5Guid.lib"
if errorlevel 1 exit /b 1
"%probeOutput%\benchmark.exe" "%probeOutput%" "%~dp0..\pictest" "%probeRepeats%" > "%probeOutput%\benchmark.log" 2>&1
exit /b %ERRORLEVEL%
