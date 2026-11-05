@echo off
setlocal
call "%~dp0..\.vscode\msvc-qt-env.cmd"
if errorlevel 1 exit /b 1
if not exist "%~dp0..\build\displacement-tests" mkdir "%~dp0..\build\displacement-tests"
cl /nologo /EHsc /std:c++17 /utf-8 /MD /I"%~dp0..\modules\workflow" /I"D:\QT\5.15.2\msvc2019_64\include" /I"D:\QT\5.15.2\msvc2019_64\include\QtCore" /I"D:\src\vcpkg\installed\x64-windows\include\eigen3" "%~dp0displacementanalysis_test.cpp" /Fo"%~dp0..\build\displacement-tests\analysis.obj" /Fe"%~dp0..\build\displacement-tests\analysis.exe" /link /LIBPATH:"D:\QT\5.15.2\msvc2019_64\lib" Qt5Core.lib
if errorlevel 1 exit /b 1
"%~dp0..\build\displacement-tests\analysis.exe"
exit /b %ERRORLEVEL%
