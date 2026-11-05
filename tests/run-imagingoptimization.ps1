$ErrorActionPreference = 'Stop'
$projectPath = Split-Path -Parent $PSScriptRoot
$buildPath = Join-Path $projectPath 'build\vscode\Debug'
$outputPath = Join-Path $projectPath 'build\imaging-tests'
New-Item -ItemType Directory -Force -Path $outputPath | Out-Null
$ninjaText = Get-Content -LiteralPath (Join-Path $buildPath 'build.ninja') -Raw
$linkBlock = [regex]::Match($ninjaText, '(?ms)^build vibration\.exe:.*?(?=^build |^# =====|\z)').Value
$libraries = [regex]::Match($linkBlock, '(?m)^  LINK_LIBRARIES = (.*)$').Groups[1].Value.Trim()
$libraryPaths = [regex]::Match($linkBlock, '(?m)^  LINK_PATH = (.*)$').Groups[1].Value.Trim()
if (-not $libraries) { throw 'Build vibration with .vscode\build-debug.cmd before running this regression.' }
$qtPath = 'D:\QT\5.15.2\msvc2019_64'
$arguments = @('/nologo', '/c', '/EHsc', '/std:c++17', '/utf-8', '/MDd', '/Od', '/DNOMINMAX')
foreach ($include in @('modules\ui', 'modules\autoimaging', 'modules\workflow', 'modules\marker', 'modules\camera\src')) {
    $arguments += '/I"' + (Join-Path $projectPath $include) + '"'
}
foreach ($include in @("$qtPath\include", "$qtPath\include\QtCore", "$qtPath\include\QtGui", "$qtPath\include\QtWidgets", 'D:\opencv\install\include', 'D:\src\vcpkg\installed\x64-windows\include\eigen3')) {
    $arguments += '/I"' + $include + '"'
}
$arguments += '"' + (Join-Path $PSScriptRoot 'imagingoptimization_test.cpp') + '"'
$arguments += '/Fo"' + (Join-Path $outputPath 'regression.obj') + '"'
$responsePath = Join-Path $outputPath 'compile.rsp'
[IO.File]::WriteAllLines($responsePath, $arguments, [Text.Encoding]::Default)
$linkResponsePath = Join-Path $outputPath 'link.rsp'
[IO.File]::WriteAllLines($linkResponsePath, @('/NOLOGO', ('/OUT:"' + (Join-Path $outputPath 'regression.exe') + '"'), ('"' + (Join-Path $outputPath 'regression.obj') + '"'), $libraryPaths.Replace('-LIBPATH:', '/LIBPATH:'), $libraries), [Text.Encoding]::Default)
Push-Location -LiteralPath $buildPath
try {
    & cl.exe "@$responsePath"; if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
    & link.exe "@$linkResponsePath"; if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}
finally { Pop-Location }
$env:QT_QPA_PLATFORM = 'offscreen'
& (Join-Path $outputPath 'regression.exe') $outputPath
exit $LASTEXITCODE
