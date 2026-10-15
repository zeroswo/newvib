# UI 与参数回归检查

先构建工作站主项目，再使用同一个 MSVC x64 开发终端配置独立测试项目。测试使用无硬件相机实现，不依赖 Galaxy 运行时，不扫描或操作真实相机。镜头与串口功能不在测试中执行。

```powershell
cmake -S tests/ui_rework -B build/ui-rework-smoke -G Ninja `
  -DWORKSTATION_BUILD_DIR=D:/codexwork/visual_inspection/newvib/build/ui-rework-check `
  -DCMAKE_PREFIX_PATH=D:/QT/5.15.2/msvc2019_64 `
  -DCMAKE_BUILD_TYPE=Debug
cmake --build build/ui-rework-smoke
```

`WORKSTATION_BUILD_DIR` 应指向本次主项目构建目录，不能使用旧模块库。该测试项目目前对应本项目的 Windows/MSVC、Qt 5 与 OpenCV 4.10 Debug 配置。依赖路径沿用主项目；可用 `OPENCV_ROOT` 覆盖 OpenCV 安装目录。

运行时确保 PATH 包含 Qt bin、OpenCV bin、vcpkg debug/bin 与 bin、CUDA bin，以及 `modules/lens/vendor`。设置 Qt 插件目录并使用离屏平台：

```powershell
$env:QT_QPA_PLATFORM = 'offscreen'
$env:QT_QPA_FONTDIR = 'C:/Windows/Fonts'
$env:QT_PLUGIN_PATH = 'D:/QT/5.15.2/msvc2019_64/plugins'
Set-Location build/ui-rework-smoke
./ui_rework_smoke.exe
```

退出码 0 表示通过。1600×940 与 1180×720 的四页渲染图保存在测试工作目录的 `screenshots`。设置 `QT_SCALE_FACTOR=1.25` 可复查 125% 缩放，输出另存于 `screenshots-scale-1.25`。

参数保存使用测试工作目录的 `isolated-settings`，不修改用户的工作站设置。检测测试在 CUDA 可用并存在本地 `pictest/test1.bmp` 时执行；缺少这些条件时会跳过图像检查。

若本机 MSVC 报 C1902 调试数据库管理器不匹配，可在独立验证构建中把 C/C++ Debug 信息改为 `/Z7`，CUDA Debug 参数改为 `-Xcompiler=/Z7,/Od,/RTC1`，链接使用 `/INCREMENTAL:NO /DEBUG:NONE`。这只用于本机验证，不需要改项目的默认构建配置。

自动 ROI 回归检查粗 AE/AF 检查节奏、黄金分割与斐波那契搜索在 ROI 事件后的缓存和区间重置、逐挡标定校验、完整匹配启用门槛、粘滞状态及传播。CUDA 可用时使用真实检测/空间匹配建立 ROI。另输出 1180×720 下成像优化各阶段的截图。
