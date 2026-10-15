# 电站智能巡检视觉测振系统

本项目是基于 C++、Qt 5 和 OpenCV 开发的 Windows 桌面程序，用于工业相机图像采集、标志点检测和双目视觉位移测量，面向电站设备巡检与振动分析场景。

## 主要功能

- **离线测量**：读取左右相机图像，选择感兴趣区域（ROI），检测与匹配标志点，结合双目标定数据计算三维位移、PCA 主模态 RMS 振幅，并导出 CSV 结果。
- **在线采集与设备控制**：连接一台或两台工业相机，配置曝光和触发参数，控制镜头变焦、对焦及光圈，并提供云台、同步器等设备接口。
- **成像优化模块**：独立选择左右相机和镜头，执行粗曝光、自动 ROI 适应、联合变焦对焦与精细曝光优化；支持逐挡实测标定导入、双路 ROI 预览、阶段日志和回读结果。
- **开发者测试**：按标签提供相机采集、轮廓识别、标志点匹配和模板匹配测试。
- **算法参数**：检测、椭圆筛选、模板定位和空间/时间匹配参数可在界面调整，支持应用、同步、恢复默认和 JSON 导入导出。

操作流程及参数说明见 [界面与算法参数](docs/界面与算法参数.md)。

## 项目结构

```text
newvib/
├─ app/                  程序入口
├─ modules/
│  ├─ camera/            工业相机接口与采集控制
│  ├─ lens/              镜头控制
│  ├─ serial/            串口设备通信
│  ├─ autoimaging/       自动成像相关功能
│  ├─ marker/            标志点检测与匹配
│  ├─ workflow/          在线、离线业务流程
│  └─ ui/                主界面与功能页面
├─ docs/                 技术说明
├─ pictest/              图像测试资料
└─ CMakeLists.txt        项目构建配置
```

## 开发与运行

当前构建配置面向 Windows x64，主要依赖：

- 支持 C++17 的 MSVC 编译器、CMake 3.20 或以上版本。
- Qt 5（Widgets、Xml、OpenGL、Core、Gui、Charts、SerialPort）。
- OpenCV 4.10.0、CUDA Toolkit 12.4，以及通过 vcpkg 配置的 PCL、Boost。
- Galaxy 工业相机 SDK、镜头及其他设备所需的驱动和运行库。

使用 Qt Creator 打开项目根目录的 `CMakeLists.txt`，选择匹配的 Qt 5 / MSVC x64 构建套件，完成 CMake 配置后构建并运行 `vibration`。

**注意**：当前 CMake 中包含本机 OpenCV、vcpkg 的绝对路径，换电脑后需要先修改这些路径；CUDA 当前指定架构为 `86`，也需要确认与目标显卡匹配。运行时需确保 Qt、OpenCV 和设备 SDK 的动态库可被程序找到。

离线测量时，准备包含 `L`、`R` 子目录的左右图像数据，并加载对应的双目标定文件。若希望位移结果以毫米表示，标定文件中的平移向量也应使用毫米单位。在线功能需要连接相应硬件。

## GitHub 版本管理

仓库地址：https://github.com/zeroswo/power-station-visual-inspection

在 PowerShell 中进入实际仓库目录后，检查、提交并上传改动：

```powershell
cd D:\codexwork\visual_inspection\newvib
git status
git diff
git add -A
git commit -m "简要描述本次修改"
git push origin main
```

`git commit` 保存本地版本，`git push` 上传到 GitHub。`git add -A` 会包含新增、修改和删除，请先确认变更列表；测试图片等较大文件也应确认是否需要纳入版本管理。

在另一台电脑修改过仓库后，可在本地没有未提交改动时执行 `git pull --ff-only origin main` 同步更新。构建产物、日志等已通过 `.gitignore` 排除，具体以该文件规则为准。
