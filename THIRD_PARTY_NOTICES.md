# 第三方组件与发布检查

本文是仓库清单，不替代任何许可证原文，也不构成法律意见。面向公开 Git 仓库或二进制发布前，
维护者必须根据实际取得的软件包版本核对并随发行物提供相应许可证、notice 和可再分发文件。

## 1. 构建依赖

| 组件 | 仓库中的用途 | 获取方式 | 发布前检查 |
|---|---|---|---|
| Qt 5.15.2 | Widgets、Charts、SerialPort、Xml、OpenGL | 用户安装 | 确认所用 Qt 发行版许可证及动态链接义务 |
| OpenCV 4.10 | 图像、标定、CUDA 模块 | 用户安装/自编译 | 附对应版本许可证；记录 CUDA 构建选项 |
| CUDA Toolkit 12.4 | 自定义 `.cu` 和 OpenCV CUDA runtime | 用户安装 | 遵守 NVIDIA Toolkit/runtime 再分发条款 |
| Eigen | 线性代数、PCA、拟合 | 既有经典 vcpkg 安装目录 | 附实际安装版本的许可证 |
| PCL | 原 CMake 查找并链接 | 既有经典 vcpkg 安装目录 | 附实际安装版本的许可证 |
| Boost.Thread | 原 CMake 查找并链接 | 既有经典 vcpkg 安装目录 | 附实际安装版本的许可证 |
| QGLViewer | 原 CMake 查找并链接 | 用户本机安装/编译 | 核对 QGLViewer 与其 Qt/OpenGL 依赖许可 |
| OpenGL | 原 CMake 构建依赖 | Windows/显卡环境 | 核对所分发组件 |
| CMake / Ninja / MSVC | Qt Creator Kit 的构建工具 | 用户安装 | 不打包进应用时通常不进入发行物 |

项目没有 vcpkg manifest 或固定 baseline；根 CMake 直接使用 `D:/src/vcpkg`。
因此面试官需要自行准备兼容版本，仓库不能声称依赖版本完全可复现。

## 2. 厂商相机文件

仓库当前包含：

- `modules/camera/inc/` 下的 Galaxy C++ SDK 头文件；
- `modules/camera/lib/x64/GxIAPICPPEx.lib`；
- 原 camera target 编译的 `modules/camera/src/cam.*`、
  `modules/camera/Common/GXBitmap.*` 和 `threadpool.h`。

仓库不包含 `GxIAPICPPEx.dll`；运行者须安装 Galaxy SDK/驱动。公开仓库前应确认厂商是否允许
再分发头文件、import library 和示例衍生代码；若不允许，应改为安装时查找外部 SDK，
并从仓库移除受限文件。

## 3. Silicon Labs CP2112 文件

`modules/lens/vendor/` 包含 CP2112 头文件、C 适配代码、x64 import library 及
`SLABHIDDevice.dll`、`SLABHIDtoSMBus.dll`。原 CMake 不会自动复制两只 DLL；
运行者必须自行配置 PATH 或放到可执行文件目录。

公开源码和发布二进制前都必须核对这些文件的原始 SDK 许可与再分发范围。若不能随仓库分发，
应把它们改为用户本机安装依赖，并在 CMake 配置时通过明确路径查找。

## 4. 项目自身许可证

当前仓库**没有项目级 `LICENSE`**。这意味着 README 可用于说明项目，但不能让第三方自动获得
复制、修改或再分发项目源码的许可。推送到公开托管平台前，项目所有者需要：

1. 确认自己有权公开全部源码、样例和厂商文件；
2. 选择与第三方依赖兼容的项目许可证；
3. 添加完整 `LICENSE`，并在 README 中声明；
4. 对不能公开的大图、标定文件、设备序列号和现场信息做脱敏；
5. 再次检查 Git 历史，避免仅从工作区删除但仍留在旧提交中。

## 5. 大型数据

原始测试图不随仓库提交。只有在数据已经脱敏且获得授权时，才应通过 Git LFS、Release 或
外部对象存储发布，并提供校验值、目录格式、标定单位和许可证。不要把现场原图直接加入普通
Git 历史。
