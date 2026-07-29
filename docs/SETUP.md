# Qt Creator 构建与环境配置

## 1. 先认识四个东西

| 名称 | 是什么 | 能否删除 |
|---|---|---|
| `CMakeLists.txt` | 项目真实构建说明 | 不能 |
| Qt Creator Kit | Qt、编译器、调试器、CMake、Ninja 的组合 | 在 Qt Creator 中维护 |
| `build/` | 编译缓存、目标文件和最终程序 | 可以，关闭 Qt Creator 后重建 |
| `.qtcreator/` | 这台电脑上的项目选择和运行设置 | 可以，删除后重新选择 Kit |

Git 与这四者相互独立。`.git` 只保存版本历史，不决定用哪个编译器。

## 2. 项目实际基线

| 组件 | 当前使用 |
|---|---|
| Qt | 5.15.2 `msvc2019_64` |
| Qt Creator | 18.0.0 |
| 实际 C/C++ 编译器 | Visual Studio 2022 17.14，MSVC 14.44，amd64 |
| 构建系统 | 根 `CMakeLists.txt` |
| CMake | Qt Creator Kit 中的稳定版；旧工程记录使用 3.30.5 |
| Generator | Ninja |
| 配置 | Debug |
| CUDA | 12.4.99，原 CMake 架构值 `86` |
| OpenCV | 4.10 Debug，`opencv_world4100d` |

Kit 名字中的 “MSVC2019” 是 Qt 安装包名称；当前 Kit 实际绑定 VS2022 的 64 位编译器，这不是冲突。

## 3. 检查 Qt Creator Kit

打开 Qt Creator：

```text
编辑 → Preferences/首选项 → Kits
```

选择：

```text
Desktop Qt 5.15.2 MSVC2019 64bit
```

应重点确认：

| 项目 | 应看到的内容 |
|---|---|
| Qt version | `D:\QT\5.15.2\msvc2019_64\bin\qmake.exe` |
| C compiler | Visual Studio 2022 amd64 |
| C++ compiler | Visual Studio 2022 amd64 |
| CMake | 稳定版 CMake，优先 Qt 安装器附带版本 |
| Generator | Ninja |
| Debugger | 与 MSVC x64 匹配的 CDB |

不要选择 MinGW、32 位 MSVC、Qt 6 或系统中的 CMake 4.x 预览/不兼容版本。

## 4. 原 CMake 中的依赖路径

该项目沿用原工程的本机路径配置。克隆到另一台电脑后，应修改根
[`CMakeLists.txt`](../CMakeLists.txt) 中对应值。

| CMake 设置 | 当前原工程值 | 作用 |
|---|---|---|
| `CUDAToolkit_ROOT` | `C:/Program Files/NVIDIA GPU Computing Toolkit/CUDA/v12.4` | 查找 CUDA Toolkit |
| `CMAKE_CUDA_ARCHITECTURES` | `86` | 为 Ampere SM86 生成 CUDA 代码 |
| `OpenCV_INCLUDE_DIR` | `D:/opencv_vs/install/include` | OpenCV 头文件 |
| `OpenCV_LIB_DIR` | `D:/opencv_vs/install/x64/vc17/lib` | OpenCV `.lib` |
| `OpenCV_BIN_DIR` | `D:/opencv_vs/install/x64/vc17/bin` | OpenCV DLL 位置说明 |
| vcpkg toolchain/include | `D:/src/vcpkg` | Eigen、PCL、Boost |
| `QGLViewer_LIBS_PATH` | `D:/libQGLViewer-main/libQGLViewer-main/QGLViewer` | QGLViewer Debug/Release 库 |

你这台机器实际的 `nvcc.exe` 位于：

```text
D:\cudaprogram\bin\nvcc.exe
```

Qt Creator 的 MSVC/CUDA 环境能够把它提供给 CMake。若重新配置时提示找不到 CUDA，应把根 CMake 的 `CUDAToolkit_ROOT` 和 marker 模块的 CUDA include 路径改成 `D:/cudaprogram` 对应目录。

原根 CMake 还会查找或链接：

- Qt Widgets、Xml、OpenGL、Charts、SerialPort；
- OpenGL；
- PCL；
- Boost.Thread；
- QGLViewer；
- CUDA cudart、cufft、cublas；
- OpenCV `opencv_world4100d.lib`（Debug）。

这些依赖即使不在当前主业务路径中直接使用，也仍是原 CMake 的配置要求。

## 5. 第一次打开或完全重建

先保存代码并完全关闭 Qt Creator，然后删除：

```text
D:\codexwork\visual_inspection\newvib\build
D:\codexwork\visual_inspection\newvib\.qtcreator
```

删除它们不会丢失源码。若 Windows 不允许删除，先在任务管理器确认这些进程已经结束：

```text
vibration.exe
cmake.exe
ninja.exe
qtcreator.exe
```

重新打开 Qt Creator 后：

1. 打开仓库根 `CMakeLists.txt`。
2. 选择 `Desktop Qt 5.15.2 MSVC2019 64bit`。
3. 只勾选 `Debug`。
4. 保留 Qt Creator 自动建议的 Debug 构建目录。
5. 点击 `Configure Project`。
6. 查看底部“问题”和“编译输出”，确保 CMake 配置完成。
7. 按 `Ctrl+B` 构建 `vibration`。
8. 点击绿色三角运行；需要断点时点击小虫子。

项目没有 Preset；正常情况下会重新看到 Debug、Release 等 Kit 构建选项。当前只使用 Debug。

## 6. 程序在哪里

原构建没有固定 `build/bin`。可执行文件通常位于 Qt Creator 为当前 Kit 创建的 Debug 构建目录根部，例如：

```text
build\Desktop_Qt_5_15_2_MSVC2019_64bit-Debug\vibration.exe
```

最终位置以 Qt Creator 左侧“项目 → 运行设置”中的可执行文件路径为准。

## 7. 运行时 DLL

原 CMake 不会自动部署 DLL。运行失败并提示找不到 DLL 时，应把 DLL 所在目录加入 Qt Creator 的 Run Environment/PATH，或把必要 DLL 复制到 `vibration.exe` 同目录。

主要运行库：

- Qt 5.15.2 的 Widgets、Charts、SerialPort 和 platform plugin；
- `D:\opencv_vs\install\x64\vc17\bin\opencv_world4100d.dll`；
- `D:\cudaprogram\bin` 中的 CUDA runtime；
- Galaxy SDK：
  - `C:\Program Files\Daheng Imaging\GalaxySDK\APIDll\Win64`
  - `C:\Program Files\Daheng Imaging\GalaxySDK\GenICam\bin\Win64_x64`
- `modules/lens/vendor` 中的 CP2112 DLL。

不要让 Win32 Galaxy 目录排在 Win64 目录前面。

## 8. 常见报错

| 报错/现象 | 原因 | 处理 |
|---|---|---|
| 只看到 `CMake preset - 临时` | 旧的 `.qtcreator` 仍保存了 Preset target | 关闭 Qt Creator，删除 `.qtcreator` 和 `build`，再打开根 CMake |
| `Could NOT find Qt5` | Kit 没绑定 Qt 5.15.2 | 检查 Kit 的 qmake/Qt version |
| `No CUDA toolset` / 找不到 nvcc | CUDA 路径或 MSVC 环境不对 | 检查 `D:\cudaprogram` 和 Kit 的 amd64 编译器 |
| 找不到 PCL/Boost/Eigen | `D:/src/vcpkg` 未安装对应 x64 依赖 | 恢复原 vcpkg 安装或修改根 CMake 路径 |
| 找不到 OpenCV 头文件/库 | `D:/opencv_vs/install` 不存在 | 修改根 CMake 的三个 OpenCV 路径 |
| Release 链接失败 | 当前只有 `opencv_world4100d` | 使用 Debug，或另行构建完整 Release OpenCV |
| 找不到 `windows` platform plugin | Qt DLL/plugin 未部署 | 用 Qt 的 `windeployqt` 处理当前 exe |
| Git `dubious ownership` | `.git` 由另一个 Windows 账号创建 | 由当前用户重新初始化 Git；这和编译无关 |

## 9. 面试官 clone 后要做什么

1. 安装 Qt 5.15.2、VS x64、CUDA、OpenCV、vcpkg 依赖和厂商 SDK。
2. 修改根 CMake 中记录的本机绝对路径。
3. 在 Qt Creator 中建立/选择 Qt 5.15.2 MSVC x64 Kit。
4. 打开根 CMake，选择 Debug，配置并构建。
5. 配置运行时 DLL。
6. 用无敏感信息的样例数据验证离线链；硬件链需对应设备。

这种方式与原项目一致，但依赖路径是机器相关的。README 会明确告诉面试官需要修改哪里，不把它描述成完全自动配置。
