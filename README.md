# 电站智能巡检视觉测振系统

这是一个 **Qt 5.15.2 Widgets** 桌面项目。离线链路完成双目环形标志点检测、左右匹配、三维重建、跨帧跟踪、位移计算和 PCA 振幅估计；在线链路负责双相机、双镜头、同步器、云台及自动对焦。

> 项目当前是算法与设备控制原型，不是已经完成计量认证的工业测振产品。离线算法链已经接通；在线采集尚未直接接入离线重建链，真实双相机、双镜头与同步器组合仍需实机验收。

## 一、构建方式没有改变

本项目沿用原来的构建方式：

```text
根 CMakeLists.txt
        ↓
Qt Creator 中已有的 Desktop Qt 5.15.2 MSVC2019 64bit Kit
        ↓
Qt Creator 调用 CMake + Ninja
        ↓
自动生成 build 和 .qtcreator
```

仓库不再使用 `CMakePresets.json`、`vcpkg.json` 或额外构建脚本。Git 只管理版本，不参与编译。

必须打开仓库根目录的 `CMakeLists.txt`，不要把 `app/CMakeLists.txt` 当成项目入口。

## 二、在你的电脑上打开

1. 完全关闭旧的 Qt Creator 项目。
2. 需要重新配置时，可以删除以下两个自动生成目录：

```text
D:\codexwork\visual_inspection\newvib\build
D:\codexwork\visual_inspection\newvib\.qtcreator
```

3. 启动 Qt Creator，打开：

```text
D:\codexwork\visual_inspection\newvib\CMakeLists.txt
```

4. 选择你原来使用的 Kit：

```text
Desktop Qt 5.15.2 MSVC2019 64bit
```

5. 只勾选 `Debug`，构建目录让 Qt Creator 自动填写。
6. 点击 `Configure Project`。
7. 配置成功后按 `Ctrl+B` 编译，再点击绿色三角运行。

当前机器的 OpenCV 只有 `opencv_world4100d.lib/.dll`，其中 `d` 表示 Debug；没有对应的 Release 库，所以暂时不要选择 Release。

详细的 Kit 检查、依赖路径和故障处理见 [docs/SETUP.md](docs/SETUP.md)。

## 三、当前 CMake 使用的本机依赖

原工程在根 `CMakeLists.txt` 中直接记录依赖位置。换电脑后，面试官需要把这些路径改成自己电脑的实际安装位置。

| 依赖 | 当前工程路径或配置 | 作用 |
|---|---|---|
| Qt | 由 Qt Creator Kit 提供 | Widgets、Charts、SerialPort、Xml、OpenGL |
| CUDA | 12.4，GPU 架构固定为 `86` | 自定义 CUDA 检测与模板匹配 |
| OpenCV | `D:/opencv_vs/install` | 图像、标定、重建及 CUDA 模块 |
| vcpkg | `D:/src/vcpkg` | Eigen、PCL、Boost 等头文件和库 |
| QGLViewer | `D:/libQGLViewer-main/libQGLViewer-main` | 原 CMake 保留的构建依赖 |
| Galaxy SDK | `modules/camera` 中的头文件/import library，加本机 runtime | 大恒相机 |
| CP2112 SDK | `modules/lens/vendor` | 电动镜头 I²C 控制 |

虽然当前主业务主要使用 `CameraController`，原相机 target 仍会编译 `CAM/GXBitmap` 代码；这些源文件必须随 Git 仓库一起保留。

## 四、算法主链

```mermaid
flowchart LR
    A["L/R 同名双目图像"] --> B["ROI：人工选择或 GPU 模板定位"]
    B --> C["CUDA 高斯、Devernay 亚像素边缘与链化"]
    C --> D["弧段分类、重连、椭圆/同心圆筛选"]
    D --> E["对称 kNN 局部描述子"]
    E --> F["Hungarian 左右全局匹配"]
    F --> G["去畸变 + CPU 4×4 DLT/SVD 三角化"]
    G --> H["跨帧 Hungarian ID 继承"]
    H --> I["相对首见位置的三维位移"]
    I --> J["共享协方差的单主方向 PCA RMS 振幅"]
```

| 页面 | 已实现 | 当前边界 |
|---|---|---|
| 离线测量 | L/R 配对、ROI、标志点检测、空间/时间匹配、三维位移、CSV、PCA | 整批计算在 GUI 线程；仓库不包含大型样例数据 |
| 在线采集 | 双相机/双镜头、软/外触发、存图、同步器、云台、自动对焦 | 在线帧未送入离线测量链；外触发命令入队不等于硬件确认 |
| 开发者测试 | 相机、镜头、检测、重建的独立入口 | 部分入口依赖真实硬件和用户数据 |

## 五、离线数据格式

选择一个同时包含 `L`、`R` 子目录的根目录。左右图片只有在**完整文件名忽略大小写相同**时才组成一帧；单边缺失会被跳过。

```text
dataset/
├─ L/
│  ├─ 001.bmp
│  └─ 002.bmp
├─ R/
│  ├─ 001.bmp
│  └─ 002.bmp
└─ calibration.yml
```

支持 `bmp/png/jpg/jpeg/tif/tiff`。标定文件由 OpenCV `FileStorage` 读取，必须包含：

```yaml
K1: !!opencv-matrix   # 左内参 3×3
D1: !!opencv-matrix   # 左畸变系数
K2: !!opencv-matrix   # 右内参 3×3
D2: !!opencv-matrix   # 右畸变系数
R:  !!opencv-matrix   # 左到右旋转 3×3
T:  !!opencv-matrix   # 左到右平移，3 个元素
```

三维坐标和位移单位继承 `T`：`T` 用毫米，输出才是毫米。原始约 489 MB 测试图没有放入普通 Git 仓库；公开样例前必须先脱敏并确认授权。

## 六、输出含义

- 三维点：左右去畸变像素经 CPU DLT/SVD 得到，并保留左右深度与重投影误差。
- 位移：同一全局 ID 当前三维位置减去该 ID 首次出现的位置。
- CSV：一行一个 ID、一列一个输入帧，单元格为 `(dx,dy,dz)`，缺测留空。
- PCA：全部有效轨迹共同形成 `3×3` 协方差矩阵；最大特征向量是主方向，`sqrt(最大特征值)` 是 RMS 振幅。

PCA 结果没有时间戳、频率、相位、阻尼或多模态分解，不能表述成完整的模态识别或频域测振。

## 七、源码导航

| 模块 | 入口 | 作用 |
|---|---|---|
| 应用 | [`app/main.cpp`](app/main.cpp) | QApplication、主窗口与事件循环 |
| UI | [`modules/ui`](modules/ui) | 主窗口、三页面、ROI 视图 |
| 离线编排 | [`offlineworkflow.cpp`](modules/workflow/offlineworkflow.cpp) | 数据批处理、匹配、位移、PCA、CSV |
| 在线编排 | [`onlineworkflow.cpp`](modules/workflow/onlineworkflow.cpp) | 设备状态机、采集、自动对焦 |
| 标志点 | [`modules/marker`](modules/marker) | CUDA 前端、弧段/椭圆、图匹配、立体几何 |
| 自动对焦 | [`modules/autofocus`](modules/autofocus) | 清晰度指标、整数搜索、焦距范围 |
| 相机/镜头/串口 | [`modules/camera`](modules/camera)、[`lens`](modules/lens)、[`serial`](modules/serial) | 硬件适配层 |

## 八、继续阅读

- [Qt Creator、依赖路径与故障排查](docs/SETUP.md)
- [架构、数据流、坐标系与线程](docs/ARCHITECTURE.md)
- [全部生效算法与参数字典](docs/ALGORITHMS.md)
- [在线设备、协议与运行参数](docs/HARDWARE.md)
- [验证结果与已知限制](docs/VALIDATION.md)
- [变更记录](CHANGELOG.md)
- [第三方组件与发布检查](THIRD_PARTY_NOTICES.md)

文档只陈述当前源码能够支持的事实；如有冲突，以源码和最近一次实际验证结果为准。
