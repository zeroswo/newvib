# 架构、数据流与边界

## 1. 总体结构

应用只有一个可执行目标 `vibration`，其余目录编译为内部静态库。

```mermaid
graph TD
    app["vibration / app"] --> ui["ui"]
    ui --> workflow["workflow"]
    ui --> camera["camera"]
    ui --> lens["lens"]
    ui --> autofocus["autofocus"]
    ui --> marker["marker"]
    workflow --> camera
    workflow --> lens
    workflow --> serial["serial"]
    workflow --> autofocus
    workflow --> marker
    marker --> opencv["OpenCV + CUDA + Eigen"]
    autofocus --> opencv
    camera --> galaxy["Galaxy SDK"]
    lens --> cp2112["CP2112 SDK"]
    serial --> qtserial["Qt SerialPort"]
```

模块依赖是单向的：页面调用工作流，工作流调用算法/设备控制器，底层模块不反向依赖 UI。

## 2. 目录与职责

| 目录 | 当前职责 | 主要入口 |
|---|---|---|
| `app` | 创建 `QApplication`、主窗口并进入事件循环 | `main.cpp` |
| `modules/ui` | 主窗口、离线/在线/开发者三页面、ROI 交互、结果展示 | `mainwindow.cpp`、`offlinepage.cpp`、`onlinepage.cpp` |
| `modules/workflow` | 把 UI 意图编排成完整离线或在线事务 | `OfflineWorkflow`、`OnlineWorkflow` |
| `modules/marker` | 标志点检测、模板定位、图匹配、去畸变、三角化 | `findcircle*`、`markermatcher`、`stereo*` |
| `modules/autofocus` | 清晰度/熵指标、整数搜索、预测 Focus 范围 | `afcore.cpp` |
| `modules/camera` | 大恒相机扫描、独占打开、参数、回调、软触发、异步存图 | `CameraController` |
| `modules/lens` | CP2112 扫描、镜头寄存器、Zoom/Focus/Iris 运动 | `LensController` |
| `modules/serial` | Pelco-D 云台和文本协议同步器 | `GimbalController`、`SynchronizerController` |

正式在线工作流调用 `CameraController`。为了保持原工程构建方式，相机 target 仍同时编译
旧 `CAM/GXBitmap/ThreadPool` 代码；它们不是当前页面和工作流的业务入口。
`autoroi.cpp` 和 `afcore.cpp` 中若干评价函数属于备用/实验实现，不在当前工作流上，
详见 [ALGORITHMS](ALGORITHMS.md)。

## 3. 应用启动

`app/main.cpp` 的顺序：

1. 创建 `QApplication`；
2. 创建 `MainWindow`；
3. `MainWindow` 以代码创建 `OfflinePage`、`OnlinePage`、`DeveloperPage`；
4. 显示窗口并进入 Qt 事件循环。

页面构造只创建控制器和 UI，不自动打开硬件。Windows loader 仍会在进程启动阶段解析 Galaxy SDK DLL，因此“未操作在线页”不等于运行时可以缺少 Galaxy SDK。

## 4. 离线数据流

```mermaid
sequenceDiagram
    participant UI as OfflinePage
    participant WF as OfflineWorkflow
    participant DET as findcircle
    participant MATCH as markermatcher
    participant GEO as stereo

    UI->>WF: L/R 文件对、标定文件、左右 ROI
    WF->>WF: 灰度读取；裁左 ROI
    alt 右 ROI 未选择
        WF->>WF: 左模板在右图做 GPU 模板定位
    else 右 ROI 已选择
        WF->>WF: 直接裁右 ROI
    end
    WF->>DET: 左/右 ROI, sigma=1, thH=15, thL=10
    DET-->>WF: 三类标志点及 ROI 内坐标
    WF->>MATCH: 左右点 + SpatialStereo
    MATCH->>GEO: 每个候选先去畸变、DLT/SVD、重投影
    MATCH-->>WF: Hungarian 点对 + 3D
    WF->>MATCH: 上一成功帧左点 vs 当前左点 + Temporal
    MATCH-->>WF: ID 继承关系
    WF-->>UI: 分帧检测、匹配、3D、失败原因
    UI->>WF: 计算位移 / PCA / 导出
```

### 4.1 批处理成功语义

- 一个文件对失败不会立即中断全部批次；
- 失败帧记录原因并跳过；
- 下一成功帧与“上一成功帧”做时间匹配，而不是与紧邻的原始帧号匹配；
- 至少有一帧产生有效空间匹配时，整批可以返回成功；
- CSV 仍保留原输入帧列，失败或缺测位置留空。

因此 UI 显示“批处理完成”不代表每一帧都成功，必须查看分帧状态。

## 5. 在线数据流

在线页有两条相互独立的控制链：

1. 相机/镜头：扫描 → 分配左右设备 → 打开 → 设置参数 → 选择目录 → 启动采集 → 停止；
2. 同步器/云台：扫描串口 → 连接 → 参数或运动命令 → 收取日志/位置。

软触发时，程序依次向左、右相机发送软件触发命令；它不是同时曝光。外触发时，程序先启动两路采集，再把同步器开输出命令放入串口队列。工作流返回“启动成功”只证明命令已经接受/入队，不证明同步器已回 ACK 或两相机已经收到同一硬件沿。

当前在线预览帧只用于显示、存图和自动对焦。它尚未进入离线的标志点检测、匹配、三维重建与位移链。

## 6. 核心数据约定

### 6.1 文件对

- 根目录必须有 `L/` 和 `R/`；
- 只把完整文件名忽略大小写相同的文件配对；
- 自然排序；
- 支持 `bmp/png/jpg/jpeg/tif/tiff`；
- 单边缺失跳过。

### 6.2 标志点

`Point2D`/`MarkerPoint2D` 携带：

- 全图像素坐标 `x,y`；
- 椭圆方向类型：CW、CCW、Concentric；
- 支撑轮廓最终是否闭合；
- 帧号与后续分配的全局 ID。

检测在 ROI 局部坐标中运行，工作流把 ROI 左上角偏移加回，之后的匹配使用全图坐标。

### 6.3 空间匹配结果

每个有效左右点对含：

- 左/右检测索引；
- 类型、邻距、邻域角、重投影四项代价；
- 三维点；
- 左/右相机深度；
- 左/右重投影误差。

### 6.4 位移

全局 ID 第一次出现的三维位置是该 ID 的参考位置：

`d_t = X_t - X_first(id)`

不同 ID 的参考帧可能不同。首见位移总是 `(0,0,0)`；短时消失后若重新分配新 ID，会建立新的参考位置。

## 7. 坐标系与单位

| 名称 | 原点/方向 | 单位 | 产生位置 |
|---|---|---|---|
| ROI 局部像素 | ROI 左上；x 向右，y 向下 | px | `findcircle` |
| 原图像素 | 原图左上；x 向右，y 向下 | px | 工作流加 ROI offset |
| 去畸变理想像素 | 仍使用各自相机的 `K` 投影 | px | `undistortPoints(..., P=K)` |
| 左相机三维坐标 | `P_L=K1[I|0]` 定义 | 与 `T` 相同 | DLT/SVD |
| 位移/PCA | 左相机三维坐标差 | 与 `T` 相同 | OfflineWorkflow |

只有标定 `T` 使用毫米时，界面与报告中的数值才可称为毫米。代码不会自动识别或换算 `T` 的单位。

当前做的是左右独立去畸变，不是 `stereoRectify` 立体校正。左右点不要求同一行，匹配也没有显式极线距离硬门。

## 8. 线程、内存与生命周期

| 区域 | 执行线程 | 关键约束 |
|---|---|---|
| Qt Widgets | GUI 线程 | 所有页面控件只在 GUI 线程访问 |
| 离线批处理 | 当前为 GUI 线程 | 大图/多帧会阻塞界面 |
| Galaxy SDK 回调 | SDK 线程 | 回调数据立即深拷贝；不能在回调返回后持有原 buffer |
| 预览信号 | 控制器限频约 30 fps | 限频仅影响预览，不代表采集帧率 |
| 相机存图 | 内部队列/工作线程 | 队列上限 16；保存全部入队帧 |
| 自动对焦 | 单个后台 operation | 独占两相机/镜头，取消或失败时恢复状态 |
| 串口 | Qt 事件循环 | 同步器命令串行排队，单条等待 ACK/超时 |

`CameraController`、`LensController` 和 `OnlineWorkflow` 使用 RAII/PIMPL 或 Qt 父对象所有权；控制器不可复制。页面销毁时工作流停止操作并释放设备。

## 9. 构建架构

项目沿用原来的 Qt Creator Kit + 根 `CMakeLists.txt` 构建方式：

1. Qt、编译器、CMake、Ninja 和调试器由 `Desktop Qt 5.15.2 MSVC2019 64bit` Kit 提供；
2. 顶层 CMake 固定 CUDA 12.4/SM86，并记录 OpenCV、vcpkg、PCL、Boost、QGLViewer 等本机路径；
3. 顶层 CMake按顺序添加各模块，并直接定义 `vibration` 可执行目标；
4. `app/CMakeLists.txt` 不是根工程入口，也没有被顶层 CMake 引入；
5. 构建产物位于 Qt Creator 为 Kit 生成的 Debug build 目录，不固定为 `build/bin`；
6. 原 CMake 不自动部署 Qt、OpenCV、Galaxy 或 CP2112 DLL，运行环境需要人工配置。

`build/` 与 `.qtcreator/` 都是本机生成内容，关闭 Qt Creator 后可以删除并重新选择 Kit 生成。
Git 的 `.gitignore/.gitattributes` 不参与构建。

## 10. 修改入口

| 想改什么 | 入口 |
|---|---|
| 页面和用户流程 | `modules/ui/*page.cpp` |
| 离线阶段顺序/成功条件 | `modules/workflow/offlineworkflow.cpp` |
| 在线事务、回退、自动对焦时序 | `modules/workflow/onlineworkflow.cpp` |
| 边缘/链化 | `modules/marker/findcircle.cu` |
| 弧段分类与重连 | `modules/marker/findcircle_arc.cpp` |
| 全周、椭圆、同心配对 | `modules/marker/findcircle_fit.cpp` |
| 左右/跨帧代价和 Hungarian | `modules/marker/markermatcher.*` |
| 标定与去畸变 | `modules/marker/stereocalibration.cpp` |
| 三角化门槛 | `modules/marker/stereotriangulation.cpp` |
| 清晰度指标/整数搜索 | `modules/autofocus/afcore.cpp` |
| 设备协议 | `modules/camera`、`lens`、`serial` |

算法参数的默认值、增减影响和运行期/编译期属性统一维护在 [ALGORITHMS](ALGORITHMS.md) 与 [HARDWARE](HARDWARE.md)，不要在新的文档中复制第二份参数表。
