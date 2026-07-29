# 在线设备、协议与运行参数

本文只描述当前在线链路实际执行的行为。离线检测、匹配和三维重建见
[ALGORITHMS](ALGORITHMS.md)；模块边界见 [ARCHITECTURE](ARCHITECTURE.md)。

## 1. 在线链路能做什么

`OnlinePage` 通过 `OnlineWorkflow` 管理两台相机、两只电动镜头、一个同步器和一个
Pelco-D 云台：

```mermaid
flowchart LR
    UI["OnlinePage"] --> WF["OnlineWorkflow"]
    WF --> LC["左 CameraController"]
    WF --> RC["右 CameraController"]
    WF --> LL["左 LensController"]
    WF --> RL["右 LensController"]
    WF --> SYNC["SynchronizerController"]
    WF --> PTZ["GimbalController"]
    LC --> PREVIEW["预览 / BMP 存图"]
    RC --> PREVIEW
    LC --> AF["自动对焦取帧"]
    RC --> AF
```

当前在线帧用于预览、存图和自动对焦，**尚未直接进入离线标志点检测、左右匹配和三维位移链**。

## 2. 启动采集的真实时序

开始按钮执行以下事务：

1. 校验左右相机、左右镜头、保存目录和触发配置；
2. 把 Zoom、Focus、Iris 写入两只镜头；
3. 暂时把相机 `TriggerMode` 置为 `Off`，再写触发源、外触发边沿和曝光；
4. 把 `TriggerMode` 置为 `On`；
5. 开启存图，先启动左相机采集，再启动右相机采集；
6. 软触发模式下，依次向左、右相机发送 `TriggerSoftware`；
7. 外触发模式下，把所选同步器通道的“开启输出”命令放入串口队列。

任一步失败，工作流会尽量停止已启动的设备并恢复相机或镜头原值。停止外触发采集时，
顺序相反：先把同步器关闭命令入队，再停止两台相机。

> “命令成功入队”不等于“设备已执行”。`startCapture()` 返回成功时，同步器命令可能仍在
> 等待发送或 ACK；代码也没有验证两台相机是否实际收到同一个硬件沿。软触发是先左后右的
> 两次 SDK 调用，也不是硬件级同时曝光。

实现入口：`modules/workflow/onlineworkflow.cpp` 的 `startCapture()`、
`configureCameras()`、`triggerSoftwarePair()` 和 `queueExternalOutputs()`。

## 3. 大恒 Galaxy 相机

### 3.1 运行前提

- 仓库包含 Galaxy C++ 头文件、x64 import library，以及原 target 编译的
  `CAM/GXBitmap` 旧实现；正式工作流使用 `CameraController`；
- 运行电脑仍须安装对应的 Galaxy SDK/驱动；
- `GalaxySDK\APIDll\Win64` 与 `GalaxySDK\GenICam\bin\Win64_x64` 都必须在 `PATH`；
- 前者提供 `GxIAPICPPEx.dll`、`DxImageProc.dll`，后者提供 GenApi/GCBase 直接依赖；
- 应用启动时 Windows loader 就需要该 DLL，即使只使用离线页面也不能缺少它。

原工程没有自动检查或部署脚本，需要在 Qt Creator 的 Run Environment/PATH 中人工确认这些目录。

### 3.2 打开和采集

| 行为/参数 | 当前实现 | 作用 |
|---|---:|---|
| 扫描超时默认值 | `1000 ms` | 等待 Galaxy 枚举设备 |
| 设备选择 | Serial Number | 左右相机由序列号绑定 |
| 打开模式 | Exclusive | 防止另一个进程同时控制 |
| 数据流 | stream `0` | 使用第一路数据流 |
| GigE 优化 | SDK 推荐包长 | 打开 GigE 相机后设置最佳包尺寸 |
| AcquisitionMode | Continuous | 触发模式仍由 TriggerMode/Source 决定 |
| 预览上限 | 约 `30 fps` | 只限制 UI 信号发送频率，不限制相机采集 |
| 异步存图队列 | 最多 `16` 帧 | 队列满时不能保证每一帧都落盘 |
| 彩色输出 | 最近邻转 RGB24 | 回调内复制成 `QImage::Format_RGB888` |
| 单色输出 | 8-bit 灰度 | 高位深格式按有效位转为 8-bit |

Galaxy runtime 用进程内引用计数初始化/反初始化。SDK 回调中的图像缓冲会立即深拷贝，
避免回调返回后继续持有厂商 buffer。

### 3.3 在线参数

| 界面参数 | 界面范围/默认值 | 实际约束 |
|---|---:|---|
| Exposure | `1 … 1,000,000 μs`，默认 `1000 μs` | 最终必须落在两台相机各自节点的可写范围内 |
| TriggerMode | Software / External | 两种模式最终都设置 `TriggerMode=On` |
| TriggerSource | 设备枚举值 | 软触发强制匹配 `Software`；外触发由左右设备列表选择 |
| TriggerActivation | 设备枚举值 | 只在外触发且设备有此节点时写入 |
| 同步器通道 | 不控制 / CH1 / CH2 | 左右可选相同通道；工作流会去重后发送 |

界面范围不是硬件能力声明。扫描并打开设备后，工作流会读取节点的 available、writable、
minimum、maximum 和枚举列表再校验。

### 3.4 保存格式

保存目录必须已经存在且可写。文件名为：

```text
<相机序列号>_yyyyMMdd_HHmmss_zzz_frame_<10位帧号>.bmp
```

例：`ABC123_20260729_142530_018_frame_0000000042.bmp`。预览限频不会减少存图回调，
但存图队列上限仍可能造成丢帧；当前报告没有单独的丢帧计数。

实现入口：`modules/camera/src/cameracontroller.*`。

## 4. CP2112 电动镜头

### 4.1 总线参数

| 参数 | 值 |
|---|---:|
| USB VID / PID | `0x10C4 / 0x8D08` |
| I²C 7-bit slave address | `0x20` |
| I²C bit rate | `100000 Hz` |
| 写超时 / 读超时 | `1000 ms / 1000 ms` |

仓库包含 CP2112 头文件、x64 import library 和两只运行时 DLL。原 CMake 不会自动复制
`SLABHIDDevice.dll`、`SLABHIDtoSMBus.dll`；运行前应把它们放到可执行文件旁，或把
`modules/lens/vendor` 加入 Qt Creator 的运行环境 `PATH`。

### 4.2 轴范围与运动

- Zoom 范围读取设备的 `ZOOM_POSITION_MIN/MAX`；
- Focus 范围读取 `FOCUS_MECH_STEP_MIN/MAX`；
- Iris 范围读取 `IRIS_MECH_STEP_MIN/MAX`；
- 界面先给出 `0 … 65535`，默认 Zoom=`5000`、Focus=`5000`、Iris=`300`；
- 真正写入前必须通过已连接镜头返回的范围校验，因此这些默认值不是所有镜头的通用标定值。

移动超时按下式计算：

```text
timeout_ms = max(2000, 1100 × distance / speed)
```

初始化/移动会等待设备状态位结束。速度来自镜头能力寄存器，不由当前在线界面直接输入。

实现入口：`modules/lens/lenscontroller.*`；寄存器与总线常量在
`modules/lens/vendor/devAddr.h`、`ConfigVal.h`。

## 5. 自动对焦和光圈寻优

完整评分函数、搜索策略、公式和参数影响见
[ALGORITHMS](ALGORITHMS.md#11-在线自动对焦与光圈寻优)。
这里说明设备时序：

1. 暂停常规采集并保存两台相机、两只镜头的原状态；
2. 把相机固定为给定 Exposure，并切换为软件触发；
3. 先采左、后采右参考图；右图用左图模板做 GPU 定位；
4. 对左镜头依次搜索 Iris → Focus → Iris → Focus，再对右镜头执行相同步骤；
5. 每次镜头移动后等待 `150 ms`，触发一帧并最多等待 `1200 ms`；
6. 成功时停在最优值；失败或取消时尽量恢复相机和镜头原状态。

当前有效参数：

| 参数 | 值 | 作用 |
|---|---:|---|
| 粗搜索地址精度 | `20` | 缩小整数搜索次数 |
| 细搜索地址精度 | `1` | 最终逐步搜索 |
| 细搜索半窗口 | `10` | 在粗最优点两侧继续搜索 |
| 镜头稳定等待 | `150 ms` | 移动后再取测量帧 |
| 新帧等待超时 | `1200 ms` | 单次软件触发取帧上限 |
| 右模板最低相关分数 | `0.50` | 低于此值拒绝右侧 ROI |
| 最佳/次佳峰值差 | `0.02` | 抑制重复纹理的歧义定位 |

这里所谓“曝光优化”实际优化的是 **Iris**；相机 Exposure 在一次自动对焦任务中保持固定。

## 6. Pelco-D 云台

| 参数 | 当前值 |
|---|---:|
| 串口 | `9600 baud, 8N1` |
| Pelco-D 地址 | `1` |
| 协议速度范围 | `0 … 63` |
| 界面速度范围/默认值 | `1 … 63 / 20` |
| 角度编码 | `0 … 360° × 100` |
| 连续定位帧间隔 | `50 ms` |

支持上、下、左、右及对角方向移动、停止、绝对角度设置和位置查询。方向速度会在控制器内
再次夹紧到 `0 … 63`。固定地址不适用于地址不是 1 的云台，需要修改
`modules/serial/gimbalcontroller.cpp`。

## 7. 同步器串口协议

| 参数 | 当前值 |
|---|---:|
| 串口 | `115200 baud, 8N1` |
| 单命令 ACK 超时 | `800 ms` |
| CH1 前缀 | `WM` |
| CH2 前缀 | `WF` |

命令按串口队列逐条发送，以换行结束。波形编号 `0/1/2` 分别对应正弦、方波、
CMOS/PWM；说明书格式中的一位波形编号不补前导零。

| 参数 | 协议校验 | 界面范围/默认值 | 文本精度 |
|---|---:|---:|---:|
| waveform | `0 … 99` | `0 … 2 / 1` | 整数 |
| frequency | `> 0` | `0.000001 … 60,000,000 Hz / 100` | 6 位小数 |
| amplitude | `>= 0` | `0 … 20 Vpp / 5` | 3 位小数 |
| duty | `(0,100)` | `0.1 … 99.9% / 50` | 1 位小数 |

控制器参数校验比界面范围更宽；改变 UI 范围并不会自动改变设备协议能力。
实现入口：`modules/serial/synchronizercontroller.*`。

## 8. 实机验收清单

发布或面试演示前，逐项记录设备型号、固件和结果：

1. 两台相机均可按序列号独占打开，曝光和触发节点可写；
2. 连续采集 10 分钟，检查回调异常、存图队列溢出、帧号跳变和磁盘速度；
3. 示波器检查左右曝光时刻，分别量化软触发时差和外触发时差；
4. 两只镜头读取的范围、速度和当前位置合理，极限位置不会反复超时；
5. 自动对焦成功、取消和中途拔设备三条路径均能恢复状态；
6. 同步器每条命令均收到 ACK，开/关输出与真实通道一致；
7. 云台地址、方向、速度、绝对角度和反馈单位与实机一致；
8. 将在线保存的 L/R 图复制到离线数据结构，单独验证检测、匹配和重建。

截至 [VALIDATION](VALIDATION.md) 记录的日期，上述组合实机验收尚未完成，不能从“程序可编译”
推断为“硬件链已验证”。
