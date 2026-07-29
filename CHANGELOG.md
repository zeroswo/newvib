# 变更记录

只记录会影响构建、运行、算法理解或面试演示的变更。更细的实现以源码为准。

## 2026-07-30：恢复原 Qt Creator 构建方式

- 按用户要求恢复 `newvib_backup_5` 的根/模块 CMake 构建逻辑；
- 删除备份中不存在的 `CMakePresets.json`、`vcpkg.json` 和两个构建辅助脚本；
- Qt Creator 再次使用已有 `Desktop Qt 5.15.2 MSVC2019 64bit` Kit，并自动生成
  `build` 与 `.qtcreator`；
- 调整 `.gitignore`，确保原 camera target 必编译的 `cam.cpp`、`GXBitmap.cpp` 等文件
  能被 Git 收录；
- 用 Qt Kit 同款 CMake 3.30.5、Ninja、MSVC x64 完成原 CMake 的全量配置、50 步构建、
  链接和 3 秒无硬件离屏启动；
- 同步重写 README、SETUP、架构、硬件和验证文档，不再把 Preset/manifest 当作项目入口。

本次修改前已完成 `newvib_backup_6`：120 个文件的集合与 SHA-256 全部一致。

## 2026-07-29：Git 准备与文档收口

- 确认技术基线为 Qt **5.15.2**，未迁移 Qt 6；
- 完成 `newvib_backup_5`，125 个文件的相对路径集合与 SHA-256 全部一致；
- 初始化 Git 文件规则，排除 build、Qt Creator 用户配置、日志、PDB 和现场大图；
- 删除未被构建的旧 `mainwindow.ui`、marker 目录内手工备份源码和重复/失效说明；
- 将文档收口为 README、架构、算法参数、硬件、安装和验证专题。

本次构建和测试证据见 [docs/VALIDATION.md](docs/VALIDATION.md)。

## 2026-07-24：时空匹配与位移报告

- 引入对称 kNN 局部描述子和 Hungarian 全局匹配；
- 左右匹配候选加入 DLT/SVD 三角化与重投影代价；
- 增加跨帧 ID 继承、相对首见位置的三维位移、CSV 和单主方向 PCA RMS 振幅。

## 2026-07-23：标志点检测拆分

- 将 CUDA 边缘前端、弧段分类/重连、椭圆拟合和同心筛选拆分为独立实现文件；
- 固化当前离线参数 `sigma=1`、`high=15`、`low=10`；
- 增加 GPU 模板定位。

## 2026-07-22：双目标定与 CPU 重建

- 加入 `K1/D1/K2/D2/R/T` 标定读取和有限值/尺寸校验；
- 使用 `undistortPoints(..., P=K)` 得到理想像素；
- 使用 CPU 4×4 DLT、完整 SVD、正深度和重投影结果完成三角化。

## 2026-07-19：自动对焦

- 加入参考 ROI、熵/Brenner 评分、Zoom 到 Focus 范围预测和整数黄金分割搜索；
- 接入双相机、双镜头的 Iris/Focus 四阶段寻优与取消恢复。

## 2026-07-18：在线设备工作流

- 接入 Galaxy 相机、CP2112 镜头、Pelco-D 云台和双通道同步器；
- 加入左右相机配置、软/外触发、预览和异步 BMP 存图。

## 2026-07-08：应用页面

- 建立 Qt Widgets 主窗口；
- 增加离线测量、在线采集和开发者测试三个页面。
