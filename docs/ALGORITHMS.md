# 算法与参数字典

本文只描述当前源码。每个算法都标明“主链生效”或“备用/未接入”，避免把实验函数误写成产品能力。

## 1. 主链总览

| 顺序 | 算法 | 输入 → 输出 | 状态 |
|---|---|---|---|
| 1 | 文件名配对与自然排序 | `L/R` 文件 → 双目帧对 | 生效 |
| 2 | ROI 裁剪 / CUDA 模板匹配 | 左 ROI + 右图 → 左右检测区域 | 生效 |
| 3 | 高斯 + Devernay 亚像素边缘 | 灰度 ROI → 亚像素边缘点 | 生效 |
| 4 | 边缘链化、滞后阈值、切链 | 边缘点 → 有序轮廓 | 生效 |
| 5 | 弧段方向分类与碎弧重连 | 轮廓 → CW/CCW 候选 | 生效 |
| 6 | 全周约束、椭圆拟合、同心配对 | 弧段 → 三类标志点 | 生效 |
| 7 | 对称 kNN 局部描述子 | 两组标志点 → 候选代价 | 生效 |
| 8 | Hungarian + dummy | 代价矩阵 → 一一匹配/未匹配 | 生效 |
| 9 | 去畸变 + 4×4 DLT/SVD | 左右像点 → 三维点/重投影误差 | 生效 |
| 10 | 时间 Hungarian | 上一成功帧 → 当前帧 ID | 生效 |
| 11 | 首见参考位移 | ID 三维轨迹 → `(dx,dy,dz)` | 生效 |
| 12 | 单主方向 PCA | 全部中心化位移 → RMS/方向 | 生效 |
| 13 | 熵/Brenner + 整数黄金分割 | 镜头地址与新帧 → 最佳 Iris/Focus | 在线生效 |

## 2. 文件配对

`OfflinePage` 扫描 `L/` 与 `R/` 的直接子文件，按完整文件名忽略大小写求交集，再自然排序。它不按时间戳、序号近似或 EXIF 配对。

参数：

| 参数 | 值 | 作用 |
|---|---:|---|
| 扩展名集合 | bmp/png/jpg/jpeg/tif/tiff | 限定可读图片 |
| 文件名比较 | 忽略大小写、其余完全相同 | 防止错误近似配对 |
| 缺失策略 | 跳过单边文件 | 保留其他有效帧 |

修改入口：`modules/ui/offlinepage.cpp` 的目录扫描和扩展名过滤。

## 3. ROI 与 GPU 模板匹配

左 ROI 必选。右 ROI 有两种来源：

- 用户已框选：直接裁剪；
- 未框选：把左 ROI 灰度图作为模板，在整张右图运行 OpenCV CUDA `TM_CCOEFF_NORMED`。

模板匹配返回相关响应的最大值位置。常量模板标准差接近 0 时没有判别信息，直接拒绝。API 还会屏蔽与主峰重叠的区域后取空间独立次峰。

| 调用场景 | 最佳分数门槛 | 主峰－次峰 | 说明 |
|---|---:|---:|---|
| 离线右 ROI | `> 0` 且有限 | 未使用 | 当前门槛很宽，重复纹理可能误定位 |
| 在线单侧 ROI 映射 | `>= 0.50` | `>= 0.02` | 自动对焦才使用双门槛 |

`TM_CCOEFF_NORMED` 的相关系数越接近 1，零均值模板和候选区域越相似。提高阈值降低误匹配、也会降低光照/视差变化下的召回。峰差越大，最佳候选相对独立次峰越明确。

修改入口：`modules/marker/templatematch.cu`；在线门槛在 `modules/workflow/onlineworkflow.cpp`。

## 4. CUDA 边缘前端

每个 ROI 使用固定调用参数：

| 参数 | 默认值 | 单位 | 增大时的主要影响 | 修改入口 |
|---|---:|---|---|---|
| `sigma` | 1.0 | px | 更强平滑、抑噪，但边缘定位变钝，小目标可能消失 | `offlineworkflow.cpp` |
| `highThreshold` | 15.0 | 梯度强度 | 强边缘种子更少、更保守 | 同上 |
| `lowThreshold` | 10.0 | 梯度强度 | 弱边缘续接更少，链更短；代码会自动交换错误的高低顺序 | 同上 |

内部顺序：

1. 根据 `sigma` 生成一维高斯核，先横向、再纵向卷积；
2. 中心差分求 `Gx/Gy` 与梯度模；
3. 沿梯度方向做局部极大值和 Devernay 亚像素偏移；
4. 在邻域内按梯度方向连接 `next/prev`；
5. 解决多个点争抢同一前驱/后继的冲突；
6. 双阈值滞后保留与强边缘相连的弱边缘；
7. 隔离无效点并修复链；
8. 把 GPU 链复制回 CPU，导出轮廓及闭合标记。

### 4.1 CUDA/导出编译期参数

| 名称 | 默认值 | 作用与调参影响 |
|---|---:|---|
| `kCudaBlockSideLength` | 16 | `16×16=256` 线程/块；调大增加单块资源压力，调小增加调度开销 |
| `kChainSearchRadiusPixels` | 2 px | 搜索 `5×5` 链点邻域；调大能跨更宽断口，也更容易误连 |
| `kEdgePointBorderPixels` | 2 px | 防止梯度/链化越界；必须覆盖搜索半径 |
| `kGradientComparisonEpsilonMultiplier` | 1000 | 实际容差为该值乘 `DBL_EPSILON`，稳定几乎相等的梯度比较 |
| `gaussianTailLog10Attenuation` | 3.0 | 高斯尾部截断到约 `10^-3`；核半径 `ceil(sigma*sqrt(2*3*ln(10)))` |
| `minExportedContourPoints` | 6 | 更大时更早过滤碎链，但会失去可重连短弧 |
| `maxExportedContourPoints` | 1499 | 限制异常长链；过小会删除大目标轮廓 |

修改入口：`modules/marker/findcircle.cu` 文件顶部统一参数区。

## 5. 弧段分类与重连

### 5.1 方向分类

对链上点 `P[i-w], P[i], P[i+w]` 计算归一化叉积。正负号表示局部转向；绝对值很小时记为中性。足够多且主符号占比足够高，才分类为 CW/CCW；其余是 UNKNOWN。

| 名称 | 默认值 | 作用与增大后的影响 |
|---|---:|---|
| `turnWindowPoints` | 3 点 | 更抗像素抖动，但会抹平短弧局部曲率 |
| `normalizedCrossDeadZone` | 0.01 | 忽略约 0.57° 内微转向；增大会产生更多 UNKNOWN |
| `minValidTurns` | 6 | 增大后短弧更难分类 |
| `minDominantSignRatio` | 0.70 | 增大后方向更纯、更保守 |
| `maxSignFlipRate` | 0.25 | 减小后更拒绝局部反转和噪声 |

### 5.2 碎弧重连

端点使用 PCA 拟合有向切线；候选必须同时满足端点距离与切线夹角。每轮只保留“尾端最佳出边”和“首端最佳入边”互相一致的候选，降低多对一误连。合并后重新判方向和闭合。

候选排序：

`cost = 0.60 * distance/12 + 0.40 * angle/35°`

| 名称 | 默认值 | 作用与调参影响 |
|---|---:|---|
| `tangentFitPoints` | 6 点 | 增大更抗噪但不够局部 |
| `maxEndpointDistancePixels` | 12 px | 增大提高断口召回，也提高误连和候选数 |
| `maxTangentAngleRadians` | 35° | 增大允许更急接缝，减小要求更光滑 |
| `distanceCostWeight` | 0.60 | 增大更偏好空间接近 |
| `tangentCostWeight` | 0.40 | 增大更偏好切线连续 |
| `minimumAttemptLimit` | 512 | 小规模数据的最少尝试预算 |
| `attemptsPerInitialArcPair` | 2 | 总上限 `max(512, 2*N²)`；增大提高最坏耗时 |

### 5.3 数值容差

这些值防止除零/退化，不是样图质量阈值：

| 名称 | 默认值 | 含义 |
|---|---:|---|
| `genericZeroEpsilon` | `1e-12` | 向量、叉积分母、协方差近零 |
| `coincidentPointDistancePixels` | `1e-6` px | 两点视为重合 |
| `signedAreaAbsoluteEpsilon` | `1e-6` px² | 有向面积绝对死区 |
| `signedAreaRelativeEpsilon` | `1e-6` | 相对包围盒面积死区 |
| `residualGradientSquaredEpsilon` | `1e-12` | Sampson 残差分母保护 |

修改入口：`modules/marker/findcircle_arc.cpp`。

## 6. 全周、椭圆与同心标志点

### 6.1 全周转角约束

拟合前先计算平滑有向切线的累计转角，要求接近 `+2π` 或 `-2π`，并限制相邻切线突然折返。

| 名称 | 默认值 | 作用 |
|---|---:|---|
| `tangentWindowPoints` | 3 点 | 切线平滑窗口 |
| `minValidTangents` | 12 | 有效切线最少数量 |
| `minValidTangentRatio` | 0.90 | 有效切线/原轮廓点最低比例 |
| `maxAdjacentTurnRadians` | 90° | 拒绝单步急折或乱序 |
| `maxTotalTurnErrorRadians` | 90° | 累计转角对整周的允许误差 |

增大窗口更抗噪；提高最少数/比例更保守；减小两项角度门槛要求轮廓更连续、更完整。

### 6.2 椭圆拟合和质量过滤

点集先做椭圆拟合，再计算几何/Sampson 型残差。自适应内点阈值：

`tau = clamp(median + 3 * 1.4826 * MAD, 1 px, 3 px)`

| 名称 | 默认值 | 作用与调参影响 |
|---|---:|---|
| `minPoints` | 20 | 增大减少短轮廓退化拟合 |
| `minSemiAxis` | 15 px | 最小直径约 30 px；增大过滤小目标 |
| `maxSemiAxis` | 250 px | 最大直径约 500 px；减小过滤大目标 |
| `maxAspectRatio` | 1.5 | 长/短半轴最大比；增大允许更扁的投影 |
| `residualThresholdFloor` | 1.0 px | 干净轮廓的内点阈值下限 |
| `residualThresholdCeiling` | 3.0 px | 劣质轮廓自适应放宽上限 |
| `residualMadMultiplier` | 3.0 | 增大提高内点召回 |
| `maxMedianResidual` | 1.5 px | 典型残差上限 |
| `maxP90Residual` | 3.0 px | 尾部残差上限 |
| `minInlierRatio` | 0.85 | 增大要求更多轮廓点服从椭圆 |
| `medianPercentile` | 0.50 | 中位数统计定义 |
| `p90ResidualPercentile` | 0.90 | P90 统计定义 |
| `madToGaussianSigmaScale` | 1.4826 | MAD 到高斯 sigma 的统计系数 |

### 6.3 同心双椭圆

两个已通过单椭圆过滤的候选只有在以下条件同时满足时才配对：

- 内外轮廓方向相反；
- 几何包含关系成立；
- 中心距离不超过 `max(2 px, 0.05 * 外圈短半轴)`；
- 长短轴比相对误差不超过 0.10；
- 每个候选只能参加一个最终配对。

合法候选按归一化中心距离与轴比误差等权消歧。融合中心权重约为 `pointCount / max(medianResidual, 0.10)`。

| 名称 | 默认值 | 作用 |
|---|---:|---|
| `minCenterDistanceThreshold` | 2.0 px | 小目标中心距离下限 |
| `centerDistanceToMinorAxis` | 0.05 | 大目标自适应中心门槛 |
| `maxAspectRatioRelativeError` | 0.10 | 内外投影形状一致性 |
| `residualWeightFloor` | 0.10 px | 防止近零残差权重爆炸 |
| `centerCostWeight` | 1.0 | 消歧中心项权重 |
| `aspectCostWeight` | 1.0 | 消歧轴比项权重 |

输出类型：

- `ClockwiseSingleEllipse`；
- `CounterClockwiseSingleEllipse`；
- `ConcentricEllipse`。

参与同心配对的内外单椭圆不会再重复输出。修改入口：`modules/marker/findcircle_fit.cpp`。

## 7. 图描述子与 Hungarian 匹配

空间和时间匹配复用同一个框架。

### 7.1 对称 kNN

每个点先找 `k` 个最近邻，再把两端任一方向出现的边合并成无向图，所以最终度数可能大于 `k`。

每个点提取两类旋转/尺度较稳健的局部描述：

1. 邻距除以该点邻距中值，形成尺度归一化序列；
2. 邻居极角排序后取循环角间隙，消除整体旋转角。

两个序列用编辑距离比较；少/多邻居使用缺失惩罚。

### 7.2 真实候选代价

`C(i,j) = C_type + 0.45*C_distance + 0.35*C_angle + 0.50*C_reprojection`

时间模式没有重投影项。空间模式对**每个**左右候选先去畸变、三角化，失败的候选直接赋 `forbiddenCost`。

重投影分量：

`C_reprojection = min((e_left + e_right) / 2 / 2px, 1)`

### 7.3 全部默认参数

| 参数 | 默认值 | 作用与增减影响 |
|---|---:|---|
| `neighborCount` | 6 | 增大使用更大邻域、提高计算量，也可能跨结构 |
| CW→CW | 0.05 | 同类普通点基础成本 |
| CCW→CCW | 0.05 | 同类普通点基础成本 |
| Concentric→Concentric | 0.00 | 最可信同心类型成本 |
| CW↔CCW | 0.80 | 相反单椭圆类型惩罚 |
| CW↔Concentric | 1.20 | 普通/同心混配惩罚 |
| CCW↔Concentric | 1.20 | 普通/同心混配惩罚 |
| `normalizedDistanceWeight` | 0.45 | 增大更信任局部距离比例 |
| `neighborhoodAngleWeight` | 0.35 | 增大更信任邻域角结构 |
| `reprojectionWeight` | 0.50 | 增大更信任双目几何 |
| `reprojectionScalePixels` | 2.0 px | 减小会更快把重投影误差推到 1 |
| `missingNeighborPenalty` | 0.75 | 增大更排斥度数不同的局部图 |
| `sourceUnmatchedCost` | 0.75 | 源点删除成本 |
| `targetUnmatchedCost` | 0.75 | 目标点插入成本 |
| `forbiddenCost` | `1e6` | 有限大数，阻止无效候选被选中 |

扩展矩阵尺寸是 `(n+m)×(n+m)`：

```text
[ 真实候选 C(i,j)       源点删除：只开放对角 ]
[ 目标点插入：只开放对角  dummy↔dummy：全 0  ]
```

一个真实候选通常只有比“删除源点 + 插入目标点”即 `0.75+0.75=1.50` 更有利时才会保留，但这是全局最优中的相对权衡，不是逐点硬阈值。

Hungarian 时间复杂度为 `O((n+m)^3)`。修改入口：`modules/marker/markermatcher.h/.cpp`。

## 8. 标定、去畸变与三维重建

### 8.1 标定输入

固定 key：

- `K1,D1`：左相机；
- `K2,D2`：右相机；
- `R,T`：左相机坐标到右相机坐标。

`K1/K2/R` 必须为 `3×3`，`T` 有 3 个元素，畸变向量非空，所有数有限。

投影矩阵：

`P_L = K1 [I | 0]`

`P_R = K2 [R | T]`

### 8.2 去畸变

左右点分别调用 OpenCV `undistortPoints`，并传入各自 `K` 作为输出投影矩阵，因此结果仍是理想像素坐标，而不是归一化坐标。当前没有执行 `stereoRectify`。

### 8.3 CPU 4×4 DLT + SVD

每个左右候选构造：

```text
uL * P_L(row3) - P_L(row1)
vL * P_L(row3) - P_L(row2)
uR * P_R(row3) - P_R(row1)
vR * P_R(row3) - P_R(row2)
```

对 `A X = 0` 做 full SVD，取最小奇异值对应的右奇异向量，并除以齐次 `W` 得到三维点。

当前硬门：

| 参数 | 默认值 | 作用 |
|---|---:|---|
| `kHomogeneousEpsilon` | `1e-12` | 拒绝 `|W|` 过小和重投影分母退化 |
| `kRelativeRankEpsilon` | `1e-12` | 用最大/第三奇异值检查有效秩 |
| 左右深度 | 必须 `> 0` | 拒绝相机后的点 |
| 有限性 | 全部有限 | 拒绝 NaN/Inf |

左右重投影误差会计算并参与匹配成本，但没有独立的“误差大于 X 就拒绝”硬阈值。也没有显式极线距离、最小视差、三角化夹角或最大深度门。

修改入口：`modules/marker/stereocalibration.cpp`、`stereotriangulation.cpp`。

## 9. 跨帧 ID 与位移

第一成功帧按点坐标分配新 ID。后续帧只把“上一成功帧左点”和“当前左点”用 `Temporal` 模式匹配：

- 使用类型、邻距、邻域角；
- 不使用右图、三维点、重投影或运动模型；
- 未匹配当前点按 `y/x` 排序分配新 ID；
- 失败帧跳过，下一帧接到最后成功帧。

因此遮挡后重现、大运动、图结构相似时可能换 ID 或串 ID。

位移不是再次三角化；空间匹配阶段已经保存三维点。对每个 ID：

`d(frame,id) = X(frame,id) - X(first_seen,id)`

模长仅用于界面统计：`sqrt(dx²+dy²+dz²)`。CSV 当前不单独导出模长。

## 10. 单主方向 PCA

算法：

1. 按 ID 收集三维位移轨迹；
2. 只保留至少 2 个观测的轨迹；
3. 每条轨迹分别减去自己的时间均值；
4. 把所有中心化样本累加成共享 `3×3` 协方差；
5. 除以实际观测总数 `N`，不是 `N-1`；
6. 对称特征分解；
7. 最大特征向量是主方向，最大特征值平方根是 RMS 振幅；
8. 把绝对值最大分量强制为正，稳定特征向量符号。

| 参数/定义 | 值 | 作用 |
|---|---:|---|
| 最少轨迹观测 | 2 | 单点不能描述变化 |
| 协方差分母 | 总有效观测数 `N` | 总体协方差定义 |
| `kDirectionEpsilon` | `1e-12` | 静止数据/无效方向门槛 |
| RMS | `sqrt(lambda_max)` | 主方向位移标准差 |
| 方差贡献率 | `lambda_max / sum(lambda)` | 单主方向解释比例 |

这不是逐标志点独立 PCA，也不是完整结构模态识别；它输出全部有效轨迹共同的单一主方向。

## 11. 在线自动对焦与光圈寻优

UI 中的“自动对焦与曝光”实际改变镜头 `Iris`，相机 `ExposureTime` 在一次搜索中保持固定。

### 11.1 ROI 规则

| 左 ROI | 右 ROI | 评价区域 |
|---|---|---|
| 无 | 无 | 左右各用整图 |
| 有 | 有 | 左右各用自己 ROI |
| 仅一侧有 | 另一侧无 | 在另一侧参考帧模板匹配；分数≥0.50且峰差≥0.02 |

参考帧按左、右顺序抓取，不是同步帧。

### 11.2 评价函数

熵用于粗 Iris：

`H = -Σ p(i) log2 p(i)`，256 个灰度 bin。内容/亮度分布越丰富通常熵越大，但它不等同于物理曝光误差。

Brenner 用于 Focus 和细 Iris：

`B = mean((I(y+2,x)-I(y,x))²)`

当前只计算竖直方向相隔两行的差，方向性纹理可能影响分数。

### 11.3 Focus 预测范围

```text
y_min = 45720245.6018 / (zoom - 995.5679) - 11458.8393 + 1.0024*zoom
y_max = 53145544.1085 / (zoom - 771.4964) - 12675.8711 + 1.1168*zoom
focusMin = y_min - 0.10*(y_max-y_min)
focusMax = y_max + 0.10*(y_max-y_min)
```

最后与镜头报告的机械范围求交。拟合式有奇点，必须依赖合法 Zoom/机械范围保护；它是当前镜头经验模型，不是通用光学公式。

### 11.4 四阶段顺序

每一侧独立完成，先左后右：

1. Focus、Iris 移到机械中点；
2. 粗 Iris：全机械范围，熵，整数精度 20；
3. 粗 Focus：预测有效范围，Brenner，整数精度 20；
4. 细 Iris：粗结果 `±10`，Brenner，整数精度 1；
5. 细 Focus：粗结果 `±10`，Brenner，整数精度 1；
6. 移到最终结果，再抓一张严格新帧并要求 Brenner `>0`。

整数黄金分割缓存已评价地址；同分取较小地址。精度为 1 且剩余区间不超过 8 时做穷举，减少整数取整漏最优。算法假设搜索区间近似单峰，每个地址只评价一帧。

### 11.5 生效参数

| 名称 | 默认值 | 作用与调参影响 |
|---|---:|---|
| `kCoarseAddressAccuracy` | 20 地址 | 增大更快但粗糙 |
| `kFineAddressAccuracy` | 1 地址 | 最终整数精度 |
| `kFineHalfWindow` | 10 地址 | 细搜半窗；增大更稳但采帧更多 |
| `kLensStabilizationMilliseconds` | 150 ms | 移动后等待；过短可能评价未稳定画面 |
| `kMeasurementFrameTimeoutMilliseconds` | 1200 ms | 严格新帧超时 |
| `kMinimumTemplateMatchScore` | 0.50 | 单侧 ROI 映射的绝对分数 |
| `kMinimumTemplateMatchPeakMargin` | 0.02 | 最佳/独立次峰歧义门 |
| 精确穷举区间 | 8 地址 | 黄金分割末段穷举 |
| Focus 范围余量 | 10% | 预测上下界向外扩展 |

失败或取消会恢复左右 Focus/Iris 与相机参数；成功保留两侧各自最优 Focus/Iris。修改入口：`modules/workflow/onlineworkflow.cpp`、`modules/autofocus/afcore.cpp`。

## 12. 已实现但未接入主链的算法

这些函数可以在实验中调用，但当前离线/在线工作流不会使用，不能当作当前结果来源。

| 算法/函数 | 计算内容 | 内部固定参数 |
|---|---|---|
| `computeSMLSharpness` | 相邻二阶差分的改进拉普拉斯和 | 无外部参数 |
| `computeLaplacianVarianceSharpness` | 3×3 Laplacian 的方差 | kernel=3 |
| `computeLaplacianEnergySharpness` | 3×3 Laplacian 平方均值 | kernel=3 |
| `computeGradientMean` | Sobel 梯度幅值均值 | Sobel kernel=3 |
| `computeGradientVariance` | Sobel 梯度幅值方差 | Sobel kernel=3 |
| `computeTenenbaumSharpness` | Sobel 梯度统计 | Sobel kernel=3 |
| `computeTenengradSharpness` | `Gx²+Gy²` 均值 | Sobel kernel=3 |
| `computeGrayVarianceSharpness` | 灰度方差 | 无外部参数 |
| `computeFFTHighFreqEnergySharpness` | DFT 能量去掉中心低频圆 | 低频半径=`0.1*min(cx,cy)` |
| `computeWeightedHistScore` | 灰度直方图乘高斯权重 | `mu=128`,`sigma=60` |
| `fibonacci_search_integer` | 整数 Fibonacci 区间搜索 | 当前工作流未调用 |
| `findcircleROI` | Laplacian/自适应阈值/形态学找圆并包 ROI | blur 5×5、Laplacian 3、block 31、C=-5、close 5×5、面积 50..50000、圆度≥0.7、半径 5..100 px、padding 20% |
| `dynamicfixROI` | 按 Focus 比例缩放固定 4024×3036 坐标中的 ROI | 图像尺寸硬编码 4024×3036 |
| `clippingROI` | 从文件裁 ROI 并写盘 | 当前工作流使用内存图，不调用 |

备用算法保留是为了比较清晰度指标和早期实验，不应在 README 主流程中展开。若确认不再需要，应先补等价测试再删除。

## 13. 复杂度与优先调参顺序

| 阶段 | 主要复杂度/成本 |
|---|---|
| CUDA 高斯/梯度/链化 | 近似 `O(像素数)`，但当前每帧重复分配和释放 GPU 内存 |
| 弧段重连 | 候选与尝试上限最坏接近 `O(N²)` |
| 每对点 DLT | 左右候选笛卡尔积，每个候选一次 4×4 SVD |
| Hungarian | `O((n+m)^3)` |
| PCA | 对有效观测线性累积 + 固定 3×3 特征分解 |
| 自动对焦 | 地址评价次数 × 镜头稳定等待 × 新帧等待 |

推荐调参顺序：

1. 固定相机、光照、标定与 ROI；
2. 先调 `sigma/thH/thL` 让边缘稳定；
3. 再调弧段方向/重连；
4. 再调椭圆和同心几何过滤；
5. 用真值对应点调图匹配权重；
6. 最后增加重投影/极线/视差硬门；
7. 每次只改一组参数，保存检测数、误匹配数、重投影误差和耗时。

当前默认值来自现有样图和历史实现，没有形成公开真值集上的系统标定。所有精度表述都应以新的定量实验为准。
