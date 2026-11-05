#ifndef MARKERMATCHER_H
#define MARKERMATCHER_H

#include "findcircle.h"
#include "reconstruct.h"

#include <array>
#include <string>
#include <vector>

// 两张图的含义由模式决定：
// - Temporal：同一相机在两个时刻拍摄，不使用运动模型，也不计算重投影误差；
// - SpatialStereo：同一时刻的左右相机图，先按标定筛选候选点对，
//   再用双目三角化及左右平均重投影误差辅助匹配。
enum class MarkerMatchMode {
    Temporal = 0,
    SpatialStereo = 1
};

struct MarkerMatchPoint
{
    double x = 0.0;
    double y = 0.0;
    EllipseMarkerType type = EllipseMarkerType::ClockwiseSingleEllipse;
};

// 三分类中心点代价是对称 3x3 矩阵，只暴露上三角的六个独立值。
// 即使类别相同也读取独立的对角项，调用者可以分别调整三类点的可信度。
struct MarkerTypeCostParameters
{
    double clockwiseToClockwise = 0.05;
    double counterClockwiseToCounterClockwise = 0.05;
    double concentricToConcentric = 0.00;
    double clockwiseToCounterClockwise = 0.80;
    double clockwiseToConcentric = 1.20;
    double counterClockwiseToConcentric = 1.20;

    double cost(EllipseMarkerType first, EllipseMarkerType second) const;
};

struct MarkerMatchParameters
{
    // 每个点先找 k 个最近邻，再把单向 kNN 边并成无向边。
    int neighborCount = 6;

    MarkerTypeCostParameters typeCosts;
    double normalizedDistanceWeight = 0.45;
    double neighborhoodAngleWeight = 0.35;
    double reprojectionWeight = 0.50;

    // 重投影分量 = min(左右平均重投影误差 / scale, 1)。
    double reprojectionScalePixels = 2.0;

    // 两个邻域度数不同时，编辑距离用该值惩罚多出或缺失的邻居。
    double missingNeighborPenalty = 0.75;

    // 一个真实匹配 C(i,j) 只有比“源点删除 + 目标点插入”更便宜时，
    // 才会被 Hungarian 保留。默认阈值因此是 0.75 + 0.75 = 1.50。
    double sourceUnmatchedCost = 0.75;
    double targetUnmatchedCost = 0.75;

    // 用有限大数表示虚拟矩阵中的禁配位置，避免 Hungarian 接触 Inf/NaN。
    double forbiddenCost = 1.0e6;

    bool enableTypeCosts = true;
    bool enableNormalizedDistance = true;
    bool enableNeighborhoodAngle = true;
    bool enableReprojectionCost = true;
    bool enableMissingNeighborPenalty = true;

    // 空间匹配的 Sampson 距离上限（开方后的像素值），设为 0 可关闭。
    double maxEpipolarErrorPixels = 3.0;
};

struct StereoMatchContext
{
    StereoCameraParameters cameraParameters;
    std::array<double, 12> projectionLeft{};
    std::array<double, 12> projectionRight{};
};

bool validateMarkerMatchParameters(const MarkerMatchParameters& parameters, std::string* errorMessage = nullptr);

struct MarkerPairCost
{
    double type = 0.0;
    double normalizedNeighborDistance = 0.0;
    double neighborhoodAngle = 0.0;
    double reprojection = 0.0;
    double total = 0.0;
};

struct MarkerMatchPair
{
    int sourceIndex = -1;
    int targetIndex = -1;
    MarkerPairCost cost;

    // 只有 SpatialStereo 模式的有效匹配具有三维重建结果。
    bool hasReconstruction = false;
    DltReconstructionPoint reconstruction;
};

struct MarkerMatchResult
{
    bool ok = false;
    std::string message;
    std::vector<MarkerMatchPair> pairs;
    std::vector<int> unmatchedSourceIndices;
    std::vector<int> unmatchedTargetIndices;
};

// 完整流程：
// 1. 构造对称 kNN；
// 2. 为每个点提取尺度归一化邻距序列和旋转不变的邻域夹角间隔；
// 3. 空间模式先用极线筛点，仅对通过的候选计算匹配代价和三角化；
// 4. 构造带删除/插入虚拟点的 (n+m)x(n+m) 矩阵；
// 5. 只执行一次 O((n+m)^3) Hungarian 全局分配。
MarkerMatchResult matchMarkerPoints(
    const std::vector<MarkerMatchPoint>& sourcePoints,
    const std::vector<MarkerMatchPoint>& targetPoints,
    MarkerMatchMode mode,
    const MarkerMatchParameters& parameters = MarkerMatchParameters(),
    const StereoMatchContext* stereoContext = nullptr);

#endif // MARKERMATCHER_H
