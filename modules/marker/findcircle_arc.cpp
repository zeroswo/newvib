#include "findcircle_internal.h"

// 本文件负责“轮廓成为可拟合候选”之前的全部 CPU 处理。
// 完整流程：
//   1. 逐条轮廓统计局部转向，分类为 CLOCKWISE/COUNTER_CLOCKWISE/UNKNOWN；
//   2. 根据端点距离和有向切线，互选最优候选并重连碎弧；
//   3. 每次合并后重新判方向，并复验首尾能否闭合；
//   4. 重连结束仍为 UNKNOWN 的轮廓在这里删除，不再进入全周和椭圆拟合；
//   5. 把保留轮廓重新压平为连续数组，交给 findcircle_fit.cpp。

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <opencv2/opencv.hpp>
#include <opencv2/imgproc/imgproc.hpp>

namespace findcircle_internal {
namespace {

// ============================================================================
// 弧段分类、重连和闭合参数。修改后应结合三色分类图与重连日志复测。
// ============================================================================

// ---- C. 弧段转向初筛参数 ---------------------------------------------------
struct ArcClassificationConfig {
    // 计算局部叉积时，中心点向前、向后各跨越的链点数。
    // 调大更抗像素抖动，但会抹平短弧的局部曲率；有效范围：>=1。
    int turnWindowPoints;

    // 归一化叉积绝对值不超过本值时记为“中性转角”。
    // 归一化叉积等价于转角正弦；0.01 约忽略 0.57° 内的微小转向。
    // 调大将产生更多 UNKNOWN，调小会把噪声也计入正负序列；范围：[0,1)。
    double normalizedCrossDeadZone;

    // 给弧段判定顺/逆方向所需的最少非中性转角数。
    // 不足时保持 UNKNOWN，但仍允许与同组弧段继续聚合；有效范围：>=1。
    int minValidTurns;

    // 主符号数量/有效转角数量的最低比例。
    // 调大使顺/逆弧更纯、更保守；调小提高召回但会接纳波动弧；范围：[0.5,1]。
    double minDominantSignRatio;

    // 相邻有效转角符号的最大变号率；闭环还统计末项到首项。
    // 调小要求转向更一致，调大允许更多局部反转；范围：[0,1]。
    double maxSignFlipRate;
};

constexpr ArcClassificationConfig kArcClassificationConfig = {
    3,     // turnWindowPoints
    0.01,  // normalizedCrossDeadZone
    6,     // minValidTurns
    0.70,  // minDominantSignRatio
    0.25   // maxSignFlipRate
};
static_assert(
    kArcClassificationConfig.turnWindowPoints >= 1 &&
        kArcClassificationConfig.normalizedCrossDeadZone >= 0.0 &&
        kArcClassificationConfig.normalizedCrossDeadZone < 1.0 &&
        kArcClassificationConfig.minValidTurns >= 1 &&
        kArcClassificationConfig.minDominantSignRatio >= 0.5 &&
        kArcClassificationConfig.minDominantSignRatio <= 1.0 &&
        kArcClassificationConfig.maxSignFlipRate >= 0.0 &&
        kArcClassificationConfig.maxSignFlipRate <= 1.0,
    "Arc classification parameters are outside their valid ranges.");

// ---- D. 弧段重连与闭合参数 -------------------------------------------------
struct ArcReconnectConfig {
    // 每个端点用于 PCA 有向切线拟合的点数。
    // 调大更抗噪但切线不够局部；调小响应局部变化更快但更易抖动；>=2。
    int tangentFitPoints;

    // 第一段尾点到第二段首点的最大距离，单位为像素。
    // 同一阈值也用于单弧首尾自闭合。调大提高断口召回，同时增加候选量和
    // 误连风险；调小更严格。必须 >0。
    double maxEndpointDistancePixels;

    // 两段有向局部切线允许的最大夹角，单位为弧度；当前等于 35°。
    // 同一阈值也用于首尾自闭合。调大允许更急的接缝，调小要求更光滑。
    // 有效范围：(0,pi]。
    double maxTangentAngleRadians;

    // 候选排序中归一化端点距离的权重。权重越大越偏好距离近的候选。
    // 与 tangentCostWeight 只看相对比例；两者应非负且不能同时为 0。
    double distanceCostWeight;

    // 候选排序中归一化切线夹角的权重。权重越大越偏好切线连续的候选。
    double tangentCostWeight;

    // 重连尝试次数的固定下限。调大可避免小规模轮廓过早触顶，但会提高
    // 异常数据的最坏耗时；必须 >0。
    std::size_t minimumAttemptLimit;

    // 尝试上限相对“初始弧段数平方”的倍率。
    // 当前上限=max(512, 2*N^2)。调小可能提前停止，调大增加最坏耗时。
    std::size_t attemptsPerInitialArcPair;
};

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegreesToRadians = kPi / 180.0;
constexpr double kRadiansToDegrees = 180.0 / kPi;

constexpr ArcReconnectConfig kArcReconnectConfig = {
    6,                              // tangentFitPoints
    12.0,                           // maxEndpointDistancePixels
    35.0 * kDegreesToRadians,       // maxTangentAngleRadians
    0.60,                           // distanceCostWeight
    0.40,                           // tangentCostWeight
    512,                            // minimumAttemptLimit
    2                               // attemptsPerInitialArcPair
};
static_assert(
    kArcReconnectConfig.tangentFitPoints >= 2 &&
        kArcReconnectConfig.maxEndpointDistancePixels > 0.0 &&
        kArcReconnectConfig.maxTangentAngleRadians > 0.0 &&
        kArcReconnectConfig.maxTangentAngleRadians <= kPi &&
        kArcReconnectConfig.distanceCostWeight >= 0.0 &&
        kArcReconnectConfig.tangentCostWeight >= 0.0 &&
        kArcReconnectConfig.distanceCostWeight +
                kArcReconnectConfig.tangentCostWeight >
            0.0 &&
        kArcReconnectConfig.minimumAttemptLimit > 0 &&
        kArcReconnectConfig.attemptsPerInitialArcPair > 0,
    "Arc reconnect parameters are outside their valid ranges.");


// ---- H. 内部数值容差 -------------------------------------------------------
// 这些值用于避免除零、退化向量和近零面积导致的数值不稳定，不是业务目标
// 尺寸或质量阈值。通常不应随样图标定而修改。
struct NumericalToleranceConfig {
    // 向量长度、叉积分母和切线协方差的近零判定。
    double genericZeroEpsilon;

    // 两轮廓点视为同一点的最大距离，单位为像素。
    double coincidentPointDistancePixels;

    // 双倍有向面积的绝对死区下限，单位约为 px^2。
    double signedAreaAbsoluteEpsilon;

    // 双倍有向面积相对包围盒面积的死区比例。
    double signedAreaRelativeEpsilon;

    // Sampson 残差梯度平方和中的防除零项。
    double residualGradientSquaredEpsilon;
};

constexpr NumericalToleranceConfig kNumericalTolerance = {
    1e-12,  // genericZeroEpsilon
    1e-6,   // coincidentPointDistancePixels
    1e-6,   // signedAreaAbsoluteEpsilon
    1e-6,   // signedAreaRelativeEpsilon
    1e-12   // residualGradientSquaredEpsilon
};
static_assert(
    kNumericalTolerance.genericZeroEpsilon > 0.0 &&
        kNumericalTolerance.coincidentPointDistancePixels >= 0.0 &&
        kNumericalTolerance.signedAreaAbsoluteEpsilon >= 0.0 &&
        kNumericalTolerance.signedAreaRelativeEpsilon >= 0.0 &&
        kNumericalTolerance.residualGradientSquaredEpsilon > 0.0,
    "Numerical tolerances must be non-negative.");


const char* arcDirectionName(ArcDirection direction)
{
    switch (direction) {
    case ArcDirection::Clockwise:
        return "CLOCKWISE";
    case ArcDirection::CounterClockwise:
        return "COUNTERCLOCKWISE";
    default:
        return "UNKNOWN";
    }
}

const char* boundaryPolarityName(BoundaryPolarity polarity)
{
    switch (polarity) {
    case BoundaryPolarity::BrightInsideDarkOutside:
        return "BRIGHT_INSIDE_DARK_OUTSIDE";
    case BoundaryPolarity::DarkInsideBrightOutside:
        return "DARK_INSIDE_BRIGHT_OUTSIDE";
    default:
        return "UNKNOWN";
    }
}


struct ArcTurnStats {
    int positiveCount = 0;
    int negativeCount = 0;
    int neutralCount = 0;
    int signFlipCount = 0;
    int validCount = 0;
    double dominantSignRatio = 0.0;
    double signFlipRate = 0.0;
    ArcDirection statisticalDirection = ArcDirection::Unknown;
};

struct ArcContour {
    int groupId = -1;
    int order = -1;
    std::vector<int> sourceContourIds;
    std::vector<cv::Point2d> points;
    bool closed = false;
    double signedArea2 = 0.0;
    ArcDirection areaDirection = ArcDirection::Unknown;
    ArcDirection direction = ArcDirection::Unknown;
    BoundaryPolarity polarity = BoundaryPolarity::Unknown;
    ArcTurnStats turnStats;
    cv::Point2d head;
    cv::Point2d tail;
    cv::Point2d headTangent;
    cv::Point2d tailTangent;
};

struct ArcJoinCandidate {
    int from = -1;
    int to = -1;
    double endpointDistance = 0.0;
    double tangentAngle = 0.0;
    double cost = 0.0;
};

double cross2d(const cv::Point2d& first, const cv::Point2d& second)
{
    return first.x * second.y - first.y * second.x;
}

double vectorNorm(const cv::Point2d& value)
{
    return std::sqrt(value.x * value.x + value.y * value.y);
}

cv::Point2d normalizedVector(const cv::Point2d& value)
{
    const double length = vectorNorm(value);
    if (length <= kNumericalTolerance.genericZeroEpsilon ||
        !std::isfinite(length)) {
        return cv::Point2d(0.0, 0.0);
    }
    return value * (1.0 / length);
}

double clampUnit(double value)
{
    return std::max(-1.0, std::min(1.0, value));
}

bool pointsCoincide(const cv::Point2d& first, const cv::Point2d& second)
{
    return vectorNorm(first - second) <=
           kNumericalTolerance.coincidentPointDistancePixels;
}

ArcTurnStats calculateArcTurnStats(const std::vector<cv::Point2d>& points,
                                   bool closed)
{
    ArcTurnStats stats;
    const int pointCount = static_cast<int>(points.size());
    if (pointCount < 3) {
        return stats;
    }

    const int maxWindow = std::max(1, (pointCount - 1) / 2);
    const int window = std::min(kArcClassificationConfig.turnWindowPoints,
                                maxWindow);
    if (!closed && pointCount <= 2 * window) {
        return stats;
    }

    int previousSign = 0;
    int firstSign = 0;
    const int sampleCount = closed ? pointCount : pointCount - 2 * window;
    for (int sample = 0; sample < sampleCount; ++sample) {
        const int center = closed ? sample : sample + window;
        const int previous = closed
                                 ? (center - window + pointCount) % pointCount
                                 : center - window;
        const int next = closed
                             ? (center + window) % pointCount
                             : center + window;
        const cv::Point2d firstVector = points[center] - points[previous];
        const cv::Point2d secondVector = points[next] - points[center];
        const double denominator = vectorNorm(firstVector) *
                                   vectorNorm(secondVector);
        if (denominator <= kNumericalTolerance.genericZeroEpsilon ||
            !std::isfinite(denominator)) {
            ++stats.neutralCount;
            continue;
        }

        const double normalizedCross =
            cross2d(firstVector, secondVector) / denominator;
        if (!std::isfinite(normalizedCross) ||
            std::abs(normalizedCross) <=
                kArcClassificationConfig.normalizedCrossDeadZone) {
            ++stats.neutralCount;
            continue;
        }

        const int sign = normalizedCross > 0.0 ? 1 : -1;
        if (firstSign == 0) {
            firstSign = sign;
        }
        if (sign > 0) {
            ++stats.positiveCount;
        } else {
            ++stats.negativeCount;
        }
        if (previousSign != 0 && sign != previousSign) {
            ++stats.signFlipCount;
        }
        previousSign = sign;
        ++stats.validCount;
    }

    // 闭环的符号序列是周期序列，末项到首项也必须计入一次变号判断。
    if (closed && stats.validCount > 1 &&
        previousSign != firstSign) {
        ++stats.signFlipCount;
    }

    if (stats.validCount > 0) {
        stats.dominantSignRatio =
            static_cast<double>(std::max(stats.positiveCount,
                                         stats.negativeCount)) /
            static_cast<double>(stats.validCount);
    }
    if (stats.validCount > 1) {
        const int transitionCount =
            closed ? stats.validCount : stats.validCount - 1;
        stats.signFlipRate =
            static_cast<double>(stats.signFlipCount) /
            static_cast<double>(transitionCount);
    }

    if (stats.validCount >= kArcClassificationConfig.minValidTurns &&
        stats.dominantSignRatio >=
            kArcClassificationConfig.minDominantSignRatio &&
        stats.signFlipRate <= kArcClassificationConfig.maxSignFlipRate) {
        stats.statisticalDirection =
            stats.positiveCount >= stats.negativeCount
                ? ArcDirection::Clockwise
                : ArcDirection::CounterClockwise;
    }
    return stats;
}

double calculateSignedArea2(const std::vector<cv::Point2d>& points)
{
    if (points.size() < 3) {
        return 0.0;
    }

    double area2 = 0.0;
    for (size_t index = 0; index < points.size(); ++index) {
        const cv::Point2d& current = points[index];
        const cv::Point2d& next = points[(index + 1) % points.size()];
        area2 += current.x * next.y - next.x * current.y;
    }
    return area2;
}

double signedAreaEpsilon(const std::vector<cv::Point2d>& points)
{
    if (points.empty()) {
        return kNumericalTolerance.signedAreaAbsoluteEpsilon;
    }

    double minX = points.front().x;
    double maxX = points.front().x;
    double minY = points.front().y;
    double maxY = points.front().y;
    for (const cv::Point2d& point : points) {
        minX = std::min(minX, point.x);
        maxX = std::max(maxX, point.x);
        minY = std::min(minY, point.y);
        maxY = std::max(maxY, point.y);
    }
    const double boundsArea = std::max(0.0, (maxX - minX) * (maxY - minY));
    return std::max(
        kNumericalTolerance.signedAreaAbsoluteEpsilon,
        boundsArea * kNumericalTolerance.signedAreaRelativeEpsilon);
}

cv::Point2d fittedOrderedTangent(const std::vector<cv::Point2d>& points,
                                 int begin,
                                 int count)
{
    if (count < 2 || begin < 0 ||
        begin + count > static_cast<int>(points.size())) {
        return cv::Point2d(0.0, 0.0);
    }

    cv::Point2d mean(0.0, 0.0);
    for (int index = begin; index < begin + count; ++index) {
        mean += points[index];
    }
    mean *= 1.0 / static_cast<double>(count);

    double covarianceXX = 0.0;
    double covarianceXY = 0.0;
    double covarianceYY = 0.0;
    for (int index = begin; index < begin + count; ++index) {
        const cv::Point2d centered = points[index] - mean;
        covarianceXX += centered.x * centered.x;
        covarianceXY += centered.x * centered.y;
        covarianceYY += centered.y * centered.y;
    }

    const cv::Point2d orderedChord =
        points[begin + count - 1] - points[begin];
    cv::Point2d tangent;
    if (covarianceXX + covarianceYY <=
        kNumericalTolerance.genericZeroEpsilon) {
        tangent = normalizedVector(orderedChord);
    } else {
        const double angle =
            0.5 * std::atan2(2.0 * covarianceXY,
                             covarianceXX - covarianceYY);
        tangent = cv::Point2d(std::cos(angle), std::sin(angle));
        if (tangent.dot(orderedChord) < 0.0) {
            tangent *= -1.0;
        }
        tangent = normalizedVector(tangent);
    }
    return tangent;
}

void updateArcDescriptor(ArcContour& arc)
{
    arc.turnStats = calculateArcTurnStats(arc.points, arc.closed);
    arc.signedArea2 = arc.closed ? calculateSignedArea2(arc.points) : 0.0;
    arc.areaDirection = ArcDirection::Unknown;
    arc.direction = arc.turnStats.statisticalDirection;
    arc.polarity = BoundaryPolarity::Unknown;

    if (arc.closed) {
        const double epsilon = signedAreaEpsilon(arc.points);
        if (arc.signedArea2 > epsilon) {
            arc.areaDirection = ArcDirection::Clockwise;
            arc.polarity = BoundaryPolarity::BrightInsideDarkOutside;
        } else if (arc.signedArea2 < -epsilon) {
            arc.areaDirection = ArcDirection::CounterClockwise;
            arc.polarity = BoundaryPolarity::DarkInsideBrightOutside;
        }

        // 面积负责闭环极性，叉积统计负责所有轮廓统一的初筛分类。
        // 两种独立方向证据不完整或冲突时，不让该闭环进入顺/逆弧配对。
        if (arc.areaDirection == ArcDirection::Unknown ||
            arc.direction != arc.areaDirection) {
            arc.direction = ArcDirection::Unknown;
        }
    }

    if (arc.points.empty()) {
        arc.head = cv::Point2d();
        arc.tail = cv::Point2d();
        arc.headTangent = cv::Point2d();
        arc.tailTangent = cv::Point2d();
        return;
    }

    arc.head = arc.points.front();
    arc.tail = arc.points.back();
    const int tangentPointCount = std::min(
        kArcReconnectConfig.tangentFitPoints,
        static_cast<int>(arc.points.size()));
    arc.headTangent = fittedOrderedTangent(arc.points, 0,
                                           tangentPointCount);
    arc.tailTangent = fittedOrderedTangent(
        arc.points,
        static_cast<int>(arc.points.size()) - tangentPointCount,
        tangentPointCount);
}

bool turnSequencePasses(const ArcTurnStats& stats)
{
    // 极短弧暂时保留为 UNKNOWN，使其仍可与相邻同向弧段继续聚合。
    if (stats.validCount < kArcClassificationConfig.minValidTurns) {
        return true;
    }
    return stats.dominantSignRatio >=
               kArcClassificationConfig.minDominantSignRatio &&
           stats.signFlipRate <=
               kArcClassificationConfig.maxSignFlipRate &&
           stats.statisticalDirection != ArcDirection::Unknown;
}

std::vector<ArcContour> buildArcContours(const double* xpos,
                                         const double* ypos,
                                         const int* curveLimits,
                                         const bool* curveClosed,
                                         int contourCount,
                                         bool verboseLogs)
{
    std::ostream& detailLog = detailLogStream(verboseLogs);
    std::vector<ArcContour> arcs;
    arcs.reserve(std::max(0, contourCount));
    for (int contour = 0; contour < contourCount; ++contour) {
        ArcContour arc;
        arc.groupId = contour;
        arc.order = contour;
        arc.sourceContourIds.push_back(contour);
        arc.closed = curveClosed != nullptr && curveClosed[contour];

        const int begin = curveLimits[contour];
        const int end = curveLimits[contour + 1];
        arc.points.reserve(std::max(0, end - begin));
        for (int pointIndex = begin; pointIndex < end; ++pointIndex) {
            if (std::isfinite(xpos[pointIndex]) &&
                std::isfinite(ypos[pointIndex])) {
                arc.points.emplace_back(xpos[pointIndex], ypos[pointIndex]);
            }
        }

        // CUDA 闭环导出会在末尾再次写入首点；CPU 度量前只保留唯一点。
        if (arc.closed && arc.points.size() > 1 &&
            pointsCoincide(arc.points.front(), arc.points.back())) {
            arc.points.pop_back();
        }
        updateArcDescriptor(arc);

        detailLog << "[arc_class] contour=" << contour
                  << " points=" << arc.points.size()
                  << " topology=" << (arc.closed ? "CLOSED" : "OPEN")
                  << " signedArea2=" << arc.signedArea2
                  << " positiveTurns=" << arc.turnStats.positiveCount
                  << " negativeTurns=" << arc.turnStats.negativeCount
                  << " neutralTurns=" << arc.turnStats.neutralCount
                  << " dominantRatio=" << arc.turnStats.dominantSignRatio
                  << " signFlipRate=" << arc.turnStats.signFlipRate
                  << " areaDirection="
                  << arcDirectionName(arc.areaDirection)
                  << " direction=" << arcDirectionName(arc.direction)
                  << " polarity=" << boundaryPolarityName(arc.polarity)
                  << std::endl;
        arcs.push_back(std::move(arc));
    }
    return arcs;
}

cv::Scalar arcDebugColor(ArcDirection direction)
{
    switch (direction) {
    case ArcDirection::Clockwise:
        return cv::Scalar(0, 255, 0);
    case ArcDirection::CounterClockwise:
        return cv::Scalar(255, 0, 0);
    default:
        return cv::Scalar(0, 0, 255);
    }
}

void saveArcClassificationDebug(const std::vector<ArcContour>& arcs,
                                int imageWidth,
                                int imageHeight)
{
    if (imageWidth <= 0 || imageHeight <= 0) {
        return;
    }

    static int debugFrameId = 0;
    const int frameId = debugFrameId++;
    const bool horizontalLegend = imageWidth >= 260;
    const int legendHeight = horizontalLegend ? 28 : 62;
    cv::Mat debugImage(imageHeight + legendHeight, imageWidth, CV_8UC3,
                       cv::Scalar(0, 0, 0));
    for (const ArcContour& arc : arcs) {
        if (arc.points.size() < 2) {
            continue;
        }
        std::vector<cv::Point> integerPoints;
        integerPoints.reserve(arc.points.size());
        for (const cv::Point2d& point : arc.points) {
            integerPoints.emplace_back(cvRound(point.x),
                                       cvRound(point.y) + legendHeight);
        }
        cv::polylines(debugImage, integerPoints, arc.closed,
                      arcDebugColor(arc.direction), 1, cv::LINE_AA);
    }

    const double fontScale = imageWidth >= 600 ? 0.45 : 0.35;
    if (horizontalLegend) {
        cv::putText(debugImage, "CW", cv::Point(8, 19),
                    cv::FONT_HERSHEY_SIMPLEX, fontScale,
                    arcDebugColor(ArcDirection::Clockwise), 1, cv::LINE_AA);
        cv::putText(debugImage, "CCW", cv::Point(72, 19),
                    cv::FONT_HERSHEY_SIMPLEX, fontScale,
                    arcDebugColor(ArcDirection::CounterClockwise), 1,
                    cv::LINE_AA);
        cv::putText(debugImage, "UNKNOWN", cv::Point(145, 19),
                    cv::FONT_HERSHEY_SIMPLEX, fontScale,
                    arcDebugColor(ArcDirection::Unknown), 1, cv::LINE_AA);
    } else {
        cv::putText(debugImage, "CW", cv::Point(8, 17),
                    cv::FONT_HERSHEY_SIMPLEX, fontScale,
                    arcDebugColor(ArcDirection::Clockwise), 1, cv::LINE_AA);
        cv::putText(debugImage, "CCW", cv::Point(8, 36),
                    cv::FONT_HERSHEY_SIMPLEX, fontScale,
                    arcDebugColor(ArcDirection::CounterClockwise), 1,
                    cv::LINE_AA);
        cv::putText(debugImage, "UNKNOWN", cv::Point(8, 55),
                    cv::FONT_HERSHEY_SIMPLEX, fontScale,
                    arcDebugColor(ArcDirection::Unknown), 1, cv::LINE_AA);
    }

    char filename[256];
    sprintf(filename,
            "debug_arc_classification/arc_classification_%05d.png",
            frameId);
    const bool saved = cv::imwrite(filename, debugImage);
    std::cout << "[arc_class] debugImage=" << filename
              << " result=" << (saved ? "SAVED" : "SAVE_FAILED")
              << std::endl;
}

bool mayAppendSecondArcToFirst(ArcDirection first, ArcDirection second)
{
    // 候选有方向：first.tail -> second.head。只有最初已判为顺/逆弧，
    // 或由它吸收 UNKNOWN 后仍通过方向复验的合并弧，才可以继续发起匹配。
    // UNKNOWN 可以被 known 吸收，但不能作为起点生成 UNKNOWN->* 候选。
    return first != ArcDirection::Unknown &&
           (second == ArcDirection::Unknown || first == second);
}

double tangentAngleBetween(const cv::Point2d& first,
                           const cv::Point2d& second)
{
    const cv::Point2d normalizedFirst = normalizedVector(first);
    const cv::Point2d normalizedSecond = normalizedVector(second);
    if (vectorNorm(normalizedFirst) <=
            kNumericalTolerance.genericZeroEpsilon ||
        vectorNorm(normalizedSecond) <=
            kNumericalTolerance.genericZeroEpsilon) {
        return std::numeric_limits<double>::infinity();
    }
    return std::acos(clampUnit(normalizedFirst.dot(normalizedSecond)));
}

std::uint64_t directedGroupPairKey(int fromGroupId, int toGroupId)
{
    return (static_cast<std::uint64_t>(
                static_cast<std::uint32_t>(fromGroupId)) << 32) |
           static_cast<std::uint32_t>(toGroupId);
}

std::uint64_t spatialCellKey(int cellX, int cellY)
{
    return (static_cast<std::uint64_t>(
                static_cast<std::uint32_t>(cellX)) << 32) |
           static_cast<std::uint32_t>(cellY);
}

int spatialCoordinate(double coordinate, double cellSize)
{
    return static_cast<int>(std::floor(coordinate / cellSize));
}

std::vector<ArcJoinCandidate> buildArcJoinCandidates(
    const std::vector<ArcContour>& arcs,
    const std::unordered_set<std::uint64_t>& bannedPairs)
{
    std::unordered_map<std::uint64_t, std::vector<int>> headGrid;
    for (int index = 0; index < static_cast<int>(arcs.size()); ++index) {
        const ArcContour& arc = arcs[index];
        if (arc.closed || arc.points.size() < 2) {
            continue;
        }
        const int cellX = spatialCoordinate(
            arc.head.x, kArcReconnectConfig.maxEndpointDistancePixels);
        const int cellY = spatialCoordinate(
            arc.head.y, kArcReconnectConfig.maxEndpointDistancePixels);
        headGrid[spatialCellKey(cellX, cellY)].push_back(index);
    }

    std::vector<ArcJoinCandidate> candidates;
    for (int from = 0; from < static_cast<int>(arcs.size()); ++from) {
        const ArcContour& first = arcs[from];
        if (first.closed || first.points.size() < 2) {
            continue;
        }
        const int tailCellX = spatialCoordinate(
            first.tail.x, kArcReconnectConfig.maxEndpointDistancePixels);
        const int tailCellY = spatialCoordinate(
            first.tail.y, kArcReconnectConfig.maxEndpointDistancePixels);

        for (int offsetY = -1; offsetY <= 1; ++offsetY) {
            for (int offsetX = -1; offsetX <= 1; ++offsetX) {
                const auto cell = headGrid.find(spatialCellKey(
                    tailCellX + offsetX, tailCellY + offsetY));
                if (cell == headGrid.end()) {
                    continue;
                }
                for (int to : cell->second) {
                    if (from == to) {
                        continue;
                    }
                    const ArcContour& second = arcs[to];
                    if (!mayAppendSecondArcToFirst(first.direction,
                                                  second.direction) ||
                        bannedPairs.count(directedGroupPairKey(
                            first.groupId, second.groupId)) != 0) {
                        continue;
                    }

                    const double distance =
                        vectorNorm(second.head - first.tail);
                    if (!std::isfinite(distance) ||
                        distance >
                            kArcReconnectConfig.maxEndpointDistancePixels) {
                        continue;
                    }
                    const double tangentAngle = tangentAngleBetween(
                        first.tailTangent, second.headTangent);
                    if (!std::isfinite(tangentAngle) ||
                        tangentAngle >
                            kArcReconnectConfig.maxTangentAngleRadians) {
                        continue;
                    }

                    ArcJoinCandidate candidate;
                    candidate.from = from;
                    candidate.to = to;
                    candidate.endpointDistance = distance;
                    candidate.tangentAngle = tangentAngle;
                    candidate.cost =
                        kArcReconnectConfig.distanceCostWeight *
                            distance /
                            kArcReconnectConfig.maxEndpointDistancePixels +
                        kArcReconnectConfig.tangentCostWeight *
                            tangentAngle /
                            kArcReconnectConfig.maxTangentAngleRadians;
                    candidates.push_back(candidate);
                }
            }
        }
    }

    std::sort(candidates.begin(), candidates.end(),
              [](const ArcJoinCandidate& first,
                 const ArcJoinCandidate& second) {
                  if (first.cost != second.cost) {
                      return first.cost < second.cost;
                  }
                  if (first.from != second.from) {
                      return first.from < second.from;
                  }
                  return first.to < second.to;
              });
    return candidates;
}

ArcContour concatenateArcs(const ArcContour& first,
                           const ArcContour& second,
                           int newGroupId)
{
    ArcContour merged;
    merged.groupId = newGroupId;
    merged.order = std::min(first.order, second.order);
    merged.sourceContourIds = first.sourceContourIds;
    merged.sourceContourIds.insert(merged.sourceContourIds.end(),
                                   second.sourceContourIds.begin(),
                                   second.sourceContourIds.end());
    merged.points = first.points;
    const bool duplicatedJoinPoint =
        !merged.points.empty() && !second.points.empty() &&
        pointsCoincide(merged.points.back(), second.points.front());
    merged.points.insert(
        merged.points.end(),
        second.points.begin() + (duplicatedJoinPoint ? 1 : 0),
        second.points.end());
    merged.closed = false;
    updateArcDescriptor(merged);
    return merged;
}

bool mergedArcPasses(const ArcContour& first,
                     const ArcContour& second,
                     const ArcContour& merged)
{
    if (!turnSequencePasses(merged.turnStats)) {
        return false;
    }

    ArcDirection requiredDirection = ArcDirection::Unknown;
    if (first.direction != ArcDirection::Unknown) {
        requiredDirection = first.direction;
    }
    if (second.direction != ArcDirection::Unknown) {
        if (requiredDirection != ArcDirection::Unknown &&
            requiredDirection != second.direction) {
            return false;
        }
        requiredDirection = second.direction;
    }
    return requiredDirection == ArcDirection::Unknown ||
           merged.direction == requiredDirection;
}

bool tryMarkArcClosed(ArcContour& arc, std::ostream& detailLog)
{
    if (arc.closed || arc.points.size() < 3) {
        return false;
    }
    const double distance = vectorNorm(arc.head - arc.tail);
    const double tangentAngle =
        tangentAngleBetween(arc.tailTangent, arc.headTangent);
    if (!std::isfinite(distance) || !std::isfinite(tangentAngle) ||
        distance > kArcReconnectConfig.maxEndpointDistancePixels ||
        tangentAngle > kArcReconnectConfig.maxTangentAngleRadians) {
        return false;
    }

    const ArcDirection previousDirection = arc.direction;
    ArcContour closedCandidate = arc;
    closedCandidate.closed = true;
    updateArcDescriptor(closedCandidate);
    if (closedCandidate.direction == ArcDirection::Unknown ||
        closedCandidate.areaDirection != closedCandidate.direction ||
        !turnSequencePasses(closedCandidate.turnStats) ||
        (previousDirection != ArcDirection::Unknown &&
         previousDirection != closedCandidate.direction) ||
        (closedCandidate.turnStats.statisticalDirection !=
             ArcDirection::Unknown &&
         closedCandidate.turnStats.statisticalDirection !=
             closedCandidate.direction)) {
        return false;
    }

    arc = std::move(closedCandidate);
    detailLog << "[arc_reconnect] group=" << arc.groupId
              << " action=CLOSE"
              << " endpointDistance=" << distance
              << " tangentAngleDeg="
              << tangentAngle * kRadiansToDegrees
              << " direction=" << arcDirectionName(arc.direction)
              << " polarity=" << boundaryPolarityName(arc.polarity)
              << std::endl;
    return true;
}

void reconnectArcContours(std::vector<ArcContour>& arcs,
                          const FindCircleRunOptions& options)
{
    const auto reconnectStart = FindCircleClock::now();
    std::ostream& detailLog = detailLogStream(options.verboseLogs);
    for (ArcContour& arc : arcs) {
        tryMarkArcClosed(arc, detailLog);
    }

    std::unordered_set<std::uint64_t> bannedPairs;
    int nextGroupId = 0;
    for (const ArcContour& arc : arcs) {
        nextGroupId = std::max(nextGroupId, arc.groupId + 1);
    }

    const size_t initialCount = arcs.size();
    const size_t maxAttempts = std::max<size_t>(
        kArcReconnectConfig.minimumAttemptLimit,
        initialCount * std::max<size_t>(initialCount, 1) *
            kArcReconnectConfig.attemptsPerInitialArcPair);
    size_t attempts = 0;
    size_t acceptedMerges = 0;
    size_t rejectedMerges = 0;
    size_t generatedCandidateCount = 0;
    double candidateBuildMs = 0.0;
    double mergeValidationMs = 0.0;

    while (arcs.size() > 1 && attempts < maxAttempts) {
        const auto candidateBuildStart = FindCircleClock::now();
        const std::vector<ArcJoinCandidate> candidates =
            buildArcJoinCandidates(arcs, bannedPairs);
        candidateBuildMs += elapsedMilliseconds(
            candidateBuildStart, FindCircleClock::now());
        generatedCandidateCount += candidates.size();
        if (candidates.empty()) {
            break;
        }

        std::vector<int> bestOutgoing(arcs.size(), -1);
        std::vector<int> bestIncoming(arcs.size(), -1);
        for (int candidateIndex = 0;
             candidateIndex < static_cast<int>(candidates.size());
             ++candidateIndex) {
            const ArcJoinCandidate& candidate = candidates[candidateIndex];
            if (bestOutgoing[candidate.from] < 0) {
                bestOutgoing[candidate.from] = candidateIndex;
            }
            if (bestIncoming[candidate.to] < 0) {
                bestIncoming[candidate.to] = candidateIndex;
            }
        }

        int selectedCandidateIndex = -1;
        for (int candidateIndex = 0;
             candidateIndex < static_cast<int>(candidates.size());
             ++candidateIndex) {
            const ArcJoinCandidate& candidate = candidates[candidateIndex];
            if (bestOutgoing[candidate.from] == candidateIndex &&
                bestIncoming[candidate.to] == candidateIndex) {
                selectedCandidateIndex = candidateIndex;
                break;
            }
        }
        if (selectedCandidateIndex < 0) {
            detailLog << "[arc_reconnect] result=STOP"
                      << " reason=NO_MUTUAL_BEST"
                      << " remainingArcs=" << arcs.size() << std::endl;
            break;
        }

        ++attempts;
        const ArcJoinCandidate candidate =
            candidates[selectedCandidateIndex];
        const ArcContour& first = arcs[candidate.from];
        const ArcContour& second = arcs[candidate.to];
        const auto mergeValidationStart = FindCircleClock::now();
        ArcContour merged =
            concatenateArcs(first, second, nextGroupId);

        if (!mergedArcPasses(first, second, merged)) {
            mergeValidationMs += elapsedMilliseconds(
                mergeValidationStart, FindCircleClock::now());
            bannedPairs.insert(directedGroupPairKey(first.groupId,
                                                    second.groupId));
            ++rejectedMerges;
            detailLog << "[arc_reconnect] fromGroup=" << first.groupId
                      << " toGroup=" << second.groupId
                      << " fromDirection="
                      << arcDirectionName(first.direction)
                      << " toDirection="
                      << arcDirectionName(second.direction)
                      << " endpointDistance=" << candidate.endpointDistance
                      << " tangentAngleDeg="
                      << candidate.tangentAngle * kRadiansToDegrees
                      << " dominantRatio="
                      << merged.turnStats.dominantSignRatio
                      << " signFlipRate=" << merged.turnStats.signFlipRate
                      << " mergedDirection="
                      << arcDirectionName(merged.direction)
                      << " result=REJECT reason=TURN_SEQUENCE"
                      << std::endl;
            continue;
        }

        ++nextGroupId;
        tryMarkArcClosed(merged, detailLog);
        mergeValidationMs += elapsedMilliseconds(
            mergeValidationStart, FindCircleClock::now());
        detailLog << "[arc_reconnect] fromGroup=" << first.groupId
                  << " toGroup=" << second.groupId
                  << " newGroup=" << merged.groupId
                  << " fromDirection="
                  << arcDirectionName(first.direction)
                  << " toDirection="
                  << arcDirectionName(second.direction)
                  << " endpointDistance=" << candidate.endpointDistance
                  << " tangentAngleDeg="
                  << candidate.tangentAngle * kRadiansToDegrees
                  << " points=" << merged.points.size()
                  << " dominantRatio="
                  << merged.turnStats.dominantSignRatio
                  << " signFlipRate=" << merged.turnStats.signFlipRate
                  << " direction=" << arcDirectionName(merged.direction)
                  << " topology=" << (merged.closed ? "CLOSED" : "OPEN")
                  << " result=ACCEPT" << std::endl;

        const int lowerIndex = std::min(candidate.from, candidate.to);
        const int higherIndex = std::max(candidate.from, candidate.to);
        arcs[lowerIndex] = std::move(merged);
        arcs.erase(arcs.begin() + higherIndex);
        ++acceptedMerges;
    }

    std::sort(arcs.begin(), arcs.end(),
              [](const ArcContour& first, const ArcContour& second) {
                  return first.order < second.order;
              });
    std::cout << "[arc_reconnect_timing]"
              << " mode=" << options.timingMode
              << " initial=" << initialCount
              << " final=" << arcs.size()
              << " accepted=" << acceptedMerges
              << " rejected=" << rejectedMerges
              << " attempts=" << attempts
              << " generatedCandidates=" << generatedCandidateCount
              << " candidateBuildMs=" << candidateBuildMs
              << " mergeValidationMs=" << mergeValidationMs
              << " totalMs="
              << elapsedMilliseconds(reconnectStart, FindCircleClock::now())
              << (attempts >= maxAttempts ? " limitReached=1" :
                                            " limitReached=0")
              << std::endl;
}

void flattenArcContours(const std::vector<ArcContour>& arcs,
                        double* xpos,
                        double* ypos,
                        int* curveLimits,
                        bool* curveClosed,
                        int& pointCount,
                        int& contourCount,
                        std::vector<ArcDirection>& directions)
{
    int writeIndex = 0;
    curveLimits[0] = 0;
    directions.clear();
    directions.reserve(arcs.size());
    for (int contour = 0; contour < static_cast<int>(arcs.size());
         ++contour) {
        const ArcContour& arc = arcs[contour];
        for (const cv::Point2d& point : arc.points) {
            xpos[writeIndex] = point.x;
            ypos[writeIndex] = point.y;
            ++writeIndex;
        }
        curveLimits[contour + 1] = writeIndex;
        curveClosed[contour] = arc.closed;
        directions.push_back(arc.direction);
    }
    pointCount = writeIndex;
    contourCount = static_cast<int>(arcs.size());
}


} // namespace

ArcProcessingStats processArcContours(double* xpos,
                                      double* ypos,
                                      int* curveLimits,
                                      bool* curveClosed,
                                      int& pointCount,
                                      int& contourCount,
                                      int imageWidth,
                                      int imageHeight,
                                      std::vector<ArcDirection>& directions,
                                      const FindCircleRunOptions& options)
{
    ArcProcessingStats result;
    std::ostream& detailLog = detailLogStream(options.verboseLogs);

    // 阶段 1：把 CUDA 导出的平面数组还原为便于分类和拼接的 ArcContour。
    // curveClosed 是 CUDA 链拓扑给出的原始闭合状态；后续自闭合/重连会更新它。
    const auto buildStart = FindCircleClock::now();
    detailLog << "numbers of contours: " << contourCount << std::endl;
    int initiallyClosedCount = 0;
    for (int contour = 0; contour < contourCount; ++contour) {
        if (curveClosed[contour]) {
            ++initiallyClosedCount;
        }
    }
    detailLog << "[curve_closure] summary total=" << contourCount
              << " closed=" << initiallyClosedCount
              << " open=" << (contourCount - initiallyClosedCount)
              << std::endl;
    std::vector<ArcContour> arcs = buildArcContours(
        xpos, ypos, curveLimits, curveClosed, contourCount,
        options.verboseLogs);
    result.buildMs = elapsedMilliseconds(buildStart, FindCircleClock::now());

    // 阶段 2：开发模式保存“初筛后、重连前”的三色图，用于区分分类和重连问题。
    const auto debugStart = FindCircleClock::now();
    if (options.saveDebugImages) {
        saveArcClassificationDebug(arcs, imageWidth, imageHeight);
    }
    result.debugMs = elapsedMilliseconds(debugStart, FindCircleClock::now());

    // 阶段 3：仅有方向的前段能发起连接；后段可暂时 UNKNOWN，合并后整体复判。
    const auto reconnectStart = FindCircleClock::now();
    reconnectArcContours(arcs, options);
    result.reconnectMs = elapsedMilliseconds(reconnectStart,
                                             FindCircleClock::now());

    // 阶段 4：这是 UNKNOWN 的唯一正常出口。重连已无法让它获得稳定方向，
    // 继续拟合会把“不确定轮廓”伪装成可靠标志点，所以必须在压平前删除。
    const int beforeFilterCount = static_cast<int>(arcs.size());
    arcs.erase(std::remove_if(arcs.begin(), arcs.end(),
                              [](const ArcContour& arc) {
                                  return arc.direction == ArcDirection::Unknown;
                              }),
               arcs.end());
    result.filteredUnknownCount =
        beforeFilterCount - static_cast<int>(arcs.size());
    detailLog << "[arc_filter] before=" << beforeFilterCount
              << " filteredUnknown=" << result.filteredUnknownCount
              << " remaining=" << arcs.size() << std::endl;

    // 阶段 5：重建平面数组。此后的轮廓下标、闭合状态和方向必须严格一一对应。
    const auto flattenStart = FindCircleClock::now();
    flattenArcContours(arcs, xpos, ypos, curveLimits, curveClosed,
                       pointCount, contourCount, directions);
    int clockwiseCount = 0;
    int counterClockwiseCount = 0;
    int defensiveUnknownCount = 0;
    int finallyClosedCount = 0;
    for (int contour = 0; contour < contourCount; ++contour) {
        if (curveClosed[contour]) {
            ++finallyClosedCount;
        }
        switch (directions[contour]) {
        case ArcDirection::Clockwise:
            ++clockwiseCount;
            break;
        case ArcDirection::CounterClockwise:
            ++counterClockwiseCount;
            break;
        default:
            ++defensiveUnknownCount;
            break;
        }
    }
    detailLog << "[arc_class] finalContours=" << contourCount
              << " closed=" << finallyClosedCount
              << " clockwise=" << clockwiseCount
              << " counterClockwise=" << counterClockwiseCount
              << " unknown=" << defensiveUnknownCount
              << " filteredUnknown=" << result.filteredUnknownCount
              << std::endl;
    result.flattenMs = elapsedMilliseconds(flattenStart,
                                           FindCircleClock::now());
    return result;
}

} // namespace findcircle_internal
