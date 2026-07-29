#include "findcircle_internal.h"

// 本文件负责已知方向轮廓的几何验收和公开 marker 输出。
// 完整流程：
//   1. 防御性拒绝 UNKNOWN；
//   2. 检查累计转角是否覆盖约一整周且方向一致；
//   3. 最小二乘拟合椭圆并用残差、MAD 和内点比例过滤；
//   4. 在相反方向候选中寻找合法内外圈并做互斥同心配对；
//   5. 输出三种 marker 类型，同时携带支撑轮廓最终闭合状态。

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdio>
#include <limits>
#include <vector>

#include <Eigen/Dense>
#include <opencv2/opencv.hpp>
#include <opencv2/imgproc/imgproc.hpp>

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegreesToRadians = kPi / 180.0;
constexpr double kRadiansToDegrees = 180.0 / kPi;

// ============================================================================
// 全周、椭圆质量和同心配对参数。三组过滤按本文件顶部流程依次生效。
// ============================================================================

// ---- E. 拼接后全周转角过滤参数 ---------------------------------------------
struct FullTurnConstraintConfig {
    // 估计内部轮廓点有向切线时，向前、向后最多跨越的点数。
    // 内部点使用 P[i+w]-P[i-w]，闭环使用周期索引；开放弧首末点改用
    // 最近有效线段，避免窗口弦把端点切线移向弧内并系统性少算覆盖角。
    // 调大更抗像素级抖动，但会削弱内部局部性；有效范围：>=1。
    int tangentWindowPoints;

    // 计算全周转角所需的最少有效切线数。
    // 调大可拒绝由少量有效点造成的不可靠绕数，调小允许更短轮廓；>=3。
    int minValidTangents;

    // 有效切线数/原始轮廓点数的最低比例。
    // 调大可更严格地拒绝重复点和退化段，调小会容忍更多无效局部；范围：(0,1]。
    double minValidTangentRatio;

    // 相邻平滑切线允许的最大单步转角，单位为弧度；当前为 90°。
    // 它用于拒绝折返或严重乱序，不是全周覆盖容差；范围：(0,pi]。
    double maxAdjacentTurnRadians;

    // 累计转角相对目标 +2pi/-2pi 的最大误差，单位为弧度；当前为 90°。
    // 调小要求轮廓更接近完整一周，调大允许更大的首尾缺口；范围：(0,pi)。
    double maxTotalTurnErrorRadians;
};

constexpr FullTurnConstraintConfig kFullTurnConstraint = {
    3,                              // tangentWindowPoints
    12,                             // minValidTangents
    0.90,                           // minValidTangentRatio
    90.0 * kDegreesToRadians,       // maxAdjacentTurnRadians
    90.0 * kDegreesToRadians        // maxTotalTurnErrorRadians
};
static_assert(
    kFullTurnConstraint.tangentWindowPoints >= 1 &&
        kFullTurnConstraint.minValidTangents >= 3 &&
        kFullTurnConstraint.minValidTangentRatio > 0.0 &&
        kFullTurnConstraint.minValidTangentRatio <= 1.0 &&
        kFullTurnConstraint.maxAdjacentTurnRadians > 0.0 &&
        kFullTurnConstraint.maxAdjacentTurnRadians <= kPi &&
        kFullTurnConstraint.maxTotalTurnErrorRadians > 0.0 &&
        kFullTurnConstraint.maxTotalTurnErrorRadians < kPi,
    "Full-turn constraint parameters are outside their valid ranges.");

// ---- F. 单椭圆拟合与质量过滤参数 -------------------------------------------
struct FitEllipseFilterConfig {
    // 最小拟合点数。调大可排除不稳定短轮廓，调小会增加退化拟合；>=5。
    int minPoints;

    // 允许的最小短半轴，单位为像素。当前对应最小直径约 30 px。
    // 调大过滤小目标，调小允许更小目标；必须 >0。
    double minSemiAxis;

    // 允许的最大长半轴，单位为像素。当前对应最大直径约 500 px。
    // 调小过滤大目标，调大允许更大目标；必须 > minSemiAxis。
    double maxSemiAxis;

    // 最大长短半轴比 major/minor。1 表示圆；调大允许更扁的椭圆，
    // 调小更接近圆形；有效范围：>=1。
    double maxAspectRatio;

    // MAD 自适应内点阈值下限，单位为像素。
    // 调大可容忍更多轮廓偏差，调小对清晰轮廓更严格；必须 >=0。
    double residualThresholdFloor;

    // MAD 自适应内点阈值上限，单位为像素。
    // 调大允许劣质轮廓自行放宽阈值，调小更保守；应 >= floor。
    double residualThresholdCeiling;

    // 自适应阈值 median + multiplier*robustSigma 中的尺度倍数。
    // 调大提高内点召回，调小收紧内点；必须 >=0。
    double residualMadMultiplier;

    // 残差中位数允许上限，单位为像素。调小提高典型拟合质量要求。
    double maxMedianResidual;

    // 残差 P90 允许上限，单位为像素。调小会更强地拒绝局部坏点。
    double maxP90Residual;

    // 内点数/轮廓点数的最低比例。调大更严格；范围：[0,1]。
    double minInlierRatio;

    // 中位数使用的分位点。0.50 是统计定义，一般不应修改。
    double medianPercentile;

    // 尾部残差使用的分位点。当前 0.90 与 maxP90Residual 和日志 P90 对应；
    // 若修改，需同时重命名指标和日志，避免语义误导。
    double p90ResidualPercentile;

    // MAD 转高斯标准差的常用系数 1.4826，属于统计定义而非业务阈值。
    double madToGaussianSigmaScale;
};

constexpr FitEllipseFilterConfig kFitEllipseFilter = {
    20,      // minPoints
    15.0,    // minSemiAxis
    250.0,   // maxSemiAxis
    1.5,     // maxAspectRatio
    1.0,     // residualThresholdFloor
    3.0,     // residualThresholdCeiling
    3.0,     // residualMadMultiplier
    1.5,     // maxMedianResidual
    3.0,     // maxP90Residual
    0.85,    // minInlierRatio
    0.50,    // medianPercentile
    0.90,    // p90ResidualPercentile
    1.4826   // madToGaussianSigmaScale
};
static_assert(
    kFitEllipseFilter.minPoints >= 5 &&
        kFitEllipseFilter.minSemiAxis > 0.0 &&
        kFitEllipseFilter.maxSemiAxis >
            kFitEllipseFilter.minSemiAxis &&
        kFitEllipseFilter.maxAspectRatio >= 1.0 &&
        kFitEllipseFilter.residualThresholdFloor >= 0.0 &&
        kFitEllipseFilter.residualThresholdCeiling >=
            kFitEllipseFilter.residualThresholdFloor &&
        kFitEllipseFilter.residualMadMultiplier >= 0.0 &&
        kFitEllipseFilter.maxMedianResidual >= 0.0 &&
        kFitEllipseFilter.maxP90Residual >= 0.0 &&
        kFitEllipseFilter.minInlierRatio >= 0.0 &&
        kFitEllipseFilter.minInlierRatio <= 1.0 &&
        kFitEllipseFilter.medianPercentile >= 0.0 &&
        kFitEllipseFilter.medianPercentile <= 1.0 &&
        kFitEllipseFilter.p90ResidualPercentile >= 0.0 &&
        kFitEllipseFilter.p90ResidualPercentile <= 1.0 &&
        kFitEllipseFilter.madToGaussianSigmaScale > 0.0,
    "Ellipse filter parameters are outside their valid ranges.");

// ---- G. 同心椭圆配对与中心融合参数 -----------------------------------------
struct ConcentricPairConfig {
    // 小目标仍允许的最小圆心距离，单位为像素。
    // 调大提高同心配对召回，但可能把相邻非同心椭圆配在一起；可以为 0，
    // 但不能与 centerDistanceToMinorAxis 同时为 0，否则归一化代价会除零。
    double minCenterDistanceThreshold;

    // 自适应圆心距离相对外圈短半轴的比例。
    // 最终阈值=max(固定下限, 外圈短半轴×本比例)；调大对大目标更宽松。
    double centerDistanceToMinorAxis;

    // 内外椭圆长短轴比允许的最大相对误差。调大允许形状差异更大；
    // 调小要求投影形状更一致。它还用作消歧代价分母，范围：(0,1]。
    double maxAspectRatioRelativeError;

    // 融合圆心权重 pointCount/max(medianResidual,floor) 的残差下限，像素。
    // 调小会放大近零残差候选的权重，调大使点数作用更突出；必须 >0。
    double residualWeightFloor;

    // 多个合法配对消歧时，归一化圆心距离项的权重。
    // 与 aspectCostWeight 只看相对比例；两者应非负且不能同时为 0。
    double centerCostWeight;

    // 多个合法配对消歧时，归一化轴比误差项的权重。
    double aspectCostWeight;
};

constexpr ConcentricPairConfig kConcentricPairConfig = {
    2.0,   // minCenterDistanceThreshold
    0.05,  // centerDistanceToMinorAxis
    0.10,  // maxAspectRatioRelativeError
    0.10,  // residualWeightFloor
    1.0,   // centerCostWeight；保持原中心项等权
    1.0    // aspectCostWeight；保持原轴比项等权
};
static_assert(
    kConcentricPairConfig.minCenterDistanceThreshold >= 0.0 &&
        kConcentricPairConfig.centerDistanceToMinorAxis >= 0.0 &&
        kConcentricPairConfig.minCenterDistanceThreshold +
                kConcentricPairConfig.centerDistanceToMinorAxis >
            0.0 &&
        kConcentricPairConfig.maxAspectRatioRelativeError > 0.0 &&
        kConcentricPairConfig.maxAspectRatioRelativeError <= 1.0 &&
        kConcentricPairConfig.residualWeightFloor > 0.0 &&
        kConcentricPairConfig.centerCostWeight >= 0.0 &&
        kConcentricPairConfig.aspectCostWeight >= 0.0 &&
        kConcentricPairConfig.centerCostWeight +
                kConcentricPairConfig.aspectCostWeight >
            0.0,
    "Concentric pair parameters are outside their valid ranges.");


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


const char* arcDirectionNameForLog(ArcDirection direction)
{
    switch (direction) {
    case ArcDirection::Clockwise:
        return "CLOCKWISE";
    case ArcDirection::CounterClockwise:
        return "COUNTER_CLOCKWISE";
    default:
        return "UNKNOWN";
    }
}

struct FullTurnStats {
    int originalPointCount = 0;
    int uniquePointCount = 0;
    int validTangentCount = 0;
    int validAngleCount = 0;
    double validTangentRatio = 0.0;
    double totalTurnRadians = 0.0;
    double targetTurnRadians = 0.0;
    double errorRadians = std::numeric_limits<double>::infinity();
    double maxAdjacentTurnRadians = 0.0;
    ArcDirection measuredDirection = ArcDirection::Unknown;
    bool enoughValidTangents = false;
    bool adjacentTurnsValid = false;
    bool finiteResult = false;
    bool passes = false;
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

FullTurnStats calculateFullTurnStats(const double* xpos,
                                     const double* ypos,
                                     int begin,
                                     int end,
                                     bool closed,
                                     ArcDirection expectedDirection)
{
    FullTurnStats stats;
    stats.originalPointCount = std::max(0, end - begin);
    if (xpos == nullptr || ypos == nullptr || begin < 0 || end <= begin) {
        return stats;
    }

    // 连续重复点不提供切线信息；闭环末尾若再次保存首点，也只保留一个。
    std::vector<cv::Point2d> points;
    points.reserve(stats.originalPointCount);
    for (int pointIndex = begin; pointIndex < end; ++pointIndex) {
        const cv::Point2d point(xpos[pointIndex], ypos[pointIndex]);
        if (points.empty() || !pointsCoincide(points.back(), point)) {
            points.push_back(point);
        }
    }
    if (closed && points.size() > 1 &&
        pointsCoincide(points.front(), points.back())) {
        points.pop_back();
    }
    stats.uniquePointCount = static_cast<int>(points.size());
    if (stats.uniquePointCount < 3 || stats.originalPointCount <= 0) {
        return stats;
    }

    const int maxWindow = std::max(1, (stats.uniquePointCount - 1) / 2);
    const int window = std::min(
        kFullTurnConstraint.tangentWindowPoints, maxWindow);
    std::vector<cv::Point2d> validTangents;
    validTangents.reserve(points.size());
    for (int pointIndex = 0;
         pointIndex < stats.uniquePointCount;
         ++pointIndex) {
        cv::Point2d tangent;
        if (!closed && pointIndex == 0) {
            tangent = normalizedVector(points[1] - points[0]);
        } else if (!closed &&
                   pointIndex == stats.uniquePointCount - 1) {
            tangent = normalizedVector(
                points[stats.uniquePointCount - 1] -
                points[stats.uniquePointCount - 2]);
        } else {
            const int previous = closed
                                     ? (pointIndex - window +
                                        stats.uniquePointCount) %
                                           stats.uniquePointCount
                                     : std::max(0, pointIndex - window);
            const int next = closed
                                 ? (pointIndex + window) %
                                       stats.uniquePointCount
                                 : std::min(stats.uniquePointCount - 1,
                                            pointIndex + window);
            tangent =
                normalizedVector(points[next] - points[previous]);
        }
        if (vectorNorm(tangent) >
            kNumericalTolerance.genericZeroEpsilon) {
            validTangents.push_back(tangent);
        }
    }

    stats.validTangentCount = static_cast<int>(validTangents.size());
    stats.validTangentRatio =
        static_cast<double>(stats.validTangentCount) /
        static_cast<double>(stats.originalPointCount);
    stats.enoughValidTangents =
        stats.validTangentCount >= kFullTurnConstraint.minValidTangents &&
        stats.validTangentRatio >=
            kFullTurnConstraint.minValidTangentRatio;
    if (!stats.enoughValidTangents) {
        return stats;
    }

    const int angleCount = closed
                               ? stats.validTangentCount
                               : stats.validTangentCount - 1;
    bool adjacentTurnsValid = angleCount > 0;
    for (int angleIndex = 0; angleIndex < angleCount; ++angleIndex) {
        const int nextIndex = (angleIndex + 1) %
                              stats.validTangentCount;
        const cv::Point2d& first = validTangents[angleIndex];
        const cv::Point2d& second = validTangents[nextIndex];
        const double angle = std::atan2(
            cross2d(first, second), clampUnit(first.dot(second)));
        if (!std::isfinite(angle)) {
            adjacentTurnsValid = false;
            break;
        }
        stats.totalTurnRadians += angle;
        stats.maxAdjacentTurnRadians =
            std::max(stats.maxAdjacentTurnRadians, std::abs(angle));
        ++stats.validAngleCount;
        if (std::abs(angle) >
            kFullTurnConstraint.maxAdjacentTurnRadians) {
            adjacentTurnsValid = false;
        }
    }
    stats.adjacentTurnsValid = adjacentTurnsValid;
    if (!stats.adjacentTurnsValid ||
        !std::isfinite(stats.totalTurnRadians)) {
        return stats;
    }

    if (stats.totalTurnRadians >
        kNumericalTolerance.genericZeroEpsilon) {
        stats.measuredDirection = ArcDirection::Clockwise;
    } else if (stats.totalTurnRadians <
               -kNumericalTolerance.genericZeroEpsilon) {
        stats.measuredDirection = ArcDirection::CounterClockwise;
    }

    const double clockwiseTarget = 2.0 * kPi;
    const double counterClockwiseTarget = -2.0 * kPi;
    if (expectedDirection == ArcDirection::Clockwise) {
        stats.targetTurnRadians = clockwiseTarget;
    } else if (expectedDirection == ArcDirection::CounterClockwise) {
        stats.targetTurnRadians = counterClockwiseTarget;
    } else {
        // UNKNOWN 只选择更近的目标来检查完整度，不会因此晋升为 known，
        // 因而也不会获得发起重连或进入反向同心配对的资格。
        stats.targetTurnRadians =
            std::abs(stats.totalTurnRadians - clockwiseTarget) <=
                    std::abs(stats.totalTurnRadians -
                             counterClockwiseTarget)
                ? clockwiseTarget
                : counterClockwiseTarget;
    }
    stats.errorRadians =
        std::abs(stats.totalTurnRadians - stats.targetTurnRadians);
    stats.finiteResult = std::isfinite(stats.errorRadians);
    stats.passes =
        stats.finiteResult &&
        stats.errorRadians <=
            kFullTurnConstraint.maxTotalTurnErrorRadians;
    return stats;
}

struct EllipseCandidate {
    int contourIndex;
    int numPoints;
    // direction retains the arc classifier result used by concentric pairing.
    // singleMarkerType is the final public type after full-turn verification.
    ArcDirection direction;
    EllipseMarkerType singleMarkerType;
    // CUDA 拓扑、自闭合和重连之后的最终闭合状态。
    bool closed;
    double centerX;
    double centerY;
    double majorAxis;
    double minorAxis;
    double medianResidual;
    double p90Residual;
    double inlierRatio;
    double minInlierX;
    double maxInlierX;
    double minInlierY;
    double maxInlierY;
};

struct CandidatePair {
    int innerCandidateIndex;
    int outerCandidateIndex;
    double matchingCost;
};

struct MarkerResult {
    Point2D point;
    std::vector<int> candidateIndices;
    int order;
};

double candidateAspectRatio(const EllipseCandidate& candidate)
{
    return candidate.majorAxis / candidate.minorAxis;
}

bool inlierBoundsContained(const EllipseCandidate& inner,
                           const EllipseCandidate& outer)
{
    // 图像坐标的 y 轴向下：内圈顶部 minY 应大于外圈顶部，
    // 内圈底部 maxY 应小于外圈底部；x 方向同理。
    return inner.minInlierX > outer.minInlierX &&
           inner.maxInlierX < outer.maxInlierX &&
           inner.minInlierY > outer.minInlierY &&
           inner.maxInlierY < outer.maxInlierY;
}

double candidateCenterWeight(const EllipseCandidate& candidate)
{
    // 点越多、典型残差越小，拟合中心的权重越高。
    // 残差设置下限，避免接近零的数值残差产生不受控的大权重。
    const double residual = std::max(candidate.medianResidual,
                                     kConcentricPairConfig.residualWeightFloor);
    return static_cast<double>(candidate.numPoints) / residual;
}

// 从已经按升序排列的数组中计算指定分位数。
// 分位数落在两个元素之间时采用线性插值，避免小样本统计量发生突变。
double percentileFromSorted(const std::vector<double>& sortedValues, double percentile)
{
    if (sortedValues.empty()) {
        return 0.0;
    }

    const double position = percentile * static_cast<double>(sortedValues.size() - 1);
    const size_t lower = static_cast<size_t>(std::floor(position));
    const size_t upper = static_cast<size_t>(std::ceil(position));
    if (lower == upper) {
        return sortedValues[lower];
    }

    const double fraction = position - static_cast<double>(lower);
    return sortedValues[lower] * (1.0 - fraction) + sortedValues[upper] * fraction;
}


} // namespace

const char* ellipseMarkerTypeName(EllipseMarkerType type)
{
    switch (type) {
    case EllipseMarkerType::ClockwiseSingleEllipse:
        return "SINGLE_CLOCKWISE";
    case EllipseMarkerType::CounterClockwiseSingleEllipse:
        return "SINGLE_COUNTERCLOCKWISE";
    case EllipseMarkerType::ConcentricEllipse:
        return "CONCENTRIC";
    }
    return "INVALID";
}


namespace findcircle_internal {

int fitellipseImpl(double* xpos,
                   double* ypos,
                   int* curve_limits,
                   const ArcDirection* curve_directions,
                   const bool* curve_closed,
                   std::vector<Point2D> &markers,
                   int M,
                   int roix,
                   int roiy,
                   const FindCircleRunOptions& options)
{
    const auto fitTotalStart = FindCircleClock::now();
    std::ostream& detailLog = detailLogStream(options.verboseLogs);
    static int debug_frame_id = 0;
    int frame_id = debug_frame_id++;
    int rejectedContours = 0;
    int unknownDirectionRejectedContours = 0;
    int fullTurnPassedContours = 0;
    int fullTurnRejectedContours = 0;
    const auto emitFitTiming =
        [&](double debugWriteMs, bool debugImageSaved) {
            std::cout << "[fitellipse_timing]"
                      << " mode=" << options.timingMode
                      << " frame=" << frame_id
                      << " debugWriteMs=" << debugWriteMs
                      << " debugSaved=" << (debugImageSaved ? 1 : 0)
                      << " fullTurnPassed=" << fullTurnPassedContours
                      << " fullTurnRejected=" << fullTurnRejectedContours
                      << " totalMs="
                      << elapsedMilliseconds(fitTotalStart,
                                             FindCircleClock::now())
                      << std::endl;
        };
    const auto saveEmptyFitDebug =
        [&](const char* reason, double& debugWriteMs) {
            if (!options.saveDebugImages) {
                return false;
            }

            cv::Mat placeholder(120, 640, CV_8UC3,
                                cv::Scalar(0, 0, 0));
            cv::putText(placeholder,
                        "No ellipse fit result for current frame",
                        cv::Point(16, 45),
                        cv::FONT_HERSHEY_SIMPLEX, 0.7,
                        cv::Scalar(0, 165, 255), 2);
            cv::putText(placeholder, reason, cv::Point(16, 86),
                        cv::FONT_HERSHEY_SIMPLEX, 0.6,
                        cv::Scalar(190, 190, 190), 1);

            char filename[256];
            sprintf(filename,
                    "debug_cpufit/contour_cpufit_%05d.png", frame_id);
            const auto debugWriteStart = FindCircleClock::now();
            const bool saved = cv::imwrite(filename, placeholder);
            debugWriteMs = elapsedMilliseconds(
                debugWriteStart, FindCircleClock::now());
            return saved;
        };

    // ---------- 1. 全局输入保护 ----------
    // 没有轮廓属于正常的空结果，数组为空指针则表示调用参数非法。
    if (M <= 0) {
        detailLog << "[fitellipse] frame=" << frame_id
                  << " result=EMPTY reason=NO_CONTOURS" << std::endl;
        double debugWriteMs = 0.0;
        const bool debugImageSaved =
            saveEmptyFitDebug("reason=NO_CONTOURS", debugWriteMs);
        emitFitTiming(debugWriteMs, debugImageSaved);
        return 0;
    }
    if (xpos == nullptr || ypos == nullptr || curve_limits == nullptr) {
        detailLog << "[fitellipse] frame=" << frame_id
                  << " result=REJECT_ALL reason=NULL_INPUT" << std::endl;
        double debugWriteMs = 0.0;
        const bool debugImageSaved =
            saveEmptyFitDebug("reason=NULL_INPUT", debugWriteMs);
        emitFitTiming(debugWriteMs, debugImageSaved);
        return 0;
    }

    // ---------- 2. 计算调试图画布范围 ----------
    // 只使用有限坐标计算包围盒，避免将 NaN 或 Inf 转换成整数像素坐标。
    int min_x = INT_MAX, min_y = INT_MAX;
    int max_x = INT_MIN, max_y = INT_MIN;
    bool hasFinitePoint = false;
    for (int i = 0; i < M; i++) {
        if (curve_limits[i] < 0 || curve_limits[i + 1] < curve_limits[i]) {
            detailLog << "[fitellipse] frame=" << frame_id
                      << " result=REJECT_ALL reason=INVALID_CURVE_LIMITS contour=" << i
                      << std::endl;
            double debugWriteMs = 0.0;
            const bool debugImageSaved =
                saveEmptyFitDebug("reason=INVALID_CURVE_LIMITS",
                                  debugWriteMs);
            emitFitTiming(debugWriteMs, debugImageSaved);
            return 0;
        }
        for (int j = curve_limits[i]; j < curve_limits[i + 1]; j++) {
            if (!std::isfinite(xpos[j]) || !std::isfinite(ypos[j])) {
                continue;
            }
            int x = (int)xpos[j];
            int y = (int)ypos[j];
            min_x = std::min(min_x, x);
            min_y = std::min(min_y, y);
            max_x = std::max(max_x, x);
            max_y = std::max(max_y, y);
            hasFinitePoint = true;
        }
    }
    if (!hasFinitePoint) {
        detailLog << "[fitellipse] frame=" << frame_id
                  << " result=REJECT_ALL reason=NO_FINITE_POINTS" << std::endl;
        double debugWriteMs = 0.0;
        const bool debugImageSaved =
            saveEmptyFitDebug("reason=NO_FINITE_POINTS", debugWriteMs);
        emitFitTiming(debugWriteMs, debugImageSaved);
        return 0;
    }
    int canvas_w = max_x - min_x + 1;
    int canvas_h = max_y - min_y + 1;

    cv::Mat contourMask;
    if (options.saveDebugImages) {
        contourMask = cv::Mat(canvas_h, canvas_w, CV_8UC3,
                              cv::Scalar(0, 0, 0));
    }
    std::vector<EllipseCandidate> candidates;
    candidates.reserve(M);

    // ---------- 3. 逐条处理候选轮廓 ----------
    for (int i = 0; i < M; i++) {
        const int numPoints = curve_limits[i + 1] - curve_limits[i];

        // 3.1 检查候选点集。
        // minPoints 只保证拟合安全，不再把点数多少作为目标轮廓的主要依据。
        if (numPoints < kFitEllipseFilter.minPoints) {
            detailLog << "[fitellipse] frame=" << frame_id
                      << " contour=" << i
                      << " points=" << numPoints
                      << " result=REJECT reason=TOO_FEW_POINTS" << std::endl;
            rejectedContours++;
            continue;
        }
        bool allPointsFinite = true;
        for (int j = curve_limits[i]; j < curve_limits[i + 1]; j++) {
            if (!std::isfinite(xpos[j]) || !std::isfinite(ypos[j])) {
                allPointsFinite = false;
                break;
            }
        }
        if (!allPointsFinite) {
            detailLog << "[fitellipse] frame=" << frame_id
                      << " contour=" << i
                      << " points=" << numPoints
                      << " result=REJECT reason=NON_FINITE_POINT" << std::endl;
            rejectedContours++;
            continue;
        }

        // 3.2 在最小二乘之前检查轮廓是否实际完成约一整周。
        // 开放弧绝不人工添加 tail->head 或末切线->首切线；否则普通残弧
        // 会因人为闭合而错误得到 +/-2pi。只有已标记闭环才使用周期切线。
        const ArcDirection expectedDirection =
            curve_directions != nullptr
                ? curve_directions[i]
                : ArcDirection::Unknown;

        // 正常入口已过滤 UNKNOWN；这里防御性拒绝直接调用者传入的不确定方向。
        // 方向不能再由拟合结果反推，否则会破坏前级分类的可信边界。
        if (expectedDirection == ArcDirection::Unknown) {
            detailLog << "[fitellipse] frame=" << frame_id
                      << " contour=" << i
                      << " points=" << numPoints
                      << " result=REJECT reason=UNKNOWN_DIRECTION"
                      << std::endl;
            ++unknownDirectionRejectedContours;
            ++rejectedContours;
            continue;
        }
        const bool closed =
            curve_closed != nullptr && curve_closed[i];
        const FullTurnStats fullTurn = calculateFullTurnStats(
            xpos, ypos, curve_limits[i], curve_limits[i + 1],
            closed, expectedDirection);
        if (!fullTurn.passes) {
            ++fullTurnRejectedContours;
            const char* reason =
                !fullTurn.enoughValidTangents
                    ? "FULL_TURN_DEGENERATE"
                : !fullTurn.adjacentTurnsValid
                    ? "FULL_TURN_LOCAL_JUMP"
                : expectedDirection != ArcDirection::Unknown &&
                          fullTurn.measuredDirection !=
                              ArcDirection::Unknown &&
                          fullTurn.measuredDirection !=
                              expectedDirection
                    ? "FULL_TURN_DIRECTION"
                    : "FULL_TURN_COVERAGE";
            detailLog << "[fitellipse] frame=" << frame_id
                      << " contour=" << i
                      << " points=" << numPoints
                      << " topology=" << (closed ? "CLOSED" : "OPEN")
                      << " direction="
                      << arcDirectionNameForLog(expectedDirection)
                      << " measuredDirection="
                      << arcDirectionNameForLog(fullTurn.measuredDirection)
                      << " totalTurnDeg="
                      << fullTurn.totalTurnRadians * kRadiansToDegrees
                      << " targetTurnDeg="
                      << fullTurn.targetTurnRadians * kRadiansToDegrees
                      << " errorDeg="
                      << fullTurn.errorRadians * kRadiansToDegrees
                      << " validTangents="
                      << fullTurn.validTangentCount
                      << " validRatio="
                      << fullTurn.validTangentRatio
                      << " maxStepDeg="
                      << fullTurn.maxAdjacentTurnRadians *
                             kRadiansToDegrees
                      << " result=REJECT reason=" << reason
                      << std::endl;
            rejectedContours++;
            continue;
        }
        ++fullTurnPassedContours;
        detailLog << "[fitellipse_full_turn] frame=" << frame_id
                  << " contour=" << i
                  << " topology=" << (closed ? "CLOSED" : "OPEN")
                  << " direction="
                  << arcDirectionNameForLog(expectedDirection)
                  << " measuredDirection="
                  << arcDirectionNameForLog(fullTurn.measuredDirection)
                  << " totalTurnDeg="
                  << fullTurn.totalTurnRadians * kRadiansToDegrees
                  << " targetTurnDeg="
                  << fullTurn.targetTurnRadians * kRadiansToDegrees
                  << " errorDeg="
                  << fullTurn.errorRadians * kRadiansToDegrees
                  << " validTangents="
                  << fullTurn.validTangentCount
                  << " validRatio="
                  << fullTurn.validTangentRatio
                  << " maxStepDeg="
                  << fullTurn.maxAdjacentTurnRadians *
                         kRadiansToDegrees
                  << " result=PASS" << std::endl;

        // 3.3 对候选轮廓坐标做中心化。
        // 后续高次项均使用中心化坐标，降低绝对坐标过大引起的数值误差。
        double mx = 0, my = 0;
        for (int j = curve_limits[i]; j < curve_limits[i+1]; j++) {
            mx += xpos[j]; my += ypos[j];
        }
        mx /= numPoints; my /= numPoints;

        // ---------- 4. 执行原有最小二乘椭圆拟合 ----------
        // 固定 x^2 项系数为 1，求解下列二次曲线方程：
        // x^2 + XA*x*y + XB*y^2 + XC*x + XD*y + XE = 0.
        double XA=0, XB=0, XC=0, XD=0, XE=0;
        double x2y2=0,x1y3=0,x2y1=0,x1y2=0,x1y1=0,
            yyy4=0,yyy3=0,yyy2=0,xxx2=0,xxx1=0,
            yyy1=0,x3y1=0,xxx3=0;
        for (int j = curve_limits[i]; j < curve_limits[i + 1]; j++) {
            double x = xpos[j]-mx;
            double y = ypos[j]-my;
            x2y2 += x*x*y*y;
            x1y3 += x*y*y*y;
            x2y1 += x*x*y;
            x1y2 += x*y*y;
            x1y1 += x*y;
            yyy4 += y*y*y*y;
            yyy3 += y*y*y;
            yyy2 += y*y;
            xxx2 += x*x;
            xxx1 += x;
            yyy1 += y;
            x3y1 += x*x*x*y;
            xxx3 += x*x*x;
        }

        Eigen::MatrixXd A(5,5);
        A << x2y2, x1y3, x2y1, x1y2, x1y1,
            x1y3, yyy4, x1y2, yyy3, yyy2,
            x2y1, x1y2, xxx2, x1y1, xxx1,
            x1y2, yyy3, x1y1, yyy2, yyy1,
            x1y1, yyy2, xxx1, yyy1, numPoints;

        Eigen::VectorXd B(5);
        B << -x3y1, -x2y2, -xxx3, -x2y1, -xxx2;

        // 保留原有 FullPivLU 求解器。非有限解无法转换为有效的椭圆几何参数。
        Eigen::VectorXd X = A.fullPivLu().solve(B);
        if (!X.allFinite()) {
            detailLog << "[fitellipse] frame=" << frame_id
                      << " contour=" << i
                      << " points=" << numPoints
                      << " result=REJECT reason=NON_FINITE_FIT" << std::endl;
            rejectedContours++;
            continue;
        }
        XA = X[0]; XB = X[1]; XC = X[2]; XD = X[3]; XE = X[4];

        // 4.1 检查二次曲线类型。
        // 当 x^2 项系数固定为 1 时，XA^2 - 4*XB 必须小于 0 才可能是椭圆。
        double discriminant = XA * XA - 4 * XB;
        if (discriminant >= 0) {
            detailLog << "[fitellipse] frame=" << frame_id
                      << " contour=" << i
                      << " points=" << numPoints
                      << " result=REJECT reason=NOT_ELLIPSE" << std::endl;
            rejectedContours++; continue;
        }

        // 4.2 根据二次曲线系数恢复椭圆中心和两条半轴。
        // center*_rel 位于中心化坐标系，因此最终圆心需要加回 mx 和 my。
        double centerx_rel = (2 * XB * XC - XA * XD) / discriminant;
        double centery_rel = (2 * XD - XA * XC) / discriminant;
        double centerx = centerx_rel + mx;
        double centery = centery_rel + my;
        double up = 2 * (XA * XC * XD - XB * XC * XC - XD * XD + 4 * XB * XE - XA * XA * XE);
        double sqrtPart = sqrt(XA * XA + (1 - XB) * (1 - XB));
        double el_a = sqrt(fabs(up / (discriminant * (XB - sqrtPart + 1))));
        double el_b = sqrt(fabs(up / (discriminant * (XB + sqrtPart + 1))));

        // 圆心或半轴出现 NaN/Inf 时，该候选没有有效的几何意义，直接拒绝。
        if (!std::isfinite(centerx) || !std::isfinite(centery) ||
            !std::isfinite(el_a) || !std::isfinite(el_b)) {
            detailLog << "[fitellipse] frame=" << frame_id
                      << " contour=" << i
                      << " points=" << numPoints
                      << " result=REJECT reason=NON_FINITE_GEOMETRY" << std::endl;
            rejectedContours++; continue;
        }

        // ---------- 5. 应用目标尺寸和形状约束 ----------
        // 统一保证 majorAxis 不小于 minorAxis，便于与集中配置进行比较。
        const double majorAxis = std::max(el_a, el_b);
        const double minorAxis = std::min(el_a, el_b);
        const double aspectRatio = majorAxis / minorAxis;
        if (minorAxis < kFitEllipseFilter.minSemiAxis ||
            majorAxis > kFitEllipseFilter.maxSemiAxis) {
            detailLog << "[fitellipse] frame=" << frame_id
                      << " contour=" << i
                      << " points=" << numPoints
                      << " axes=" << majorAxis << ',' << minorAxis
                      << " result=REJECT reason=SIZE_OUT_OF_RANGE" << std::endl;
            rejectedContours++; continue;
        }
        if (aspectRatio > kFitEllipseFilter.maxAspectRatio) {
            detailLog << "[fitellipse] frame=" << frame_id
                      << " contour=" << i
                      << " points=" << numPoints
                      << " axes=" << majorAxis << ',' << minorAxis
                      << " aspect=" << aspectRatio
                      << " result=REJECT reason=ASPECT_RATIO" << std::endl;
            rejectedContours++; continue;
        }

        // ---------- 6. 计算轮廓点对拟合椭圆的支持程度 ----------
        // 使用一阶几何距离，也就是 Sampson 距离：
        // abs(F(x,y)) / length(gradient(F(x,y)))。
        // 与直接使用代数残差不同，该值近似以像素为单位，便于统一设定阈值。
        std::vector<double> residuals;
        residuals.reserve(numPoints);
        bool residualsFinite = true;
        for (int j = curve_limits[i]; j < curve_limits[i + 1]; j++) {
            const double x = xpos[j] - mx;
            const double y = ypos[j] - my;
            const double value = x*x + XA*x*y + XB*y*y + XC*x + XD*y + XE;
            const double gradientX = 2.0*x + XA*y + XC;
            const double gradientY = XA*x + 2.0*XB*y + XD;
            const double denominator = std::sqrt(
                gradientX*gradientX + gradientY*gradientY +
                kNumericalTolerance.residualGradientSquaredEpsilon);
            const double residual = std::abs(value) / denominator;
            if (!std::isfinite(residual)) {
                residualsFinite = false;
                break;
            }
            residuals.push_back(residual);
        }
        if (!residualsFinite || residuals.size() != static_cast<size_t>(numPoints)) {
            detailLog << "[fitellipse] frame=" << frame_id
                      << " contour=" << i
                      << " points=" << numPoints
                      << " result=REJECT reason=NON_FINITE_RESIDUAL" << std::endl;
            rejectedContours++; continue;
        }

        // 6.1 计算整体拟合质量。
        // 中位数表示典型误差，P90 约束尾部误差，防止少量坏点被平均值掩盖。
        std::vector<double> sortedResiduals = residuals;
        std::sort(sortedResiduals.begin(), sortedResiduals.end());
        const double medianResidual = percentileFromSorted(
            sortedResiduals, kFitEllipseFilter.medianPercentile);
        const double p90Residual = percentileFromSorted(
            sortedResiduals, kFitEllipseFilter.p90ResidualPercentile);

        // 6.2 使用 MAD 估计残差的鲁棒尺度。
        // robustSigma = 1.4826 * MAD，在高斯噪声下近似普通标准差，
        // 同时不容易被少量离群点明显拉大。
        std::vector<double> absoluteDeviations;
        absoluteDeviations.reserve(sortedResiduals.size());
        for (size_t j = 0; j < sortedResiduals.size(); ++j) {
            absoluteDeviations.push_back(std::abs(sortedResiduals[j] - medianResidual));
        }
        std::sort(absoluteDeviations.begin(), absoluteDeviations.end());
        const double mad = percentileFromSorted(
            absoluteDeviations, kFitEllipseFilter.medianPercentile);
        const double robustSigma =
            kFitEllipseFilter.madToGaussianSigmaScale * mad;

        // 将自适应阈值限制在下限和上限之间。
        // 下限避免对清晰轮廓过度过滤，上限防止劣质轮廓把自身阈值无限放宽。
        const double adaptiveThreshold = std::max(
            kFitEllipseFilter.residualThresholdFloor,
            std::min(kFitEllipseFilter.residualThresholdCeiling,
                     medianResidual +
                         kFitEllipseFilter.residualMadMultiplier * robustSigma));

        // 保留每个内点与原轮廓坐标的对应关系，并计算后续包含判断需要的
        // 上、下、左、右内点极值。
        size_t inlierCount = 0;
        double minInlierX = std::numeric_limits<double>::infinity();
        double maxInlierX = -std::numeric_limits<double>::infinity();
        double minInlierY = std::numeric_limits<double>::infinity();
        double maxInlierY = -std::numeric_limits<double>::infinity();
        for (int j = 0; j < numPoints; ++j) {
            if (residuals[static_cast<size_t>(j)] > adaptiveThreshold) {
                continue;
            }

            const int pointIndex = curve_limits[i] + j;
            minInlierX = std::min(minInlierX, xpos[pointIndex]);
            maxInlierX = std::max(maxInlierX, xpos[pointIndex]);
            minInlierY = std::min(minInlierY, ypos[pointIndex]);
            maxInlierY = std::max(maxInlierY, ypos[pointIndex]);
            ++inlierCount;
        }
        const double inlierRatio = static_cast<double>(inlierCount) /
                                   static_cast<double>(numPoints);

        // ---------- 7. 执行残差质量联合验收 ----------
        // 任一指标不合格都拒绝，并输出最先触发的原因，便于区分中位数、
        // 尾部误差和内点比例导致的失败。
        if (medianResidual > kFitEllipseFilter.maxMedianResidual ||
            p90Residual > kFitEllipseFilter.maxP90Residual ||
            inlierRatio < kFitEllipseFilter.minInlierRatio) {
            const char* reason = medianResidual > kFitEllipseFilter.maxMedianResidual
                                     ? "MEDIAN_RESIDUAL"
                                 : p90Residual > kFitEllipseFilter.maxP90Residual
                                     ? "P90_RESIDUAL"
                                     : "LOW_INLIER_RATIO";
            detailLog << "[fitellipse] frame=" << frame_id
                      << " contour=" << i
                      << " points=" << numPoints
                      << " axes=" << majorAxis << ',' << minorAxis
                      << " aspect=" << aspectRatio
                      << " residualMedian=" << medianResidual
                      << " residualP90=" << p90Residual
                      << " residualThreshold=" << adaptiveThreshold
                      << " inliers=" << inlierCount << '/' << numPoints
                      << " inlierRatio=" << inlierRatio
                      << " result=REJECT reason=" << reason << std::endl;
            rejectedContours++; continue;
        }

        if (inlierCount == 0 ||
            !std::isfinite(minInlierX) || !std::isfinite(maxInlierX) ||
            !std::isfinite(minInlierY) || !std::isfinite(maxInlierY)) {
            detailLog << "[fitellipse] frame=" << frame_id
                      << " contour=" << i
                      << " points=" << numPoints
                      << " result=REJECT reason=NO_FINITE_INLIER_BOUNDS" << std::endl;
            rejectedContours++;
            continue;
        }

        // 前级已给出稳定方向，因此公开单圆类型不再依赖拟合阶段猜测。
        const ArcDirection singleMarkerDirection = expectedDirection;

        EllipseCandidate candidate;
        candidate.contourIndex = i;
        candidate.numPoints = numPoints;
        candidate.direction = expectedDirection;
        candidate.singleMarkerType =
            singleMarkerDirection == ArcDirection::Clockwise
                ? EllipseMarkerType::ClockwiseSingleEllipse
                : EllipseMarkerType::CounterClockwiseSingleEllipse;
        candidate.closed = closed;
        candidate.centerX = centerx;
        candidate.centerY = centery;
        candidate.majorAxis = majorAxis;
        candidate.minorAxis = minorAxis;
        candidate.medianResidual = medianResidual;
        candidate.p90Residual = p90Residual;
        candidate.inlierRatio = inlierRatio;
        candidate.minInlierX = minInlierX;
        candidate.maxInlierX = maxInlierX;
        candidate.minInlierY = minInlierY;
        candidate.maxInlierY = maxInlierY;
        candidates.push_back(candidate);

        // 所有单椭圆过滤条件均通过。此时只形成候选，不立即写入 markers。
        detailLog << "[fitellipse] frame=" << frame_id
                  << " contour=" << i
                  << " points=" << numPoints
                  << " direction=" << arcDirectionNameForLog(candidate.direction)
                  << " closed=" << candidate.closed
                  << " singleType="
                  << ellipseMarkerTypeName(candidate.singleMarkerType)
                  << " center=" << centerx << ',' << centery
                  << " axes=" << majorAxis << ',' << minorAxis
                  << " aspect=" << aspectRatio
                  << " residualMedian=" << medianResidual
                  << " residualP90=" << p90Residual
                  << " residualThreshold=" << adaptiveThreshold
                  << " inliers=" << inlierCount << '/' << numPoints
                  << " inlierRatio=" << inlierRatio
                  << " inlierBounds=" << minInlierX << ',' << minInlierY
                  << ',' << maxInlierX << ',' << maxInlierY
                  << " result=CANDIDATE" << std::endl;
    }

    // ---------- 8. 枚举所有满足硬条件的同心候选对 ----------
    std::vector<CandidatePair> candidatePairs;
    for (int first = 0; first < static_cast<int>(candidates.size()); ++first) {
        for (int second = first + 1; second < static_cast<int>(candidates.size()); ++second) {
            const double firstArea = candidates[first].majorAxis * candidates[first].minorAxis;
            const double secondArea = candidates[second].majorAxis * candidates[second].minorAxis;
            const int innerIndex = firstArea < secondArea ? first : second;
            const int outerIndex = firstArea < secondArea ? second : first;
            const EllipseCandidate& inner = candidates[innerIndex];
            const EllipseCandidate& outer = candidates[outerIndex];

            const bool axesOrdered = inner.majorAxis < outer.majorAxis &&
                                     inner.minorAxis < outer.minorAxis;
            const double dx = inner.centerX - outer.centerX;
            const double dy = inner.centerY - outer.centerY;
            const double centerDistance = std::sqrt(dx * dx + dy * dy);
            const double centerDistanceThreshold = std::max(
                kConcentricPairConfig.minCenterDistanceThreshold,
                outer.minorAxis * kConcentricPairConfig.centerDistanceToMinorAxis);
            const bool centerMatched = centerDistance <= centerDistanceThreshold;

            const double innerAspectRatio = candidateAspectRatio(inner);
            const double outerAspectRatio = candidateAspectRatio(outer);
            const double aspectRatioRelativeError =
                std::abs(innerAspectRatio - outerAspectRatio) /
                std::max(innerAspectRatio, outerAspectRatio);
            const bool aspectMatched = aspectRatioRelativeError <=
                                       kConcentricPairConfig.maxAspectRatioRelativeError;
            const bool boundsContained = inlierBoundsContained(inner, outer);
            const bool oppositeDirection =
                (inner.direction == ArcDirection::Clockwise &&
                 outer.direction == ArcDirection::CounterClockwise) ||
                (inner.direction == ArcDirection::CounterClockwise &&
                 outer.direction == ArcDirection::Clockwise);

            const bool pairAccepted = oppositeDirection &&
                                      axesOrdered &&
                                      centerMatched &&
                                      aspectMatched &&
                                      boundsContained;

            const char* pairReason = !oppositeDirection
                                         ? (inner.direction ==
                                                        ArcDirection::Unknown ||
                                                    outer.direction ==
                                                        ArcDirection::Unknown
                                                ? "UNKNOWN_DIRECTION"
                                                : "SAME_DIRECTION")
                                     : !axesOrdered
                                         ? "AXIS_ORDER"
                                     : !centerMatched
                                         ? "CENTER_DISTANCE"
                                     : !aspectMatched
                                         ? "ASPECT_RATIO"
                                     : !boundsContained
                                         ? "INLIER_BOUNDS"
                                         : "ALL_CONDITIONS_PASSED";
            detailLog << "[ellipse_pair] frame=" << frame_id
                      << " innerContour=" << inner.contourIndex
                      << " outerContour=" << outer.contourIndex
                      << " innerDirection="
                      << arcDirectionNameForLog(inner.direction)
                      << " outerDirection="
                      << arcDirectionNameForLog(outer.direction)
                      << " centerDistance=" << centerDistance
                      << " centerThreshold=" << centerDistanceThreshold
                      << " innerAspect=" << innerAspectRatio
                      << " outerAspect=" << outerAspectRatio
                      << " aspectError=" << aspectRatioRelativeError
                      << " innerBounds=" << inner.minInlierX << ',' << inner.minInlierY
                      << ',' << inner.maxInlierX << ',' << inner.maxInlierY
                      << " outerBounds=" << outer.minInlierX << ',' << outer.minInlierY
                      << ',' << outer.maxInlierX << ',' << outer.maxInlierY
                      << " result=" << (pairAccepted ? "ACCEPT" : "REJECT")
                      << " reason=" << pairReason << std::endl;

            if (!pairAccepted) {
                continue;
            }

            CandidatePair pair;
            pair.innerCandidateIndex = innerIndex;
            pair.outerCandidateIndex = outerIndex;
            // matchingCost 只用于多个合法配对之间的一对一消歧，不是置信度。
            pair.matchingCost =
                kConcentricPairConfig.centerCostWeight *
                    centerDistance / centerDistanceThreshold +
                kConcentricPairConfig.aspectCostWeight *
                    aspectRatioRelativeError /
                    kConcentricPairConfig.maxAspectRatioRelativeError;
            candidatePairs.push_back(pair);
        }
    }

    std::sort(candidatePairs.begin(), candidatePairs.end(),
              [](const CandidatePair& lhs, const CandidatePair& rhs) {
                  if (lhs.matchingCost != rhs.matchingCost) {
                      return lhs.matchingCost < rhs.matchingCost;
                  }
                  if (lhs.innerCandidateIndex != rhs.innerCandidateIndex) {
                      return lhs.innerCandidateIndex < rhs.innerCandidateIndex;
                  }
                  return lhs.outerCandidateIndex < rhs.outerCandidateIndex;
              });

    // ---------- 9. 一对一选择并生成同心双椭圆目标 ----------
    std::vector<bool> candidateUsed(candidates.size(), false);
    std::vector<MarkerResult> markerResults;
    markerResults.reserve(candidates.size());
    int concentricCount = 0;

    for (const CandidatePair& pair : candidatePairs) {
        if (candidateUsed[pair.innerCandidateIndex] ||
            candidateUsed[pair.outerCandidateIndex]) {
            continue;
        }

        const EllipseCandidate& inner = candidates[pair.innerCandidateIndex];
        const EllipseCandidate& outer = candidates[pair.outerCandidateIndex];
        const double innerWeight = candidateCenterWeight(inner);
        const double outerWeight = candidateCenterWeight(outer);
        const double totalWeight = innerWeight + outerWeight;

        MarkerResult result;
        result.point.x = (innerWeight * inner.centerX + outerWeight * outer.centerX) /
                         totalWeight + roix;
        result.point.y = (innerWeight * inner.centerY + outerWeight * outer.centerY) /
                         totalWeight + roiy;
        result.point.type = EllipseMarkerType::ConcentricEllipse;
        // 同心结果分别记录内外支撑轮廓的最终闭合状态。
        result.point.contourClosure.inner = inner.closed;
        result.point.contourClosure.outer = outer.closed;
        result.candidateIndices = {pair.innerCandidateIndex, pair.outerCandidateIndex};
        result.order = std::min(inner.contourIndex, outer.contourIndex);
        markerResults.push_back(result);

        candidateUsed[pair.innerCandidateIndex] = true;
        candidateUsed[pair.outerCandidateIndex] = true;
        ++concentricCount;

        detailLog << "[ellipse_pair] frame=" << frame_id
                  << " innerContour=" << inner.contourIndex
                  << " outerContour=" << outer.contourIndex
                  << " innerWeight=" << innerWeight
                  << " outerWeight=" << outerWeight
                  << " innerClosed=" << inner.closed
                  << " outerClosed=" << outer.closed
                  << " fusedCenter=" << result.point.x << ',' << result.point.y
                  << " outputType=CONCENTRIC" << std::endl;
    }

    // ---------- 10. 未参与配对的合格椭圆直接作为单椭圆输出 ----------
    int clockwiseSingleCount = 0;
    int counterClockwiseSingleCount = 0;
    for (int candidateIndex = 0;
         candidateIndex < static_cast<int>(candidates.size());
         ++candidateIndex) {
        if (candidateUsed[candidateIndex]) {
            continue;
        }

        const EllipseCandidate& candidate = candidates[candidateIndex];
        MarkerResult result;
        result.point.x = candidate.centerX + roix;
        result.point.y = candidate.centerY + roiy;
        result.point.type = candidate.singleMarkerType;
        // 单圆只读取 single；inner/outer 保持默认 false。
        result.point.contourClosure.single = candidate.closed;
        result.candidateIndices = {candidateIndex};
        result.order = candidate.contourIndex;
        markerResults.push_back(result);
        if (result.point.type ==
            EllipseMarkerType::ClockwiseSingleEllipse) {
            ++clockwiseSingleCount;
        } else {
            ++counterClockwiseSingleCount;
        }

        detailLog << "[ellipse_pair] frame=" << frame_id
                  << " contour=" << candidate.contourIndex
                  << " center=" << result.point.x << ',' << result.point.y
                  << " outputType="
                  << ellipseMarkerTypeName(result.point.type)
                  << " closed=" << candidate.closed
                  << " reason=UNMATCHED" << std::endl;
    }

    // 输出顺序继续以原始轮廓顺序为主，避免配对过程无谓改变后续容器顺序。
    std::sort(markerResults.begin(), markerResults.end(),
              [](const MarkerResult& lhs, const MarkerResult& rhs) {
                  return lhs.order < rhs.order;
              });

    // ---------- 11. 写入输出并绘制调试结果 ----------
    for (int resultIndex = 0;
         resultIndex < static_cast<int>(markerResults.size());
         ++resultIndex) {
        const MarkerResult& result = markerResults[resultIndex];
        markers.push_back(result.point);

        if (options.saveDebugImages) {
            const bool isConcentric =
                result.point.type == EllipseMarkerType::ConcentricEllipse;
            const bool isClockwiseSingle =
                result.point.type ==
                EllipseMarkerType::ClockwiseSingleEllipse;
            const cv::Scalar color =
                isConcentric
                    ? cv::Scalar(0, 255, 0)
                    : isClockwiseSingle
                        ? cv::Scalar(0, 165, 255)
                        : cv::Scalar(255, 0, 255);

            for (int candidateIndex : result.candidateIndices) {
                const int contourIndex =
                    candidates[candidateIndex].contourIndex;
                for (int j = curve_limits[contourIndex];
                     j < curve_limits[contourIndex + 1];
                     ++j) {
                    const int x = static_cast<int>(xpos[j]) - min_x;
                    const int y = static_cast<int>(ypos[j]) - min_y;
                    if (x >= 0 && x < canvas_w &&
                        y >= 0 && y < canvas_h) {
                        contourMask.at<cv::Vec3b>(y, x) =
                            cv::Vec3b(color[0], color[1], color[2]);
                    }
                }
            }

            const int cx =
                static_cast<int>(result.point.x - roix - min_x);
            const int cy =
                static_cast<int>(result.point.y - roiy - min_y);
            if (cx >= 0 && cx < canvas_w &&
                cy >= 0 && cy < canvas_h) {
                if (isConcentric) {
                    cv::circle(contourMask, cv::Point(cx, cy),
                               3, color, -1);
                } else {
                    cv::drawMarker(contourMask, cv::Point(cx, cy), color,
                                   cv::MARKER_CROSS, 7, 1);
                }

                char txt[16];
                const char* labelPrefix =
                    isConcentric
                        ? "D"
                        : isClockwiseSingle ? "CW" : "CCW";
                sprintf(txt, "%s%d", labelPrefix, resultIndex + 1);
                cv::putText(contourMask, txt,
                            cv::Point(cx + 5, cy - 5),
                            cv::FONT_HERSHEY_SIMPLEX, 0.45, color, 1);
            }
        }

        detailLog << "[marker_output] frame=" << frame_id
                  << " index=" << resultIndex
                  << " center=" << result.point.x << ',' << result.point.y
                  << " type="
                  << ellipseMarkerTypeName(result.point.type)
                  << " singleClosed=" << result.point.contourClosure.single
                  << " innerClosed=" << result.point.contourClosure.inner
                  << " outerClosed=" << result.point.contourClosure.outer
                  << std::endl;
    }

    // ---------- 12. 保存本帧调试图 ----------
    double debugWriteMs = 0.0;
    bool debugImageSaved = false;
    if (options.saveDebugImages) {
        char filename[256];
        sprintf(filename,
                "debug_cpufit/contour_cpufit_%05d.png", frame_id);
        const auto debugWriteStart = FindCircleClock::now();
        debugImageSaved = cv::imwrite(filename, contourMask);
        debugWriteMs = elapsedMilliseconds(
            debugWriteStart, FindCircleClock::now());
    }

    detailLog << "[fitellipse] frame=" << frame_id
              << " contours=" << M
              << " rejectedContours=" << rejectedContours
              << " unknownDirectionRejected="
              << unknownDirectionRejectedContours
              << " fullTurnPassed=" << fullTurnPassedContours
              << " fullTurnRejected=" << fullTurnRejectedContours
              << " ellipseCandidates=" << candidates.size()
              << " concentricMarkers=" << concentricCount
              << " clockwiseSingleMarkers=" << clockwiseSingleCount
              << " counterClockwiseSingleMarkers="
              << counterClockwiseSingleCount
              << " markersAdded=" << markerResults.size() << std::endl;
    emitFitTiming(debugWriteMs, debugImageSaved);

    return static_cast<int>(markerResults.size());
}


} // namespace findcircle_internal

int fitellipse(double* xpos,
               double* ypos,
               int* curve_limits,
               const ArcDirection* curve_directions,
               std::vector<Point2D> &markers,
               int M,
               int roix,
               int roiy)
{
    return findcircle_internal::fitellipseImpl(
        xpos, ypos, curve_limits, curve_directions,
        nullptr, markers, M, roix, roiy,
        findcircle_internal::kDeveloperTestRunOptions);
}
