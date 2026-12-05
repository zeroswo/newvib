#include "findcircle_internal.h"

// 本文件负责已知方向轮廓的几何验收和公开 marker 输出。
#include <algorithm>
#include <array>
#include <atomic>
#include <climits>
#include <cmath>
#include <cstdio>
#include <utility>
#include <vector>

#include <Eigen/Dense>
#include <opencv2/opencv.hpp>
#include <opencv2/imgproc/imgproc.hpp>

namespace {

// Statistical definitions remain fixed; all business thresholds are runtime inputs.
constexpr double kMedianPercentile = 0.50;
constexpr double kP90Percentile = 0.90;
constexpr double kMadToGaussianSigmaScale = 1.4826;
// Five independent coefficients require at least five supporting points.
constexpr int kMinimumEllipseSolvePoints = 5;

constexpr double kResidualGradientSquaredEpsilon = 1e-12;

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

struct EllipseCandidate {
    int contourIndex;
    // direction retains the arc classifier result used by concentric pairing.
    ArcDirection direction;
    // CUDA 拓扑、自闭合和重连之后的最终闭合状态。
    bool closed;
    double centerX;
    double centerY;
    double majorAxis;
    double minorAxis;
    double medianResidual;
    // q(x,y) = x² + Axy + By² + Cx + Dy + E in fit-local coordinates.
    double meanX, meanY;
    Eigen::Matrix<double, 5, 1> coefficients;
    std::vector<int> supportPointIndices;
};

struct CandidatePair {
    int innerCandidateIndex;
    int outerCandidateIndex;
    double matchingCost;
};

bool containsInnerSupport(const EllipseCandidate& outer, const EllipseCandidate& inner,
                          const double* xpos, const double* ypos)
{
    const auto& q = outer.coefficients;
    if (inner.majorAxis >= outer.majorAxis || inner.minorAxis >= outer.minorAxis ||
        q[0] * q[0] >= 4.0 * q[1]) return false;
    // The x² coefficient is fixed to +1, so the interior has q < 0.
    for (const int i : inner.supportPointIndices) {
        const double x = xpos[i] - outer.meanX, y = ypos[i] - outer.meanY;
        const double value = x * x + q[0] * x * y + q[1] * y * y + q[2] * x + q[3] * y + q[4];
        if (!(value < 0.0)) return false;
    }
    return true;
}

struct MarkerResult {
    Point2D point;
    std::array<int, 2> candidateIndices;
    int order;
};

double candidateCenterWeight(const EllipseCandidate& candidate, const FindCircleParameters& parameters)
{
    // 点越多、典型残差越小，拟合中心的权重越高。
    // 残差设置下限，避免接近零的数值残差产生不受控的大权重。
    const double residual = std::max(candidate.medianResidual,
                                     parameters.residualWeightFloor);
    return static_cast<double>(candidate.supportPointIndices.size()) / residual;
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


struct FittedEllipse {
    double meanX = 0.0, meanY = 0.0;
    Eigen::Matrix<double, 5, 1> coefficients = Eigen::Matrix<double, 5, 1>::Zero();
    double centerX = 0.0, centerY = 0.0;
    double majorAxis = 0.0, minorAxis = 0.0;
};

bool fitEllipseOnce(const double* xpos, const double* ypos,
                    const std::vector<int>& indices, FittedEllipse& model)
{
    if (indices.size() < kMinimumEllipseSolvePoints) return false;
    model = {};
    for (const int index : indices) {
        model.meanX += xpos[index];
        model.meanY += ypos[index];
    }
    model.meanX /= indices.size();
    model.meanY /= indices.size();
    if (!std::isfinite(model.meanX) || !std::isfinite(model.meanY)) return false;

    // The existing centered five-coefficient least-squares model and FullPivLU
    // solver are reused for both initialization and every inlier-only refit.
    Eigen::Matrix<double, 5, 5> normal = Eigen::Matrix<double, 5, 5>::Zero();
    Eigen::Matrix<double, 5, 1> rhs = Eigen::Matrix<double, 5, 1>::Zero();
    for (const int index : indices) {
        const double x = xpos[index] - model.meanX;
        const double y = ypos[index] - model.meanY;
        Eigen::Matrix<double, 5, 1> row;
        row << x * y, y * y, x, y, 1.0;
        normal.noalias() += row * row.transpose();
        rhs.noalias() -= row * (x * x);
    }
    if (!normal.allFinite() || !rhs.allFinite()) return false;
    const auto solver = normal.fullPivLu();
    if (solver.rank() < kMinimumEllipseSolvePoints) return false;
    model.coefficients = solver.solve(rhs);
    if (!model.coefficients.allFinite()) return false;
    const double a = model.coefficients[0], b = model.coefficients[1];
    const double c = model.coefficients[2], d = model.coefficients[3], e = model.coefficients[4];
    const double discriminant = a * a - 4.0 * b;
    if (!std::isfinite(discriminant) || discriminant >= 0.0) return false;
    model.centerX = (2.0 * b * c - a * d) / discriminant + model.meanX;
    model.centerY = (2.0 * d - a * c) / discriminant + model.meanY;
    const double up = 2.0 * (a * c * d - b * c * c - d * d + 4.0 * b * e - a * a * e);
    const double root = std::sqrt(a * a + (1.0 - b) * (1.0 - b));
    const double firstAxis = std::sqrt(std::abs(up / (discriminant * (b - root + 1.0))));
    const double secondAxis = std::sqrt(std::abs(up / (discriminant * (b + root + 1.0))));
    model.majorAxis = std::max(firstAxis, secondAxis);
    model.minorAxis = std::min(firstAxis, secondAxis);
    return std::isfinite(model.centerX) && std::isfinite(model.centerY) &&
           std::isfinite(model.majorAxis) && std::isfinite(model.minorAxis) &&
           model.minorAxis > 0.0;
}

struct EllipseResidualStats {
    std::vector<double> values;
    double median = 0.0;
    double p90 = 0.0;
    double maximum = 0.0;
    double threshold = 0.0;
};

bool estimateEllipseResiduals(const double* xpos, const double* ypos,
                             const std::vector<int>& indices, const FittedEllipse& model,
                             const FindCircleParameters& parameters, EllipseResidualStats& stats)
{
    stats = {};
    stats.values.reserve(indices.size());
    const auto& q = model.coefficients;
    for (const int index : indices) {
        const double x = xpos[index] - model.meanX, y = ypos[index] - model.meanY;
        const double value = x * x + q[0] * x * y + q[1] * y * y + q[2] * x + q[3] * y + q[4];
        const double gx = 2.0 * x + q[0] * y + q[2];
        const double gy = q[0] * x + 2.0 * q[1] * y + q[3];
        const double residual = std::abs(value) / std::sqrt(
            gx * gx + gy * gy + kResidualGradientSquaredEpsilon);
        if (!std::isfinite(residual)) return false;
        stats.values.push_back(residual);
    }
    auto sorted = stats.values;
    std::sort(sorted.begin(), sorted.end());
    stats.median = percentileFromSorted(sorted, kMedianPercentile);
    stats.p90 = percentileFromSorted(sorted, kP90Percentile); // diagnostics only
    stats.maximum = sorted.back();
    // Every possible adaptive threshold admits these points. The initial fit
    // is already the inlier fit; its median still determines fusion weight.
    if (stats.maximum <= parameters.residualThresholdFloor) {
        stats.threshold = parameters.residualThresholdFloor;
        return true;
    }
    for (double& residual : sorted) residual = std::abs(residual - stats.median);
    std::sort(sorted.begin(), sorted.end());
    const double mad = percentileFromSorted(sorted, kMedianPercentile);
    // Same median + multiplier * 1.4826 * MAD estimator and existing bounds.
    stats.threshold = std::max(parameters.residualThresholdFloor,
        std::min(parameters.residualThresholdCeiling,
                 stats.median + parameters.residualMadMultiplier * kMadToGaussianSigmaScale * mad));
    return std::isfinite(stats.threshold);
}

struct InlierEllipseFit {
    FittedEllipse model;
    std::vector<int> support;
    EllipseResidualStats residuals;
    int refitCount = 0;
    int selectionRounds = 0;
    const char* stopReason = "MAX_ITERATIONS";
};

bool refitEllipseInliers(const double* xpos, const double* ypos, int begin, int end,
                        const FindCircleParameters& parameters, InlierEllipseFit& result)
{
    result = {};
    result.support.reserve(end - begin);
    for (int index = begin; index < end; ++index) result.support.push_back(index);
    if (!fitEllipseOnce(xpos, ypos, result.support, result.model) ||
        !estimateEllipseResiduals(xpos, ypos, result.support, result.model, parameters, result.residuals))
        return false;

    for (int round = 0; round < parameters.maxEllipseRefitIterations; ++round) {
        ++result.selectionRounds;
        if (result.residuals.maximum <= result.residuals.threshold) {
            result.stopReason = "INLIERS_STABLE";
            break;
        }
        std::vector<int> inliers;
        inliers.reserve(result.support.size());
        for (size_t i = 0; i < result.support.size(); ++i)
            if (result.residuals.values[i] <= result.residuals.threshold)
                inliers.push_back(result.support[i]);
        if (inliers.size() < kMinimumEllipseSolvePoints) {
            result.stopReason = "INSUFFICIENT_INLIERS_KEEP_LAST";
            break;
        }
        FittedEllipse nextModel;
        EllipseResidualStats nextResiduals;
        if (!fitEllipseOnce(xpos, ypos, inliers, nextModel) ||
            !estimateEllipseResiduals(xpos, ypos, inliers, nextModel, parameters, nextResiduals)) {
            result.stopReason = "DEGENERATE_REFIT_KEEP_LAST";
            break;
        }
        result.model = std::move(nextModel);
        result.support = std::move(inliers);
        result.residuals = std::move(nextResiduals);
        ++result.refitCount;
    }
    return true;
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
    const auto& parameters = options.parameters;
    const auto fitTotalStart = FindCircleClock::now();
    std::ostream& detailLog = detailLogStream(options.verboseLogs);
    static std::atomic<int> debugFrameId{0};
    const int frame_id = debugFrameId.fetch_add(1, std::memory_order_relaxed);
    int rejectedContours = 0;
    int unknownDirectionRejectedContours = 0;
    const auto emitFitTiming =
        [&](double debugWriteMs, bool debugImageSaved) {
            std::cout << "[fitellipse_timing]"
                      << " mode=" << options.timingMode
                      << " frame=" << frame_id
                      << " debugWriteMs=" << debugWriteMs
                      << " debugSaved=" << (debugImageSaved ? 1 : 0)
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
        // Only the mathematical minimum remains; short-arc filtering is upstream.
        if (numPoints < kMinimumEllipseSolvePoints) {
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

        const ArcDirection expectedDirection =
            curve_directions != nullptr
                ? curve_directions[i]
                : ArcDirection::Unknown;

        // 方向由前级提供，椭圆入口保留未知方向保护。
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
        // Adaptive residuals select the next fit's points; they do not reject
        // an otherwise valid contour by median/P90/support-ratio quality gates.
        InlierEllipseFit fit;
        if (!refitEllipseInliers(xpos, ypos, curve_limits[i], curve_limits[i + 1], parameters, fit)) {
            detailLog << "[fitellipse] frame=" << frame_id << " contour=" << i
                      << " result=REJECT reason=UNSOLVABLE_ELLIPSE" << std::endl;
            ++rejectedContours;
            continue;
        }
        const double centerx = fit.model.centerX, centery = fit.model.centerY;
        const double majorAxis = fit.model.majorAxis, minorAxis = fit.model.minorAxis;
        const double aspectRatio = majorAxis / minorAxis;
        // Existing target size/shape constraints apply to the final refitted model.
        if (minorAxis < parameters.minSemiAxis || majorAxis > parameters.maxSemiAxis) {
            detailLog << "[fitellipse] frame=" << frame_id << " contour=" << i
                      << " axes=" << majorAxis << ',' << minorAxis
                      << " result=REJECT reason=SIZE_OUT_OF_RANGE" << std::endl;
            ++rejectedContours;
            continue;
        }
        if (aspectRatio > parameters.maxAspectRatio) {
            detailLog << "[fitellipse] frame=" << frame_id << " contour=" << i
                      << " aspect=" << aspectRatio << " result=REJECT reason=ASPECT_RATIO" << std::endl;
            ++rejectedContours;
            continue;
        }
        const size_t inlierCount = fit.support.size();
        const double inlierRatio = static_cast<double>(inlierCount) / numPoints;
        const double medianResidual = fit.residuals.median;
        const double p90Residual = fit.residuals.p90;
        const double adaptiveThreshold = fit.residuals.threshold;
        detailLog << "[ellipse_refit] frame=" << frame_id << " contour=" << i
                  << " originalPoints=" << numPoints << " fitPoints=" << inlierCount
                  << " selectionRounds=" << fit.selectionRounds << " refits=" << fit.refitCount
                  << " maxRefits=" << parameters.maxEllipseRefitIterations
                  << " thresholdPx=" << adaptiveThreshold << " stop=" << fit.stopReason << std::endl;

        EllipseCandidate candidate;
        candidate.contourIndex = i;
        candidate.direction = expectedDirection;
        candidate.closed = closed;
        candidate.centerX = centerx;
        candidate.centerY = centery;
        candidate.majorAxis = majorAxis;
        candidate.minorAxis = minorAxis;
        candidate.medianResidual = medianResidual;
        candidate.meanX = fit.model.meanX;
        candidate.meanY = fit.model.meanY;
        candidate.coefficients = fit.model.coefficients;
        candidate.supportPointIndices = std::move(fit.support);

        // 所有单椭圆过滤条件均通过。此时只形成候选，不立即写入 markers。
        detailLog << "[fitellipse] frame=" << frame_id
                  << " contour=" << i
                  << " points=" << numPoints
                  << " direction=" << arcDirectionNameForLog(candidate.direction)
                  << " closed=" << candidate.closed
                  << " center=" << centerx << ',' << centery
                  << " axes=" << majorAxis << ',' << minorAxis
                  << " aspect=" << aspectRatio
                  << " residualMedian=" << medianResidual
                  << " residualP90=" << p90Residual
                  << " residualThreshold=" << adaptiveThreshold
                  << " inliers=" << inlierCount << '/' << numPoints
                  << " inlierRatio=" << inlierRatio
                  << " result=CANDIDATE" << std::endl;
        candidates.push_back(std::move(candidate));
    }

    // ---------- 8. 枚举所有满足硬条件的同心候选对 ----------
    std::vector<CandidatePair> candidatePairs;
    std::vector<int> outerIndices;
    for (int i = 0; i < static_cast<int>(candidates.size()); ++i)
        if (candidates[i].direction == ArcDirection::CounterClockwise) outerIndices.push_back(i);
    for (int innerIndex = 0; innerIndex < static_cast<int>(candidates.size()); ++innerIndex) {
        const EllipseCandidate& inner = candidates[innerIndex];
        if (inner.direction != ArcDirection::Clockwise) continue;
        for (const int outerIndex : outerIndices) {
            const EllipseCandidate& outer = candidates[outerIndex];

            const double dx = inner.centerX - outer.centerX;
            const double dy = inner.centerY - outer.centerY;
            const double centerDistance = std::hypot(dx, dy);
            const double centerDistanceThreshold = parameters.minCenterDistanceThreshold;
            const bool centerMatched = centerDistance < centerDistanceThreshold;
            const bool nested = centerMatched && containsInnerSupport(outer, inner, xpos, ypos);
            if (options.verboseLogs) detailLog << "[ellipse_pair] frame=" << frame_id
                      << " innerContour=" << inner.contourIndex
                      << " outerContour=" << outer.contourIndex
                      << " innerDirection="
                      << arcDirectionNameForLog(inner.direction)
                      << " outerDirection="
                      << arcDirectionNameForLog(outer.direction)
                      << " centerDistance=" << centerDistance
                      << " centerThreshold=" << centerDistanceThreshold
                      << " result=" << (nested ? "ACCEPT" : "REJECT")
                      << " reason=" << (!centerMatched ? "CENTER_DISTANCE" :
                                          nested ? "ALL_CONDITIONS_PASSED" : "NOT_NESTED") << std::endl;

            if (!nested) {
                continue;
            }

            CandidatePair pair;
            pair.innerCandidateIndex = innerIndex;
            pair.outerCandidateIndex = outerIndex;
            // Prefer the nearest center when legal pairs compete for a contour.
            pair.matchingCost = centerDistance;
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

    for (const CandidatePair& pair : candidatePairs) {
        if (candidateUsed[pair.innerCandidateIndex] ||
            candidateUsed[pair.outerCandidateIndex]) {
            continue;
        }

        const EllipseCandidate& inner = candidates[pair.innerCandidateIndex];
        const EllipseCandidate& outer = candidates[pair.outerCandidateIndex];
        const double innerWeight = candidateCenterWeight(inner, parameters);
        const double outerWeight = candidateCenterWeight(outer, parameters);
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
            const cv::Scalar color(0, 255, 0);
            for (int candidateIndex : result.candidateIndices) {
                for (const int j : candidates[candidateIndex].supportPointIndices) {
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
                cv::circle(contourMask, cv::Point(cx, cy), 3, color, -1);
                char txt[16];
                sprintf(txt, "D%d", resultIndex + 1);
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
              << " ellipseCandidates=" << candidates.size()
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
