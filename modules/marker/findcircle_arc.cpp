#include "findcircle_internal.h"

// CPU 负责弧方向分类、保守网格候选筛选、固定顺序合并和最终点链导出。
// GPU evaluates ordinary Kasa union fits; CPU grows groups in fixed candidate order.
// 合并组统一方向，按圆心极角整理原始点后送入既有椭圆后端。

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <utility>
#include <unordered_map>
#include <vector>

#include <opencv2/opencv.hpp>
#include <opencv2/imgproc/imgproc.hpp>

namespace findcircle_internal {
namespace {

// ============================================================================
// CPU 弧段分类参数。GPU 重连参数统一位于 findcircle.cu 文件头部。
// 修改后应结合三色分类图与重连日志复测。
// ============================================================================

// ---- H. 内部数值容差 -------------------------------------------------------
// 这些值用于避免除零、退化向量和近零面积导致的数值不稳定，不是业务目标
// 尺寸或质量阈值。通常不应随样图标定而修改。
struct NumericalToleranceConfig {
    // 向量长度、叉积分母的近零判定。
    double genericZeroEpsilon;

    // 两轮廓点视为同一点的最大距离，单位为像素。
    double coincidentPointDistancePixels;

    // 双倍有向面积的绝对死区下限，单位约为 px^2。
    double signedAreaAbsoluteEpsilon;

    // 双倍有向面积相对包围盒面积的死区比例。
    double signedAreaRelativeEpsilon;

};

constexpr NumericalToleranceConfig kNumericalTolerance = {
    1e-12,  // genericZeroEpsilon
    1e-6,   // coincidentPointDistancePixels
    1e-6,   // signedAreaAbsoluteEpsilon
    1e-6    // signedAreaRelativeEpsilon
};
static_assert(
    kNumericalTolerance.genericZeroEpsilon > 0.0 &&
        kNumericalTolerance.coincidentPointDistancePixels >= 0.0 &&
        kNumericalTolerance.signedAreaAbsoluteEpsilon >= 0.0 &&
        kNumericalTolerance.signedAreaRelativeEpsilon >= 0.0,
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
    int validCount = 0;
    double signedAngle = 0.0;
    double absoluteAngle = 0.0;
    double consistency = 0.0;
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
};

double cross2d(const cv::Point2d& first, const cv::Point2d& second)
{
    return first.x * second.y - first.y * second.x;
}

double vectorNorm(const cv::Point2d& value)
{
    return std::sqrt(value.x * value.x + value.y * value.y);
}

bool pointsCoincide(const cv::Point2d& first, const cv::Point2d& second)
{
    return vectorNorm(first - second) <=
           kNumericalTolerance.coincidentPointDistancePixels;
}

// Classification geometry only: sample at approximately one-pixel arc length,
// then suppress subpixel zigzag. The measured coordinates used for ellipse
// fitting and export are never moved or replaced by this proxy.
std::vector<cv::Point2d> directionGeometry(const std::vector<cv::Point2d>& points,
                                         bool closed, int window,
                                         std::vector<size_t>* sourceIndices = nullptr)
{
    if (sourceIndices) sourceIndices->clear();
    if (points.size() < 3) return points;
    std::vector<double> distances(points.size() + (closed ? 1 : 0), 0.0);
    for (size_t i = 1; i < distances.size(); ++i)
        distances[i] = distances[i - 1] + vectorNorm(points[i % points.size()] - points[i - 1]);
    const double length = distances.back();
    if (!std::isfinite(length) || length <= kNumericalTolerance.genericZeroEpsilon)
        return {};
    const int count = static_cast<int>(std::min(8192.0,
        std::max(3.0, std::ceil(length) + (closed ? 0.0 : 1.0))));
    std::vector<cv::Point2d> sampled;
    sampled.reserve(count);
    size_t segment = 1;
    for (int i = 0; i < count; ++i) {
        const double s = length * i / (closed ? count : count - 1);
        while (segment + 1 < distances.size() && distances[segment] < s) ++segment;
        const double span = distances[segment] - distances[segment - 1];
        const double t = span > kNumericalTolerance.genericZeroEpsilon
            ? (s - distances[segment - 1]) / span : 0.0;
        sampled.push_back(points[segment - 1] * (1.0 - t) +
                          points[segment % points.size()] * t);
        if (sourceIndices)
            sourceIndices->push_back(t < 0.5 ? segment - 1 : segment % points.size());
    }
    const double sigma = std::max(1.0, static_cast<double>(window));
    const int radius = std::min(static_cast<int>(std::ceil(3.0 * sigma)), (count - 1) / 2);
    std::vector<double> weights(2 * radius + 1);
    double weightSum = 0.0;
    for (int k = -radius; k <= radius; ++k) {
        weights[k + radius] = std::exp(-0.5 * k * k / (sigma * sigma));
        weightSum += weights[k + radius];
    }
    std::vector<cv::Point2d> smoothed(count, cv::Point2d(0.0, 0.0));
    for (int i = 0; i < count; ++i) {
        for (int k = -radius; k <= radius; ++k) {
            const int j = closed ? (i + k + count) % count : std::clamp(i + k, 0, count - 1);
            smoothed[i] += sampled[j] * (weights[k + radius] / weightSum);
        }
    }
    return smoothed;
}

ArcTurnStats calculateOpenArcTurnStats(const std::vector<cv::Point2d>& points,
                                       const FindCircleParameters& parameters)
{
    ArcTurnStats stats;
    const auto geometry = directionGeometry(points, false, parameters.turnWindowPoints);
    const int pointCount = static_cast<int>(geometry.size());
    if (pointCount < 3) return stats;
    const int window = std::min(parameters.turnWindowPoints, (pointCount - 1) / 2);
    for (int center = window; center < pointCount - window; ++center) {
        const auto u = geometry[center] - geometry[center - window];
        const auto v = geometry[center + window] - geometry[center];
        const double denominator = vectorNorm(u) * vectorNorm(v);
        if (!std::isfinite(denominator) || denominator <= kNumericalTolerance.genericZeroEpsilon)
            continue;
        const double angle = std::atan2(cross2d(u, v), u.dot(v));
        if (!std::isfinite(angle)) continue;
        stats.signedAngle += angle;
        stats.absoluteAngle += std::abs(angle);
        ++stats.validCount;
    }
    // Only numerical degeneracy protection remains for straight/zero-turn chains.
    if (stats.absoluteAngle <= kNumericalTolerance.genericZeroEpsilon ||
        std::abs(stats.signedAngle) <= kNumericalTolerance.genericZeroEpsilon)
        return stats;
    stats.consistency = std::clamp(std::abs(stats.signedAngle) / stats.absoluteAngle, 0.0, 1.0);
    if (!parameters.enableTurnConsistency || stats.consistency >= parameters.minTurnConsistency)
        stats.statisticalDirection = stats.signedAngle > 0.0
            ? ArcDirection::Clockwise : ArcDirection::CounterClockwise;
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

void updateArcDescriptor(ArcContour& arc, const FindCircleParameters& parameters)
{
    arc.turnStats = {};
    arc.signedArea2 = arc.closed ? calculateSignedArea2(arc.points) : 0.0;
    arc.areaDirection = ArcDirection::Unknown;
    arc.direction = ArcDirection::Unknown;
    arc.polarity = BoundaryPolarity::Unknown;
    if (arc.closed) {
        // Closed boundaries use signed area only; open-arc consistency is not a gate.
        const double epsilon = signedAreaEpsilon(arc.points);
        if (arc.signedArea2 > epsilon) {
            arc.areaDirection = ArcDirection::Clockwise;
            arc.polarity = BoundaryPolarity::BrightInsideDarkOutside;
        } else if (arc.signedArea2 < -epsilon) {
            arc.areaDirection = ArcDirection::CounterClockwise;
            arc.polarity = BoundaryPolarity::DarkInsideBrightOutside;
        }
        arc.direction = arc.areaDirection;
    } else {
        arc.turnStats = calculateOpenArcTurnStats(arc.points, parameters);
        arc.direction = arc.turnStats.statisticalDirection;
    }
}

std::vector<ArcContour> buildArcContours(const double* xpos,
                                         const double* ypos,
                                         const int* curveLimits,
                                         const bool* curveClosed,
                                         int contourCount,
                                         bool verboseLogs, const FindCircleParameters& parameters)
{
    std::ostream& detailLog = detailLogStream(verboseLogs);
    std::vector<ArcContour> arcs;
    arcs.reserve(std::max(0, contourCount));
    const size_t minimumPoints = static_cast<size_t>(minimumArcPointsForClassification(parameters));
    size_t filteredShortArcs = 0;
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
        if (arc.points.size() < minimumPoints) {
            ++filteredShortArcs;
            continue;
        }
        arc.order = static_cast<int>(arcs.size());
        updateArcDescriptor(arc, parameters);
        detailLog << "[arc_class] contour=" << contour
                  << " points=" << arc.points.size()
                  << " topology=" << (arc.closed ? "CLOSED" : "OPEN")
                  << " signedArea2=" << arc.signedArea2
                  << " validTurns=" << arc.turnStats.validCount
                  << " signedTurnRad=" << arc.turnStats.signedAngle
                  << " absoluteTurnRad=" << arc.turnStats.absoluteAngle
                  << " turnConsistency=" << arc.turnStats.consistency
                  << " areaDirection=" << arcDirectionName(arc.areaDirection)
                  << " direction=" << arcDirectionName(arc.direction)
                  << " polarity=" << boundaryPolarityName(arc.polarity)
                  << std::endl;
        arcs.push_back(std::move(arc));
    }
    detailLog << "[arc_size_filter] radiusMinPx=" << parameters.minSemiAxis
              << " minimumArcDegrees=30 minimumPoints=" << minimumPoints
              << " rejected=" << filteredShortArcs << " retained=" << arcs.size()
              << std::endl;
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

    static std::atomic<int> debugFrameId{0};
    const int frameId = debugFrameId.fetch_add(1, std::memory_order_relaxed);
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

void orderMergedArcPoints(ArcContour& arc, const GpuArcFit& fit)
{
    // The ellipse/polar stages need ordered samples. Order only after growing
    // a group; this does not create links or move any measured coordinates.
    std::vector<std::pair<double, cv::Point2d>> ordered;
    ordered.reserve(arc.points.size());
    for (const auto& p : arc.points)
        ordered.emplace_back(std::atan2(p.y - fit.centerY, p.x - fit.centerX), p);
    const double sign = arc.direction == ArcDirection::CounterClockwise ? -1.0 : 1.0;
    std::stable_sort(ordered.begin(), ordered.end(), [sign](const auto& a, const auto& b) {
        return sign * a.first < sign * b.first;
    });
    // Keep the largest missing angular sector outside the open point sequence.
    size_t first = 0;
    double largestGap = -1.0;
    for (size_t i = 0; i < ordered.size(); ++i) {
        const size_t j = (i + 1) % ordered.size();
        double gap = sign * (ordered[j].first - ordered[i].first);
        if (gap < 0.0) gap += 2.0 * CV_PI;
        if (gap > largestGap) { largestGap = gap; first = j; }
    }
    arc.points.clear();
    for (size_t k = 0; k < ordered.size(); ++k)
        arc.points.push_back(ordered[(first + k) % ordered.size()].second);
}

struct ArcBounds {
    double minX, maxX, minY, maxY;
};

// Each AABB is indexed in every covered cell. Centroid/endpoint indexing alone
// would miss long arcs. Oversized queries and disabled radius limits fall back
// to the full set; the grid must never introduce a new geometric restriction.
class ArcSpatialGrid {
    struct Cell {
        int64_t x, y;
        bool operator==(const Cell& other) const { return x == other.x && y == other.y; }
    };
    struct Hash {
        size_t operator()(const Cell& cell) const {
            const size_t x = std::hash<int64_t>{}(cell.x);
            return x ^ (std::hash<int64_t>{}(cell.y) + size_t(0x9e3779b9) + (x << 6) + (x >> 2));
        }
    };
public:
    ArcSpatialGrid(size_t count, double distance)
        : distance_(distance), cellSize_(std::isfinite(distance) ? distance / 2.0 : 1.0),
          occupied_(count), overflow_(count, false), seen_(count, 0) {}

    void erase(int id) {
        for (const auto& cell : occupied_[id]) {
            auto found = buckets_.find(cell);
            auto& ids = found->second;
            ids.erase(std::remove(ids.begin(), ids.end(), id), ids.end());
            if (ids.empty()) buckets_.erase(found);
        }
        occupied_[id].clear();
        overflow_[id] = false;
    }
    void insert(int id, const ArcBounds& bounds) {
        if (!cells(bounds, 0.0, occupied_[id])) { overflow_[id] = true; return; }
        for (const auto& cell : occupied_[id]) buckets_[cell].push_back(id);
    }
    std::vector<int> query(const ArcBounds& bounds, double padding) {
        std::vector<Cell> region;
        std::vector<int> result;
        if (!std::isfinite(distance_) || !cells(bounds, padding, region)) {
            for (int i = 0; i < static_cast<int>(occupied_.size()); ++i) result.push_back(i);
            return result;
        }
        if (++stamp_ == 0) { std::fill(seen_.begin(), seen_.end(), 0); ++stamp_; }
        auto add = [&](int id) {
            if (seen_[id] != stamp_) { seen_[id] = stamp_; result.push_back(id); }
        };
        for (const auto& cell : region) {
            const auto found = buckets_.find(cell);
            if (found != buckets_.end()) for (int id : found->second) add(id);
        }
        for (int i = 0; i < static_cast<int>(overflow_.size()); ++i)
            if (overflow_[i]) add(i);
        std::sort(result.begin(), result.end()); // original first-passing order
        return result;
    }
private:
    bool cells(const ArcBounds& b, double padding, std::vector<Cell>& result) const {
        if (!std::isfinite(distance_)) return false;
        const double x0 = std::floor((b.minX - padding) / cellSize_);
        const double x1 = std::floor((b.maxX + padding) / cellSize_);
        const double y0 = std::floor((b.minY - padding) / cellSize_);
        const double y1 = std::floor((b.maxY + padding) / cellSize_);
        // Bound enumeration/memory and avoid undefined floating-to-int casts.
        constexpr double safeCoordinate = double(int64_t(1) << 50);
        if (!std::isfinite(x0) || !std::isfinite(x1) || !std::isfinite(y0) || !std::isfinite(y1)
            || std::abs(x0) > safeCoordinate || std::abs(x1) > safeCoordinate
            || std::abs(y0) > safeCoordinate || std::abs(y1) > safeCoordinate
            || (x1 - x0 + 1.0) * (y1 - y0 + 1.0) > 4096.0) return false;
        for (int64_t x = static_cast<int64_t>(x0); x <= static_cast<int64_t>(x1); ++x)
            for (int64_t y = static_cast<int64_t>(y0); y <= static_cast<int64_t>(y1); ++y)
                result.push_back({x, y});
        return true;
    }
    double distance_, cellSize_;
    std::unordered_map<Cell, std::vector<int>, Hash> buckets_;
    std::vector<std::vector<Cell>> occupied_;
    std::vector<bool> overflow_;
    std::vector<unsigned int> seen_;
    unsigned int stamp_ = 0;
};

void reconnectArcContours(std::vector<ArcContour>& arcs,
                          const FindCircleRunOptions& options)
{
    const auto start = FindCircleClock::now();
    std::ostream& log = detailLogStream(options.verboseLogs);
    const size_t originalCount = arcs.size();
    std::string parameterError;
    if (!validateFindCircleParameters(options.parameters, &parameterError))
        throw std::invalid_argument(parameterError);
    const double distance = options.parameters.enableMaxSemiAxis
        ? 2.0 * options.parameters.maxSemiAxis : std::numeric_limits<double>::infinity();
    ArcSpatialGrid grid(arcs.size(), distance);
    std::vector<ArcBounds> bounds;
    std::vector<cv::Point2d> points;
    std::vector<GpuArcDescriptor> descriptors;
    double coordinateScale = 1.0;
    for (int i = 0; i < static_cast<int>(arcs.size()); ++i) {
        const auto& arc = arcs[i];
        if (arc.points.size() > static_cast<size_t>((std::numeric_limits<int>::max)()) - points.size())
            throw std::length_error("Arc point count exceeds int indexing");
        descriptors.push_back({static_cast<int>(points.size()), static_cast<int>(arc.points.size()),
                               arc.direction, arc.closed});
        points.insert(points.end(), arc.points.begin(), arc.points.end());
        const auto first = arc.points.front();
        ArcBounds box{first.x, first.x, first.y, first.y};
        for (const auto& p : arc.points) {
            box.minX = (std::min)(box.minX, p.x); box.maxX = (std::max)(box.maxX, p.x);
            box.minY = (std::min)(box.minY, p.y); box.maxY = (std::max)(box.maxY, p.y);
            coordinateScale = (std::max)({coordinateScale, std::abs(p.x), std::abs(p.y)});
        }
        bounds.push_back(box);
        if (!arc.closed) grid.insert(i, box);
    }
    // Conservative padding protects the unchanged GPU distance gate at floating
    // point boundaries. The GPU remains authoritative for final acceptance.
    const double padding = std::isfinite(distance)
        ? distance + 32.0 * std::numeric_limits<double>::epsilon()
            * (std::max)(coordinateScale, distance) : distance;
    thread_local GpuArcWorkspace workspace;
    const auto setupStart = FindCircleClock::now();
    if (arcs.size() > 1) workspace.beginFrame(points, descriptors);
    double gpuMs = elapsedMilliseconds(setupStart, FindCircleClock::now());
    std::vector<GpuArcFit> models(arcs.size());
    std::vector<unsigned char> active(arcs.size(), 1);
    std::vector<unsigned char> exhausted(arcs.size(), 0);
    std::vector<int> candidates;
    size_t mergedCount = 0, searches = 0, targetedScans = 0, rangeRejected = 0;
    int changedGroup = -1;
    for (;;) {
        int mergedGroup = -1;
        for (int i = 0; i < static_cast<int>(arcs.size()); ++i) {
            if (!active[i] || arcs[i].closed) continue;
            if (exhausted[i] && changedGroup <= i) continue;
            candidates.clear();
            const auto addCandidate = [&](int j) {
                if (j <= i || !active[j] || arcs[j].closed) return;
                const auto a = arcs[i].direction, b = arcs[j].direction;
                if (a == ArcDirection::Unknown && b == ArcDirection::Unknown) return;
                if (a != ArcDirection::Unknown && b != ArcDirection::Unknown && a != b) return;
                const auto& aBox = bounds[i];
                const auto& bBox = bounds[j];
                const double dx = (std::max)({0.0, aBox.minX - bBox.maxX, bBox.minX - aBox.maxX});
                const double dy = (std::max)({0.0, aBox.minY - bBox.maxY, bBox.minY - aBox.maxY});
                if (std::hypot(dx, dy) > padding) { ++rangeRejected; return; }
                candidates.push_back(j);
            };
            if (exhausted[i]) {
                // An exhausted group can only gain a match with the latest
                // changed group. If an earlier group accepts it, that target
                // is removed and the next pass only has to check the new union.
                addCandidate(changedGroup);
                ++targetedScans;
            } else {
                for (int j : grid.query(bounds[i], padding)) addCandidate(j);
            }
            exhausted[i] = 1;
            if (candidates.empty()) continue;
            const auto gpuStart = FindCircleClock::now();
            const auto fits = workspace.fitCandidates(i, candidates, options.parameters);
            gpuMs += elapsedMilliseconds(gpuStart, FindCircleClock::now());
            ++searches;
            size_t accepted = fits.size();
            for (size_t k = 0; k < fits.size(); ++k) {
                if (std::isfinite(fits[k].rms)) { accepted = k; break; }
            }
            if (accepted == fits.size()) continue;
            const int j = candidates[accepted];
            auto& group = arcs[i];
            const auto& source = arcs[j];
            group.points.insert(group.points.end(), source.points.begin(), source.points.end());
            group.sourceContourIds.insert(group.sourceContourIds.end(),
                source.sourceContourIds.begin(), source.sourceContourIds.end());
            if (group.direction == ArcDirection::Unknown) group.direction = source.direction;
            group.order = std::min(group.order, source.order);
            models[i] = fits[accepted];
            if (options.verboseLogs) log << "[arc_merge] group=" << group.groupId << " added=" << source.groupId
                << " points=" << group.points.size() << " radiusPx=" << models[i].radius
                << " rmsPx=" << models[i].rms << std::endl;
            const auto mergeStart = FindCircleClock::now();
            workspace.mergeGroups(i, j);
            gpuMs += elapsedMilliseconds(mergeStart, FindCircleClock::now());
            grid.erase(i);
            grid.erase(j);
            bounds[i] = {(std::min)(bounds[i].minX, bounds[j].minX),
                         (std::max)(bounds[i].maxX, bounds[j].maxX),
                         (std::min)(bounds[i].minY, bounds[j].minY),
                         (std::max)(bounds[i].maxY, bounds[j].maxY)};
            grid.insert(i, bounds[i]);
            active[j] = 0;
            exhausted[i] = 0;
            ++mergedCount;
            mergedGroup = i;
            break;
        }
        if (mergedGroup < 0) break;
        changedGroup = mergedGroup;
    }
    size_t retained = 0;
    for (size_t i = 0; i < arcs.size(); ++i) {
        if (!active[i]) continue;
        auto& group = arcs[i];
        if (std::isfinite(models[i].rms)) orderMergedArcPoints(group, models[i]);
        group.polarity = group.direction == ArcDirection::Clockwise
            ? BoundaryPolarity::BrightInsideDarkOutside
            : group.direction == ArcDirection::CounterClockwise
                ? BoundaryPolarity::DarkInsideBrightOutside : BoundaryPolarity::Unknown;
        if (retained != i) arcs[retained] = std::move(group);
        ++retained;
    }
    arcs.resize(retained);
    const auto counters = originalCount > 1 ? workspace.stats() : GpuArcWorkspaceStats{};
    std::cout << "[arc_reconnect_timing] backend=CUDA_KASA_GRID"
              << " inputArcs=" << originalCount << " outputArcs=" << arcs.size()
              << " acceptedMerges=" << mergedCount << " searches=" << searches
              << " candidateFits=" << counters.candidateFits << " targetedScans=" << targetedScans
              << " rangeRejected=" << rangeRejected << " allocations=" << counters.allocations
              << " uploadedBytes=" << counters.uploadedBytes
              << " gpuMs=" << gpuMs
              << " totalMs=" << elapsedMilliseconds(start, FindCircleClock::now())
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
    // curveClosed 是 CUDA 像素链的原始闭合状态；弧段图真正成环才新增闭合标记。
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
        options.verboseLogs, options.parameters);
    result.buildMs = elapsedMilliseconds(buildStart, FindCircleClock::now());

    // 阶段 2：开发模式保存“初筛后、重连前”的三色图，用于区分分类和重连问题。
    const auto debugStart = FindCircleClock::now();
    if (options.saveDebugImages) {
        saveArcClassificationDebug(arcs, imageWidth, imageHeight);
    }
    result.debugMs = elapsedMilliseconds(debugStart, FindCircleClock::now());

    // 阶段3：在约束下搜索候选，联合Kasa与整组RMS合格即合并，再继续搜索。
    // 合并组按拟合圆心极角整理点序，原始测量坐标不变。
    const auto reconnectStart = FindCircleClock::now();
    if (options.parameters.enableArcReconnect) reconnectArcContours(arcs, options);
    result.reconnectMs = elapsedMilliseconds(reconnectStart,
                                             FindCircleClock::now());

    // Export groups directly. Unknown is not pruned as a graph operation;
    // the existing ellipse entry handles candidates without a known direction.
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
