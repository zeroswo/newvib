#include "findcircle_internal.h"

// CPU 仅负责原始弧方向分类、GPU 输入打包和最终点链导出。
// 重连评分/双向选优/互反/UNKNOWN 冲突处理在 findcircle.cu 执行。
// 链方向继承已知成员；拼接点直接交给既有椭圆拟合与过滤后端。

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <vector>

#include <opencv2/opencv.hpp>
#include <opencv2/imgproc/imgproc.hpp>

namespace findcircle_internal {
namespace {

// ============================================================================
// CPU 弧段分类参数。GPU 重连参数统一位于 findcircle.cu 文件头部。
// 修改后应结合三色分类图与重连日志复测。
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

void reconnectArcContours(std::vector<ArcContour>& arcs,
                          const FindCircleRunOptions& options)
{
    const auto start = FindCircleClock::now();
    std::ostream& log = detailLogStream(options.verboseLogs);
    std::vector<cv::Point2d> points;
    std::vector<GpuArcDescriptor> descriptors;
    descriptors.reserve(arcs.size());
    for (const ArcContour& arc : arcs) {
        const size_t limit = static_cast<size_t>(std::numeric_limits<int>::max());
        if (arc.points.size() > limit || points.size() > limit - arc.points.size())
            throw std::length_error("Arc point count exceeds int indexing");
        GpuArcDescriptor d;
        d.begin = static_cast<int>(points.size());
        d.count = static_cast<int>(arc.points.size());
        d.direction = arc.direction;
        d.closed = arc.closed;
        descriptors.push_back(d);
        points.insert(points.end(), arc.points.begin(), arc.points.end());
    }
    const auto gpuStart = FindCircleClock::now();
    const GpuArcLinks links = reconnectArcsGpu(points, descriptors);
    const double gpuMs = elapsedMilliseconds(gpuStart, FindCircleClock::now());
    size_t linkCount = 0;
    for (int i = 0; i < static_cast<int>(arcs.size()); ++i) {
        if (links.next[i] >= 0) {
            ++linkCount;
            log << "[arc_reconnect] from=" << i << " to=" << links.next[i]
                << " kasaMaxRmsPx=" << links.nextScore[i] << std::endl;
        }
    }

    // GPU 最终图的每个节点入/出度至多1，因此只会产生开链和简单环。
    // 先从所有开链头遍历，再从剩余节点中的最小编号遍历环。
    std::vector<bool> visited(arcs.size(), false);
    std::vector<ArcContour> assembled;
    assembled.reserve(arcs.size());
    auto appendChain = [&](int first) {
        ArcContour output;
        output.order = arcs[first].order;
        output.groupId = arcs[first].groupId;
        output.closed = arcs[first].closed; // 原始像素链闭环保持原样
        int current = first;
        while (current >= 0) {
            if (visited[current]) {
                if (current != first)
                    throw std::logic_error("GPU arc graph contains a non-reciprocal chain");
                output.closed = true;
                break;
            }
            visited[current] = true;
            const ArcContour& source = arcs[current];
            output.order = std::min(output.order, source.order);
            output.sourceContourIds.insert(output.sourceContourIds.end(),
                source.sourceContourIds.begin(), source.sourceContourIds.end());
            if (source.direction != ArcDirection::Unknown) {
                if (output.direction != ArcDirection::Unknown &&
                    output.direction != source.direction)
                    throw std::logic_error("GPU arc graph contains opposite directions");
                output.direction = source.direction;
            }
            size_t begin = 0;
            if (!output.points.empty() && !source.points.empty() &&
                pointsCoincide(output.points.back(), source.points.front()))
                begin = 1;
            output.points.insert(output.points.end(), source.points.begin() + begin,
                                 source.points.end());
            const int next = links.next[current];
            if (next >= 0 && links.previous[next] != current)
                throw std::logic_error("GPU arc link is not reciprocal");
            current = next;
        }
        if (output.closed && output.points.size() > 1 &&
            pointsCoincide(output.points.front(), output.points.back()))
            output.points.pop_back();
        // 不在拼接接缝处重新统计转向；UNKNOWN 只继承已知成员方向。
        output.polarity = output.direction == ArcDirection::Clockwise
            ? BoundaryPolarity::BrightInsideDarkOutside
            : output.direction == ArcDirection::CounterClockwise
                ? BoundaryPolarity::DarkInsideBrightOutside : BoundaryPolarity::Unknown;
        log << "[arc_reconnect] group=" << output.groupId
            << " members=" << output.sourceContourIds.size()
            << " points=" << output.points.size()
            << " direction=" << arcDirectionName(output.direction)
            << " closed=" << output.closed << std::endl;
        assembled.push_back(std::move(output));
    };
    for (int i = 0; i < static_cast<int>(arcs.size()); ++i)
        if (!visited[i] && links.previous[i] < 0) appendChain(i);
    for (int i = 0; i < static_cast<int>(arcs.size()); ++i)
        if (!visited[i]) appendChain(i);
    std::sort(assembled.begin(), assembled.end(),
        [](const ArcContour& a, const ArcContour& b) { return a.order < b.order; });
    const size_t originalCount = arcs.size();
    arcs = std::move(assembled);
    std::cout << "[arc_reconnect_timing] backend=CUDA_KASA"
              << " inputArcs=" << originalCount << " outputArcs=" << arcs.size()
              << " acceptedLinks=" << linkCount << " gpuMs=" << gpuMs
              << " totalMs=" << elapsedMilliseconds(start, FindCircleClock::now())
              << " oneShot=1" << std::endl;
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
        options.verboseLogs);
    result.buildMs = elapsedMilliseconds(buildStart, FindCircleClock::now());

    // 阶段 2：开发模式保存“初筛后、重连前”的三色图，用于区分分类和重连问题。
    const auto debugStart = FindCircleClock::now();
    if (options.saveDebugImages) {
        saveArcClassificationDebug(arcs, imageWidth, imageHeight);
    }
    result.debugMs = elapsedMilliseconds(debugStart, FindCircleClock::now());

    // 阶段 3：GPU Kasa 几何评分、双向选优、互反与 UNKNOWN 冲突裁边；
    // CPU 按最终索引图导出点链，不补点、不重分类、不按距离猜测闭合。
    const auto reconnectStart = FindCircleClock::now();
    reconnectArcContours(arcs, options);
    result.reconnectMs = elapsedMilliseconds(reconnectStart,
                                             FindCircleClock::now());

    // 阶段 4：只删除没有连接到任何已知方向弧的 UNKNOWN。
    // 已连接的 UNKNOWN 在导出时继承方向，直接进入既有椭圆后端。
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
