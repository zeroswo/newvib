#include "markermatcher.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <sstream>
#include <utility>

namespace {

constexpr double kPointEpsilon = 1.0e-12;
constexpr double kTwoPi = 6.28318530717958647692;

struct PointDescriptor
{
    // 两个序列都只描述中心点周围的局部几何，不包含邻居类别直方图或度数差。
    std::vector<double> normalizedDistances;
    std::vector<double> cyclicAngleGaps;
};

bool isKnownType(EllipseMarkerType type)
{
    return type == EllipseMarkerType::ClockwiseSingleEllipse
        || type == EllipseMarkerType::CounterClockwiseSingleEllipse
        || type == EllipseMarkerType::ConcentricEllipse;
}

bool validateParameters(const MarkerMatchParameters& parameters, std::string* error)
{
    const std::array<double, 12> finiteNonNegative = {
        parameters.typeCosts.clockwiseToClockwise,
        parameters.typeCosts.counterClockwiseToCounterClockwise,
        parameters.typeCosts.concentricToConcentric,
        parameters.typeCosts.clockwiseToCounterClockwise,
        parameters.typeCosts.clockwiseToConcentric,
        parameters.typeCosts.counterClockwiseToConcentric,
        parameters.normalizedDistanceWeight,
        parameters.neighborhoodAngleWeight,
        parameters.reprojectionWeight,
        parameters.missingNeighborPenalty,
        parameters.sourceUnmatchedCost,
        parameters.targetUnmatchedCost
    };
    if (parameters.neighborCount <= 0) {
        *error = "neighborCount must be positive.";
        return false;
    }
    for (double value : finiteNonNegative) {
        if (!std::isfinite(value) || value < 0.0) {
            *error = "All matching costs and weights must be finite and non-negative.";
            return false;
        }
    }
    if (!std::isfinite(parameters.reprojectionScalePixels)
        || parameters.reprojectionScalePixels <= 0.0) {
        *error = "reprojectionScalePixels must be finite and positive.";
        return false;
    }
    if (!std::isfinite(parameters.forbiddenCost)
        || parameters.forbiddenCost <= parameters.sourceUnmatchedCost
             + parameters.targetUnmatchedCost) {
        *error = "forbiddenCost must exceed the sum of unmatched costs.";
        return false;
    }
    return true;
}

bool validatePoints(const std::vector<MarkerMatchPoint>& points, std::string* error)
{
    for (std::size_t index = 0; index < points.size(); ++index) {
        if (!std::isfinite(points[index].x) || !std::isfinite(points[index].y)
            || !isKnownType(points[index].type)) {
            std::ostringstream stream;
            stream << "Marker point " << index << " has a non-finite coordinate or unknown type.";
            *error = stream.str();
            return false;
        }
    }
    return true;
}

std::vector<std::vector<int>> buildSymmetricKnn(
    const std::vector<cv::Point2d>& points,
    int requestedNeighborCount)
{
    // 点数通常只有几十到几百，直接计算全距离矩阵可避免近邻索引的随机性。
    // 对每一行用 partial_sort 只取前 k 个；随后把 i->j 与 j->i 的并集
    // 作为无向邻接，因此一个点最终的度数可能大于 k。
    const int count = static_cast<int>(points.size());
    std::vector<std::vector<int>> directed(count);
    if (count <= 1) {
        return directed;
    }

    const int k = std::min(requestedNeighborCount, count - 1);
    for (int i = 0; i < count; ++i) {
        std::vector<std::pair<double, int>> distances;
        distances.reserve(count - 1);
        for (int j = 0; j < count; ++j) {
            if (i == j) {
                continue;
            }
            distances.emplace_back(cv::norm(points[i] - points[j]), j);
        }
        std::partial_sort(
            distances.begin(),
            distances.begin() + k,
            distances.end(),
            [](const auto& first, const auto& second) {
                if (first.first != second.first) {
                    return first.first < second.first;
                }
                return first.second < second.second;
            });
        directed[i].reserve(k);
        for (int rank = 0; rank < k; ++rank) {
            directed[i].push_back(distances[rank].second);
        }
    }

    std::vector<std::vector<int>> symmetric(count);
    for (int i = 0; i < count; ++i) {
        for (int j : directed[i]) {
            symmetric[i].push_back(j);
            symmetric[j].push_back(i);
        }
    }
    for (auto& neighbors : symmetric) {
        std::sort(neighbors.begin(), neighbors.end());
        neighbors.erase(std::unique(neighbors.begin(), neighbors.end()), neighbors.end());
    }
    return symmetric;
}

double median(std::vector<double> values)
{
    if (values.empty()) {
        return 1.0;
    }
    const std::size_t middle = values.size() / 2;
    std::nth_element(values.begin(), values.begin() + middle, values.end());
    double result = values[middle];
    if (values.size() % 2 == 0) {
        const double lower = *std::max_element(values.begin(), values.begin() + middle);
        result = 0.5 * (lower + result);
    }
    return std::max(result, kPointEpsilon);
}

std::vector<PointDescriptor> buildDescriptors(
    const std::vector<cv::Point2d>& points,
    const std::vector<std::vector<int>>& graph)
{
    std::vector<PointDescriptor> descriptors(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
        std::vector<double> distances;
        std::vector<double> angles;
        distances.reserve(graph[i].size());
        angles.reserve(graph[i].size());
        for (int neighbor : graph[i]) {
            const cv::Point2d delta = points[neighbor] - points[i];
            const double distance = cv::norm(delta);
            if (distance <= kPointEpsilon || !std::isfinite(distance)) {
                continue;
            }
            distances.push_back(distance);
            angles.push_back(std::atan2(delta.y, delta.x));
        }

        const double localScale = median(distances);
        for (double distance : distances) {
            descriptors[i].normalizedDistances.push_back(distance / localScale);
        }
        std::sort(descriptors[i].normalizedDistances.begin(),
                  descriptors[i].normalizedDistances.end());

        // 绝对角度会随相机姿态或物体整体旋转改变。把相邻射线的循环角差
        // 作为描述量后，序列只差一个循环起点，因而不需要任何运动模型。
        if (angles.size() >= 2) {
            std::sort(angles.begin(), angles.end());
            for (std::size_t j = 0; j < angles.size(); ++j) {
                const double current = angles[j];
                const double next = j + 1 < angles.size()
                    ? angles[j + 1]
                    : angles.front() + kTwoPi;
                descriptors[i].cyclicAngleGaps.push_back((next - current) / kTwoPi);
            }
        }
    }
    return descriptors;
}

template <typename SubstitutionCost>
double orderedEditCost(const std::vector<double>& first,
                       const std::vector<double>& second,
                       double missingPenalty,
                       SubstitutionCost substitutionCost)
{
    if (first.empty() && second.empty()) {
        return 0.0;
    }

    std::vector<double> previous(second.size() + 1, 0.0);
    std::vector<double> current(second.size() + 1, 0.0);
    for (std::size_t j = 1; j <= second.size(); ++j) {
        previous[j] = previous[j - 1] + missingPenalty;
    }

    for (std::size_t i = 1; i <= first.size(); ++i) {
        current[0] = previous[0] + missingPenalty;
        for (std::size_t j = 1; j <= second.size(); ++j) {
            const double replace = previous[j - 1]
                + substitutionCost(first[i - 1], second[j - 1]);
            const double remove = previous[j] + missingPenalty;
            const double insert = current[j - 1] + missingPenalty;
            current[j] = std::min({replace, remove, insert});
        }
        previous.swap(current);
    }

    return previous.back()
        / static_cast<double>(std::max(first.size(), second.size()));
}

double normalizedDistanceCost(const PointDescriptor& first,
                              const PointDescriptor& second,
                              double missingPenalty)
{
    // 对数比值同时处理“1.2 对 1.0”和“1.0 对 1.2”，比直接相减更对称。
    // 比例差达到 2 倍时该邻居的差异饱和到 1。
    return orderedEditCost(
        first.normalizedDistances,
        second.normalizedDistances,
        missingPenalty,
        [](double a, double b) {
            return std::min(std::abs(std::log(a / b)) / std::log(2.0), 1.0);
        });
}

std::vector<double> rotated(const std::vector<double>& values, std::size_t shift)
{
    std::vector<double> result;
    result.reserve(values.size());
    for (std::size_t i = 0; i < values.size(); ++i) {
        result.push_back(values[(i + shift) % values.size()]);
    }
    return result;
}

double neighborhoodAngleCost(const PointDescriptor& first,
                             const PointDescriptor& second,
                             double missingPenalty)
{
    if (first.cyclicAngleGaps.empty() && second.cyclicAngleGaps.empty()) {
        return 0.0;
    }
    if (first.cyclicAngleGaps.empty() || second.cyclicAngleGaps.empty()) {
        return 1.0;
    }

    // 循环间隔序列没有固定起点。枚举目标序列的循环位移，并同时允许反向，
    // 用最小编辑代价处理视角变化与邻居漏检。这里只比较夹角，不使用度数差。
    double best = std::numeric_limits<double>::infinity();
    std::vector<double> forward = second.cyclicAngleGaps;
    std::vector<double> backward = second.cyclicAngleGaps;
    std::reverse(backward.begin(), backward.end());
    for (const auto* orientation : {&forward, &backward}) {
        for (std::size_t shift = 0; shift < orientation->size(); ++shift) {
            const std::vector<double> candidate = rotated(*orientation, shift);
            const double cost = orderedEditCost(
                first.cyclicAngleGaps,
                candidate,
                missingPenalty,
                [](double a, double b) {
                    // 0.125 圈即 45°；达到该差值时单项代价饱和。
                    return std::min(std::abs(a - b) / 0.125, 1.0);
                });
            best = std::min(best, cost);
        }
    }
    return std::min(best, 1.0);
}

std::vector<int> hungarianAssignment(const std::vector<std::vector<double>>& cost)
{
    // 经典势函数形式的 Hungarian。矩阵已扩成方阵，复杂度 O(N^3)；
    // 返回 row -> column。算法只接收有限值，因此禁配边使用 forbiddenCost。
    const int size = static_cast<int>(cost.size());
    std::vector<double> rowPotential(size + 1, 0.0);
    std::vector<double> columnPotential(size + 1, 0.0);
    std::vector<int> columnMatchedRow(size + 1, 0);
    std::vector<int> previousColumn(size + 1, 0);

    for (int row = 1; row <= size; ++row) {
        columnMatchedRow[0] = row;
        int currentColumn = 0;
        std::vector<double> minimumReducedCost(
            size + 1, std::numeric_limits<double>::infinity());
        std::vector<bool> used(size + 1, false);

        do {
            used[currentColumn] = true;
            const int currentRow = columnMatchedRow[currentColumn];
            double delta = std::numeric_limits<double>::infinity();
            int nextColumn = 0;
            for (int column = 1; column <= size; ++column) {
                if (used[column]) {
                    continue;
                }
                const double reduced = cost[currentRow - 1][column - 1]
                    - rowPotential[currentRow] - columnPotential[column];
                if (reduced < minimumReducedCost[column]) {
                    minimumReducedCost[column] = reduced;
                    previousColumn[column] = currentColumn;
                }
                if (minimumReducedCost[column] < delta) {
                    delta = minimumReducedCost[column];
                    nextColumn = column;
                }
            }
            for (int column = 0; column <= size; ++column) {
                if (used[column]) {
                    rowPotential[columnMatchedRow[column]] += delta;
                    columnPotential[column] -= delta;
                } else {
                    minimumReducedCost[column] -= delta;
                }
            }
            currentColumn = nextColumn;
        } while (columnMatchedRow[currentColumn] != 0);

        do {
            const int previous = previousColumn[currentColumn];
            columnMatchedRow[currentColumn] = columnMatchedRow[previous];
            currentColumn = previous;
        } while (currentColumn != 0);
    }

    std::vector<int> assignment(size, -1);
    for (int column = 1; column <= size; ++column) {
        if (columnMatchedRow[column] > 0) {
            assignment[columnMatchedRow[column] - 1] = column - 1;
        }
    }
    return assignment;
}

} // namespace

double MarkerTypeCostParameters::cost(EllipseMarkerType first,
                                      EllipseMarkerType second) const
{
    if (static_cast<int>(first) > static_cast<int>(second)) {
        std::swap(first, second);
    }
    if (first == EllipseMarkerType::ClockwiseSingleEllipse
        && second == EllipseMarkerType::ClockwiseSingleEllipse) {
        return clockwiseToClockwise;
    }
    if (first == EllipseMarkerType::CounterClockwiseSingleEllipse
        && second == EllipseMarkerType::CounterClockwiseSingleEllipse) {
        return counterClockwiseToCounterClockwise;
    }
    if (first == EllipseMarkerType::ConcentricEllipse
        && second == EllipseMarkerType::ConcentricEllipse) {
        return concentricToConcentric;
    }
    if (first == EllipseMarkerType::ClockwiseSingleEllipse
        && second == EllipseMarkerType::CounterClockwiseSingleEllipse) {
        return clockwiseToCounterClockwise;
    }
    if (first == EllipseMarkerType::ClockwiseSingleEllipse
        && second == EllipseMarkerType::ConcentricEllipse) {
        return clockwiseToConcentric;
    }
    if (first == EllipseMarkerType::CounterClockwiseSingleEllipse
        && second == EllipseMarkerType::ConcentricEllipse) {
        return counterClockwiseToConcentric;
    }
    return std::numeric_limits<double>::infinity();
}

bool validateMarkerMatchParameters(const MarkerMatchParameters& parameters, std::string* errorMessage)
{
    std::string message;
    return validateParameters(parameters, errorMessage ? errorMessage : &message);
}

MarkerMatchResult matchMarkerPoints(
    const std::vector<MarkerMatchPoint>& sourcePoints,
    const std::vector<MarkerMatchPoint>& targetPoints,
    MarkerMatchMode mode,
    const MarkerMatchParameters& parameters,
    const StereoMatchContext* stereoContext)
{
    MarkerMatchResult result;
    if (!validateParameters(parameters, &result.message)
        || !validatePoints(sourcePoints, &result.message)
        || !validatePoints(targetPoints, &result.message)) {
        return result;
    }
    if (mode == MarkerMatchMode::SpatialStereo && stereoContext == nullptr) {
        result.message = "SpatialStereo matching requires calibration and projection matrices.";
        return result;
    }

    std::vector<cv::Point2d> sourceGeometry;
    std::vector<cv::Point2d> targetGeometry;
    sourceGeometry.reserve(sourcePoints.size());
    targetGeometry.reserve(targetPoints.size());
    for (const MarkerMatchPoint& point : sourcePoints) {
        sourceGeometry.emplace_back(point.x, point.y);
    }
    for (const MarkerMatchPoint& point : targetPoints) {
        targetGeometry.emplace_back(point.x, point.y);
    }

    // 双目候选的几何比较和三角化都必须使用理想像素坐标。
    // 时间模式不依赖标定，保持同一相机的原始像素坐标即可。
    if (mode == MarkerMatchMode::SpatialStereo) {
        std::vector<cv::Point2d> undistortedSource;
        std::vector<cv::Point2d> undistortedTarget;
        if (!undistort_stereo_points(sourceGeometry,
                                     targetGeometry,
                                     stereoContext->cameraParameters,
                                     &undistortedSource,
                                     &undistortedTarget)) {
            result.message = "Failed to undistort marker points for stereo matching.";
            return result;
        }
        sourceGeometry.swap(undistortedSource);
        targetGeometry.swap(undistortedTarget);
    }

    const auto sourceGraph = buildSymmetricKnn(sourceGeometry, parameters.neighborCount);
    const auto targetGraph = buildSymmetricKnn(targetGeometry, parameters.neighborCount);
    const auto sourceDescriptors = buildDescriptors(sourceGeometry, sourceGraph);
    const auto targetDescriptors = buildDescriptors(targetGeometry, targetGraph);

    const int sourceCount = static_cast<int>(sourcePoints.size());
    const int targetCount = static_cast<int>(targetPoints.size());
    std::vector<std::vector<MarkerPairCost>> realCosts(
        sourceCount, std::vector<MarkerPairCost>(targetCount));
    std::vector<std::vector<DltReconstructionPoint>> reconstructions(
        sourceCount, std::vector<DltReconstructionPoint>(targetCount));
    std::vector<std::vector<bool>> validReconstruction(
        sourceCount, std::vector<bool>(targetCount, false));

    for (int sourceIndex = 0; sourceIndex < sourceCount; ++sourceIndex) {
        for (int targetIndex = 0; targetIndex < targetCount; ++targetIndex) {
            MarkerPairCost candidate;
            candidate.type = parameters.typeCosts.cost(
                sourcePoints[sourceIndex].type, targetPoints[targetIndex].type);
            candidate.normalizedNeighborDistance = normalizedDistanceCost(
                sourceDescriptors[sourceIndex],
                targetDescriptors[targetIndex],
                parameters.missingNeighborPenalty);
            candidate.neighborhoodAngle = neighborhoodAngleCost(
                sourceDescriptors[sourceIndex],
                targetDescriptors[targetIndex],
                parameters.missingNeighborPenalty);

            if (mode == MarkerMatchMode::SpatialStereo) {
                std::vector<DltReconstructionPoint> oneReconstruction;
                std::string reconstructionError;
                const std::vector<cv::Point2d> oneSource = {sourceGeometry[sourceIndex]};
                const std::vector<cv::Point2d> oneTarget = {targetGeometry[targetIndex]};
                if (!reconstruct_points_dlt_svd(
                        oneSource,
                        oneTarget,
                        stereoContext->projectionLeft.data(),
                        stereoContext->projectionRight.data(),
                        &oneReconstruction,
                        &reconstructionError)) {
                    candidate.total = parameters.forbiddenCost;
                    realCosts[sourceIndex][targetIndex] = candidate;
                    continue;
                }
                const DltReconstructionPoint& reconstructed = oneReconstruction.front();
                const double meanError = 0.5
                    * (reconstructed.leftReprojectionError
                       + reconstructed.rightReprojectionError);
                candidate.reprojection = std::min(
                    meanError / parameters.reprojectionScalePixels, 1.0);
                reconstructions[sourceIndex][targetIndex] = reconstructed;
                validReconstruction[sourceIndex][targetIndex] = true;
            }

            candidate.total = candidate.type
                + parameters.normalizedDistanceWeight
                    * candidate.normalizedNeighborDistance
                + parameters.neighborhoodAngleWeight
                    * candidate.neighborhoodAngle
                + (mode == MarkerMatchMode::SpatialStereo
                       ? parameters.reprojectionWeight * candidate.reprojection
                       : 0.0);
            realCosts[sourceIndex][targetIndex] = candidate;
        }
    }

    // 扩展矩阵的四个块：
    // [ 真实候选 C(i,j)       源点删除：仅对角可用 ]
    // [ 目标点插入：仅对角可用  虚拟点互配：全 0    ]
    // 因此把一个错误真实点对拆开需要 sourceUnmatchedCost +
    // targetUnmatchedCost；Hungarian 会在全局总成本上自动选择保留或丢弃。
    const int extendedSize = sourceCount + targetCount;
    if (extendedSize == 0) {
        result.ok = true;
        result.message = "Both marker sets are empty.";
        return result;
    }
    std::vector<std::vector<double>> assignmentCost(
        extendedSize,
        std::vector<double>(extendedSize, parameters.forbiddenCost));

    for (int i = 0; i < sourceCount; ++i) {
        for (int j = 0; j < targetCount; ++j) {
            assignmentCost[i][j] = realCosts[i][j].total;
        }
        assignmentCost[i][targetCount + i] = parameters.sourceUnmatchedCost;
    }
    for (int j = 0; j < targetCount; ++j) {
        assignmentCost[sourceCount + j][j] = parameters.targetUnmatchedCost;
        for (int sourceDummy = 0; sourceDummy < sourceCount; ++sourceDummy) {
            assignmentCost[sourceCount + j][targetCount + sourceDummy] = 0.0;
        }
    }

    const std::vector<int> assignment = hungarianAssignment(assignmentCost);
    std::vector<bool> matchedTargets(targetCount, false);
    for (int sourceIndex = 0; sourceIndex < sourceCount; ++sourceIndex) {
        const int assignedColumn = assignment[sourceIndex];
        if (assignedColumn >= 0 && assignedColumn < targetCount
            && realCosts[sourceIndex][assignedColumn].total
                < parameters.forbiddenCost * 0.5) {
            MarkerMatchPair pair;
            pair.sourceIndex = sourceIndex;
            pair.targetIndex = assignedColumn;
            pair.cost = realCosts[sourceIndex][assignedColumn];
            if (mode == MarkerMatchMode::SpatialStereo
                && validReconstruction[sourceIndex][assignedColumn]) {
                pair.hasReconstruction = true;
                pair.reconstruction = reconstructions[sourceIndex][assignedColumn];
            }
            result.pairs.push_back(pair);
            matchedTargets[assignedColumn] = true;
        } else {
            result.unmatchedSourceIndices.push_back(sourceIndex);
        }
    }
    for (int targetIndex = 0; targetIndex < targetCount; ++targetIndex) {
        if (!matchedTargets[targetIndex]) {
            result.unmatchedTargetIndices.push_back(targetIndex);
        }
    }

    std::sort(result.pairs.begin(), result.pairs.end(),
              [](const MarkerMatchPair& first, const MarkerMatchPair& second) {
                  return first.sourceIndex < second.sourceIndex;
              });
    result.ok = true;
    std::ostringstream message;
    message << "Matched " << result.pairs.size()
            << " pairs; unmatched source " << result.unmatchedSourceIndices.size()
            << ", unmatched target " << result.unmatchedTargetIndices.size() << ".";
    result.message = message.str();
    return result;
}
