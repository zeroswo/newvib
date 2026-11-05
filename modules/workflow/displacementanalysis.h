#ifndef DISPLACEMENTANALYSIS_H
#define DISPLACEMENTANALYSIS_H

#include <QVector>
#include <QString>
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <iterator>
#include <map>

struct FrameDisplacement
{
    int id = 0;
    int fromFrame = 0;
    int toFrame = 0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double magnitude = 0.0;
};

struct DisplacementAnalysisResult
{
    QVector<FrameDisplacement> steps;
    int markerCount = 0;
    int observationCount = 0;
    int skippedGapCount = 0;
    double meanStep = 0.0;
    double maximumStep = 0.0;
    // Shared spatial straightness after centering each marker's trajectory.
    // Stationary data has no defined direction or linearity.
    bool hasLinearity = false;
    double linearity = 0.0;
    double orthogonalRms = 0.0;
};

// Samples supply id, frameIndex and x/y/z (relative or absolute, in mm).
// Kept independent of cameras and UI so numerical behavior can be tested directly.
template<typename Samples>
bool analyzeDisplacement(const Samples& samples, DisplacementAnalysisResult* output,
                         QString* error)
{
    *output = {};
    std::map<int, std::map<int, Eigen::Vector3d>> trajectories;
    for (const auto& sample : samples) {
        Eigen::Vector3d position(sample.x, sample.y, sample.z);
        if (!position.allFinite() || sample.frameIndex < 0
            || !trajectories[sample.id].emplace(sample.frameIndex, position).second) {
            *error = QStringLiteral("位移数据包含无效数值、帧号或重复观测。");
            return false;
        }
    }
    DisplacementAnalysisResult result;
    Eigen::Matrix3d scatter = Eigen::Matrix3d::Zero();
    for (const auto& entry : trajectories) {
        const auto& positions = entry.second;
        if (positions.size() < 2) {
            continue;
        }
        ++result.markerCount;
        result.observationCount += static_cast<int>(positions.size());
        // Stable mean relative to the first observation, avoiding large offsets.
        const Eigen::Vector3d origin = positions.begin()->second;
        Eigen::Vector3d mean = Eigen::Vector3d::Zero();
        for (const auto& position : positions) {
            mean += position.second - origin;
        }
        mean /= static_cast<double>(positions.size());
        for (auto current = positions.begin(); current != positions.end(); ++current) {
            const Eigen::Vector3d centered = (current->second - origin) - mean;
            scatter += centered * centered.transpose();
            if (current == positions.begin()) {
                continue;
            }
            const auto previous = std::prev(current);
            if (current->first - previous->first != 1) {
                ++result.skippedGapCount;
                continue;
            }
            const Eigen::Vector3d delta = current->second - previous->second;
            const double magnitude = delta.norm();
            result.steps.append({entry.first, previous->first, current->first,
                                 delta.x(), delta.y(), delta.z(), magnitude});
            result.meanStep += magnitude;
            result.maximumStep = std::max(result.maximumStep, magnitude);
        }
    }
    if (result.steps.isEmpty()) {
        *error = QStringLiteral("有效数据不足：至少需要同一标志点在相邻两帧中都有位移数据。");
        return false;
    }
    result.meanStep /= result.steps.size();
    if (!scatter.allFinite() || !std::isfinite(result.meanStep)) {
        *error = QStringLiteral("位移统计超出数值范围。");
        return false;
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(scatter);
    if (solver.info() != Eigen::Success) {
        *error = QStringLiteral("轨迹直线拟合失败。");
        return false;
    }
    const Eigen::Vector3d eigenvalues = solver.eigenvalues().cwiseMax(0.0);
    const double total = eigenvalues.sum();
    result.hasLinearity = total / result.observationCount > 1e-12;
    if (result.hasLinearity) {
        result.linearity = std::clamp(eigenvalues.z() / total, 0.0, 1.0);
        result.orthogonalRms = std::sqrt((eigenvalues.x() + eigenvalues.y())
                                       / result.observationCount);
    }
    std::sort(result.steps.begin(), result.steps.end(), [](const auto& a, const auto& b) {
        return a.toFrame != b.toFrame ? a.toFrame < b.toFrame : a.id < b.id;
    });
    *output = result;
    return true;
}

#endif // DISPLACEMENTANALYSIS_H
