#include "adaptiveroi.h"
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSaveFile>
#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include <opencv2/core.hpp>

namespace autoimaging {
namespace {
bool intrinsicValid(const cv::Mat& k) {
    return k.rows == 3 && k.cols == 3 && k.type() == CV_64F && cv::checkRange(k)
        && k.at<double>(0, 0) > 0 && k.at<double>(1, 1) > 0
        && std::abs(k.at<double>(2, 0)) < 1e-8 && std::abs(k.at<double>(2, 1)) < 1e-8
        && std::abs(k.at<double>(2, 2) - 1) < 1e-8;
}
bool distortionValid(const cv::Mat& d) {
    const auto n = d.total();
    return (d.rows == 1 || d.cols == 1) && cv::checkRange(d) && (n == 4 || n == 5 || n == 8 || n == 12 || n == 14);
}
const cv::Mat& intrinsic(const AfCalibration& c, int side) { return side == 0 ? c.stereo.cameraParameters.K1 : c.stereo.cameraParameters.K2; }
}
bool loadAfCalibrations(const QString& manifest, const std::array<AfEntry, 13>& table,
                        AfCalibrations* result, QString* error)
{
    auto reject = [error](const QString& text) { if (error) *error = text; return false; };
    QFile file(manifest);
    if (!file.open(QIODevice::ReadOnly)) return reject(file.errorString());
    const auto object = QJsonDocument::fromJson(file.readAll()).object();
    if (object.value("schemaVersion").toDouble(-1) != 1 || object.value("kind").toString() != "stereo-af-calibration") return reject(QStringLiteral("不是逐挡双目标定清单。"));
    const auto entries = object.value("afModels").toArray();
    if (entries.size() != 13) return reject(QStringLiteral("需要 13 个 AF 档位的实测标定，不能插值或外推。"));
    AfCalibrations candidate;
    std::set<int> seen;
    try {
        for (const auto& value : entries) {
            const auto row = value.toObject();
            const double rawIndex = row.value("index").toDouble(-1);
            if (!std::isfinite(rawIndex) || rawIndex < 0 || rawIndex >= 13 || rawIndex != std::floor(rawIndex)) return reject(QStringLiteral("AF 索引无效。"));
            const int i = int(rawIndex);
            if (!seen.insert(i).second || row.value("zoom").toDouble(-1) != table[i].zoom || row.value("focus").toDouble(-1) != table[i].focus) return reject(QStringLiteral("AF[%1] 重复，或标定地址与当前 AF 表不一致。").arg(i));
            const auto name = row.value("calibrationFile").toString();
            if (name.isEmpty()) return reject(QStringLiteral("AF[%1] 缺少标定文件。").arg(i));
            const auto path = QFileInfo(manifest).dir().absoluteFilePath(name);
            auto& context = candidate[i].stereo;
            if (!load_camerapara(QFile::encodeName(path).toStdString(), context.projectionLeft.data(), context.projectionRight.data(), &context.cameraParameters)) return reject(QStringLiteral("无法读取 AF[%1]：%2").arg(i).arg(path));
            const auto& c = context.cameraParameters;
            if (!intrinsicValid(c.K1) || !intrinsicValid(c.K2) || !distortionValid(c.D1) || !distortionValid(c.D2)
                || !cv::checkRange(c.R) || !cv::checkRange(c.T) || cv::norm(c.T) <= 1e-12
                || cv::norm(c.R * c.R.t() - cv::Mat::eye(3, 3, CV_64F)) > 1e-4 || std::abs(cv::determinant(c.R) - 1) > 1e-4)
                return reject(QStringLiteral("AF[%1] 的内参、畸变、旋转或基线无效。").arg(i));
            const double width = row.value("imageWidth").toDouble(-1), height = row.value("imageHeight").toDouble(-1);
            if (!std::isfinite(width) || !std::isfinite(height) || width < 1 || height < 1 || width > 100000 || height > 100000 || width != std::floor(width) || height != std::floor(height)) return reject(QStringLiteral("AF[%1] 必须填写标定图像的宽高。").arg(i));
            candidate[i].imageSize = cv::Size(int(width), int(height));
        }
        for (int i = 1; i < 13; ++i) {
            if (cv::norm(candidate[i].stereo.cameraParameters.R - candidate[0].stereo.cameraParameters.R) > 1e-6 || cv::norm(candidate[i].stereo.cameraParameters.T - candidate[0].stereo.cameraParameters.T) > 1e-6) return reject(QStringLiteral("各档位须使用同一组固定双目外参 R、T。"));
        }
    } catch (const cv::Exception& e) { return reject(QString::fromLocal8Bit(e.what())); }
    *result = std::move(candidate);
    return true;
}
bool saveAfCalibrationExample(const QString& path, const std::array<AfEntry, 13>& table, QString* error)
{
    QJsonArray entries;
    for (int i = 0; i < 13; ++i) entries.append(QJsonObject{{"index", i}, {"zoom", table[i].zoom}, {"focus", table[i].focus}, {"calibrationFile", QStringLiteral("AF%1.xml").arg(i, 2, 10, QChar('0'))}, {"imageWidth", 0}, {"imageHeight", 0}});
    const auto bytes = QJsonDocument(QJsonObject{{"schemaVersion", 1}, {"kind", "stereo-af-calibration"}, {"afModels", entries}}).toJson();
    QSaveFile file(path);
    if (!file.open(QIODevice::WriteOnly) || file.write(bytes) != bytes.size() || !file.commit()) { if (error) *error = file.errorString(); return false; }
    return true;
}
bool shouldCheckRoi(RoiCheckPhase phase, int count) { return count > 0 && (phase == RoiCheckPhase::Autofocus || count % 3 == 0); }
bool usesShortAnchor(int index, const OptimizationParameters& p) { return std::abs(index - p.shortAnchor) <= std::abs(index - p.teleAnchor); }

AdaptiveStereoRoi::AdaptiveStereoRoi(AfCalibrations models, int pixels, double ratio)
    : calibrations_(std::move(models)), paddingPixels_(pixels), paddingRatio_(ratio)
{
    if (pixels < 0 || !std::isfinite(ratio) || ratio < 0) throw std::invalid_argument("Invalid ROI padding");
}
void AdaptiveStereoRoi::checkSize(int index, const std::array<cv::Size, 2>& sizes) const
{
    if (index < 0 || index >= 13) throw std::runtime_error("ROI AF index out of range");
    for (const auto& size : sizes) if (size.width < 3 || size.height < 3 || size != calibrations_[index].imageSize) throw std::runtime_error("ROI 图像尺寸与该档位标定不一致。");
}
bool AdaptiveStereoRoi::discover(const std::array<cv::Mat, 2>& images, int index, const FindCircleParameters& detection, const MarkerMatchParameters& matching)
{
    if (valid()) return false;
    checkSize(index, {images[0].size(), images[1].size()});
    std::array<std::vector<MarkerMatchPoint>, 2> points;
    for (int side = 0; side < 2; ++side) {
        std::vector<Point2D> markers;
        findcircle(images[side], detection, markers);
        for (const auto& p : markers) points[side].push_back({p.x, p.y, p.type});
    }
    const auto matches = matchMarkerPoints(points[0], points[1], MarkerMatchMode::SpatialStereo, matching, &calibrations_[index].stereo);
    return acceptMatches(points, matches, index, {images[0].size(), images[1].size()});
}
bool AdaptiveStereoRoi::acceptMatches(const std::array<std::vector<MarkerMatchPoint>, 2>& points,
    const MarkerMatchResult& matches, int index, const std::array<cv::Size, 2>& sizes)
{
    if (valid()) return false;
    checkSize(index, sizes);
    if (!matches.ok || points[0].empty() || points[0].size() != points[1].size() || matches.pairs.size() != points[0].size() || !matches.unmatchedSourceIndices.empty() || !matches.unmatchedTargetIndices.empty()) return false;
    std::array<std::set<int>, 2> seen;
    for (const auto& pair : matches.pairs) {
        if (pair.sourceIndex < 0 || pair.targetIndex < 0 || pair.sourceIndex >= int(points[0].size()) || pair.targetIndex >= int(points[1].size()) || !pair.hasReconstruction || !seen[0].insert(pair.sourceIndex).second || !seen[1].insert(pair.targetIndex).second) return false;
    }
    std::array<cv::Rect2d, 2> candidate;
    for (int side = 0; side < 2; ++side) {
        double minX = sizes[side].width, minY = sizes[side].height, maxX = 0, maxY = 0;
        for (const auto& p : points[side]) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || p.x < 0 || p.y < 0 || p.x >= sizes[side].width || p.y >= sizes[side].height) return false;
            minX = std::min(minX, p.x); minY = std::min(minY, p.y); maxX = std::max(maxX, p.x); maxY = std::max(maxY, p.y);
        }
        const double dx = std::max(16., paddingPixels_ + (maxX - minX) * paddingRatio_);
        const double dy = std::max(16., paddingPixels_ + (maxY - minY) * paddingRatio_);
        candidate[side] = cv::Rect2d(minX - dx, minY - dy, maxX - minX + 2 * dx, maxY - minY + 2 * dy) & cv::Rect2d(0, 0, sizes[side].width, sizes[side].height);
    }
    reference_ = candidate;
    referenceIndex_ = index;
    return true;
}
std::array<cv::Rect, 2> AdaptiveStereoRoi::regions(int index, const std::array<cv::Size, 2>& sizes) const
{
    if (!valid()) throw std::runtime_error("ROI 尚未建立。");
    checkSize(index, sizes);
    std::array<cv::Rect, 2> result;
    for (int side = 0; side < 2; ++side) {
        const auto& from = intrinsic(calibrations_[referenceIndex_], side);
        const auto& to = intrinsic(calibrations_[index], side);
        const auto& r = reference_[side];
        const double sx = to.at<double>(0, 0) / from.at<double>(0, 0), sy = to.at<double>(1, 1) / from.at<double>(1, 1);
        auto x = [&](double v) { return to.at<double>(0, 2) + sx * (v - from.at<double>(0, 2)); };
        auto y = [&](double v) { return to.at<double>(1, 2) + sy * (v - from.at<double>(1, 2)); };
        if (!std::isfinite(sx) || !std::isfinite(sy) || !std::isfinite(x(r.x)) || !std::isfinite(y(r.y))
            || !std::isfinite(x(r.x + r.width)) || !std::isfinite(y(r.y + r.height))) throw std::runtime_error("ROI 标定传播产生非有限坐标。");
        const double left = std::clamp(std::floor(x(r.x)), 0., double(sizes[side].width));
        const double top = std::clamp(std::floor(y(r.y)), 0., double(sizes[side].height));
        const double right = std::clamp(std::ceil(x(r.x + r.width)), 0., double(sizes[side].width));
        const double bottom = std::clamp(std::ceil(y(r.y + r.height)), 0., double(sizes[side].height));
        result[side] = cv::Rect(int(left), int(top), int(right - left), int(bottom - top));
        if (result[side].width < 3 || result[side].height < 3) throw std::runtime_error("传播后的 ROI 已离开视野或过小；优化停止。");
    }
    return result;
}
}
