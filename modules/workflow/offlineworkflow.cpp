#include "offlineworkflow.h"

#include "findcircle.h"
#include "markermatcher.h"
#include "reconstruct.h"
#include "templatematch.h"

#include <QFileInfo>
#include <QHash>
#include <QSaveFile>
#include <QSet>
#include <QTextStream>
#include <QtMath>

#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <vector>

namespace {

std::string toLocalPath(const QString& path)
{
    // OpenCV 的 imread 接收 std::string。Windows 中文路径先转换为本地编码，
    // 避免直接 toStdString 时被当前系统代码页错误解释。
    return QFileInfo(path).absoluteFilePath().toLocal8Bit().constData();
}

cv::Rect toClampedCvRect(const QRect& roi, const cv::Mat& image)
{
    // ROI 来自鼠标框选，可能贴边或反向拖动。先标准化，再限制到图像范围，
    // 从源头避免 OpenCV Mat(roi) 因越界抛异常。
    const QRect imageRect(0, 0, image.cols, image.rows);
    const QRect clipped = roi.normalized().intersected(imageRect);
    if (clipped.isEmpty()) {
        return {};
    }
    return cv::Rect(clipped.x(), clipped.y(), clipped.width(), clipped.height());
}

QVector<MarkerPoint2D> toMarkerPoints(const std::vector<Point2D>& markers,
                                      const cv::Rect& roi,
                                      int frameIndex)
{
    // findcircle 在 ROI 小图中工作，输出圆心仍是 ROI 局部坐标。
    // 匹配与标定都使用原图像素坐标，所以必须加回 ROI 左上角偏移。
    // 此时 id 还未知，等空间匹配和跨时刻匹配完成后再统一填写。
    QVector<MarkerPoint2D> points;
    points.reserve(static_cast<int>(markers.size()));
    for (const Point2D& marker : markers) {
        MarkerPoint2D point;
        point.frameIndex = frameIndex;
        point.x = marker.x + roi.x;
        point.y = marker.y + roi.y;
        point.type = marker.type;
        point.contourClosure = marker.contourClosure;
        points.append(point);
    }
    return points;
}

std::vector<MarkerMatchPoint> toMatchPoints(const QVector<MarkerPoint2D>& points)
{
    std::vector<MarkerMatchPoint> result;
    result.reserve(points.size());
    for (const MarkerPoint2D& point : points) {
        result.push_back({point.x, point.y, point.type});
    }
    return result;
}

bool pointOrder(const MarkerPoint2D& first, const MarkerPoint2D& second)
{
    // 第一次出现的新点按“从上到下、同一行从左到右”获得新 id。
    // 该顺序只负责确定编号，不参与后续匹配。
    if (first.y != second.y) {
        return first.y < second.y;
    }
    return first.x < second.x;
}

} // namespace

WorkflowResult OfflineWorkflow::setAlgorithmSettings(const AlgorithmSettings& settings)
{
    std::string error;
    if (!validateFindCircleParameters(settings.detection, &error)) {
        return {false, QString::fromStdString(error)};
    }
    if (!validateMarkerMatchParameters(settings.spatial, &error)
        || !validateMarkerMatchParameters(settings.temporal, &error)) {
        return {false, QString::fromStdString(error)};
    }
    if (!validateTemplateMatchParameters(settings.templateMatching)) {
        return {false, "模板匹配参数无效。"};
    }
    settings_ = settings;
    clearDetectionResults();
    return {true, "算法参数已应用，旧检测、位移和 PCA 结果已清空。"};
}

void OfflineWorkflow::reset()
{
    // reset 表示重新开始一次离线测量：输入、ROI、检测、匹配和位移都清空。
    pairs_.clear();
    calibrationFilePath_.clear();
    currentPairIndex_ = -1;
    leftRoi_ = QRect();
    rightRoi_ = QRect();
    clearDetectionResults();
}

void OfflineWorkflow::setImagePairs(const QVector<OfflineImagePair>& pairs)
{
    // 图片序列变化后，旧 id 继承链已经失去含义，必须从第一帧重新编号。
    // 标定文件可以继续复用，因此不在这里清空。
    pairs_ = pairs;
    currentPairIndex_ = pairs_.isEmpty() ? -1 : 0;
    leftRoi_ = QRect();
    rightRoi_ = QRect();
    clearDetectionResults();
}

WorkflowResult OfflineWorkflow::setCalibrationFile(const QString& filePath)
{
    const QFileInfo fileInfo(filePath);
    if (!fileInfo.exists() || !fileInfo.isFile()) {
        calibrationFilePath_.clear();
        clearDetectionResults();
        return {false, "标定参数文件不存在：" + filePath};
    }

    // 空间匹配的候选代价包含重投影误差，标定文件一旦变化，
    // 旧左右匹配和三维坐标都不能继续使用。
    const QString absolutePath = fileInfo.absoluteFilePath();
    if (calibrationFilePath_ != absolutePath) {
        calibrationFilePath_ = absolutePath;
        clearDetectionResults();
    }
    return {true, "已选择标定参数：" + calibrationFilePath_};
}

WorkflowResult OfflineWorkflow::selectPair(int index)
{
    if (index < 0 || index >= pairs_.size()) {
        currentPairIndex_ = -1;
        return {false, "请选择有效的图片组。"};
    }

    // 切换预览帧不会删除已经完成的整段序列结果。
    // 真正改变图像、ROI 或标定参数时，相关 setter 才会使结果失效。
    currentPairIndex_ = index;
    return {true, QString("已选择第 %1 组图片。").arg(index + 1)};
}

WorkflowResult OfflineWorkflow::setRoi(const QRect& roi)
{
    return setLeftRoi(roi);
}

WorkflowResult OfflineWorkflow::setLeftRoi(const QRect& roi)
{
    if (roi.width() <= 0 || roi.height() <= 0) {
        leftRoi_ = QRect();
        clearDetectionResults();
        return {false, "左图 ROI 无效，请重新框选。"};
    }

    leftRoi_ = roi.normalized();
    clearDetectionResults();
    return {true, QString("左图 ROI 已设置：x=%1, y=%2, w=%3, h=%4。")
                      .arg(leftRoi_.x())
                      .arg(leftRoi_.y())
                      .arg(leftRoi_.width())
                      .arg(leftRoi_.height())};
}

WorkflowResult OfflineWorkflow::setRightRoi(const QRect& roi)
{
    if (roi.width() <= 0 || roi.height() <= 0) {
        rightRoi_ = QRect();
        clearDetectionResults();
        return {false, "右图 ROI 无效，请重新框选。"};
    }

    rightRoi_ = roi.normalized();
    clearDetectionResults();
    return {true, QString("右图 ROI 已设置：x=%1, y=%2, w=%3, h=%4。")
                      .arg(rightRoi_.x())
                      .arg(rightRoi_.y())
                      .arg(rightRoi_.width())
                      .arg(rightRoi_.height())};
}

WorkflowResult OfflineWorkflow::detectCurrentPair()
{
    const WorkflowResult ready = validateCurrentPairReady();
    if (!ready.ok) {
        return ready;
    }

    StereoMatchContext stereoContext;
    const WorkflowResult calibration = loadStereoMatchContext(&stereoContext);
    if (!calibration.ok) {
        return calibration;
    }

    clearDetectionResults();
    MatchedFrame frame;
    const WorkflowResult detection = runMarkerDetectionForPair(
        pairs_[currentPairIndex_],
        currentPairIndex_,
        stereoContext,
        nullptr,
        &frame);
    if (!detection.ok) {
        return detection;
    }

    matchedFrames_.append(frame);
    return finishDetection(detection.message);
}

WorkflowResult OfflineWorkflow::detectAllPairs()
{
    // 批处理严格按 pairs_ 的自然文件顺序运行：
    // 每一帧先做 L-R 空间匹配；首个成功帧建立固定时序参考，后续所有
    // 成功帧都直接与该参考帧左点匹配，不因中间某帧局部漏检而丢失参考 ID。
    if (pairs_.isEmpty()) {
        return {false, "没有可检测的图片组，请先选择数据目录。"};
    }
    if (!hasRoi()) {
        return {false, "请先选取左图 ROI，再检测全部图片。"};
    }

    StereoMatchContext stereoContext;
    const WorkflowResult calibration = loadStereoMatchContext(&stereoContext);
    if (!calibration.ok) {
        return calibration;
    }

    clearDetectionResults();
    QStringList failures;
    int rawPairCount = 0;
    for (int frameIndex = 0; frameIndex < pairs_.size(); ++frameIndex) {
        MatchedFrame frame;
        const MatchedFrame* temporalReference = matchedFrames_.isEmpty()
            ? nullptr
            : &matchedFrames_.first();
        const WorkflowResult detection = runMarkerDetectionForPair(
            pairs_[frameIndex],
            frameIndex,
            stereoContext,
            temporalReference,
            &frame);
        if (!detection.ok) {
            failures.append(QString("第 %1 帧：%2").arg(frameIndex + 1).arg(detection.message));
            continue;
        }
        rawPairCount += frame.leftPoints.size();
        matchedFrames_.append(frame);
    }
    if (matchedFrames_.isEmpty()) {
        return {false, "批量检测失败：没有任何帧得到有效的左右空间匹配。"};
    }

    QString message = QString(
        "批量检测与匹配完成：成功 %1 / %2 帧，得到 %3 个左右点对；"
        "编号已按首个成功帧固定参考继承，结果按帧号和编号排序。")
                          .arg(matchedFrames_.size())
                          .arg(pairs_.size())
                          .arg(rawPairCount);
    if (!failures.isEmpty()) {
        message += " 失败摘要：" + failures.mid(0, 3).join("；");
        if (failures.size() > 3) {
            message += QString("；另有 %1 帧失败").arg(failures.size() - 3);
        }
    }
    return finishDetection(message);
}

WorkflowResult OfflineWorkflow::finishDetection(const QString& detectionMessage)
{
    rebuildFlattenedPointLists();
    const auto displacement = reconstructDisplacement();
    return {displacement.ok, detectionMessage + "\n" + displacement.message};
}

WorkflowResult OfflineWorkflow::reconstructDisplacement()
{
    if (!hasDetections()) {
        return {false, "没有已匹配的左右标志点，请先检测单组或全部图片。"};
    }

    // 三维坐标已经在空间匹配计算重投影误差时得到，这一步只负责按 id
    // 找到参考坐标并做帧间相减，不再错误地把“到原点距离”称为位移。
    return runReconstructionFromMatchedFrames();
}

WorkflowResult OfflineWorkflow::calculatePcaAmplitude()
{
    if (!hasDisplacementResults()) {
        return {false, "没有位移数据，请先计算三维位移。"};
    }

    // 计算全部有效轨迹的共享最大方差方向；这不是结构模态识别：
    //   1. 按 id 收集每个标志点随时间变化的三维位移；
    //   2. 每条轨迹分别减去自己的时间均值，避免不同零点或静态偏置污染协方差；
    //   3. 把全部中心化后的样本共同累加为 3x3 协方差矩阵；
    //   4. 最大特征值的平方根是 RMS 振幅，最大特征向量是振动方向。
    //
    // 漏点不会导致不同标志点按错误帧下标相减：每条轨迹只使用它实际存在的帧。
    // 只有一个观测的轨迹无法描述振动，因此不进入 PCA。
    std::map<int, std::vector<Eigen::Vector3d>> trajectories;
    for (const DisplacementResult& result : displacementResults_) {
        trajectories[result.id].emplace_back(result.x, result.y, result.z);
    }

    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    int markerCount = 0;
    int observationCount = 0;
    for (const auto& trajectoryEntry : trajectories) {
        const std::vector<Eigen::Vector3d>& samples = trajectoryEntry.second;
        if (samples.size() < 2) {
            continue;
        }

        Eigen::Vector3d mean = Eigen::Vector3d::Zero();
        for (const Eigen::Vector3d& sample : samples) {
            mean += sample;
        }
        mean /= static_cast<double>(samples.size());

        for (const Eigen::Vector3d& sample : samples) {
            const Eigen::Vector3d centered = sample - mean;
            covariance += centered * centered.transpose();
        }
        ++markerCount;
        observationCount += static_cast<int>(samples.size());
    }

    if (markerCount == 0 || observationCount < 2) {
        hasPcaAmplitudeResult_ = false;
        pcaAmplitudeResult_ = PcaAmplitudeResult();
        return {false, "有效轨迹不足：至少需要一个标志点在两个或更多帧中有位移数据。"};
    }

    // 参考程序使用总体协方差定义 C/(N*T)，这里相应除以实际有效观测数。
    covariance /= static_cast<double>(observationCount);
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
    if (solver.info() != Eigen::Success) {
        hasPcaAmplitudeResult_ = false;
        pcaAmplitudeResult_ = PcaAmplitudeResult();
        return {false, "PCA 特征分解失败，位移数据可能包含无效数值。"};
    }

    const Eigen::Vector3d eigenvalues = solver.eigenvalues();
    Eigen::Index maximumIndex = 0;
    const double maximumEigenvalue = std::max(
        0.0, eigenvalues.maxCoeff(&maximumIndex));
    Eigen::Vector3d direction = solver.eigenvectors().col(maximumIndex);

    // 特征向量的 e 与 -e 表示同一条轴。固定符号后，报告不会在重复计算时
    // 无意义地正负翻转。零振动时方向没有物理意义，明确报告为 (0,0,0)。
    constexpr double kDirectionEpsilon = 1e-12;
    if (maximumEigenvalue <= kDirectionEpsilon
        || !direction.allFinite()) {
        direction.setZero();
    } else {
        Eigen::Index dominantComponent = 0;
        direction.cwiseAbs().maxCoeff(&dominantComponent);
        if (direction(dominantComponent) < 0.0) {
            direction = -direction;
        }
        direction.normalize();
    }

    const double rmsAmplitude = std::sqrt(maximumEigenvalue);
    const Eigen::Vector3d amplitudeVector = rmsAmplitude * direction;
    const double totalVariance = std::max(0.0, eigenvalues.sum());

    pcaAmplitudeResult_.rmsAmplitude = rmsAmplitude;
    pcaAmplitudeResult_.directionX = direction.x();
    pcaAmplitudeResult_.directionY = direction.y();
    pcaAmplitudeResult_.directionZ = direction.z();
    pcaAmplitudeResult_.amplitudeX = amplitudeVector.x();
    pcaAmplitudeResult_.amplitudeY = amplitudeVector.y();
    pcaAmplitudeResult_.amplitudeZ = amplitudeVector.z();
    pcaAmplitudeResult_.explainedVarianceRatio =
        totalVariance > kDirectionEpsilon
            ? maximumEigenvalue / totalVariance
            : 0.0;
    pcaAmplitudeResult_.markerCount = markerCount;
    pcaAmplitudeResult_.observationCount = observationCount;
    hasPcaAmplitudeResult_ = true;

    const QString directionText = direction.isZero(kDirectionEpsilon)
        ? QString("(0, 0, 0)，静止数据没有可定义的主方向")
        : QString("(%1, %2, %3)")
              .arg(direction.x(), 0, 'f', 6)
              .arg(direction.y(), 0, 'f', 6)
              .arg(direction.z(), 0, 'f', 6);
    return {
        true,
        QString("单模态 PCA 完成：RMS 振幅 %1 mm，方向 %2，主模态方差贡献率 %3%。")
            .arg(rmsAmplitude, 0, 'f', 6)
            .arg(directionText)
            .arg(pcaAmplitudeResult_.explainedVarianceRatio * 100.0, 0, 'f', 2)
    };
}

WorkflowResult OfflineWorkflow::calculateDisplacementAnalysis()
{
    QString error;
    if (!analyzeDisplacement(displacementResults_, &displacementAnalysisResult_, &error)) {
        return {false, error};
    }
    return {true, QString("位移分析完成：%1 个相邻帧位移，平均 %2 mm，最大 %3 mm；跳过 %4 处缺帧间隔。")
                      .arg(displacementAnalysisResult_.steps.size())
                      .arg(displacementAnalysisResult_.meanStep, 0, 'f', 6)
                      .arg(displacementAnalysisResult_.maximumStep, 0, 'f', 6)
                      .arg(displacementAnalysisResult_.skippedGapCount)};
}

WorkflowResult OfflineWorkflow::exportCsv(const QString& filePath) const
{
    if (!hasDisplacementResults()) {
        return {false, "没有可导出的位移结果，请先计算三维位移。"};
    }

    QSaveFile file(filePath);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
        return {false, "CSV 文件无法写入：" + filePath};
    }

    QTextStream stream(&file);
    stream.setCodec("UTF-8");
    stream.setGenerateByteOrderMark(true);

    // 导出格式与界面一致：一行代表一个物理标志点，后续各列按帧号排列。
    // 位移单元格带逗号，所以必须用双引号包围，保证标准 CSV 软件不会拆列。
    QSet<int> markerIds;
    // 报告覆盖输入序列的第 1..n 帧；整帧检测失败时对应单元格留空。
    int maximumFrameIndex = pairs_.size() - 1;
    QHash<int, QHash<int, DisplacementResult>> resultByMarkerAndFrame;
    for (const DisplacementResult& result : displacementResults_) {
        markerIds.insert(result.id);
        maximumFrameIndex = std::max(maximumFrameIndex, result.frameIndex);
        resultByMarkerAndFrame[result.id].insert(result.frameIndex, result);
    }
    QList<int> sortedMarkerIds = markerIds.values();
    std::sort(sortedMarkerIds.begin(), sortedMarkerIds.end());

    stream << "标志点序号";
    for (int frameIndex = 0; frameIndex <= maximumFrameIndex; ++frameIndex) {
        stream << ",第" << frameIndex + 1 << "帧位移(mm)";
    }
    stream << '\n';

    for (int markerId : sortedMarkerIds) {
        stream << markerId;
        const QHash<int, DisplacementResult>& frameResults =
            resultByMarkerAndFrame[markerId];
        for (int frameIndex = 0; frameIndex <= maximumFrameIndex; ++frameIndex) {
            if (!frameResults.contains(frameIndex)) {
                stream << ',';
                continue;
            }
            const DisplacementResult result = frameResults.value(frameIndex);
            stream << ",\"("
                   << QString::number(result.x, 'f', 6) << ','
                   << QString::number(result.y, 'f', 6) << ','
                   << QString::number(result.z, 'f', 6) << ")\"";
        }
        stream << '\n';
    }

    if (hasPcaAmplitudeResult_) {
        stream << "\n单模态PCA振动报告\n";
        stream << "RMS振幅(mm),方向X,方向Y,方向Z,振幅向量X(mm),振幅向量Y(mm),"
                  "振幅向量Z(mm),方差贡献率\n";
        stream << pcaAmplitudeResult_.rmsAmplitude << ','
               << pcaAmplitudeResult_.directionX << ','
               << pcaAmplitudeResult_.directionY << ','
               << pcaAmplitudeResult_.directionZ << ','
               << pcaAmplitudeResult_.amplitudeX << ','
               << pcaAmplitudeResult_.amplitudeY << ','
               << pcaAmplitudeResult_.amplitudeZ << ','
               << pcaAmplitudeResult_.explainedVarianceRatio << '\n';
    }

    if (hasDisplacementAnalysisResult()) {
        const auto& analysis = displacementAnalysisResult_;
        stream << "\n位移分析（仅相邻帧）\n";
        stream << "标志点序号,起始帧,结束帧,ΔX(mm),ΔY(mm),ΔZ(mm),位移量(mm)\n";
        for (const auto& step : analysis.steps) {
            stream << step.id << ',' << step.fromFrame + 1 << ',' << step.toFrame + 1 << ','
                   << QString::number(step.x, 'f', 6) << ','
                   << QString::number(step.y, 'f', 6) << ','
                   << QString::number(step.z, 'f', 6) << ','
                   << QString::number(step.magnitude, 'f', 6) << '\n';
        }
        stream << "\n平均帧间位移(mm),最大帧间位移(mm),整体空间线性度(%),正交偏差RMS(mm),跳过缺帧间隔数\n";
        stream << analysis.meanStep << ',' << analysis.maximumStep << ',';
        if (analysis.hasLinearity) {
            stream << analysis.linearity * 100.0 << ',' << analysis.orthogonalRms;
        } else {
            stream << "未定义（静止轨迹）,";
        }
        stream << ',' << analysis.skippedGapCount << '\n';
    }

    stream.flush();
    if (stream.status() != QTextStream::Ok || !file.commit()) {
        return {false, "CSV 写入失败：" + filePath};
    }
    return {true, "CSV 导出完成：" + QFileInfo(filePath).absoluteFilePath()};
}

bool OfflineWorkflow::hasPairs() const
{
    return !pairs_.isEmpty();
}

bool OfflineWorkflow::hasCurrentPair() const
{
    return currentPairIndex_ >= 0 && currentPairIndex_ < pairs_.size();
}

bool OfflineWorkflow::hasRoi() const
{
    return hasLeftRoi();
}

bool OfflineWorkflow::hasLeftRoi() const
{
    return leftRoi_.isValid() && leftRoi_.width() > 0 && leftRoi_.height() > 0;
}

bool OfflineWorkflow::hasRightRoi() const
{
    return rightRoi_.isValid() && rightRoi_.width() > 0 && rightRoi_.height() > 0;
}

bool OfflineWorkflow::hasCalibrationFile() const
{
    return !calibrationFilePath_.isEmpty();
}

bool OfflineWorkflow::hasDetections() const
{
    return !matchedFrames_.isEmpty()
        && !leftPoints_.isEmpty()
        && leftPoints_.size() == rightPoints_.size();
}

bool OfflineWorkflow::hasDisplacementResults() const
{
    return !displacementResults_.isEmpty();
}

bool OfflineWorkflow::hasPcaAmplitudeResult() const
{
    return hasPcaAmplitudeResult_;
}

int OfflineWorkflow::currentPairIndex() const
{
    return currentPairIndex_;
}

QString OfflineWorkflow::calibrationFilePath() const
{
    return calibrationFilePath_;
}

QRect OfflineWorkflow::roi() const
{
    return leftRoi_;
}

QRect OfflineWorkflow::leftRoi() const
{
    return leftRoi_;
}

QRect OfflineWorkflow::rightRoi() const
{
    return rightRoi_;
}

QVector<MarkerPoint2D> OfflineWorkflow::leftPoints() const
{
    return leftPoints_;
}

QVector<MarkerPoint2D> OfflineWorkflow::rightPoints() const
{
    return rightPoints_;
}

QVector<DisplacementResult> OfflineWorkflow::displacementResults() const
{
    return displacementResults_;
}

PcaAmplitudeResult OfflineWorkflow::pcaAmplitudeResult() const
{
    return pcaAmplitudeResult_;
}

WorkflowResult OfflineWorkflow::validateCurrentPairReady() const
{
    if (!hasCurrentPair()) {
        return {false, "请先加载一组左右图片。"};
    }
    if (!hasRoi()) {
        return {false, "请先手动选取左图 ROI。"};
    }
    if (!hasCalibrationFile()) {
        return {false, "空间匹配包含重投影误差，请先选择标定参数文件。"};
    }
    return {true, "当前图片组可检测。"};
}

WorkflowResult OfflineWorkflow::loadStereoMatchContext(StereoMatchContext* context) const
{
    if (context == nullptr) {
        return {false, "内部错误：空间匹配上下文为空。"};
    }
    if (!hasCalibrationFile()) {
        return {false, "空间匹配包含重投影误差，请先选择标定参数文件。"};
    }

    double projectionLeft[12] = {0.0};
    double projectionRight[12] = {0.0};
    StereoCameraParameters cameraParameters;
    if (!load_camerapara(toLocalPath(calibrationFilePath_),
                         projectionLeft,
                         projectionRight,
                         &cameraParameters)) {
        return {false, "标定参数读取失败：" + calibrationFilePath_};
    }

    context->cameraParameters = cameraParameters;
    std::copy_n(projectionLeft, 12, context->projectionLeft.begin());
    std::copy_n(projectionRight, 12, context->projectionRight.begin());
    return {true, "标定参数已加载。"};
}

WorkflowResult OfflineWorkflow::runMarkerDetectionForPair(
    const OfflineImagePair& pair,
    int frameIndex,
    const StereoMatchContext& stereoContext,
    const MatchedFrame* temporalReferenceFrame,
    MatchedFrame* outputFrame)
{
    if (outputFrame == nullptr) {
        return {false, "内部错误：帧匹配输出为空。"};
    }

    // 单帧完整流程：
    // 1. 读取 L/R 灰度图；
    // 2. 左图使用手选 ROI，右图使用手选 ROI 或模板匹配 ROI；
    // 3. 两侧分别调用 findcircle，得到圆心、三分类和闭合状态；
    // 4. 用 SpatialStereo 模式做一次对称 kNN + Hungarian；
    // 5. 若已建立首个成功帧参考，再用 Temporal 模式继承该参考中的 id；
    // 6. 保存已配对的左右点和空间匹配产生的三维坐标。
    cv::Mat leftImage = cv::imread(toLocalPath(pair.leftImagePath), cv::IMREAD_GRAYSCALE);
    cv::Mat rightImage = cv::imread(toLocalPath(pair.rightImagePath), cv::IMREAD_GRAYSCALE);
    if (leftImage.empty() || rightImage.empty()) {
        return {false, "图片读取失败：" + pair.leftImagePath + " / " + pair.rightImagePath};
    }

    const cv::Rect leftRoi = toClampedCvRect(leftRoi_, leftImage);
    if (leftRoi.empty()) {
        return {false, "左图 ROI 超出图像范围或为空。"};
    }

    const cv::Mat leftRoiImage = leftImage(leftRoi);

    cv::Rect rightRoi;
    QString rightRoiSource;
    if (hasRightRoi()) {
        rightRoi = toClampedCvRect(rightRoi_, rightImage);
        rightRoiSource = "手动右图 ROI";
        if (rightRoi.empty()) {
            return {false, "右图 ROI 超出图像范围或为空。"};
        }
    } else {
        rightRoi = matchTemplateCUDA(rightImage, leftRoiImage, nullptr, nullptr, settings_.templateMatching);
        rightRoiSource = "模板匹配 ROI";
        if (rightRoi.empty()) {
            return {false, "模板匹配失败：未能在右图找到对应 ROI。"};
        }
    }
    rightRoi &= cv::Rect(0, 0, rightImage.cols, rightImage.rows);
    if (rightRoi.empty()) {
        return {false, "右图 ROI 无效，无法裁剪检测区域。"};
    }

    const cv::Mat rightRoiImage = rightImage(rightRoi);

    // 当前调用只读取已经应用的参数快照。默认值沿用原离线流程。
    std::vector<Point2D> leftMarkers;
    std::vector<Point2D> rightMarkers;
    const int leftCount = findcircle(
        leftRoiImage, settings_.detection, leftMarkers);
    const int rightCount = findcircle(
        rightRoiImage, settings_.detection, rightMarkers);
    if (leftCount <= 0 || rightCount <= 0
        || leftMarkers.empty() || rightMarkers.empty()) {
        return {false, QString("标志点识别失败：左图 %1 点，右图 %2 点。")
                           .arg(leftCount)
                           .arg(rightCount)};
    }

    const QVector<MarkerPoint2D> leftDetected =
        toMarkerPoints(leftMarkers, leftRoi, frameIndex);
    const QVector<MarkerPoint2D> rightDetected =
        toMarkerPoints(rightMarkers, rightRoi, frameIndex);
    const MarkerMatchResult spatial = matchMarkerPoints(
        toMatchPoints(leftDetected),
        toMatchPoints(rightDetected),
        MarkerMatchMode::SpatialStereo,
        settings_.spatial,
        &stereoContext);
    if (!spatial.ok) {
        return {false, "左右空间匹配失败：" + QString::fromStdString(spatial.message)};
    }
    if (spatial.pairs.empty()) {
        return {false, "左右空间匹配没有保留任何点对。"};
    }

    struct Observation
    {
        MarkerPoint2D left;
        MarkerPoint2D right;
        cv::Point3d position;
        double maximumReprojectionError = 0.0;
    };
    std::vector<Observation> observations;
    observations.reserve(spatial.pairs.size());
    for (const MarkerMatchPair& pairMatch : spatial.pairs) {
        if (!pairMatch.hasReconstruction) {
            continue;
        }
        Observation observation;
        observation.left = leftDetected[pairMatch.sourceIndex];
        observation.right = rightDetected[pairMatch.targetIndex];
        observation.position = pairMatch.reconstruction.position;
        observation.maximumReprojectionError = std::max(
            pairMatch.reconstruction.leftReprojectionError,
            pairMatch.reconstruction.rightReprojectionError);
        observations.push_back(observation);
    }
    if (observations.empty()) {
        return {false, "左右空间匹配结果没有有效三维坐标。"};
    }

    int inheritedCount = 0;
    if (temporalReferenceFrame != nullptr
        && !temporalReferenceFrame->leftPoints.isEmpty()) {
        QVector<MarkerPoint2D> currentLeftPoints;
        currentLeftPoints.reserve(static_cast<int>(observations.size()));
        for (const Observation& observation : observations) {
            currentLeftPoints.append(observation.left);
        }

        // 时间模式只比较“首个成功帧左图”和“当前帧左图”。固定参考不会因
        // 中间帧漏掉某个首帧点而删除其身份，因此该点重现时仍可恢复首帧 id。
        // 它仍使用同一套三分类、归一化邻距和邻域夹角，但不使用重投影项，
        // 也没有速度、方向或帧率假设。首帧不存在的新点没有固定参考身份，
        // 当前实现仍会在每次未匹配时为其分配新的 id。
        const MarkerMatchResult temporal = matchMarkerPoints(
            toMatchPoints(temporalReferenceFrame->leftPoints),
            toMatchPoints(currentLeftPoints),
            MarkerMatchMode::Temporal, settings_.temporal);
        if (!temporal.ok) {
            return {false, "跨时刻匹配失败：" + QString::fromStdString(temporal.message)};
        }
        for (const MarkerMatchPair& pairMatch : temporal.pairs) {
            const int inheritedId =
                temporalReferenceFrame->leftPoints[pairMatch.sourceIndex].id;
            observations[pairMatch.targetIndex].left.id = inheritedId;
            observations[pairMatch.targetIndex].right.id = inheritedId;
            ++inheritedCount;
        }
    }

    // 第一帧的全部点，以及时间匹配未覆盖的新点，都获得新的全局 id。
    // 先按图像位置排序再编号，使同一输入下的编号稳定且易于人工核对。
    std::vector<int> newPointIndices;
    for (int i = 0; i < static_cast<int>(observations.size()); ++i) {
        if (observations[i].left.id == 0) {
            newPointIndices.push_back(i);
        }
    }
    std::sort(newPointIndices.begin(), newPointIndices.end(),
              [&observations](int first, int second) {
                  return pointOrder(observations[first].left,
                                    observations[second].left);
              });
    for (int index : newPointIndices) {
        const int newId = nextMarkerId_++;
        observations[index].left.id = newId;
        observations[index].right.id = newId;
    }

    std::sort(observations.begin(), observations.end(),
              [](const Observation& first, const Observation& second) {
                  return first.left.id < second.left.id;
              });

    outputFrame->frameIndex = frameIndex;
    outputFrame->leftPoints.clear();
    outputFrame->rightPoints.clear();
    outputFrame->positions.clear();
    outputFrame->maximumReprojectionError = 0.0;
    outputFrame->leftPoints.reserve(static_cast<int>(observations.size()));
    outputFrame->rightPoints.reserve(static_cast<int>(observations.size()));
    outputFrame->positions.reserve(static_cast<int>(observations.size()));
    for (const Observation& observation : observations) {
        outputFrame->leftPoints.append(observation.left);
        outputFrame->rightPoints.append(observation.right);
        outputFrame->positions.append(observation.position);
        outputFrame->maximumReprojectionError = std::max(
            outputFrame->maximumReprojectionError,
            observation.maximumReprojectionError);
    }

    return {
        true,
        QString("第 %1 帧完成：左/右识别 %2/%3 点，空间匹配保留 %4 对"
                "（左未匹配 %5、右未匹配 %6），时间继承 %7 个、新增 %8 个；"
                "右 ROI 来源：%9。")
            .arg(frameIndex + 1)
            .arg(leftMarkers.size())
            .arg(rightMarkers.size())
            .arg(observations.size())
            .arg(spatial.unmatchedSourceIndices.size())
            .arg(spatial.unmatchedTargetIndices.size())
            .arg(inheritedCount)
            .arg(newPointIndices.size())
            .arg(rightRoiSource)
    };
}

WorkflowResult OfflineWorkflow::runReconstructionFromMatchedFrames()
{
    // 每个 id 的第一次三维坐标定义为参考位置。后续同 id 的位移为：
    // delta(frame,id) = position(frame,id) - firstPosition(id)。
    // 如果漏点后重新出现且时间匹配仍继承同一 id，会继续使用原参考位置；
    // 新出现、无法继承的 id 在它自己的首帧位移为 0。
    QHash<int, cv::Point3d> referencePositions;
    displacementResults_.clear();
    displacementAnalysisResult_ = {};
    hasPcaAmplitudeResult_ = false;
    pcaAmplitudeResult_ = PcaAmplitudeResult();

    int observationCount = 0;
    double maximumReprojectionError = 0.0;
    for (const MatchedFrame& frame : matchedFrames_) {
        if (frame.leftPoints.size() != frame.positions.size()) {
            displacementResults_.clear();
            displacementAnalysisResult_ = {};
            return {false, QString("第 %1 帧内部点数与三维坐标数不一致。")
                               .arg(frame.frameIndex + 1)};
        }
        maximumReprojectionError = std::max(
            maximumReprojectionError, frame.maximumReprojectionError);

        for (int index = 0; index < frame.leftPoints.size(); ++index) {
            const MarkerPoint2D& marker = frame.leftPoints[index];
            const cv::Point3d& current = frame.positions[index];
            if (!referencePositions.contains(marker.id)) {
                referencePositions.insert(marker.id, current);
            }
            const cv::Point3d reference = referencePositions.value(marker.id);
            const cv::Point3d delta = current - reference;

            DisplacementResult result;
            result.frameIndex = frame.frameIndex;
            result.id = marker.id;
            result.x = delta.x;
            result.y = delta.y;
            result.z = delta.z;
            result.magnitude = qSqrt(
                delta.x * delta.x + delta.y * delta.y + delta.z * delta.z);
            displacementResults_.append(result);
            ++observationCount;
        }
    }

    std::sort(displacementResults_.begin(), displacementResults_.end(),
              [](const DisplacementResult& first, const DisplacementResult& second) {
                  if (first.frameIndex != second.frameIndex) {
                      return first.frameIndex < second.frameIndex;
                  }
                  return first.id < second.id;
              });

    return {
        !displacementResults_.isEmpty(),
        QString("三维位移完成：%1 个成功帧、%2 条观测；"
                "每个编号以第一次出现的三维坐标为零点，最大重投影误差 %3 px。")
            .arg(matchedFrames_.size())
            .arg(observationCount)
            .arg(maximumReprojectionError, 0, 'f', 4)
    };
}

void OfflineWorkflow::clearDetectionResults()
{
    matchedFrames_.clear();
    nextMarkerId_ = 1;
    leftPoints_.clear();
    rightPoints_.clear();
    displacementResults_.clear();
    displacementAnalysisResult_ = {};
    hasPcaAmplitudeResult_ = false;
    pcaAmplitudeResult_ = PcaAmplitudeResult();
}

void OfflineWorkflow::rebuildFlattenedPointLists()
{
    leftPoints_.clear();
    rightPoints_.clear();
    displacementResults_.clear();
    displacementAnalysisResult_ = {};
    hasPcaAmplitudeResult_ = false;
    pcaAmplitudeResult_ = PcaAmplitudeResult();
    for (const MatchedFrame& frame : matchedFrames_) {
        for (const MarkerPoint2D& point : frame.leftPoints) {
            leftPoints_.append(point);
        }
        for (const MarkerPoint2D& point : frame.rightPoints) {
            rightPoints_.append(point);
        }
    }
}
