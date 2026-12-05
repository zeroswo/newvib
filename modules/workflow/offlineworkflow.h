#ifndef OFFLINEWORKFLOW_H
#define OFFLINEWORKFLOW_H

#include "findcircle.h"
#include "algorithmsettings.h"
#include "markermatcher.h"
#include "displacementanalysis.h"

#include <QRect>
#include <QString>
#include <QVector>

struct OfflineImagePair
{
    QString leftImagePath;
    QString rightImagePath;
};

struct MarkerPoint2D
{
    // frameIndex 从 0 开始，界面和 CSV 中显示时加 1。
    // id 是跨帧继承的标志点编号：同一编号在不同帧代表同一个物理标志点。
    int frameIndex = 0;
    int id = 0;
    double x = 0.0;
    double y = 0.0;

    // 三分类与最终轮廓闭合状态由 findcircle 原样传递。
    // 当前匹配只使用 type；闭合状态保留给诊断和后续扩展。
    EllipseMarkerType type = EllipseMarkerType::ClockwiseSingleEllipse;
    MarkerContourClosure contourClosure;
};

struct DisplacementResult
{
    int frameIndex = 0;
    int id = 0;

    // x/y/z 的单位为 mm，表示当前三维坐标减去该 id 第一次出现时的坐标。
    // 前提是双目标定文件中的平移向量也使用 mm。
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double magnitude = 0.0;
};

struct PcaAmplitudeResult
{
    // 参考 vibcalulate.cpp：sqrt(最大特征值) 是主模态 RMS 振幅，单位 mm。
    double rmsAmplitude = 0.0;

    // 主特征向量是单位方向。特征向量正负等价；实现中会固定符号，
    // 让绝对值最大的分量非负，以便不同运行之间更容易比较。
    double directionX = 0.0;
    double directionY = 0.0;
    double directionZ = 0.0;

    // RMS 振幅向量 = rmsAmplitude * direction，单位 mm。
    double amplitudeX = 0.0;
    double amplitudeY = 0.0;
    double amplitudeZ = 0.0;

    // 最大特征值占三个特征值之和的比例，用于判断“单一模态”假设是否合理。
    double explainedVarianceRatio = 0.0;
    int markerCount = 0;
    int observationCount = 0;
};

struct WorkflowResult
{
    bool ok = false;
    QString message;
};

class OfflineWorkflow
{
public:
    void reset();
    WorkflowResult setAlgorithmSettings(const AlgorithmSettings& settings);
    void setImagePairs(const QVector<OfflineImagePair>& pairs);
    WorkflowResult setCalibrationFile(const QString& filePath);
    WorkflowResult selectPair(int index);
    WorkflowResult setRoi(const QRect& roi);
    WorkflowResult setLeftRoi(const QRect& roi);
    WorkflowResult setRightRoi(const QRect& roi);

    WorkflowResult detectCurrentPair();
    WorkflowResult detectAllPairs();
    WorkflowResult reconstructDisplacement();
    WorkflowResult calculatePcaAmplitude();
    WorkflowResult calculateDisplacementAnalysis();
    WorkflowResult exportCsv(const QString& filePath) const;

    bool hasPairs() const;
    bool hasCurrentPair() const;
    bool hasRoi() const;
    bool hasLeftRoi() const;
    bool hasRightRoi() const;
    bool hasCalibrationFile() const;
    bool hasDetections() const;
    bool hasDisplacementResults() const;
    bool hasPcaAmplitudeResult() const;

    int currentPairIndex() const;
    QString calibrationFilePath() const;
    QRect roi() const;
    QRect leftRoi() const;
    QRect rightRoi() const;
    QVector<MarkerPoint2D> leftPoints() const;
    QVector<MarkerPoint2D> rightPoints() const;
    QVector<DisplacementResult> displacementResults() const;
    PcaAmplitudeResult pcaAmplitudeResult() const;
    bool hasDisplacementAnalysisResult() const { return !displacementAnalysisResult_.steps.isEmpty(); }
    DisplacementAnalysisResult displacementAnalysisResult() const { return displacementAnalysisResult_; }

private:
    // 每个成功帧只保留“已通过空间匹配”的左右点对和对应三维坐标。
    // 三个数组按同一下标对应，并在写入前按 marker id 升序排列。
    struct MatchedFrame
    {
        int frameIndex = 0;
        QVector<MarkerPoint2D> leftPoints;
        QVector<MarkerPoint2D> rightPoints;
        QVector<cv::Point3d> positions;
        double maximumReprojectionError = 0.0;
    };

    WorkflowResult validateCurrentPairReady() const;
    WorkflowResult loadStereoMatchContext(StereoMatchContext* context) const;
    WorkflowResult runMarkerDetectionForPair(
        const OfflineImagePair& pair,
        int frameIndex,
        const StereoMatchContext& stereoContext,
        const MatchedFrame* temporalReferenceFrame,
        MatchedFrame* outputFrame);
    WorkflowResult runReconstructionFromMatchedFrames();
    WorkflowResult finishDetection(const QString& detectionMessage);
    void clearDetectionResults();
    void rebuildFlattenedPointLists();

    AlgorithmSettings settings_;
    QVector<OfflineImagePair> pairs_;
    QString calibrationFilePath_;
    int currentPairIndex_ = -1;
    QRect leftRoi_;
    QRect rightRoi_;

    QVector<MatchedFrame> matchedFrames_;
    int nextMarkerId_ = 1;

    // 扁平数组保持旧公开接口可用；顺序固定为 frameIndex，再按 id。
    QVector<MarkerPoint2D> leftPoints_;
    QVector<MarkerPoint2D> rightPoints_;
    QVector<DisplacementResult> displacementResults_;
    PcaAmplitudeResult pcaAmplitudeResult_;
    DisplacementAnalysisResult displacementAnalysisResult_;
    bool hasPcaAmplitudeResult_ = false;
};

#endif // OFFLINEWORKFLOW_H
