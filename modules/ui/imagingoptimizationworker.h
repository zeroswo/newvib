#ifndef IMAGINGOPTIMIZATIONWORKER_H
#define IMAGINGOPTIMIZATIONWORKER_H
#include "adaptiveroi.h"
#include "algorithmsettings.h"
#include <QObject>
#include <QImage>
#include <QElapsedTimer>
#include <QJsonObject>
#include <QMutex>
#include <QRect>
#include <QStringList>
#include <QWaitCondition>
#include <atomic>
#include <memory>
class CameraController;
class LensController;
// Shared independently of QObject lifetime: late camera frames cannot touch a deleted worker.
class OptimizationFrameBuffer
{
  public:
    void submitFrame(int side, const QImage &image);
    void requestCancel();

  private:
    friend class ImagingOptimizationWorker;
    QMutex mutex_;
    QWaitCondition condition_;
    std::array<QImage, 2> frames_;
    std::array<quint64, 2> generation_{};
    std::atomic_bool cancel_{false};
};
class ImagingOptimizationWorker : public QObject
{
    Q_OBJECT
  public:
    ImagingOptimizationWorker(std::array<CameraController *, 2> cameras, int count,
                              std::array<quint32, 2> indices, std::array<QString, 2> serials,
                              autoimaging::OptimizationParameters parameters,
                              AlgorithmSettings algorithms, autoimaging::AfCalibrations models,
                              std::shared_ptr<OptimizationFrameBuffer> buffer);
    ~ImagingOptimizationWorker() override;
  public slots:
    void run();
  signals:
    void phaseChanged(const QString &message);
    void evaluationReady(const QString &message);
    void sampleReady(const QJsonObject &sample);
    void samplingFinished(const QString &runId, const QString &outcome, qint64 elapsedMs);
    void succeeded(const QString &summary);
    void failed(const QString &message);
    void cancelled(const QString &message);
    void finished();
    void optimized(int zoom, int focus, int iris, double exposure);
    void roiChanged(const QRect &left, const QRect &right, int afIndex);

  private:
    friend struct ImagingOptimizationTestAccess;
    void checkCancelled() const;
    [[noreturn]] void fail(const QString &text) const;
    void execute();
    void initializeLenses();
    QStringList readBackParameters();
    autoimaging::IntegerSearchResult coarse(int index,
                                            const std::vector<autoimaging::AeEntry> &table,
                                            const QString &label);
    void applyAf(int index);
    void applyAe(const autoimaging::AeEntry &entry);
    std::array<cv::Mat, 2> waitFreshFrames();
    double evaluateSample(const QString &phase, const QString &metricName, int afIndex, int aeIndex,
                          const std::function<void()> &prepare,
                          const std::function<double(const cv::Mat &)> &metric,
                          bool discoverRoi = false,
                          autoimaging::RoiCheckPhase roiPhase = autoimaging::RoiCheckPhase::Autofocus,
                          int evaluationCount = 0, const QString &purpose = QStringLiteral("search"));
    double score(const std::array<cv::Mat, 2> &images,
                 const std::function<double(const cv::Mat &)> &metric, QJsonObject *sample);
    std::array<CameraController *, 2> cameras_;
    int count_;
    std::array<quint32, 2> indices_;
    std::array<QString, 2> serials_;
    std::array<QString, 2> cameraSerials_;
    const autoimaging::OptimizationParameters parameters_;
    const AlgorithmSettings algorithms_;
    std::unique_ptr<autoimaging::AdaptiveStereoRoi> roi_;
    std::array<std::unique_ptr<LensController>, 2> lenses_;
    std::array<int, 2> zoom_{{-1, -1}}, focus_{{-1, -1}}, iris_{{-1, -1}};
    std::array<double, 2> exposure_{{-1, -1}};
    int currentAf_ = -1, afEvaluationCount_ = 0;
    QElapsedTimer runTimer_;
    QString runId_;
    int sampleCount_ = 0;
    std::shared_ptr<OptimizationFrameBuffer> buffer_;
};
#endif
