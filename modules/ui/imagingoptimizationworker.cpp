#include "imagingoptimizationworker.h"
#include "cameracontroller.h"
#include "lenscontroller.h"
#include <QElapsedTimer>
#include <QMutexLocker>
#include <QDateTime>
#include <QUuid>
#include <opencv2/imgproc.hpp>
#include <cmath>
#include <stdexcept>
namespace
{
struct Cancelled : std::exception
{
};
cv::Mat grayMat(const QImage &image)
{
    if (image.isNull())
        throw std::runtime_error("相机返回了空图像。");
    const auto gray = image.convertToFormat(QImage::Format_Grayscale8);
    return cv::Mat(gray.height(), gray.width(), CV_8UC1, const_cast<uchar *>(gray.constBits()),
                   gray.bytesPerLine())
        .clone();
}
QString number(double v)
{
    return QString::number(v, 'g', 10);
}
double checkedAfScore(const cv::Mat &image)
{
    const double mean = cv::mean(image)[0];
    const double saturated = double(cv::countNonZero(image >= 254)) / double(image.total());
    if (mean <= 1 || saturated >= .98)
        throw std::runtime_error("AF 图像过暗或严重饱和，不能评价清晰度。");
    return autoimaging::lightNormalizedBrenner(image);
}
} // namespace
ImagingOptimizationWorker::ImagingOptimizationWorker(
    std::array<CameraController *, 2> cameras, int count, std::array<quint32, 2> indices,
    std::array<QString, 2> serials, autoimaging::OptimizationParameters parameters,
    AlgorithmSettings algorithms, autoimaging::AfCalibrations models,
    std::shared_ptr<OptimizationFrameBuffer> buffer)
    : cameras_(cameras), count_(count), indices_(indices), serials_(std::move(serials)),
      parameters_(parameters), algorithms_(algorithms), buffer_(std::move(buffer))
{
    for (int side = 0; side < count_; ++side)
        cameraSerials_[side] = cameras_[side]->serialNumber();
    if (parameters_.autoRoi)
        roi_ = std::make_unique<autoimaging::AdaptiveStereoRoi>(
            std::move(models), parameters.roiPaddingPixels, parameters.roiPaddingRatio);
}
ImagingOptimizationWorker::~ImagingOptimizationWorker() = default;
void OptimizationFrameBuffer::submitFrame(int side, const QImage &image)
{
    if (image.isNull())
        return;
    QMutexLocker lock(&mutex_);
    frames_[side] = image.copy();
    ++generation_[side];
    condition_.wakeAll();
}
void OptimizationFrameBuffer::requestCancel()
{
    cancel_.store(true);
    QMutexLocker lock(&mutex_);
    condition_.wakeAll();
}
void ImagingOptimizationWorker::run()
{
    runId_ = QUuid::createUuid().toString(QUuid::WithoutBraces);
    runTimer_.start();
    QString outcome = QStringLiteral("succeeded");
    try
    {
        execute();
    }
    catch (const Cancelled &)
    {
        outcome = QStringLiteral("cancelled");
        emit cancelled(QStringLiteral("优化已停止；设备保留最后一次成功写入的状态。"));
    }
    catch (const std::exception &e)
    {
        outcome = QStringLiteral("failed");
        emit failed(QString::fromLocal8Bit(e.what()));
    }
    catch (...)
    {
        outcome = QStringLiteral("failed");
        emit failed(QStringLiteral("成像优化发生未知错误。"));
    }
    emit samplingFinished(runId_, outcome, runTimer_.elapsed());
    emit finished();
}
void ImagingOptimizationWorker::checkCancelled() const
{
    if (buffer_->cancel_.load())
        throw Cancelled();
}
[[noreturn]] void ImagingOptimizationWorker::fail(const QString &text) const
{
    throw std::runtime_error(text.toLocal8Bit().constData());
}
void ImagingOptimizationWorker::execute()
{
    initializeLenses();

    // 两个粗 AE 锚点分别提供短焦、长焦区间的曝光初值。
    const auto table = autoimaging::generateAeTable(parameters_.ae);
    const auto shortAe = coarse(parameters_.shortAnchor, table, QStringLiteral("短焦粗 AE"));
    const auto teleAe = coarse(parameters_.teleAnchor, table, QStringLiteral("长焦粗 AE"));
    const QString method = parameters_.afSearchMethod == autoimaging::AfSearchMethod::FullScan
                               ? QStringLiteral("全量程扫描（12→0）") : QStringLiteral("斐波那契搜索");
    emit phaseChanged(QStringLiteral("联合 AF：%1，按最近粗 AE 锚点取曝光。").arg(method));
    const auto af = autoimaging::searchAfWithRoiRestart(
        parameters_.afSearchMethod, 0, 12,
        [&](int index)
        {
            const int ae = autoimaging::usesShortAnchor(index, parameters_) ? shortAe.bestPosition
                                                                            : teleAe.bestPosition;
            const double value = evaluateSample(
                QStringLiteral("af"), QStringLiteral("light_normalized_brenner"), index, ae,
                [&] { applyAf(index); applyAe(table[ae]); }, &checkedAfScore, true,
                autoimaging::RoiCheckPhase::Autofocus, ++afEvaluationCount_);
            emit evaluationReady(QStringLiteral("AF[%1] 使用 AE[%2]，归一化 Brenner=%3")
                                     .arg(index)
                                     .arg(ae)
                                     .arg(number(value)));
            return value;
        },
        [this]
        {
            emit evaluationReady(
                QStringLiteral("ROI 已启用：清空全部 AF 分数和历史区间，从 0–12 重新搜索。"));
        });
    if (roi_ && !roi_->valid())
        emit evaluationReady(QStringLiteral("AF 结束尚未建立 ROI，继续使用全图完成细 AE。"));
    // 固定最终 AF，再在最近粗 AE 周围优化曝光，避免两种变量同时改变。
    const int anchor = autoimaging::usesShortAnchor(af.bestPosition, parameters_)
                           ? shortAe.bestPosition
                           : teleAe.bestPosition;
    applyAf(af.bestPosition);
    applyAe(table[anchor]);
    const auto range = autoimaging::centeredIntegerWindow(anchor, 0, int(table.size()) - 1,
                                                          parameters_.fineWindow);
    emit phaseChanged(
        QStringLiteral("细 AE：AF[%1] 固定，在 AE[%2,%3] 内按%4双方向 Brenner 优化。")
            .arg(af.bestPosition)
            .arg(range.first)
            .arg(range.second)
            .arg(roi_ && roi_->valid() ? QStringLiteral("ROI ") : QStringLiteral("全图 ")));
    const auto fine = autoimaging::goldenSectionSearchMax(
        range.first, range.second,
        [&](int index)
        {
            const double value = evaluateSample(
                QStringLiteral("fine_ae"), QStringLiteral("bidirectional_brenner"), af.bestPosition, index,
                [&] { applyAe(table[index]); }, &autoimaging::bidirectionalBrenner);
            emit evaluationReady(
                QStringLiteral("细 AE[%1]，Brenner=%2").arg(index).arg(number(value)));
            return value;
        });
    evaluateSample(QStringLiteral("final_check"), QStringLiteral("bidirectional_brenner"),
                   af.bestPosition, fine.bestPosition, [&] { applyAe(table[fine.bestPosition]); },
                   &autoimaging::bidirectionalBrenner, false,
                   autoimaging::RoiCheckPhase::Autofocus, 0, QStringLiteral("confirmation"));
    const QStringList readbacks = readBackParameters();
    // ROI belongs to intermediate scoring/preview state, never to the returned result.
    emit succeeded(QStringLiteral("优化完成 · %4 · AF[%1] / AE[%2]\n%3")
                       .arg(af.bestPosition)
                       .arg(fine.bestPosition)
                       .arg(readbacks.join("\n"))
                       .arg(method));
}
autoimaging::IntegerSearchResult ImagingOptimizationWorker::coarse(
    int index, const std::vector<autoimaging::AeEntry> &table, const QString &label)
{
    emit phaseChanged(label + QStringLiteral("：AF[%1]，信息熵 / 黄金分割。").arg(index));
    applyAf(index);
    int evaluations = 0; // Per-anchor new evaluations; cache hits do not advance the cadence.
    return autoimaging::searchWithRoiRestart(
        false, 0, int(table.size()) - 1,
        [&](int ae)
        {
            const double value = evaluateSample(
                index == parameters_.shortAnchor ? QStringLiteral("coarse_ae_short") : QStringLiteral("coarse_ae_tele"),
                QStringLiteral("normalized_entropy"), index, ae,
                [&] { applyAe(table[ae]); }, &autoimaging::normalizedEntropy, true,
                autoimaging::RoiCheckPhase::CoarseAe, ++evaluations);
            emit evaluationReady(QStringLiteral("%1：AE[%2]，Iris=%3，Exposure=%4 µs，H/8=%5")
                                     .arg(label)
                                     .arg(ae)
                                     .arg(table[ae].iris)
                                     .arg(number(table[ae].exposureTimeUs), number(value)));
            return value;
        },
        [this, label]
        {
            emit evaluationReady(label +
                                 QStringLiteral("：清空当前锚点的全图熵缓存，重新搜索 ROI 熵。"));
        });
}
void ImagingOptimizationWorker::applyAf(int index)
{
    checkCancelled();
    const auto entry = parameters_.af[index];
    for (int side = 0; side < count_; ++side)
    {
        QString error;
        if (zoom_[side] != entry.zoom && !lenses_[side]->setZoom(quint16(entry.zoom), &error))
            fail(error);
        zoom_[side] = entry.zoom;
        checkCancelled();
        if (focus_[side] != entry.focus && !lenses_[side]->setFocus(quint16(entry.focus), &error))
            fail(error);
        focus_[side] = entry.focus;
        checkCancelled();
    }
    currentAf_ = index;
}
void ImagingOptimizationWorker::applyAe(const autoimaging::AeEntry &entry)
{
    checkCancelled();
    for (int side = 0; side < count_; ++side)
    {
        QString error;
        if (iris_[side] != entry.iris && !lenses_[side]->setIris(quint16(entry.iris), &error))
            fail(error);
        iris_[side] = entry.iris;
        checkCancelled();
        if (exposure_[side] != entry.exposureTimeUs)
        {
            bool ok = false;
            const bool invoked = QMetaObject::invokeMethod(
                cameras_[side],
                [&, side] { ok = cameras_[side]->setExposure(entry.exposureTimeUs, &error); },
                Qt::BlockingQueuedConnection);
            if (!invoked || !ok)
                fail(error.isEmpty() ? QStringLiteral("设置曝光失败。") : error);
            exposure_[side] = entry.exposureTimeUs;
        }
    }
    checkCancelled();
}
std::array<cv::Mat, 2> ImagingOptimizationWorker::waitFreshFrames()
{
    checkCancelled();
    std::array<QImage, 2> frames;
    {
        // 以写参后的帧代数为基线等待新图；这只保证新鲜度，不保证硬件同步。
        QMutexLocker lock(&buffer_->mutex_);
        const auto baseline = buffer_->generation_;
        QElapsedTimer timer;
        timer.start();
        for (;;)
        {
            checkCancelled();
            bool ready = true;
            for (int side = 0; side < count_; ++side)
                ready &=
                    buffer_->generation_[side] - baseline[side] >= quint64(parameters_.freshFrames);
            if (ready)
                break;
            const int remaining = parameters_.frameTimeoutMs - int(timer.elapsed());
            if (remaining <= 0)
                fail(QStringLiteral("等待左右相机参数写入后的新帧超时。"));
            buffer_->condition_.wait(&buffer_->mutex_, remaining);
        }
        frames = buffer_->frames_;
    }
    std::array<cv::Mat, 2> result;
    for (int side = 0; side < count_; ++side)
        result[side] = grayMat(frames[side]);
    return result;
}
double ImagingOptimizationWorker::evaluateSample(
    const QString &phase, const QString &metricName, int afIndex, int aeIndex,
    const std::function<void()> &prepare, const std::function<double(const cv::Mat &)> &metric,
    bool discoverRoi, autoimaging::RoiCheckPhase roiPhase, int evaluationCount,
    const QString &purpose)
{
    QElapsedTimer timer;
    timer.start();
    QJsonObject sample{{"run_id", runId_}, {"run_status", "running"},
                       {"sample_index", ++sampleCount_},
                       {"timestamp_utc", QDateTime::currentDateTimeUtc().toString(Qt::ISODateWithMs)},
                       {"af_method", parameters_.afSearchMethod == autoimaging::AfSearchMethod::FullScan
                                         ? "full_scan" : "fibonacci"},
                       {"phase", phase}, {"purpose", purpose}, {"metric", metricName},
                       {"score_domain", roi_ && roi_->valid() ? "roi" : "full_frame"},
                       {"af_index", afIndex}, {"ae_index", aeIndex}, {"camera_count", count_},
                       {"fresh_frames", parameters_.freshFrames}};
    auto publish = [&](const QString &status, const QString &error = QString()) {
        sample.insert("sample_status", status);
        sample.insert("error", error);
        sample.insert("elapsed_ms", double(runTimer_.elapsed()));
        sample.insert("sample_ms", double(timer.elapsed()));
        // These values describe successful commands, not per-frame hardware readbacks.
        for (int side = 0; side < count_; ++side) {
            const QString prefix = side == 0 ? QStringLiteral("left_") : QStringLiteral("right_");
            sample.insert(prefix + "camera_serial", cameraSerials_[side]);
            if (zoom_[side] >= 0) sample.insert(prefix + "zoom_command", zoom_[side]);
            if (focus_[side] >= 0) sample.insert(prefix + "focus_command", focus_[side]);
            if (iris_[side] >= 0) sample.insert(prefix + "iris_command", iris_[side]);
            if (exposure_[side] >= 0) sample.insert(prefix + "exposure_us_command", exposure_[side]);
        }
        emit sampleReady(sample);
    };
    bool changed = false;
    double value = 0;
    try {
        prepare();
        sample.insert("motion_ms", double(timer.elapsed()));
        const qint64 waitStart = timer.elapsed();
        const auto images = waitFreshFrames();
        sample.insert("frame_wait_ms", double(timer.elapsed() - waitStart));
        const qint64 scoreStart = timer.elapsed();
        value = score(images, metric, &sample);
        sample.insert("score_ms", double(timer.elapsed() - scoreStart));
        sample.insert("joint_score", value);
        if (discoverRoi && roi_ && !roi_->valid()
            && autoimaging::shouldCheckRoi(roiPhase, evaluationCount)) {
            checkCancelled();
            const qint64 roiStart = timer.elapsed();
            changed = roi_->discover(images, currentAf_, algorithms_.detection, algorithms_.spatial);
            sample.insert("roi_check_ms", double(timer.elapsed() - roiStart));
            emit evaluationReady(changed
                ? QStringLiteral("AF[%1] 左右点数与完整一一匹配数相等且非零，启用 ROI。").arg(currentAf_)
                : QStringLiteral("AF[%1] 尚未形成完整双目匹配，继续全图搜索。").arg(currentAf_));
        }
    } catch (const Cancelled &) {
        publish(QStringLiteral("cancelled"), QStringLiteral("采样被取消"));
        throw;
    } catch (const std::exception &e) {
        publish(QStringLiteral("failed"), QString::fromLocal8Bit(e.what()));
        throw;
    } catch (...) {
        publish(QStringLiteral("failed"), QStringLiteral("采样发生未知错误"));
        throw;
    }
    publish(changed ? QStringLiteral("roi_discovered_restart") : QStringLiteral("ok"));
    if (changed) {
        // Keep both the old-domain observation and the new-domain reshoot in the log.
        // Neither is inserted into the restarted search's score cache.
        evaluateSample(phase, metricName, afIndex, aeIndex, [] {}, metric, false,
                       roiPhase, 0, QStringLiteral("roi_recheck"));
        throw autoimaging::ScoreDomainChanged();
    }
    return value;
}
double ImagingOptimizationWorker::score(const std::array<cv::Mat, 2> &images,
                                        const std::function<double(const cv::Mat &)> &metric,
                                        QJsonObject *sample)
{
    checkCancelled();
    std::array<cv::Rect, 2> regions;
    if (roi_ && roi_->valid())
    {
        regions = roi_->regions(currentAf_, {images[0].size(), images[1].size()});
        auto rect = [](const cv::Rect &r) { return QRect(r.x, r.y, r.width, r.height); };
        emit roiChanged(rect(regions[0]), rect(regions[1]), currentAf_);
    }
    double total = 0;
    for (int side = 0; side < count_; ++side)
    {
        const cv::Rect region = roi_ && roi_->valid() ? regions[side]
            : cv::Rect(0, 0, images[side].cols, images[side].rows);
        const cv::Mat image = images[side](region);
        const QString prefix = side == 0 ? QStringLiteral("left_") : QStringLiteral("right_");
        sample->insert(prefix + "mean", cv::mean(image)[0]);
        sample->insert(prefix + "saturated_fraction", double(cv::countNonZero(image >= 254)) / double(image.total()));
        sample->insert(prefix + "roi_x", region.x);
        sample->insert(prefix + "roi_y", region.y);
        sample->insert(prefix + "roi_width", region.width);
        sample->insert(prefix + "roi_height", region.height);
        const double value = metric(image);
        if (!std::isfinite(value))
            fail(QStringLiteral("评价分数非有限值。"));
        total += value;
        sample->insert(prefix + "score", value);
    }
    return total / count_;
}

void ImagingOptimizationWorker::initializeLenses()
{
    emit phaseChanged(
        QStringLiteral("设备准备：初始化 %1 组镜头的 Zoom、Focus、Iris。").arg(count_));
    for (int side = 0; side < count_; ++side)
    {
        checkCancelled();
        lenses_[side] = std::make_unique<LensController>();
        QString error;
        if (!lenses_[side]->openDevice(indices_[side], serials_[side], &error) ||
            !lenses_[side]->initializeAxes(true, true, true, &error))
            fail(QStringLiteral("%1镜头初始化失败：%2")
                     .arg(side == 0 ? QStringLiteral("左") : QStringLiteral("右"), error));
        const auto s = lenses_[side]->parameters();
        auto inside = [](int v, const LensAxisParameters &a)
        { return a.available && a.initialized && v >= a.minimum && v <= a.maximum; };
        if (!inside(parameters_.ae.irisOpen, s.iris) || !inside(parameters_.ae.irisClosed, s.iris))
            fail(QStringLiteral("光圈地址超出镜头能力。"));
        for (const auto &af : parameters_.af)
            if (!inside(af.zoom, s.zoom) || !inside(af.focus, s.focus))
                fail(QStringLiteral("AF 表超出镜头能力。"));
    }
}

QStringList ImagingOptimizationWorker::readBackParameters()
{
    QStringList readbacks;
    for (int side = 0; side < count_; ++side)
    {
        checkCancelled();
        QString error;
        double exposure = 0;
        bool ok = false;
        const bool invoked = QMetaObject::invokeMethod(
            cameras_[side],
            [&, side]
            {
                const auto s = cameras_[side]->readParameters(&error);
                ok = error.isEmpty() && s.exposure.available;
                exposure = s.exposure.value;
            },
            Qt::BlockingQueuedConnection);
        if (!invoked || !ok)
            fail(QStringLiteral("曝光回读失败：%1").arg(error));
        const auto lens = lenses_[side]->parameters();
        readbacks << QStringLiteral("%1：Zoom %2 / Focus %3 / Iris %4 / 曝光 %5 µs")
                         .arg(side == 0 ? QStringLiteral("左") : QStringLiteral("右"))
                         .arg(lens.zoom.current)
                         .arg(lens.focus.current)
                         .arg(lens.iris.current)
                         .arg(exposure, 0, 'f', 3);
        if (side == 0)
            emit optimized(lens.zoom.current, lens.focus.current, lens.iris.current, exposure);
    }
    return readbacks;
}
