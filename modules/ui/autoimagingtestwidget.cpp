#include "autoimagingtestwidget.h"

#include "autoimaging.h"
#include "cameracontroller.h"
#include "lenscontroller.h"

#include <QComboBox>
#include <QCoreApplication>
#include <QDateTime>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QHBoxLayout>
#include <QImage>
#include <QLabel>
#include <QMessageBox>
#include <QMutex>
#include <QMutexLocker>
#include <QPlainTextEdit>
#include <QProgressBar>
#include <QPushButton>
#include <QThread>
#include <QVBoxLayout>
#include <QVariant>
#include <QWaitCondition>

#include <opencv2/core/mat.hpp>

#include <atomic>
#include <algorithm>
#include <cmath>
#include <exception>
#include <limits>
#include <stdexcept>
#include <utility>

namespace {

class AutoImagingCancelled final : public std::exception
{
public:
    const char *what() const noexcept override
    {
        return "auto-imaging test cancelled";
    }
};

cv::Mat qImageToGrayMat(const QImage &image)
{
    if (image.isNull()) {
        throw std::runtime_error("相机返回了空图像。");
    }
    const QImage gray = image.convertToFormat(QImage::Format_Grayscale8);
    return cv::Mat(
               gray.height(),
               gray.width(),
               CV_8UC1,
               const_cast<uchar *>(gray.constBits()),
               gray.bytesPerLine())
        .clone();
}

QString scoreText(double score)
{
    return QString::number(score, 'g', 10);
}

} // namespace

class AutoImagingTestWorker : public QObject
{
    Q_OBJECT

public:
    AutoImagingTestWorker(
        CameraController *cameraController,
        quint32 lensDeviceIndex,
        QString lensSerialNumber,
        double minimumExposureUs,
        double maximumExposureUs)
        : cameraController_(cameraController)
        , lensDeviceIndex_(lensDeviceIndex)
        , lensSerialNumber_(std::move(lensSerialNumber))
        , minimumExposureUs_(minimumExposureUs)
        , maximumExposureUs_(maximumExposureUs)
    {
    }

    void submitFrame(const QImage &image)
    {
        if (image.isNull()) {
            return;
        }
        QMutexLocker locker(&frameMutex_);
        latestFrame_ = image.copy();
        ++frameGeneration_;
        frameCondition_.wakeAll();
    }

    void requestCancel()
    {
        cancelled_.store(true, std::memory_order_release);
        QMutexLocker locker(&frameMutex_);
        frameCondition_.wakeAll();
    }

public slots:
    void run()
    {
        try {
            execute();
        } catch (const AutoImagingCancelled &) {
            emit cancelled(QStringLiteral("测试已停止；设备保留最后一次成功写入的状态。"));
        } catch (const std::exception &error) {
            emit failed(QString::fromLocal8Bit(error.what()));
        } catch (...) {
            emit failed(QStringLiteral("自动成像测试发生未知错误。"));
        }
        emit finished();
    }

signals:
    void phaseChanged(const QString &message);
    void evaluationReady(const QString &message);
    void succeeded(const QString &summary);
    void failed(const QString &message);
    void cancelled(const QString &message);
    void finished();

private:
    void execute()
    {
        checkCancelled();
        emit phaseChanged(QStringLiteral("正在打开并初始化单镜头的 Zoom、Focus、Iris……"));

        LensController lens;
        QString error;
        if (!lens.openDevice(lensDeviceIndex_, lensSerialNumber_, &error)) {
            fail(error.isEmpty() ? QStringLiteral("打开镜头失败。") : error);
        }
        if (!lens.initializeAxes(true, true, true, &error)) {
            fail(error.isEmpty() ? QStringLiteral("初始化镜头轴失败。") : error);
        }

        lens_ = &lens;
        autoimaging::AeTableParameters aeParameters;
        aeParameters.exposureMinUs = minimumExposureUs_;
        aeParameters.exposureMaxUs = maximumExposureUs_;
        const std::vector<autoimaging::AeEntry> aeTable =
            autoimaging::generateAeTable(aeParameters);
        const auto &afTable = autoimaging::defaultAfTable();

        emit phaseChanged(QStringLiteral("粗 AE 1/2：移动到 AF[3]，使用信息熵执行黄金分割。"));
        applyAf(3, afTable[3]);
        const auto shortAe = autoimaging::goldenSectionSearchMax(
            0,
            static_cast<int>(aeTable.size()) - 1,
            [this, &aeTable](int aeIndex) {
                return evaluateAe(
                    QStringLiteral("粗AE@AF[3]"),
                    aeIndex,
                    aeTable[aeIndex],
                    &autoimaging::normalizedEntropy);
            });

        emit evaluationReady(
            QStringLiteral("粗AE@AF[3] 完成：AE[%1]，Iris=%2，Exposure=%3 µs，Entropy=%4")
                .arg(shortAe.bestPosition)
                .arg(aeTable[shortAe.bestPosition].iris)
                .arg(aeTable[shortAe.bestPosition].exposureTimeUs, 0, 'f', 3)
                .arg(scoreText(shortAe.bestScore)));

        emit phaseChanged(QStringLiteral("粗 AE 2/2：移动到 AF[9]，使用信息熵执行黄金分割。"));
        applyAf(9, afTable[9]);
        const auto teleAe = autoimaging::goldenSectionSearchMax(
            0,
            static_cast<int>(aeTable.size()) - 1,
            [this, &aeTable](int aeIndex) {
                return evaluateAe(
                    QStringLiteral("粗AE@AF[9]"),
                    aeIndex,
                    aeTable[aeIndex],
                    &autoimaging::normalizedEntropy);
            });

        emit evaluationReady(
            QStringLiteral("粗AE@AF[9] 完成：AE[%1]，Iris=%2，Exposure=%3 µs，Entropy=%4")
                .arg(teleAe.bestPosition)
                .arg(aeTable[teleAe.bestPosition].iris)
                .arg(aeTable[teleAe.bestPosition].exposureTimeUs, 0, 'f', 3)
                .arg(scoreText(teleAe.bestScore)));

        emit phaseChanged(
            QStringLiteral("AF：在 13 挡表上执行斐波那契搜索；AF[0..6]/AF[7..12] 使用两套粗 AE。"));
        const auto afResult = autoimaging::fibonacciSearchMax(
            0,
            static_cast<int>(afTable.size()) - 1,
            [this, &afTable, &aeTable, &shortAe, &teleAe](int afIndex) {
                const int aeIndex = afIndex <= 6
                    ? shortAe.bestPosition
                    : teleAe.bestPosition;
                applyAf(afIndex, afTable[afIndex]);
                applyAe(aeTable[aeIndex]);
                const double score = autoimaging::lightNormalizedBrenner(
                    qImageToGrayMat(waitForFreshFrame()));
                emit evaluationReady(
                    QStringLiteral("AF：AF[%1] Zoom=%2 Focus=%3，使用 AE[%4]，归一化Brenner=%5")
                        .arg(afIndex)
                        .arg(afTable[afIndex].zoom)
                        .arg(afTable[afIndex].focus)
                        .arg(aeIndex)
                        .arg(scoreText(score)));
                return score;
            });

        const int anchorAeIndex = afResult.bestPosition <= 6
            ? shortAe.bestPosition
            : teleAe.bestPosition;
        applyAf(afResult.bestPosition, afTable[afResult.bestPosition]);
        applyAe(aeTable[anchorAeIndex]);
        emit evaluationReady(
            QStringLiteral("AF 完成：AF[%1]，Zoom=%2，Focus=%3，归一化Brenner=%4")
                .arg(afResult.bestPosition)
                .arg(afTable[afResult.bestPosition].zoom)
                .arg(afTable[afResult.bestPosition].focus)
                .arg(scoreText(afResult.bestScore)));

        const auto fineWindow = autoimaging::centeredIntegerWindow(
            anchorAeIndex,
            0,
            static_cast<int>(aeTable.size()) - 1,
            328);
        emit phaseChanged(
            QStringLiteral("细 AE：以 AE[%1] 为中心，在索引 [%2,%3]（Iris 总跨度 328）执行黄金分割。")
                .arg(anchorAeIndex)
                .arg(fineWindow.first)
                .arg(fineWindow.second));

        const auto fineAe = autoimaging::goldenSectionSearchMax(
            fineWindow.first,
            fineWindow.second,
            [this, &aeTable](int aeIndex) {
                return evaluateAe(
                    QStringLiteral("细AE"),
                    aeIndex,
                    aeTable[aeIndex],
                    &autoimaging::bidirectionalBrenner);
            });

        applyAe(aeTable[fineAe.bestPosition]);
        waitForFreshFrame();
        const auto &bestAf = afTable[afResult.bestPosition];
        const auto &bestAe = aeTable[fineAe.bestPosition];
        emit succeeded(
            QStringLiteral("自动成像完成：AF[%1]，Zoom=%2，Focus=%3；AE[%4]，Iris=%5，"
                           "Exposure=%6 µs；细AE双方向Brenner=%7。")
                .arg(afResult.bestPosition)
                .arg(bestAf.zoom)
                .arg(bestAf.focus)
                .arg(fineAe.bestPosition)
                .arg(bestAe.iris)
                .arg(bestAe.exposureTimeUs, 0, 'f', 3)
                .arg(scoreText(fineAe.bestScore)));
        lens_ = nullptr;
    }

    using MetricFunction = double (*)(const cv::Mat &);

    double evaluateAe(
        const QString &phase,
        int aeIndex,
        const autoimaging::AeEntry &entry,
        MetricFunction metric)
    {
        applyAe(entry);
        const double score = metric(qImageToGrayMat(waitForFreshFrame()));
        emit evaluationReady(
            QStringLiteral("%1：AE[%2] Iris=%3 Exposure=%4 µs，score=%5")
                .arg(phase)
                .arg(aeIndex)
                .arg(entry.iris)
                .arg(entry.exposureTimeUs, 0, 'f', 3)
                .arg(scoreText(score)));
        return score;
    }

    void applyAf(int afIndex, const autoimaging::AfEntry &entry)
    {
        checkCancelled();
        if (!lens_) {
            fail(QStringLiteral("镜头控制器尚未准备好。"));
        }

        QString error;
        if (currentZoom_ != entry.zoom) {
            if (!lens_->setZoom(static_cast<quint16>(entry.zoom), &error)) {
                fail(QStringLiteral("设置 AF[%1] Zoom=%2 失败：%3")
                         .arg(afIndex)
                         .arg(entry.zoom)
                         .arg(error));
            }
            currentZoom_ = entry.zoom;
        }
        checkCancelled();
        if (currentFocus_ != entry.focus) {
            if (!lens_->setFocus(static_cast<quint16>(entry.focus), &error)) {
                fail(QStringLiteral("设置 AF[%1] Focus=%2 失败：%3")
                         .arg(afIndex)
                         .arg(entry.focus)
                         .arg(error));
            }
            currentFocus_ = entry.focus;
        }
    }

    void applyAe(const autoimaging::AeEntry &entry)
    {
        checkCancelled();
        if (!lens_) {
            fail(QStringLiteral("镜头控制器尚未准备好。"));
        }

        QString error;
        if (currentIris_ != entry.iris) {
            if (!lens_->setIris(static_cast<quint16>(entry.iris), &error)) {
                fail(QStringLiteral("设置 Iris=%1 失败：%2").arg(entry.iris).arg(error));
            }
            currentIris_ = entry.iris;
        }
        checkCancelled();
        if (!std::isfinite(currentExposure_)
            || std::abs(currentExposure_ - entry.exposureTimeUs) > 1.0e-9) {
            bool applied = false;
            QString cameraError;
            const bool invoked = QMetaObject::invokeMethod(
                cameraController_,
                [this, &applied, &cameraError, &entry]() {
                    applied = cameraController_->setExposure(entry.exposureTimeUs, &cameraError);
                },
                Qt::BlockingQueuedConnection);
            if (!invoked || !applied) {
                fail(cameraError.isEmpty()
                         ? QStringLiteral("设置相机曝光时间失败。")
                         : cameraError);
            }
            currentExposure_ = entry.exposureTimeUs;
        }
    }

    QImage waitForFreshFrame()
    {
        checkCancelled();
        QMutexLocker locker(&frameMutex_);
        const quint64 baseline = frameGeneration_;
        quint64 observedGeneration = baseline;
        int freshFrameCount = 0;
        QElapsedTimer timer;
        timer.start();
        constexpr int timeoutMs = 8000;

        while (freshFrameCount < 2) {
            if (cancelled_.load(std::memory_order_acquire)) {
                throw AutoImagingCancelled();
            }
            const int remaining = timeoutMs - static_cast<int>(timer.elapsed());
            if (remaining <= 0) {
                fail(QStringLiteral("等待连续采集的新图像超时。"));
            }
            if (frameGeneration_ <= observedGeneration) {
                frameCondition_.wait(&frameMutex_, remaining);
                continue;
            }
            const quint64 difference = frameGeneration_ - observedGeneration;
            freshFrameCount += static_cast<int>(
                std::min<quint64>(difference, static_cast<quint64>(2 - freshFrameCount)));
            observedGeneration = frameGeneration_;
        }

        if (latestFrame_.isNull()) {
            fail(QStringLiteral("连续采集没有提供有效的新图像。"));
        }
        return latestFrame_.copy();
    }

    void checkCancelled() const
    {
        if (cancelled_.load(std::memory_order_acquire)) {
            throw AutoImagingCancelled();
        }
    }

    [[noreturn]] void fail(const QString &message) const
    {
        throw std::runtime_error(message.toLocal8Bit().constData());
    }

    CameraController *cameraController_ = nullptr;
    quint32 lensDeviceIndex_ = 0;
    QString lensSerialNumber_;
    LensController *lens_ = nullptr;
    std::atomic_bool cancelled_ = false;

    QMutex frameMutex_;
    QWaitCondition frameCondition_;
    QImage latestFrame_;
    quint64 frameGeneration_ = 0;

    int currentZoom_ = -1;
    int currentFocus_ = -1;
    int currentIris_ = -1;
    double currentExposure_ = std::numeric_limits<double>::quiet_NaN();
    double minimumExposureUs_ = 20.0;
    double maximumExposureUs_ = 5000.0;
};

AutoImagingTestWidget::AutoImagingTestWidget(
    CameraController *cameraController,
    QWidget *parent)
    : QGroupBox(QStringLiteral("单镜头 + 单相机 Auto 测试"), parent)
    , cameraController_(cameraController)
{
    auto *layout = new QVBoxLayout(this);
    layout->setContentsMargins(16, 20, 16, 16);
    layout->setSpacing(12);

    auto *hint = new QLabel(
        QStringLiteral(
            "复用上方已经打开的单相机，并自动切换为连续采集。粗 AE 在 AF[3]、AF[9] "
            "分别用信息熵和黄金分割生成两套参数；AF[0..6]、AF[7..12] 分别使用这两套参数，"
            "再以归一化 Brenner 做 13 挡斐波那契搜索；最后在 Iris 总跨度 328 内执行细 AE。"
            "本测试只使用整图，不处理 ROI。"),
        this);
    hint->setWordWrap(true);
    hint->setStyleSheet(
        QStringLiteral("color: #334155; background: #f1f5f9; border-radius: 4px; padding: 8px;"));
    layout->addWidget(hint);

    auto *exposureLayout = new QHBoxLayout;
    exposureLayout->setSpacing(10);
    exposureLayout->addWidget(new QLabel(QStringLiteral("AE 表曝光范围"), this));

    minimumExposureSpin_ = new QDoubleSpinBox(this);
    minimumExposureSpin_->setDecimals(3);
    minimumExposureSpin_->setRange(0.001, 1000000000.0);
    minimumExposureSpin_->setValue(20.0);
    minimumExposureSpin_->setSuffix(QStringLiteral(" µs"));
    minimumExposureSpin_->setKeyboardTracking(false);
    minimumExposureSpin_->setMinimumWidth(150);
    minimumExposureSpin_->setToolTip(QStringLiteral("Iris=656 时的最低曝光时间 Tmin"));

    maximumExposureSpin_ = new QDoubleSpinBox(this);
    maximumExposureSpin_->setDecimals(3);
    maximumExposureSpin_->setRange(0.001, 1000000000.0);
    maximumExposureSpin_->setValue(5000.0);
    maximumExposureSpin_->setSuffix(QStringLiteral(" µs"));
    maximumExposureSpin_->setKeyboardTracking(false);
    maximumExposureSpin_->setMinimumWidth(150);
    maximumExposureSpin_->setToolTip(QStringLiteral("Iris=0 时的最高曝光时间 Tmax"));

    exposureLayout->addWidget(new QLabel(QStringLiteral("最低曝光时间"), this));
    exposureLayout->addWidget(minimumExposureSpin_);
    exposureLayout->addWidget(new QLabel(QStringLiteral("最高曝光时间"), this));
    exposureLayout->addWidget(maximumExposureSpin_);
    exposureLayout->addStretch(1);
    layout->addLayout(exposureLayout);

    auto *formulaLabel = new QLabel(
        QStringLiteral("T(I)=Tmin+(Tmax−Tmin)×((656−I)/656)^0.75，Iris 从 656 到 0。"),
        this);
    formulaLabel->setStyleSheet(QStringLiteral("color: #64748b;"));
    formulaLabel->setWordWrap(true);
    layout->addWidget(formulaLabel);

    auto *deviceLayout = new QHBoxLayout;
    deviceLayout->setSpacing(10);
    deviceLayout->addWidget(new QLabel(QStringLiteral("镜头设备"), this));
    lensDeviceCombo_ = new QComboBox(this);
    lensDeviceCombo_->addItem(QStringLiteral("请先扫描镜头"));
    lensDeviceCombo_->setMinimumWidth(460);
    scanLensButton_ = new QPushButton(QStringLiteral("扫描镜头"), this);
    startButton_ = new QPushButton(QStringLiteral("开始 Auto 测试"), this);
    stopButton_ = new QPushButton(QStringLiteral("停止"), this);
    deviceLayout->addWidget(lensDeviceCombo_, 1);
    deviceLayout->addWidget(scanLensButton_);
    deviceLayout->addWidget(startButton_);
    deviceLayout->addWidget(stopButton_);
    layout->addLayout(deviceLayout);

    progressBar_ = new QProgressBar(this);
    progressBar_->setRange(0, 1);
    progressBar_->setValue(0);
    progressBar_->setTextVisible(false);
    layout->addWidget(progressBar_);

    statusLabel_ = new QLabel(QStringLiteral("状态：请先打开上方相机并扫描镜头。"), this);
    statusLabel_->setWordWrap(true);
    layout->addWidget(statusLabel_);

    logEdit_ = new QPlainTextEdit(this);
    logEdit_->setReadOnly(true);
    logEdit_->setMaximumBlockCount(1200);
    logEdit_->setMinimumHeight(240);
    logEdit_->setPlaceholderText(QStringLiteral("每次 AE/AF 评价的地址和分数会显示在这里。"));
    layout->addWidget(logEdit_);

    connect(scanLensButton_, &QPushButton::clicked,
            this, &AutoImagingTestWidget::scanLenses);
    connect(startButton_, &QPushButton::clicked,
            this, &AutoImagingTestWidget::startTest);
    connect(stopButton_, &QPushButton::clicked,
            this, &AutoImagingTestWidget::requestStop);
    connect(cameraController_, &CameraController::deviceStateChanged,
            this, [this](bool) { updateUiState(); });
    connect(cameraController_, &CameraController::frameReady,
            this,
            [this](const QImage &image, quint64, quint64) {
                if (worker_) {
                    worker_->submitFrame(image);
                }
            });

    updateUiState();
}

AutoImagingTestWidget::~AutoImagingTestWidget()
{
    stopTestAndWait();
}

bool AutoImagingTestWidget::isRunning() const
{
    return running_;
}

void AutoImagingTestWidget::stopTestAndWait()
{
    if (worker_) {
        worker_->requestCancel();
    }
    while (workerThread_ && workerThread_->isRunning()) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 20);
        workerThread_->wait(20);
    }
}

void AutoImagingTestWidget::scanLenses()
{
    scanLensButton_->setEnabled(false);
    statusLabel_->setText(QStringLiteral("状态：正在扫描镜头，请稍候……"));

    QString error;
    const QVector<LensDeviceInfo> devices = LensController::scanDevices(&error);
    lensDeviceCombo_->clear();
    for (const LensDeviceInfo &device : devices) {
        const QString display = device.serialNumber.isEmpty()
            ? QStringLiteral("CP2112 #%1").arg(device.index)
            : QStringLiteral("%1（索引 %2）").arg(device.serialNumber).arg(device.index);
        lensDeviceCombo_->addItem(display);
        lensDeviceCombo_->setItemData(
            lensDeviceCombo_->count() - 1,
            QVariant::fromValue(device.index),
            Qt::UserRole);
        lensDeviceCombo_->setItemData(
            lensDeviceCombo_->count() - 1,
            device.serialNumber,
            Qt::UserRole + 1);
    }

    if (devices.isEmpty()) {
        lensDeviceCombo_->addItem(QStringLiteral("未发现镜头"));
        statusLabel_->setText(
            error.isEmpty()
                ? QStringLiteral("状态：未发现镜头设备。")
                : QStringLiteral("状态：镜头扫描失败：%1").arg(error));
    } else {
        statusLabel_->setText(
            QStringLiteral("状态：发现 %1 个镜头设备，请选择后开始测试。")
                .arg(devices.size()));
    }
    updateUiState();
}

void AutoImagingTestWidget::startTest()
{
    if (running_) {
        return;
    }
    if (!cameraController_ || !cameraController_->isOpen()) {
        QMessageBox::information(this, QStringLiteral("相机未打开"),
                                 QStringLiteral("请先在上方扫描并打开一台相机。"));
        return;
    }
    if (!lensDeviceCombo_->currentData(Qt::UserRole).isValid()) {
        QMessageBox::information(this, QStringLiteral("镜头未选择"),
                                 QStringLiteral("请先扫描并选择一个镜头设备。"));
        return;
    }

    const double minimumExposureUs = minimumExposureSpin_->value();
    const double maximumExposureUs = maximumExposureSpin_->value();
    if (minimumExposureUs <= 0.0 || maximumExposureUs < minimumExposureUs) {
        QMessageBox::warning(
            this,
            QStringLiteral("曝光范围无效"),
            QStringLiteral("最低曝光时间必须大于 0，且最高曝光时间不得小于最低曝光时间。"));
        return;
    }

    QString error;
    if (!prepareContinuousCapture(&error)) {
        QMessageBox::warning(this, QStringLiteral("连续采集准备失败"), error);
        statusLabel_->setText(QStringLiteral("状态：%1").arg(error));
        return;
    }

    const quint32 lensIndex = lensDeviceCombo_->currentData(Qt::UserRole).toUInt();
    const QString lensSerial = lensDeviceCombo_->currentData(Qt::UserRole + 1).toString();
    auto *thread = new QThread(this);
    auto *worker = new AutoImagingTestWorker(
        cameraController_, lensIndex, lensSerial,
        minimumExposureUs, maximumExposureUs);
    worker->moveToThread(thread);

    workerThread_ = thread;
    worker_ = worker;
    running_ = true;
    logEdit_->clear();
    appendLog(
        QStringLiteral(
            "开始测试。AE 表按 Iris 656→0 生成："
            "T(I)=Tmin+(Tmax−Tmin)×((656−I)/656)^0.75，曝光范围 %1→%2 µs。")
            .arg(minimumExposureUs, 0, 'f', 3)
            .arg(maximumExposureUs, 0, 'f', 3));
    statusLabel_->setText(QStringLiteral("状态：自动成像测试正在运行……"));
    progressBar_->setRange(0, 0);
    emit runningChanged(true);
    updateUiState();

    connect(thread, &QThread::started, worker, &AutoImagingTestWorker::run);
    connect(worker, &AutoImagingTestWorker::phaseChanged,
            this, [this](const QString &message) {
                statusLabel_->setText(QStringLiteral("状态：%1").arg(message));
                appendLog(message);
            });
    connect(worker, &AutoImagingTestWorker::evaluationReady,
            this, &AutoImagingTestWidget::appendLog);
    connect(worker, &AutoImagingTestWorker::succeeded,
            this, [this](const QString &summary) {
                statusLabel_->setText(QStringLiteral("状态：%1").arg(summary));
                appendLog(summary);
                progressBar_->setRange(0, 1);
                progressBar_->setValue(1);
            });
    connect(worker, &AutoImagingTestWorker::failed,
            this, [this](const QString &message) {
                statusLabel_->setText(QStringLiteral("状态：失败：%1").arg(message));
                appendLog(QStringLiteral("失败：%1").arg(message));
                progressBar_->setRange(0, 1);
                progressBar_->setValue(0);
            });
    connect(worker, &AutoImagingTestWorker::cancelled,
            this, [this](const QString &message) {
                statusLabel_->setText(QStringLiteral("状态：%1").arg(message));
                appendLog(message);
                progressBar_->setRange(0, 1);
                progressBar_->setValue(0);
            });
    connect(worker, &AutoImagingTestWorker::finished,
            thread, &QThread::quit);
    connect(thread, &QThread::finished,
            worker, &QObject::deleteLater);
    connect(thread, &QThread::finished,
            this, [this, thread]() { finishThread(thread); });

    thread->start();
}

void AutoImagingTestWidget::requestStop()
{
    if (!worker_) {
        return;
    }
    statusLabel_->setText(QStringLiteral("状态：正在停止；若镜头正在运动，将在本次运动返回后结束。"));
    appendLog(QStringLiteral("收到停止请求。"));
    worker_->requestCancel();
}

bool AutoImagingTestWidget::prepareContinuousCapture(QString *errorMessage)
{
    if (!cameraController_ || !cameraController_->isOpen()) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("相机尚未打开。");
        }
        return false;
    }

    QString error;
    CameraParameterSnapshot parameters = cameraController_->readParameters(&error);
    if (!error.isEmpty()) {
        if (errorMessage) {
            *errorMessage = error;
        }
        return false;
    }

    const bool triggerIsOff = parameters.triggerMode.currentValue.compare(
        QStringLiteral("Off"), Qt::CaseInsensitive) == 0;
    if (cameraController_->isCapturing() && !triggerIsOff) {
        cameraController_->stopCapture();
    }
    if (!triggerIsOff) {
        if (!cameraController_->setTriggerMode(QStringLiteral("Off"), &error)) {
            if (errorMessage) {
                *errorMessage = error.isEmpty()
                    ? QStringLiteral("无法把相机切换到连续采集模式。")
                    : error;
            }
            return false;
        }
    }
    if (!cameraController_->isCapturing()
        && !cameraController_->startCapture(&error)) {
        if (errorMessage) {
            *errorMessage = error.isEmpty()
                ? QStringLiteral("启动连续采集失败。")
                : error;
        }
        return false;
    }
    return true;
}

void AutoImagingTestWidget::appendLog(const QString &message)
{
    const QString timestamp = QDateTime::currentDateTime().toString(QStringLiteral("HH:mm:ss.zzz"));
    logEdit_->appendPlainText(QStringLiteral("[%1] %2").arg(timestamp, message));
}

void AutoImagingTestWidget::updateUiState()
{
    const bool hasLens = lensDeviceCombo_
        && lensDeviceCombo_->currentData(Qt::UserRole).isValid();
    const bool cameraOpen = cameraController_ && cameraController_->isOpen();
    scanLensButton_->setEnabled(!running_);
    lensDeviceCombo_->setEnabled(!running_);
    minimumExposureSpin_->setEnabled(!running_);
    maximumExposureSpin_->setEnabled(!running_);
    startButton_->setEnabled(!running_ && hasLens && cameraOpen);
    stopButton_->setEnabled(running_);
}

void AutoImagingTestWidget::finishThread(QThread *thread)
{
    if (workerThread_ != thread) {
        thread->deleteLater();
        return;
    }
    worker_ = nullptr;
    workerThread_ = nullptr;
    running_ = false;
    emit runningChanged(false);
    updateUiState();
    thread->deleteLater();
}

#include "autoimagingtestwidget.moc"
