#include "onlineworkflow.h"

#include "afcore.h"
#include "cameracontroller.h"
#include "gimbalcontroller.h"
#include "lenscontroller.h"
#include "synchronizercontroller.h"
#include "templatematch.h"

#include <QByteArray>
#include <QMetaObject>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <thread>

#include <opencv2/imgproc.hpp>

namespace {

constexpr quint16 kCoarseAddressAccuracy = 20;
//自动对焦的粗搜索粒度
constexpr quint16 kFineAddressAccuracy = 1;
//自动对焦的细搜索粒度
constexpr int kFineHalfWindow = kCoarseAddressAccuracy / 2;
constexpr int kLensStabilizationMilliseconds = 150;
constexpr int kMeasurementFrameTimeoutMilliseconds = 1200;
// 单 ROI 的初始安全门槛。真实左右相机、纹理和视差会影响分数，需用现场
// 样本继续标定；门槛不满足时用户仍可直接框选左右两个 ROI。
constexpr double kMinimumTemplateMatchScore = 0.50;
constexpr double kMinimumTemplateMatchPeakMargin = 0.02;

struct AutoFocusAbort
{
    QString message;
    bool cancelled = false;
};

cv::Mat toGrayMat(const QImage &source)
{
    if (source.isNull()) {
        return cv::Mat();
    }

    // CameraController 的回调图已经深拷贝。这里仍然 clone 一次，是为了让
    // OpenCV Mat 完全脱离 QImage 的行跨度和后续生命周期。
    if (source.format() == QImage::Format_Grayscale8) {
        return cv::Mat(source.height(),
                       source.width(),
                       CV_8UC1,
                       const_cast<uchar *>(source.constBits()),
                       source.bytesPerLine()).clone();
    }

    const QImage rgb = source.convertToFormat(QImage::Format_RGB888);
    const cv::Mat rgbView(rgb.height(),
                          rgb.width(),
                          CV_8UC3,
                          const_cast<uchar *>(rgb.constBits()),
                          rgb.bytesPerLine());
    cv::Mat gray;
    cv::cvtColor(rgbView, gray, cv::COLOR_RGB2GRAY);
    return gray;
}

cv::Rect clippedCvRoi(const QRect &roi, const cv::Mat &image)
{
    if (!roi.isValid() || roi.width() <= 0 || roi.height() <= 0 || image.empty()) {
        return cv::Rect();
    }
    const cv::Rect requested(roi.x(), roi.y(), roi.width(), roi.height());
    return requested & cv::Rect(0, 0, image.cols, image.rows);
}

QRect toQRect(const cv::Rect &roi)
{
    return QRect(roi.x, roi.y, roi.width, roi.height);
}

void waitForLensStability(const std::atomic_bool &cancelRequested)
{
    // 分成短睡眠，取消时不必额外等待完整的 150 ms。
    int remaining = kLensStabilizationMilliseconds;
    while (remaining > 0) {
        if (cancelRequested.load()) {
            throw AutoFocusAbort{QStringLiteral("自动对焦已取消。"), true};
        }
        const int slice = std::min(remaining, 10);
        std::this_thread::sleep_for(std::chrono::milliseconds(slice));
        remaining -= slice;
    }
}

QString frameToHex(const QByteArray &frame)
{
    return QString::fromLatin1(frame.toHex(' ').toUpper());
}

SynchronizerController::Channel toSynchronizerChannel(int channel)
{
    return channel == 1
        ? SynchronizerController::Channel::Channel1
        : SynchronizerController::Channel::Channel2;
}

GimbalController::Direction toControllerDirection(OnlineWorkflow::GimbalDirection direction)
{
    switch (direction) {
    case OnlineWorkflow::GimbalDirection::Up:
        return GimbalController::Direction::Up;
    case OnlineWorkflow::GimbalDirection::Down:
        return GimbalController::Direction::Down;
    case OnlineWorkflow::GimbalDirection::Left:
        return GimbalController::Direction::Left;
    case OnlineWorkflow::GimbalDirection::Right:
        return GimbalController::Direction::Right;
    case OnlineWorkflow::GimbalDirection::UpLeft:
        return GimbalController::Direction::UpLeft;
    case OnlineWorkflow::GimbalDirection::UpRight:
        return GimbalController::Direction::UpRight;
    case OnlineWorkflow::GimbalDirection::DownLeft:
        return GimbalController::Direction::DownLeft;
    case OnlineWorkflow::GimbalDirection::DownRight:
        return GimbalController::Direction::DownRight;
    }

    return GimbalController::Direction::Stop;
}

// 不同相机可能返回 "On"、"ON" 等不同大小写；比较时忽略大小写，
// 真正写回相机时仍使用 SDK 返回的原始字符串。
QString matchingValue(const QStringList &values, const QString &wanted)
{
    for (const QString &value : values) {
        if (value.compare(wanted, Qt::CaseInsensitive) == 0) {
            return value;
        }
    }
    return QString();
}

OnlineNumericParameter toOnlineParameter(const CameraNumericParameter &source)
{
    OnlineNumericParameter result;
    result.available = source.available;
    result.writable = source.writable;
    result.minimum = source.minimum;
    result.maximum = source.maximum;
    result.value = source.value;
    return result;
}

OnlineEnumParameter toOnlineParameter(const CameraEnumParameter &source)
{
    OnlineEnumParameter result;
    result.available = source.available;
    result.writable = source.writable;
    result.currentValue = source.currentValue;
    result.values = source.values;
    return result;
}

OnlineCameraParameterSnapshot toOnlineSnapshot(const CameraParameterSnapshot &source,
                                               bool valid)
{
    OnlineCameraParameterSnapshot result;
    result.valid = valid;
    result.exposure = toOnlineParameter(source.exposure);
    result.triggerMode = toOnlineParameter(source.triggerMode);
    result.triggerSource = toOnlineParameter(source.triggerSource);
    result.triggerActivation = toOnlineParameter(source.triggerActivation);
    result.softwareTriggerImplemented = source.softwareTriggerImplemented;
    return result;
}

OnlineLensAxisParameters toOnlineAxis(const LensAxisParameters &source)
{
    OnlineLensAxisParameters result;
    result.available = source.available;
    result.minimum = source.minimum;
    result.maximum = source.maximum;
    result.current = source.current;
    return result;
}

OnlineLensParameterSnapshot toOnlineSnapshot(const LensParameterSnapshot &source, bool valid)
{
    OnlineLensParameterSnapshot result;
    result.valid = valid;
    result.zoom = toOnlineAxis(source.zoom);
    result.focus = toOnlineAxis(source.focus);
    result.iris = toOnlineAxis(source.iris);
    return result;
}

// 参数配置失败时尽力恢复相机原来的状态。自动对焦收尾会检查返回值并汇总
// 恢复错误；普通采集的既有调用点仍保留原始业务错误作为首要信息。
bool restoreCameraParameters(CameraController *controller,
                             const CameraParameterSnapshot &original,
                             QString *errorMessage = nullptr,
                             bool restoreTriggerActivation = true)
{
    if (!controller || !controller->isOpen()) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("相机已关闭，无法恢复参数。");
        }
        return false;
    }

    QStringList failures;
    auto record = [&failures](bool success,
                              const QString &step,
                              const QString &detail) {
        if (!success) {
            failures.push_back(detail.isEmpty()
                ? step + QStringLiteral("失败")
                : QStringLiteral("%1失败：%2").arg(step, detail));
        }
    };

    QString stepError;
    bool stepSucceeded = false;
    const QString offValue = matchingValue(original.triggerMode.values, QStringLiteral("Off"));
    if (!offValue.isEmpty()) {
        stepSucceeded = controller->setTriggerMode(offValue, &stepError);
        record(stepSucceeded, QStringLiteral("临时关闭触发模式"), stepError);
    } else if (!original.triggerMode.currentValue.isEmpty()) {
        failures.push_back(QStringLiteral("恢复前无法找到 TriggerMode=Off 枚举值"));
    }
    if (!original.triggerSource.currentValue.isEmpty()) {
        stepError.clear();
        stepSucceeded = controller->setTriggerSource(
            original.triggerSource.currentValue, &stepError);
        record(stepSucceeded, QStringLiteral("恢复触发源"), stepError);
    }
    if (restoreTriggerActivation && !original.triggerActivation.currentValue.isEmpty()) {
        stepError.clear();
        stepSucceeded = controller->setTriggerActivation(
            original.triggerActivation.currentValue, &stepError);
        record(stepSucceeded, QStringLiteral("恢复触发边沿"), stepError);
    }
    if (original.exposure.available) {
        stepError.clear();
        stepSucceeded = controller->setExposure(original.exposure.value, &stepError);
        record(stepSucceeded, QStringLiteral("恢复曝光时间"), stepError);
    }
    if (!original.triggerMode.currentValue.isEmpty()) {
        stepError.clear();
        stepSucceeded = controller->setTriggerMode(
            original.triggerMode.currentValue, &stepError);
        record(stepSucceeded, QStringLiteral("恢复触发模式"), stepError);
    }

    if (errorMessage) {
        *errorMessage = failures.join(QStringLiteral("；"));
    }
    return failures.isEmpty();
}

} // namespace

struct OnlineWorkflow::AutoFocusOperation
{
    enum class Kind {
        ReferenceCapture,
        FullSearch
    };

    Kind kind = Kind::FullSearch;
    std::atomic_bool cancelRequested{false};
    std::thread worker;

    CameraParameterSnapshot originalLeftCamera;
    CameraParameterSnapshot originalRightCamera;
    bool originalLeftSaveEnabled = false;
    bool originalRightSaveEnabled = false;
    bool cameraStateSaved = false;

    LensParameterSnapshot originalLeftLens;
    LensParameterSnapshot originalRightLens;
    bool lensStateSaved = false;
    // 镜头命令可能已写入寄存器，却在等待或回读时失败。这时控制器
    // 的 current 缓存仍可能是旧值，所以失败回滚不能只依赖缓存比较。
    bool leftFocusMoveAttempted = false;
    bool leftIrisMoveAttempted = false;
    bool rightFocusMoveAttempted = false;
    bool rightIrisMoveAttempted = false;

    OnlineAutoFocusRequest request;
    OnlineAutoFocusResult result;
    QImage leftReferenceFrame;
    QImage rightReferenceFrame;
    bool success = false;
    bool cancelled = false;
    QString errorMessage;
};

OnlineWorkflow::OnlineWorkflow(QObject *parent)
    : QObject(parent)
    // 左右设备必须各有一个控制器对象。若共用一个对象，打开右侧设备时会覆盖左侧句柄。
    , leftCameraController_(new CameraController(this))
    , rightCameraController_(new CameraController(this))
    , leftLensController_(new LensController(this))
    , rightLensController_(new LensController(this))
    , gimbalController_(new GimbalController(this))
    , synchronizerController_(new SynchronizerController(this))
{
    // LensController 在自动对焦工作线程中发出参数快照，Qt 5 的队列连接
    // 需要在首次发射前显式注册自定义类型。
    qRegisterMetaType<LensParameterSnapshot>("LensParameterSnapshot");
    qRegisterMetaType<OnlineLensParameterSnapshot>("OnlineLensParameterSnapshot");
    qRegisterMetaType<OnlineAutoFocusResult>("OnlineAutoFocusResult");

    connectCameraSignals(leftCameraController_, CameraSide::Left);
    connectCameraSignals(rightCameraController_, CameraSide::Right);
    connectLensSignals(leftLensController_, CameraSide::Left);
    connectLensSignals(rightLensController_, CameraSide::Right);

    connect(gimbalController_, &GimbalController::connectionChanged, this, [this](bool connected) {
        emit gimbalConnectionChanged(connected);
        const QString message = connected
            ? QStringLiteral("云台串口已连接：") + gimbalController_->portName()
            : QStringLiteral("云台串口已断开。");
        emit statusChanged(message);
        emit serialLog(message);
    });
    connect(gimbalController_, &GimbalController::errorOccurred,
            this, &OnlineWorkflow::reportError);
    connect(gimbalController_, &GimbalController::frameSent, this, [this](const QByteArray &frame) {
        emit serialLog(QStringLiteral("云台 TX：") + frameToHex(frame));
    });
    connect(gimbalController_, &GimbalController::panAngleReceived,
            this, &OnlineWorkflow::gimbalPanAngleReceived);
    connect(gimbalController_, &GimbalController::tiltAngleReceived,
            this, &OnlineWorkflow::gimbalTiltAngleReceived);

    connect(synchronizerController_, &SynchronizerController::connectionChanged,
            this, [this](bool connected) {
        emit synchronizerConnectionChanged(connected);
        const QString message = connected
            ? QStringLiteral("同步器串口已连接：") + synchronizerController_->portName()
            : QStringLiteral("同步器串口已断开。");
        emit statusChanged(message);
        emit serialLog(message);
    });
    connect(synchronizerController_, &SynchronizerController::errorOccurred,
            this, [this](const QString &message) {
        reportError(message);

        // 外触发由本程序控制时，同步器故障可能让左右相机只收到一路脉冲。
        // 此时立即停止双路采集，等待用户检查接线后重新开始。
        if (captureActive_
            && activeCaptureSettings_.triggerMode == TriggerMode::External
            && (activeCaptureSettings_.leftSynchronizerChannel > 0
                || activeCaptureSettings_.rightSynchronizerChannel > 0)) {
            stopCapture();
        }
    });
    connect(synchronizerController_, &SynchronizerController::commandSent,
            this, [this](const QString &command) {
        emit serialLog(QStringLiteral("同步器 TX：") + command);
    });
    connect(synchronizerController_, &SynchronizerController::responseReceived,
            this, [this](const QString &response) {
        emit serialLog(QStringLiteral("同步器 RX：")
                       + (response.isEmpty() ? QStringLiteral("<ACK>") : response));
    });
    connect(synchronizerController_, &SynchronizerController::commandQueueFinished,
            this, [this]() {
        const QString message = QStringLiteral("同步器命令队列执行完成。");
        emit statusChanged(message);
        emit serialLog(message);
    });
}

OnlineWorkflow::~OnlineWorkflow()
{
    shutdownAutoFocusOperation();
    disconnectAll();
}

bool OnlineWorkflow::rejectWhileAutoFocusing(const QString &action)
{
    if (!autoFocusActive_) {
        return false;
    }
    reportError(QStringLiteral("自动对焦期间不能%1；请先等待完成或取消自动对焦。")
                    .arg(action));
    return true;
}

QVector<OnlineCameraDeviceInfo> OnlineWorkflow::scanCameras(int timeoutMs)
{
    if (rejectWhileAutoFocusing(QStringLiteral("扫描相机"))) {
        return {};
    }
    if (isCameraCapturing(CameraSide::Left) || isCameraCapturing(CameraSide::Right)) {
        reportCameraError(CameraSide::Left, QStringLiteral("采集期间不能重新扫描相机。"));
        return {};
    }

    QString error;
    const QVector<CameraDeviceInfo> devices = leftCameraController_->scanDevices(timeoutMs, &error);
    if (!error.isEmpty()) {
        reportCameraError(CameraSide::Left, error);
        return {};
    }

    QVector<OnlineCameraDeviceInfo> result;
    result.reserve(devices.size());
    for (const CameraDeviceInfo &device : devices) {
        OnlineCameraDeviceInfo info;
        info.displayName = device.displayName;
        info.modelName = device.modelName;
        info.serialNumber = device.serialNumber;
        info.ipAddress = device.ipAddress;
        result.push_back(info);
    }

    emit statusChanged(QStringLiteral("相机扫描完成，共发现 %1 台设备。").arg(result.size()));
    return result;
}

bool OnlineWorkflow::openCamera(CameraSide side, const QString &serialNumber)
{
    if (rejectWhileAutoFocusing(QStringLiteral("更换相机"))) {
        return false;
    }
    const QString normalizedSerial = serialNumber.trimmed();
    if (normalizedSerial.isEmpty()) {
        reportCameraError(side, QStringLiteral("请先扫描并选择有效相机。"));
        return false;
    }

    CameraController *controller = cameraController(side);
    CameraController *otherController = otherCameraController(side);
    if (otherController->isOpen()
        && otherController->serialNumber().compare(normalizedSerial, Qt::CaseInsensitive) == 0) {
        reportCameraError(side, QStringLiteral("左右相机不能使用同一个序列号。"));
        return false;
    }
    if (controller->isOpen()
        && controller->serialNumber().compare(normalizedSerial, Qt::CaseInsensitive) == 0) {
        return true;
    }
    if (captureActive_ || controller->isCapturing()) {
        reportCameraError(side, QStringLiteral("请先停止双路采集，再更换相机。"));
        return false;
    }

    QString error;
    if (!controller->openDevice(normalizedSerial, &error)) {
        reportCameraError(side, error.isEmpty() ? QStringLiteral("打开相机失败。") : error);
        return false;
    }
    return true;
}

void OnlineWorkflow::closeCamera(CameraSide side)
{
    if (rejectWhileAutoFocusing(QStringLiteral("关闭相机"))) {
        return;
    }
    if (captureActive_) {
        stopCapture();
    }
    CameraController *controller = cameraController(side);
    controller->setSaveEnabled(false);
    controller->stopCapture();
    controller->closeDevice();
}

void OnlineWorkflow::closeAllCameras()
{
    if (rejectWhileAutoFocusing(QStringLiteral("关闭相机"))) {
        return;
    }
    if (captureActive_) {
        stopCapture();
    }
    closeCamera(CameraSide::Left);
    closeCamera(CameraSide::Right);
}

bool OnlineWorkflow::isCameraOpen(CameraSide side) const
{
    return cameraController(side)->isOpen();
}

bool OnlineWorkflow::isCameraCapturing(CameraSide side) const
{
    return cameraController(side)->isCapturing();
}

QString OnlineWorkflow::cameraSerialNumber(CameraSide side) const
{
    return cameraController(side)->serialNumber();
}

OnlineCameraParameterSnapshot OnlineWorkflow::cameraParameters(CameraSide side)
{
    QString error;
    const CameraParameterSnapshot snapshot = cameraController(side)->readParameters(&error);
    if (!error.isEmpty()) {
        reportCameraError(side, error);
        return toOnlineSnapshot(snapshot, false);
    }
    return toOnlineSnapshot(snapshot, true);
}

bool OnlineWorkflow::setCameraSaveDirectory(CameraSide side, const QString &directory)
{
    if (rejectWhileAutoFocusing(QStringLiteral("更换存图目录"))) {
        return false;
    }
    if (captureActive_) {
        reportCameraError(side, QStringLiteral("采集期间不能更换存图目录。"));
        return false;
    }

    QString error;
    if (!cameraController(side)->setSaveDirectory(directory, &error)) {
        reportCameraError(side, error.isEmpty() ? QStringLiteral("设置存图目录失败。") : error);
        return false;
    }

    emit statusChanged(QStringLiteral("%1相机存图目录已设置：%2")
                           .arg(cameraName(side), directory));
    return true;
}

QString OnlineWorkflow::cameraSaveDirectory(CameraSide side) const
{
    return cameraController(side)->saveDirectory();
}

QVector<OnlineLensDeviceInfo> OnlineWorkflow::scanLenses()
{
    if (rejectWhileAutoFocusing(QStringLiteral("扫描镜头"))) {
        return {};
    }
    if (captureActive_) {
        reportError(QStringLiteral("采集期间不能重新扫描镜头控制器。"));
        return {};
    }

    QString error;
    const QVector<LensDeviceInfo> devices = LensController::scanDevices(&error);
    if (!error.isEmpty()) {
        reportError(error);
        return {};
    }

    QVector<OnlineLensDeviceInfo> result;
    result.reserve(devices.size());
    for (const LensDeviceInfo &device : devices) {
        OnlineLensDeviceInfo info;
        info.index = device.index;
        info.serialNumber = device.serialNumber;
        result.push_back(info);
    }
    emit statusChanged(QStringLiteral("镜头控制器扫描完成，共发现 %1 台设备。").arg(result.size()));
    return result;
}

bool OnlineWorkflow::openLens(CameraSide side,
                              quint32 deviceIndex,
                              const QString &serialNumber)
{
    if (rejectWhileAutoFocusing(QStringLiteral("更换镜头"))) {
        return false;
    }
    LensController *controller = lensController(side);
    LensController *otherController = otherLensController(side);
    if (otherController->isOpen() && otherController->deviceIndex() == deviceIndex) {
        reportLensError(side, QStringLiteral("左右镜头不能使用同一个控制器。"));
        return false;
    }
    if (controller->isOpen() && controller->deviceIndex() == deviceIndex) {
        return true;
    }
    if (captureActive_) {
        reportLensError(side, QStringLiteral("请先停止双路采集，再更换镜头。"));
        return false;
    }

    QString error;
    if (!controller->openDevice(deviceIndex, serialNumber, &error)) {
        // LensController 会为底层通信错误发出信号；这里补齐没有信号的兜底错误。
        if (error.isEmpty()) {
            reportLensError(side, QStringLiteral("打开镜头控制器失败。"));
        }
        return false;
    }
    return true;
}

void OnlineWorkflow::closeLens(CameraSide side)
{
    if (rejectWhileAutoFocusing(QStringLiteral("关闭镜头"))) {
        return;
    }
    if (captureActive_) {
        stopCapture();
    }
    lensController(side)->closeDevice();
}

void OnlineWorkflow::closeAllLenses()
{
    if (rejectWhileAutoFocusing(QStringLiteral("关闭镜头"))) {
        return;
    }
    if (captureActive_) {
        stopCapture();
    }
    closeLens(CameraSide::Left);
    closeLens(CameraSide::Right);
}

bool OnlineWorkflow::isLensOpen(CameraSide side) const
{
    return lensController(side)->isOpen();
}

quint32 OnlineWorkflow::lensDeviceIndex(CameraSide side) const
{
    return lensController(side)->deviceIndex();
}

QString OnlineWorkflow::lensSerialNumber(CameraSide side) const
{
    return lensController(side)->serialNumber();
}

OnlineLensParameterSnapshot OnlineWorkflow::lensParameters(CameraSide side) const
{
    const LensController *controller = lensController(side);
    return toOnlineSnapshot(controller->parameters(), controller->isOpen());
}

bool OnlineWorkflow::validateLensSettings(const LensSettings &settings,
                                          QString *errorMessage) const
{
    const OnlineLensParameterSnapshot left = lensParameters(CameraSide::Left);
    const OnlineLensParameterSnapshot right = lensParameters(CameraSide::Right);
    if (!left.valid || !right.valid) {
        *errorMessage = QStringLiteral("请先打开左右两个镜头控制器。");
        return false;
    }

    auto validateAxis = [errorMessage](const QString &name,
                                       quint16 value,
                                       const OnlineLensAxisParameters &leftAxis,
                                       const OnlineLensAxisParameters &rightAxis) {
        if (!leftAxis.available || !rightAxis.available) {
            *errorMessage = QStringLiteral("左右镜头必须都支持 %1 轴。").arg(name);
            return false;
        }
        const quint16 commonMinimum = std::max(leftAxis.minimum, rightAxis.minimum);
        const quint16 commonMaximum = std::min(leftAxis.maximum, rightAxis.maximum);
        if (commonMinimum > commonMaximum) {
            *errorMessage = QStringLiteral("左右镜头的 %1 范围没有交集。").arg(name);
            return false;
        }
        if (value < commonMinimum || value > commonMaximum) {
            *errorMessage = QStringLiteral("%1 必须位于左右镜头共同范围 %2 到 %3 之间。")
                                .arg(name)
                                .arg(commonMinimum)
                                .arg(commonMaximum);
            return false;
        }
        return true;
    };

    if (settings.keepCurrentPositions) {
        // 自动对焦结果是左右独立值。这里只确认三个轴仍然存在，不读取页面的
        // 公共目标值，更不能移动 Zoom 后继续沿用旧倍率下的对焦结果。
        if (!left.zoom.available || !right.zoom.available
            || !left.focus.available || !right.focus.available
            || !left.iris.available || !right.iris.available) {
            *errorMessage = QStringLiteral("自动对焦结果无法保留：左右镜头的 Zoom/Focus/Iris 能力已变化。");
            return false;
        }
        return true;
    }

    return validateAxis(QStringLiteral("Zoom"), settings.zoom, left.zoom, right.zoom)
        && validateAxis(QStringLiteral("Focus"), settings.focus, left.focus, right.focus)
        && validateAxis(QStringLiteral("Iris"), settings.iris, left.iris, right.iris);
}

bool OnlineWorkflow::applyLensSettings(const LensSettings &settings)
{
    QString validationError;
    if (!validateLensSettings(settings, &validationError)) {
        reportError(validationError);
        return false;
    }

    LensController *left = leftLensController_;
    LensController *right = rightLensController_;
    const LensParameterSnapshot oldLeft = left->parameters();
    const LensParameterSnapshot oldRight = right->parameters();

    if (settings.keepCurrentPositions) {
        emit statusChanged(QStringLiteral("保留左右镜头各自的自动对焦结果，不覆盖当前 Zoom/Focus/Iris。"));
        return true;
    }

    struct CompletedMove {
        LensController *controller = nullptr;
        int axis = 0; // 0=Zoom，1=Focus，2=Iris
        quint16 oldValue = 0;
    };
    QVector<CompletedMove> completedMoves;

    auto move = [&completedMoves](LensController *controller,
                                  int axis,
                                  quint16 oldValue,
                                  quint16 newValue) {
        if (oldValue == newValue) {
            return true;
        }
        QString error;
        bool ok = false;
        if (axis == 0) {
            ok = controller->setZoom(newValue, &error);
        } else if (axis == 1) {
            ok = controller->setFocus(newValue, &error);
        } else {
            ok = controller->setIris(newValue, &error);
        }
        if (ok) {
            completedMoves.push_back({controller, axis, oldValue});
        }
        return ok;
    };

    // 先把所有范围校验完，再真正移动。若后续某一步失败，按相反顺序退回已移动的轴。
    const bool ok = move(left, 0, oldLeft.zoom.current, settings.zoom)
        && move(left, 1, oldLeft.focus.current, settings.focus)
        && move(left, 2, oldLeft.iris.current, settings.iris)
        && move(right, 0, oldRight.zoom.current, settings.zoom)
        && move(right, 1, oldRight.focus.current, settings.focus)
        && move(right, 2, oldRight.iris.current, settings.iris);
    if (ok) {
        emit statusChanged(QStringLiteral("左右镜头参数已应用。"));
        return true;
    }

    for (auto iterator = completedMoves.crbegin(); iterator != completedMoves.crend(); ++iterator) {
        QString ignoredError;
        if (iterator->axis == 0) {
            iterator->controller->setZoom(iterator->oldValue, &ignoredError);
        } else if (iterator->axis == 1) {
            iterator->controller->setFocus(iterator->oldValue, &ignoredError);
        } else {
            iterator->controller->setIris(iterator->oldValue, &ignoredError);
        }
    }
    return false;
}

bool OnlineWorkflow::validateCameraSettings(
    const CaptureSettings &settings,
    const OnlineCameraParameterSnapshot &left,
    const OnlineCameraParameterSnapshot &right,
    QString *errorMessage) const
{
    if (!left.valid || !right.valid) {
        *errorMessage = QStringLiteral("无法读取左右相机参数。");
        return false;
    }

    auto validateOne = [this, &settings, errorMessage](
                           CameraSide side,
                           const OnlineCameraParameterSnapshot &snapshot,
                           const QString &externalSource,
                           const QString &externalActivation) {
        const QString sideName = cameraName(side);
        if (!snapshot.exposure.available || !snapshot.exposure.writable) {
            *errorMessage = QStringLiteral("%1相机当前不能设置曝光时间。").arg(sideName);
            return false;
        }
        if (settings.exposure < snapshot.exposure.minimum
            || settings.exposure > snapshot.exposure.maximum) {
            *errorMessage = QStringLiteral("曝光时间不在%1相机允许范围 %2 到 %3 内。")
                                .arg(sideName)
                                .arg(snapshot.exposure.minimum)
                                .arg(snapshot.exposure.maximum);
            return false;
        }
        if (!snapshot.triggerMode.available || !snapshot.triggerMode.writable
            || matchingValue(snapshot.triggerMode.values, QStringLiteral("Off")).isEmpty()
            || matchingValue(snapshot.triggerMode.values, QStringLiteral("On")).isEmpty()) {
            *errorMessage = QStringLiteral("%1相机当前不能切换触发模式。").arg(sideName);
            return false;
        }
        if (!snapshot.triggerSource.available || !snapshot.triggerSource.writable) {
            *errorMessage = QStringLiteral("%1相机当前不能设置触发源。").arg(sideName);
            return false;
        }

        if (settings.triggerMode == TriggerMode::External
            && externalSource.compare(QStringLiteral("Software"), Qt::CaseInsensitive) == 0) {
            *errorMessage = QStringLiteral("%1相机的外触发输入源不能选择 Software。").arg(sideName);
            return false;
        }
        const QString wantedSource = settings.triggerMode == TriggerMode::Software
            ? matchingValue(snapshot.triggerSource.values, QStringLiteral("Software"))
            : matchingValue(snapshot.triggerSource.values, externalSource);
        if (wantedSource.isEmpty()) {
            *errorMessage = settings.triggerMode == TriggerMode::Software
                ? QStringLiteral("%1相机不支持 Software 软触发源。").arg(sideName)
                : QStringLiteral("%1相机不支持所选外触发源。").arg(sideName);
            return false;
        }
        if (settings.triggerMode == TriggerMode::Software
            && !snapshot.softwareTriggerImplemented) {
            *errorMessage = QStringLiteral("%1相机没有实现软件触发指令。").arg(sideName);
            return false;
        }

        // 有些相机没有 TriggerActivation 节点。没有这个节点时使用相机默认边沿；
        // 有该节点时，页面必须给出一个相机实际支持的选项。
        if (settings.triggerMode == TriggerMode::External
            && snapshot.triggerActivation.available) {
            if (!snapshot.triggerActivation.writable
                || matchingValue(snapshot.triggerActivation.values, externalActivation).isEmpty()) {
                *errorMessage = QStringLiteral("%1相机不支持所选外触发边沿。").arg(sideName);
                return false;
            }
        }
        return true;
    };

    if (!validateOne(CameraSide::Left, left,
                     settings.leftTriggerSource, settings.leftTriggerActivation)
        || !validateOne(CameraSide::Right, right,
                        settings.rightTriggerSource, settings.rightTriggerActivation)) {
        return false;
    }

    const int channels[] = {
        settings.leftSynchronizerChannel,
        settings.rightSynchronizerChannel
    };
    for (int channel : channels) {
        if (channel < 0 || channel > 2) {
            *errorMessage = QStringLiteral("同步器通道只能选择“不由程序控制”、CH1 或 CH2。");
            return false;
        }
    }
    if (settings.triggerMode == TriggerMode::External
        && (channels[0] > 0 || channels[1] > 0)
        && !isSynchronizerConnected()) {
        *errorMessage = QStringLiteral("已选择由程序控制同步器通道，请先连接同步器；也可选择“不由程序控制”。");
        return false;
    }
    return true;
}

bool OnlineWorkflow::configureCameras(const CaptureSettings &settings)
{
    QString leftError;
    QString rightError;
    const CameraParameterSnapshot originalLeft = leftCameraController_->readParameters(&leftError);
    const CameraParameterSnapshot originalRight = rightCameraController_->readParameters(&rightError);
    if (!leftError.isEmpty()) {
        reportCameraError(CameraSide::Left, leftError);
        return false;
    }
    if (!rightError.isEmpty()) {
        reportCameraError(CameraSide::Right, rightError);
        return false;
    }

    auto restoreBoth = [this, &settings, &originalLeft, &originalRight]() {
        // 软触发配置从未改 TriggerActivation，不应因某些相机的该节点
        // 可读但不可写，把本可恢复的软触发任务误判为失败。
        const bool activationWasConfigured = settings.triggerMode == TriggerMode::External;
        restoreCameraParameters(
            leftCameraController_, originalLeft, nullptr, activationWasConfigured);
        restoreCameraParameters(
            rightCameraController_, originalRight, nullptr, activationWasConfigured);
    };
    auto fail = [this, &restoreBoth](CameraSide side, const QString &error) {
        restoreBoth();
        reportCameraError(side, error);
        return false;
    };

    // 触发源和触发边沿通常只有在 TriggerMode=Off 时可写。
    // 因此先关闭两台相机的触发，再重新读取一次“当前可写能力”。
    const QString leftOff = matchingValue(originalLeft.triggerMode.values, QStringLiteral("Off"));
    const QString rightOff = matchingValue(originalRight.triggerMode.values, QStringLiteral("Off"));
    if (leftOff.isEmpty() || rightOff.isEmpty()) {
        reportError(QStringLiteral("左右相机必须都支持关闭触发模式。"));
        return false;
    }
    if (!leftCameraController_->setTriggerMode(leftOff, &leftError)) {
        return fail(CameraSide::Left, leftError);
    }
    if (!rightCameraController_->setTriggerMode(rightOff, &rightError)) {
        return fail(CameraSide::Right, rightError);
    }

    const CameraParameterSnapshot writableLeft = leftCameraController_->readParameters(&leftError);
    const CameraParameterSnapshot writableRight = rightCameraController_->readParameters(&rightError);
    if (!leftError.isEmpty()) {
        return fail(CameraSide::Left, leftError);
    }
    if (!rightError.isEmpty()) {
        return fail(CameraSide::Right, rightError);
    }

    QString validationError;
    if (!validateCameraSettings(settings,
                                toOnlineSnapshot(writableLeft, true),
                                toOnlineSnapshot(writableRight, true),
                                &validationError)) {
        restoreBoth();
        reportError(validationError);
        return false;
    }

    const QString leftSource = settings.triggerMode == TriggerMode::Software
        ? matchingValue(writableLeft.triggerSource.values, QStringLiteral("Software"))
        : matchingValue(writableLeft.triggerSource.values, settings.leftTriggerSource);
    const QString rightSource = settings.triggerMode == TriggerMode::Software
        ? matchingValue(writableRight.triggerSource.values, QStringLiteral("Software"))
        : matchingValue(writableRight.triggerSource.values, settings.rightTriggerSource);

    if (!leftCameraController_->setTriggerSource(leftSource, &leftError)) {
        return fail(CameraSide::Left, leftError);
    }
    if (!rightCameraController_->setTriggerSource(rightSource, &rightError)) {
        return fail(CameraSide::Right, rightError);
    }

    if (settings.triggerMode == TriggerMode::External) {
        if (writableLeft.triggerActivation.available
            && !leftCameraController_->setTriggerActivation(
                matchingValue(writableLeft.triggerActivation.values,
                              settings.leftTriggerActivation),
                &leftError)) {
            return fail(CameraSide::Left, leftError);
        }
        if (writableRight.triggerActivation.available
            && !rightCameraController_->setTriggerActivation(
                matchingValue(writableRight.triggerActivation.values,
                              settings.rightTriggerActivation),
                &rightError)) {
            return fail(CameraSide::Right, rightError);
        }
    }

    if (!leftCameraController_->setExposure(settings.exposure, &leftError)) {
        return fail(CameraSide::Left, leftError);
    }
    if (!rightCameraController_->setExposure(settings.exposure, &rightError)) {
        return fail(CameraSide::Right, rightError);
    }

    const QString leftOn = matchingValue(writableLeft.triggerMode.values, QStringLiteral("On"));
    const QString rightOn = matchingValue(writableRight.triggerMode.values, QStringLiteral("On"));
    if (!leftCameraController_->setTriggerMode(leftOn, &leftError)) {
        return fail(CameraSide::Left, leftError);
    }
    if (!rightCameraController_->setTriggerMode(rightOn, &rightError)) {
        return fail(CameraSide::Right, rightError);
    }

    emit statusChanged(QStringLiteral("左右相机的曝光与触发参数已应用。"));
    return true;
}

bool OnlineWorkflow::startCapture(const CaptureSettings &captureSettings,
                                  const LensSettings &lensSettings)
{
    if (rejectWhileAutoFocusing(QStringLiteral("启动正式采集"))) {
        return false;
    }
    if (captureActive_) {
        if (activeCaptureSettings_.triggerMode != TriggerMode::Software) {
            reportError(QStringLiteral("外触发采集已经运行，请先停采再重新启动。"));
            return false;
        }

        // 软触发模式下，采集流只启动一次；再次点击按钮只给左右相机各发一条触发指令。
        if (!triggerSoftwarePair()) {
            stopCapture();
            return false;
        }
        emit statusChanged(QStringLiteral("已再次向左右相机发送软件触发指令。"));
        return true;
    }

    if (!isCameraOpen(CameraSide::Left) || !isCameraOpen(CameraSide::Right)) {
        reportError(QStringLiteral("请先打开左右两台相机。"));
        return false;
    }
    if (!isLensOpen(CameraSide::Left) || !isLensOpen(CameraSide::Right)) {
        reportError(QStringLiteral("请先打开左右两个镜头控制器。"));
        return false;
    }
    if (cameraSaveDirectory(CameraSide::Left).isEmpty()
        || cameraSaveDirectory(CameraSide::Right).isEmpty()) {
        reportError(QStringLiteral("请先设置左右相机的存图目录。"));
        return false;
    }
    if (isCameraCapturing(CameraSide::Left) || isCameraCapturing(CameraSide::Right)) {
        reportError(QStringLiteral("检测到未由在线工作流管理的采集状态，请先同时停采。"));
        return false;
    }

    const int requestedChannels[] = {
        captureSettings.leftSynchronizerChannel,
        captureSettings.rightSynchronizerChannel
    };
    for (int channel : requestedChannels) {
        if (channel < 0 || channel > 2) {
            reportError(QStringLiteral("同步器通道只能选择“不由程序控制”、CH1 或 CH2。"));
            return false;
        }
    }
    if (captureSettings.triggerMode == TriggerMode::External
        && (requestedChannels[0] > 0 || requestedChannels[1] > 0)
        && !isSynchronizerConnected()) {
        reportError(QStringLiteral(
            "已选择由程序控制同步器通道，请先连接同步器；也可选择“不由程序控制”。"));
        return false;
    }

    const LensParameterSnapshot originalLeftLens = leftLensController_->parameters();
    const LensParameterSnapshot originalRightLens = rightLensController_->parameters();
    if (!applyLensSettings(lensSettings)) {
        return false;
    }
    if (!configureCameras(captureSettings)) {
        // 相机配置失败时，镜头已经移动过。这里分别恢复左右原位置，
        // 不能使用共同 LensSettings，因为两只镜头的原位置可能并不相同。
        QString ignoredError;
        if (leftLensController_->parameters().iris.current != originalLeftLens.iris.current) {
            leftLensController_->setIris(originalLeftLens.iris.current, &ignoredError);
        }
        if (leftLensController_->parameters().focus.current != originalLeftLens.focus.current) {
            leftLensController_->setFocus(originalLeftLens.focus.current, &ignoredError);
        }
        if (leftLensController_->parameters().zoom.current != originalLeftLens.zoom.current) {
            leftLensController_->setZoom(originalLeftLens.zoom.current, &ignoredError);
        }
        if (rightLensController_->parameters().iris.current != originalRightLens.iris.current) {
            rightLensController_->setIris(originalRightLens.iris.current, &ignoredError);
        }
        if (rightLensController_->parameters().focus.current != originalRightLens.focus.current) {
            rightLensController_->setFocus(originalRightLens.focus.current, &ignoredError);
        }
        if (rightLensController_->parameters().zoom.current != originalRightLens.zoom.current) {
            rightLensController_->setZoom(originalRightLens.zoom.current, &ignoredError);
        }
        return false;
    }

    leftCameraController_->setSaveEnabled(true);
    rightCameraController_->setSaveEnabled(true);

    QString error;
    if (!leftCameraController_->startCapture(&error)) {
        leftCameraController_->setSaveEnabled(false);
        rightCameraController_->setSaveEnabled(false);
        reportCameraError(CameraSide::Left, error);
        return false;
    }
    if (!rightCameraController_->startCapture(&error)) {
        leftCameraController_->stopCapture();
        leftCameraController_->setSaveEnabled(false);
        rightCameraController_->setSaveEnabled(false);
        reportCameraError(CameraSide::Right, error);
        return false;
    }

    activeCaptureSettings_ = captureSettings;
    captureActive_ = true;
    emit captureActiveChanged(true);

    bool triggerReady = false;
    if (captureSettings.triggerMode == TriggerMode::Software) {
        // SDK 调用是先左后右，属于“成对软触发”，不是硬件级同时脉冲。
        triggerReady = triggerSoftwarePair();
    } else {
        // 外触发先让两台相机进入等待状态，再开启所选同步器输出。
        triggerReady = queueExternalOutputs(true);
    }

    if (!triggerReady) {
        stopCapture();
        return false;
    }

    emit statusChanged(captureSettings.triggerMode == TriggerMode::Software
                           ? QStringLiteral("双路采集已启动，并已发送第一组软件触发指令。")
                           : QStringLiteral("双路采集已启动，正在等待外部触发信号。"));
    return true;
}

void OnlineWorkflow::stopCapture()
{
    if (autoFocusActive_) {
        reportError(QStringLiteral("自动对焦使用的是独立临时采集，请使用“取消自动对焦”停止。"));
        return;
    }
    const bool wasActive = captureActive_;
    const CaptureSettings previousSettings = activeCaptureSettings_;

    // 先清除工作流状态，可防止“关闭同步器输出失败”的错误信号再次递归调用停采。
    captureActive_ = false;
    if (wasActive) {
        emit captureActiveChanged(false);
    }

    if (wasActive && previousSettings.triggerMode == TriggerMode::External) {
        // 停采顺序与启动相反：先停止触发源，再停止相机取流。
        queueExternalOutputs(false);
    }

    leftCameraController_->stopCapture();
    rightCameraController_->stopCapture();
    leftCameraController_->setSaveEnabled(false);
    rightCameraController_->setSaveEnabled(false);

    if (wasActive) {
        emit statusChanged(QStringLiteral("左右相机已同时停止采集。"));
    }
}

bool OnlineWorkflow::isCaptureActive() const
{
    return captureActive_;
}

OnlineWorkflow::TriggerMode OnlineWorkflow::activeTriggerMode() const
{
    return activeCaptureSettings_.triggerMode;
}

bool OnlineWorkflow::captureAutoFocusReference(double cameraExposure)
{
    return beginAutoFocusOperation(true, cameraExposure, OnlineAutoFocusRequest{});
}

bool OnlineWorkflow::startAutoFocus(const OnlineAutoFocusRequest &request)
{
    return beginAutoFocusOperation(false, request.cameraExposure, request);
}

bool OnlineWorkflow::isAutoFocusActive() const
{
    return autoFocusActive_;
}

void OnlineWorkflow::cancelAutoFocus()
{
    if (!autoFocusOperation_ || !autoFocusActive_) {
        return;
    }
    autoFocusOperation_->cancelRequested.store(true);
    emit statusChanged(QStringLiteral("正在取消自动对焦，请等待当前硬件操作安全结束……"));
}

bool OnlineWorkflow::beginAutoFocusOperation(bool referenceOnly,
                                             double cameraExposure,
                                             const OnlineAutoFocusRequest &request)
{
    if (autoFocusActive_) {
        reportError(QStringLiteral("已有自动对焦任务正在运行。"));
        return false;
    }
    if (captureActive_
        || isCameraCapturing(CameraSide::Left)
        || isCameraCapturing(CameraSide::Right)) {
        reportError(QStringLiteral("请先停止正式双路采集，再获取参考帧或执行自动对焦。"));
        return false;
    }
    if (!isCameraOpen(CameraSide::Left) || !isCameraOpen(CameraSide::Right)) {
        reportError(QStringLiteral("请先打开左右两台相机。"));
        return false;
    }
    if (!referenceOnly
        && (!isLensOpen(CameraSide::Left) || !isLensOpen(CameraSide::Right))) {
        reportError(QStringLiteral("请先打开左右两个镜头控制器。"));
        return false;
    }

    autoFocusOperation_.reset(new AutoFocusOperation);
    AutoFocusOperation *operation = autoFocusOperation_.get();
    operation->kind = referenceOnly
        ? AutoFocusOperation::Kind::ReferenceCapture
        : AutoFocusOperation::Kind::FullSearch;
    operation->request = request;

    if (!referenceOnly) {
        operation->originalLeftLens = leftLensController_->parameters();
        operation->originalRightLens = rightLensController_->parameters();
        operation->lensStateSaved = true;
    }

    autoFocusActive_ = true;
    emit autoFocusActiveChanged(true);
    emit statusChanged(referenceOnly
                           ? QStringLiteral("正在准备不存盘的 ROI 参考帧采集……")
                           : QStringLiteral("正在准备左右自动对焦与曝光……"));

    if (!prepareAutoFocusCameras(cameraExposure)) {
        QString restoreError;
        restoreAutoFocusCameraState(&restoreError);
        autoFocusActive_ = false;
        emit autoFocusActiveChanged(false);
        QString message = QStringLiteral(
            "自动对焦相机准备失败，请查看状态信息中的具体相机错误。");
        if (!restoreError.isEmpty()) {
            message += QStringLiteral("恢复相机状态也失败：%1").arg(restoreError);
        }
        emit autoFocusFailed(message);
        autoFocusOperation_.reset();
        return false;
    }

    try {
        operation->worker = std::thread([this, operation]() {
            try {
                auto throwIfCancelled = [operation]() {
                    if (operation->cancelRequested.load()) {
                        throw AutoFocusAbort{QStringLiteral("自动对焦已取消。"), true};
                    }
                };

                if (operation->kind == AutoFocusOperation::Kind::ReferenceCapture) {
                    QString error;
                    throwIfCancelled();
                    if (!leftCameraController_->captureSoftwareFrame(
                            &operation->leftReferenceFrame,
                            kMeasurementFrameTimeoutMilliseconds,
                            &error)) {
                        throw AutoFocusAbort{
                            QStringLiteral("获取左相机 ROI 参考帧失败：%1").arg(error), false};
                    }
                    throwIfCancelled();
                    if (!rightCameraController_->captureSoftwareFrame(
                            &operation->rightReferenceFrame,
                            kMeasurementFrameTimeoutMilliseconds,
                            &error)) {
                        throw AutoFocusAbort{
                            QStringLiteral("获取右相机 ROI 参考帧失败：%1").arg(error), false};
                    }
                    operation->success = true;
                } else {
                    QRect leftRoi = operation->request.leftRoi.normalized();
                    QRect rightRoi = operation->request.rightRoi.normalized();
                    const bool hasLeftRoi = leftRoi.isValid()
                        && leftRoi.width() > 0 && leftRoi.height() > 0;
                    const bool hasRightRoi = rightRoi.isValid()
                        && rightRoi.width() > 0 && rightRoi.height() > 0;
                    bool leftMatched = false;
                    bool rightMatched = false;
                    double leftMatchScore = 0.0;
                    double leftMatchPeakMargin = 0.0;
                    double rightMatchScore = 0.0;
                    double rightMatchPeakMargin = 0.0;

                    // 只选一侧时，以该侧 ROI 为模板在另一侧整图中寻找；两侧都选
                    // 或都不选时不做模板匹配。这一规则左右完全对称。
                    if (hasLeftRoi != hasRightRoi) {
                        const cv::Mat leftReference = toGrayMat(operation->request.leftReferenceFrame);
                        const cv::Mat rightReference = toGrayMat(operation->request.rightReferenceFrame);
                        if (leftReference.empty() || rightReference.empty()) {
                            throw AutoFocusAbort{
                                QStringLiteral("单侧 ROI 需要左右参考帧，请先点击“获取 ROI 参考帧”。"),
                                false};
                        }

                        if (hasLeftRoi) {
                            const cv::Rect sourceRoi = clippedCvRoi(leftRoi, leftReference);
                            if (sourceRoi.width != leftRoi.width()
                                || sourceRoi.height != leftRoi.height()) {
                                throw AutoFocusAbort{QStringLiteral("左 ROI 超出参考帧范围。"), false};
                            }
                            const cv::Mat imageTemplate = leftReference(sourceRoi).clone();
                            double bestScore = 0.0;
                            double secondBestScore = std::numeric_limits<double>::quiet_NaN();
                            const cv::Rect matched = matchTemplateCUDA(
                                rightReference, imageTemplate, &bestScore, &secondBestScore);
                            if (matched.width <= 0 || matched.height <= 0) {
                                throw AutoFocusAbort{QStringLiteral("使用左 ROI 在右图模板匹配失败。"), false};
                            }
                            const double peakMargin = std::isfinite(secondBestScore)
                                ? bestScore - secondBestScore
                                : bestScore;
                            if (!std::isfinite(bestScore)
                                || bestScore < kMinimumTemplateMatchScore
                                || peakMargin < kMinimumTemplateMatchPeakMargin) {
                                throw AutoFocusAbort{
                                    QStringLiteral(
                                        "使用左 ROI 在右图模板匹配不可靠（峰值=%1，峰差=%2）；"
                                        "请重选有纹理 ROI，或同时框选左右 ROI。")
                                        .arg(bestScore, 0, 'f', 3)
                                        .arg(peakMargin, 0, 'f', 3),
                                    false};
                            }
                            rightRoi = toQRect(matched);
                            rightMatched = true;
                            rightMatchScore = bestScore;
                            rightMatchPeakMargin = peakMargin;
                        } else {
                            const cv::Rect sourceRoi = clippedCvRoi(rightRoi, rightReference);
                            if (sourceRoi.width != rightRoi.width()
                                || sourceRoi.height != rightRoi.height()) {
                                throw AutoFocusAbort{QStringLiteral("右 ROI 超出参考帧范围。"), false};
                            }
                            const cv::Mat imageTemplate = rightReference(sourceRoi).clone();
                            double bestScore = 0.0;
                            double secondBestScore = std::numeric_limits<double>::quiet_NaN();
                            const cv::Rect matched = matchTemplateCUDA(
                                leftReference, imageTemplate, &bestScore, &secondBestScore);
                            if (matched.width <= 0 || matched.height <= 0) {
                                throw AutoFocusAbort{QStringLiteral("使用右 ROI 在左图模板匹配失败。"), false};
                            }
                            const double peakMargin = std::isfinite(secondBestScore)
                                ? bestScore - secondBestScore
                                : bestScore;
                            if (!std::isfinite(bestScore)
                                || bestScore < kMinimumTemplateMatchScore
                                || peakMargin < kMinimumTemplateMatchPeakMargin) {
                                throw AutoFocusAbort{
                                    QStringLiteral(
                                        "使用右 ROI 在左图模板匹配不可靠（峰值=%1，峰差=%2）；"
                                        "请重选有纹理 ROI，或同时框选左右 ROI。")
                                        .arg(bestScore, 0, 'f', 3)
                                        .arg(peakMargin, 0, 'f', 3),
                                    false};
                            }
                            leftRoi = toQRect(matched);
                            leftMatched = true;
                            leftMatchScore = bestScore;
                            leftMatchPeakMargin = peakMargin;
                        }
                    }

                    auto runSide = [this, operation, &throwIfCancelled](
                                       CameraSide side,
                                       const QRect &evaluationRoi,
                                       bool matchedFromOtherSide,
                                       double roiMatchScore,
                                       double roiMatchPeakMargin,
                                       const LensParameterSnapshot &lensSnapshot,
                                       OnlineAutoFocusSideResult *result) {
                        CameraController *camera = cameraController(side);
                        LensController *lens = lensController(side);
                        const QString sideName = cameraName(side);

                        if (!lensSnapshot.zoom.available
                            || !lensSnapshot.focus.available
                            || !lensSnapshot.iris.available) {
                            throw AutoFocusAbort{
                                QStringLiteral("%1镜头必须支持 Zoom、Focus 和 Iris。")
                                    .arg(sideName),
                                false};
                        }

                        double calculatedMinimum = 0.0;
                        double calculatedMaximum = 0.0;
                        caluFocusRange(static_cast<double>(lensSnapshot.zoom.current),
                                       calculatedMinimum,
                                       calculatedMaximum);
                        if (!std::isfinite(calculatedMinimum)
                            || !std::isfinite(calculatedMaximum)
                            || calculatedMinimum > calculatedMaximum) {
                            throw AutoFocusAbort{
                                QStringLiteral("%1镜头在 Zoom=%2 时无法计算有效 Focus 范围。")
                                    .arg(sideName)
                                    .arg(lensSnapshot.zoom.current),
                                false};
                        }

                        const int focusMinimum = std::max<int>(
                            lensSnapshot.focus.minimum,
                            static_cast<int>(std::ceil(calculatedMinimum)));
                        const int focusMaximum = std::min<int>(
                            lensSnapshot.focus.maximum,
                            static_cast<int>(std::floor(calculatedMaximum)));
                        if (focusMinimum > focusMaximum) {
                            throw AutoFocusAbort{
                                QStringLiteral("%1镜头的曲线 Focus 范围与机械范围没有交集。")
                                    .arg(sideName),
                                false};
                        }

                        quint16 currentFocus = lensSnapshot.focus.current;
                        quint16 currentIris = lensSnapshot.iris.current;

                        auto moveAxis = [operation,
                                         lens,
                                         side,
                                         sideName,
                                         &currentFocus,
                                         &currentIris](
                                            bool irisAxis,
                                            quint16 candidate) {
                            if (operation->cancelRequested.load()) {
                                throw AutoFocusAbort{QStringLiteral("自动对焦已取消。"), true};
                            }
                            quint16 &current = irisAxis ? currentIris : currentFocus;
                            if (current == candidate) {
                                return;
                            }
                            QString error;
                            bool &moveAttempted = side == CameraSide::Left
                                ? (irisAxis ? operation->leftIrisMoveAttempted
                                            : operation->leftFocusMoveAttempted)
                                : (irisAxis ? operation->rightIrisMoveAttempted
                                            : operation->rightFocusMoveAttempted);
                            // 在调用 set* 之前记录：返回 false 也可能是“已写入，但等待/回读失败”。
                            moveAttempted = true;
                            const bool moved = irisAxis
                                ? lens->setIris(candidate, &error)
                                : lens->setFocus(candidate, &error);
                            if (!moved) {
                                throw AutoFocusAbort{
                                    QStringLiteral("%1镜头移动 %2 到 %3 失败：%4")
                                        .arg(sideName,
                                             irisAxis ? QStringLiteral("Iris")
                                                      : QStringLiteral("Focus"))
                                        .arg(candidate)
                                        .arg(error),
                                    false};
                            }
                            current = candidate;
                        };

                        auto evaluate = [this,
                                         operation,
                                         side,
                                         sideName,
                                         camera,
                                         &evaluationRoi,
                                         &moveAxis](bool irisAxis,
                                                    bool entropyMetric,
                                                    const QString &stage,
                                                    quint16 candidate) {
                            moveAxis(irisAxis, candidate);
                            waitForLensStability(operation->cancelRequested);

                            QImage frame;
                            QString error;
                            if (!camera->captureSoftwareFrame(
                                    &frame,
                                    kMeasurementFrameTimeoutMilliseconds,
                                    &error)) {
                                throw AutoFocusAbort{
                                    QStringLiteral("%1相机在%2候选 %3 取帧失败：%4")
                                        .arg(sideName, stage)
                                        .arg(candidate)
                                        .arg(error),
                                    false};
                            }

                            cv::Mat gray = toGrayMat(frame);
                            if (gray.empty()) {
                                throw AutoFocusAbort{
                                    QStringLiteral("%1相机在%2返回了空图像。")
                                        .arg(sideName, stage),
                                    false};
                            }

                            cv::Mat evaluationImage = gray;
                            if (evaluationRoi.isValid()
                                && evaluationRoi.width() > 0
                                && evaluationRoi.height() > 0) {
                                const cv::Rect safeRoi = clippedCvRoi(evaluationRoi, gray);
                                if (safeRoi.width != evaluationRoi.width()
                                    || safeRoi.height != evaluationRoi.height()) {
                                    throw AutoFocusAbort{
                                        QStringLiteral("%1 ROI 超出本次评价帧范围。")
                                            .arg(sideName),
                                        false};
                                }
                                evaluationImage = gray(safeRoi);
                            }

                            double score = 0.0;
                            if (entropyMetric) {
                                computeEntropyScore(evaluationImage, score);
                            } else {
                                computeBrennerSharpness(evaluationImage, score);
                            }
                            if (!std::isfinite(score)) {
                                throw AutoFocusAbort{
                                    QStringLiteral("%1相机在%2得到无效评价值。")
                                        .arg(sideName, stage),
                                    false};
                            }
                            postAutoFocusProgress(side, stage, candidate, score);
                            return score;
                        };

                        auto search = [&evaluate](bool irisAxis,
                                                  bool entropyMetric,
                                                  const QString &stage,
                                                  quint16 minimum,
                                                  quint16 maximum,
                                                  quint16 accuracy,
                                                  double *bestScore) {
                            std::map<quint16, double> scores;
                            const int best = golden_section_integer(
                                [&](quint16 candidate) {
                                    const double score = evaluate(
                                        irisAxis, entropyMetric, stage, candidate);
                                    scores[candidate] = score;
                                    return score;
                                },
                                minimum,
                                maximum,
                                accuracy);
                            const quint16 bestCandidate = static_cast<quint16>(best);
                            const auto found = scores.find(bestCandidate);
                            *bestScore = found == scores.end()
                                ? evaluate(irisAxis,
                                           entropyMetric,
                                           stage,
                                           bestCandidate)
                                : found->second;
                            return bestCandidate;
                        };

                        const quint16 irisMinimum = lensSnapshot.iris.minimum;
                        const quint16 irisMaximum = lensSnapshot.iris.maximum;
                        if (irisMinimum > irisMaximum) {
                            throw AutoFocusAbort{
                                QStringLiteral("%1镜头 Iris 范围无效。").arg(sideName), false};
                        }

                        // 参考流程先把两个轴放到各自范围中点，再依次执行四阶段。
                        moveAxis(false, static_cast<quint16>((focusMinimum + focusMaximum) / 2));
                        waitForLensStability(operation->cancelRequested);
                        moveAxis(true, static_cast<quint16>((int(irisMinimum) + irisMaximum) / 2));
                        waitForLensStability(operation->cancelRequested);

                        double ignoredScore = 0.0;
                        quint16 bestIris = search(
                            true,
                            true,
                            QStringLiteral("粗曝光（Iris/信息熵）"),
                            irisMinimum,
                            irisMaximum,
                            kCoarseAddressAccuracy,
                            &ignoredScore);
                        moveAxis(true, bestIris);
                        waitForLensStability(operation->cancelRequested);

                        quint16 bestFocus = search(
                            false,
                            false,
                            QStringLiteral("粗对焦（Focus/Brenner）"),
                            static_cast<quint16>(focusMinimum),
                            static_cast<quint16>(focusMaximum),
                            kCoarseAddressAccuracy,
                            &ignoredScore);
                        moveAxis(false, bestFocus);
                        waitForLensStability(operation->cancelRequested);

                        const quint16 fineIrisMinimum = static_cast<quint16>(
                            std::max<int>(irisMinimum, int(bestIris) - kFineHalfWindow));
                        const quint16 fineIrisMaximum = static_cast<quint16>(
                            std::min<int>(irisMaximum, int(bestIris) + kFineHalfWindow));
                        bestIris = search(
                            true,
                            false,
                            QStringLiteral("细曝光（Iris/Brenner）"),
                            fineIrisMinimum,
                            fineIrisMaximum,
                            kFineAddressAccuracy,
                            &ignoredScore);
                        moveAxis(true, bestIris);
                        waitForLensStability(operation->cancelRequested);

                        const quint16 fineFocusMinimum = static_cast<quint16>(
                            std::max<int>(focusMinimum, int(bestFocus) - kFineHalfWindow));
                        const quint16 fineFocusMaximum = static_cast<quint16>(
                            std::min<int>(focusMaximum, int(bestFocus) + kFineHalfWindow));
                        double finalScore = 0.0;
                        bestFocus = search(
                            false,
                            false,
                            QStringLiteral("细对焦（Focus/Brenner）"),
                            fineFocusMinimum,
                            fineFocusMaximum,
                            kFineAddressAccuracy,
                            &finalScore);
                        moveAxis(false, bestFocus);
                        moveAxis(true, bestIris);

                        // 再拍一张最终位置的回调帧，预览和结果分数都对应真正留下的位置。
                        finalScore = evaluate(
                            false,
                            false,
                            QStringLiteral("最终确认（Brenner）"),
                            bestFocus);
                        if (finalScore <= 0.0) {
                            throw AutoFocusAbort{
                                QStringLiteral(
                                    "%1最终 Brenner 评价值为 0，ROI/整图没有可用对焦纹理；"
                                    "请重选有边缘的 ROI 或改善照明。")
                                    .arg(sideName),
                                false};
                        }

                        result->valid = true;
                        result->zoom = lensSnapshot.zoom.current;
                        result->focusMinimum = static_cast<quint16>(focusMinimum);
                        result->focusMaximum = static_cast<quint16>(focusMaximum);
                        result->bestFocus = bestFocus;
                        result->bestIris = bestIris;
                        result->finalScore = finalScore;
                        result->evaluationRoi = evaluationRoi;
                        result->roiMatchedFromOtherSide = matchedFromOtherSide;
                        result->roiMatchScore = roiMatchScore;
                        result->roiMatchPeakMargin = roiMatchPeakMargin;
                    };

                    throwIfCancelled();
                    runSide(CameraSide::Left,
                            leftRoi,
                            leftMatched,
                            leftMatchScore,
                            leftMatchPeakMargin,
                            operation->originalLeftLens,
                            &operation->result.left);
                    throwIfCancelled();
                    runSide(CameraSide::Right,
                            rightRoi,
                            rightMatched,
                            rightMatchScore,
                            rightMatchPeakMargin,
                            operation->originalRightLens,
                            &operation->result.right);
                    operation->success = true;
                }
            } catch (const AutoFocusAbort &error) {
                operation->errorMessage = error.message;
                operation->cancelled = error.cancelled;
            } catch (const cv::Exception &error) {
                operation->errorMessage = QStringLiteral("自动对焦 OpenCV 处理失败：%1")
                                              .arg(QString::fromLocal8Bit(error.what()));
            } catch (const std::exception &error) {
                operation->errorMessage = QStringLiteral("自动对焦执行失败：%1")
                                              .arg(QString::fromLocal8Bit(error.what()));
            } catch (...) {
                operation->errorMessage = QStringLiteral("自动对焦发生未知错误。");
            }

            QMetaObject::invokeMethod(this,
                                      [this]() { finishAutoFocusOperation(); },
                                      Qt::QueuedConnection);
        });
    } catch (const std::exception &error) {
        operation->errorMessage = QStringLiteral("无法创建自动对焦工作线程：%1")
                                      .arg(QString::fromLocal8Bit(error.what()));
        QString restoreError;
        restoreAutoFocusCameraState(&restoreError);
        if (!restoreError.isEmpty()) {
            operation->errorMessage += QStringLiteral("；恢复相机状态失败：%1")
                                           .arg(restoreError);
        }
        autoFocusActive_ = false;
        emit autoFocusActiveChanged(false);
        emit autoFocusFailed(operation->errorMessage);
        reportError(operation->errorMessage);
        autoFocusOperation_.reset();
        return false;
    }

    return true;
}

bool OnlineWorkflow::prepareAutoFocusCameras(double cameraExposure)
{
    if (!autoFocusOperation_) {
        return false;
    }

    QString leftError;
    QString rightError;
    AutoFocusOperation *operation = autoFocusOperation_.get();
    operation->originalLeftCamera = leftCameraController_->readParameters(&leftError);
    operation->originalRightCamera = rightCameraController_->readParameters(&rightError);
    if (!leftError.isEmpty() || !rightError.isEmpty()) {
        reportError(!leftError.isEmpty()
                        ? QStringLiteral("读取左相机原参数失败：%1").arg(leftError)
                        : QStringLiteral("读取右相机原参数失败：%1").arg(rightError));
        return false;
    }
    operation->originalLeftSaveEnabled = leftCameraController_->saveEnabled();
    operation->originalRightSaveEnabled = rightCameraController_->saveEnabled();
    operation->cameraStateSaved = true;

    CaptureSettings settings;
    settings.exposure = cameraExposure;
    settings.triggerMode = TriggerMode::Software;
    if (!configureCameras(settings)) {
        return false;
    }

    // 自动对焦直接消费内存回调帧，绝不把几十张寻优图片塞进存盘队列。
    leftCameraController_->setSaveEnabled(false);
    rightCameraController_->setSaveEnabled(false);
    if (!leftCameraController_->startCapture(&leftError)) {
        reportCameraError(CameraSide::Left, leftError);
        return false;
    }
    if (!rightCameraController_->startCapture(&rightError)) {
        leftCameraController_->stopCapture();
        reportCameraError(CameraSide::Right, rightError);
        return false;
    }
    return true;
}

bool OnlineWorkflow::restoreAutoFocusCameraState(QString *errorMessage)
{
    if (!autoFocusOperation_) {
        return true;
    }

    AutoFocusOperation *operation = autoFocusOperation_.get();
    QStringList failures;
    leftCameraController_->stopCapture();
    rightCameraController_->stopCapture();
    if (leftCameraController_->isCapturing()) {
        failures.push_back(QStringLiteral("左相机临时采集未完全停止"));
    }
    if (rightCameraController_->isCapturing()) {
        failures.push_back(QStringLiteral("右相机临时采集未完全停止"));
    }
    leftCameraController_->setSaveEnabled(false);
    rightCameraController_->setSaveEnabled(false);

    if (operation->cameraStateSaved) {
        QString leftError;
        QString rightError;
        if (!restoreCameraParameters(
                leftCameraController_, operation->originalLeftCamera, &leftError, false)) {
            failures.push_back(QStringLiteral("左相机：%1").arg(leftError));
        }
        if (!restoreCameraParameters(
                rightCameraController_, operation->originalRightCamera, &rightError, false)) {
            failures.push_back(QStringLiteral("右相机：%1").arg(rightError));
        }
        leftCameraController_->setSaveEnabled(operation->originalLeftSaveEnabled);
        rightCameraController_->setSaveEnabled(operation->originalRightSaveEnabled);
        if (leftCameraController_->saveEnabled() != operation->originalLeftSaveEnabled) {
            failures.push_back(QStringLiteral("左相机存图开关未恢复"));
        }
        if (rightCameraController_->saveEnabled() != operation->originalRightSaveEnabled) {
            failures.push_back(QStringLiteral("右相机存图开关未恢复"));
        }
    }

    if (errorMessage) {
        *errorMessage = failures.join(QStringLiteral("；"));
    }
    return failures.isEmpty();
}

void OnlineWorkflow::postAutoFocusProgress(CameraSide side,
                                           const QString &stage,
                                           quint16 candidate,
                                           double score)
{
    QMetaObject::invokeMethod(this,
                              [this, side, stage, candidate, score]() {
        if (autoFocusActive_) {
            emit autoFocusProgress(side, stage, candidate, score);
        }
    },
                              Qt::QueuedConnection);
}

void OnlineWorkflow::finishAutoFocusOperation()
{
    if (!autoFocusOperation_) {
        return;
    }

    AutoFocusOperation *operation = autoFocusOperation_.get();
    if (operation->worker.joinable()) {
        operation->worker.join();
    }
    QString cameraRestoreError;
    if (!restoreAutoFocusCameraState(&cameraRestoreError)) {
        operation->success = false;
        const QString restoreFailure = QStringLiteral("恢复相机状态失败：%1")
                                           .arg(cameraRestoreError);
        operation->errorMessage = operation->errorMessage.isEmpty()
            ? restoreFailure
            : operation->errorMessage + QStringLiteral("；") + restoreFailure;
    }

    // 失败或取消时恢复两只镜头原位置，避免留下只完成一半的硬件状态。
    if (operation->kind == AutoFocusOperation::Kind::FullSearch
        && operation->lensStateSaved
        && !operation->success) {
        QStringList lensRestoreFailures;
        QString restoreError;
        const LensParameterSnapshot currentLeft = leftLensController_->parameters();
        const LensParameterSnapshot currentRight = rightLensController_->parameters();
        if (operation->leftFocusMoveAttempted
            || currentLeft.focus.current != operation->originalLeftLens.focus.current) {
            if (!leftLensController_->setFocus(
                    operation->originalLeftLens.focus.current, &restoreError)) {
                lensRestoreFailures.push_back(
                    QStringLiteral("左 Focus：%1").arg(restoreError));
            }
        }
        if (operation->leftIrisMoveAttempted
            || currentLeft.iris.current != operation->originalLeftLens.iris.current) {
            restoreError.clear();
            if (!leftLensController_->setIris(
                    operation->originalLeftLens.iris.current, &restoreError)) {
                lensRestoreFailures.push_back(
                    QStringLiteral("左 Iris：%1").arg(restoreError));
            }
        }
        if (operation->rightFocusMoveAttempted
            || currentRight.focus.current != operation->originalRightLens.focus.current) {
            restoreError.clear();
            if (!rightLensController_->setFocus(
                    operation->originalRightLens.focus.current, &restoreError)) {
                lensRestoreFailures.push_back(
                    QStringLiteral("右 Focus：%1").arg(restoreError));
            }
        }
        if (operation->rightIrisMoveAttempted
            || currentRight.iris.current != operation->originalRightLens.iris.current) {
            restoreError.clear();
            if (!rightLensController_->setIris(
                    operation->originalRightLens.iris.current, &restoreError)) {
                lensRestoreFailures.push_back(
                    QStringLiteral("右 Iris：%1").arg(restoreError));
            }
        }
        if (!lensRestoreFailures.isEmpty()) {
            const QString rollbackFailure = QStringLiteral("恢复镜头原位失败：%1")
                                                .arg(lensRestoreFailures.join(QStringLiteral("；")));
            operation->errorMessage = operation->errorMessage.isEmpty()
                ? rollbackFailure
                : operation->errorMessage + QStringLiteral("；") + rollbackFailure;
        }
    }

    const AutoFocusOperation::Kind kind = operation->kind;
    const bool success = operation->success;
    const bool cancelled = operation->cancelled;
    const QString errorMessage = operation->errorMessage;
    const QImage leftReference = operation->leftReferenceFrame;
    const QImage rightReference = operation->rightReferenceFrame;
    const OnlineAutoFocusResult result = operation->result;

    autoFocusActive_ = false;
    emit autoFocusActiveChanged(false);
    autoFocusOperation_.reset();

    if (success && kind == AutoFocusOperation::Kind::ReferenceCapture) {
        emit autoFocusReferenceCaptured(leftReference, rightReference);
        emit statusChanged(QStringLiteral("左右 ROI 参考帧已获取；可在任一或两侧图像上拖选 ROI。"));
    } else if (success) {
        emit autoFocusCompleted(result);
        emit statusChanged(QStringLiteral("左右自动对焦与曝光已完成，已保留各自最优 Focus/Iris。"));
    } else {
        const QString message = errorMessage.isEmpty()
            ? (cancelled ? QStringLiteral("自动对焦已取消。")
                         : QStringLiteral("自动对焦失败。"))
            : errorMessage;
        emit autoFocusFailed(message);
        reportError(message);
    }
}

void OnlineWorkflow::shutdownAutoFocusOperation()
{
    if (!autoFocusOperation_) {
        autoFocusActive_ = false;
        return;
    }

    AutoFocusOperation *operation = autoFocusOperation_.get();
    operation->cancelRequested.store(true);
    if (operation->worker.joinable()) {
        operation->worker.join();
    }
    restoreAutoFocusCameraState();

    if (operation->kind == AutoFocusOperation::Kind::FullSearch
        && operation->lensStateSaved
        && !operation->success) {
        QString ignoredError;
        const LensParameterSnapshot currentLeft = leftLensController_->parameters();
        const LensParameterSnapshot currentRight = rightLensController_->parameters();
        if (operation->leftFocusMoveAttempted
            || currentLeft.focus.current != operation->originalLeftLens.focus.current) {
            leftLensController_->setFocus(operation->originalLeftLens.focus.current, &ignoredError);
        }
        if (operation->leftIrisMoveAttempted
            || currentLeft.iris.current != operation->originalLeftLens.iris.current) {
            leftLensController_->setIris(operation->originalLeftLens.iris.current, &ignoredError);
        }
        if (operation->rightFocusMoveAttempted
            || currentRight.focus.current != operation->originalRightLens.focus.current) {
            rightLensController_->setFocus(operation->originalRightLens.focus.current, &ignoredError);
        }
        if (operation->rightIrisMoveAttempted
            || currentRight.iris.current != operation->originalRightLens.iris.current) {
            rightLensController_->setIris(operation->originalRightLens.iris.current, &ignoredError);
        }
    }

    autoFocusOperation_.reset();
    autoFocusActive_ = false;
}

bool OnlineWorkflow::triggerSoftwarePair()
{
    QString error;
    if (!leftCameraController_->softwareTrigger(&error)) {
        reportCameraError(CameraSide::Left, error);
        return false;
    }
    if (!rightCameraController_->softwareTrigger(&error)) {
        reportCameraError(CameraSide::Right, error);
        return false;
    }
    return true;
}

bool OnlineWorkflow::queueExternalOutputs(bool enabled)
{
    const int channels[] = {
        activeCaptureSettings_.leftSynchronizerChannel,
        activeCaptureSettings_.rightSynchronizerChannel
    };
    QVector<int> queuedChannels;
    for (int channel : channels) {
        if (channel == 0 || queuedChannels.contains(channel)) {
            continue;
        }
        if (!setSynchronizerOutput(channel, enabled)) {
            return false;
        }
        queuedChannels.push_back(channel);
    }
    return true;
}

QStringList OnlineWorkflow::availableSerialPorts() const
{
    return GimbalController::availablePortNames();
}

bool OnlineWorkflow::connectGimbal(const QString &portName)
{
    if (portName.trimmed().isEmpty()) {
        reportError(QStringLiteral("未选择云台串口。"));
        return false;
    }
    if (isSynchronizerConnected()
        && synchronizerPortName().compare(portName, Qt::CaseInsensitive) == 0) {
        reportError(QStringLiteral("云台和同步器不能使用同一个串口。"));
        return false;
    }

    // GimbalController 内部固定使用 Pelco-D 地址 1，页面不再传递设备地址。
    return gimbalController_->open(portName);
}

void OnlineWorkflow::disconnectGimbal()
{
    gimbalController_->close();
}

bool OnlineWorkflow::isGimbalConnected() const
{
    return gimbalController_->isOpen();
}

QString OnlineWorkflow::gimbalPortName() const
{
    return gimbalController_->portName();
}

bool OnlineWorkflow::connectSynchronizer(const QString &portName)
{
    if (portName.trimmed().isEmpty()) {
        reportError(QStringLiteral("未选择同步器串口。"));
        return false;
    }
    if (isGimbalConnected() && gimbalPortName().compare(portName, Qt::CaseInsensitive) == 0) {
        reportError(QStringLiteral("云台和同步器不能使用同一个串口。"));
        return false;
    }

    return synchronizerController_->open(portName);
}

void OnlineWorkflow::disconnectSynchronizer()
{
    if (captureActive_
        && activeCaptureSettings_.triggerMode == TriggerMode::External
        && (activeCaptureSettings_.leftSynchronizerChannel > 0
            || activeCaptureSettings_.rightSynchronizerChannel > 0)) {
        stopCapture();
    }
    synchronizerController_->close();
}

bool OnlineWorkflow::isSynchronizerConnected() const
{
    return synchronizerController_->isOpen();
}

QString OnlineWorkflow::synchronizerPortName() const
{
    return synchronizerController_->portName();
}

bool OnlineWorkflow::moveGimbal(GimbalDirection direction, int speed)
{
    return gimbalController_->move(toControllerDirection(direction), speed);
}

bool OnlineWorkflow::stopGimbal()
{
    return gimbalController_->stop();
}

bool OnlineWorkflow::setGimbalPosition(double panDegrees, double tiltDegrees)
{
    if (!gimbalController_->setPosition(panDegrees, tiltDegrees)) {
        return false;
    }

    emit statusChanged(QStringLiteral("云台定位指令已发送。"));
    return true;
}

bool OnlineWorkflow::queryGimbalPosition()
{
    if (!gimbalController_->queryPosition()) {
        return false;
    }

    emit statusChanged(QStringLiteral("云台位置查询指令已发送。"));
    return true;
}

bool OnlineWorkflow::configureSynchronizer(int channel,
                                           int waveformIndex,
                                           double frequencyHz,
                                           double amplitudeVpp,
                                           double dutyPercent)
{
    if (channel != 1 && channel != 2) {
        reportError(QStringLiteral("同步器通道编号无效。"));
        return false;
    }
    if (!isSynchronizerConnected()) {
        reportError(QStringLiteral("同步器串口尚未连接。"));
        return false;
    }

    const auto deviceChannel = toSynchronizerChannel(channel);
    if (!synchronizerController_->setWaveform(deviceChannel, waveformIndex)
        || !synchronizerController_->setFrequency(deviceChannel, frequencyHz)
        || !synchronizerController_->setAmplitude(deviceChannel, amplitudeVpp)
        || !synchronizerController_->setDutyCycle(deviceChannel, dutyPercent)) {
        return false;
    }

    emit statusChanged(QStringLiteral("同步器通道 %1 参数已进入发送队列。").arg(channel));
    return true;
}

bool OnlineWorkflow::setSynchronizerOutput(int channel, bool enabled)
{
    if (channel != 1 && channel != 2) {
        reportError(QStringLiteral("同步器通道编号无效。"));
        return false;
    }
    if (!synchronizerController_->setOutput(toSynchronizerChannel(channel), enabled)) {
        return false;
    }

    emit statusChanged(QStringLiteral("同步器通道 %1 输出%2指令已进入发送队列。")
                           .arg(channel)
                           .arg(enabled ? QStringLiteral("开启") : QStringLiteral("关闭")));
    return true;
}

void OnlineWorkflow::disconnectAll()
{
    shutdownAutoFocusOperation();
    stopCapture();
    closeAllCameras();
    closeAllLenses();
    disconnectGimbal();
    disconnectSynchronizer();
}

CameraController *OnlineWorkflow::cameraController(CameraSide side) const
{
    return side == CameraSide::Left ? leftCameraController_ : rightCameraController_;
}

CameraController *OnlineWorkflow::otherCameraController(CameraSide side) const
{
    return side == CameraSide::Left ? rightCameraController_ : leftCameraController_;
}

LensController *OnlineWorkflow::lensController(CameraSide side) const
{
    return side == CameraSide::Left ? leftLensController_ : rightLensController_;
}

LensController *OnlineWorkflow::otherLensController(CameraSide side) const
{
    return side == CameraSide::Left ? rightLensController_ : leftLensController_;
}

QString OnlineWorkflow::cameraName(CameraSide side) const
{
    return side == CameraSide::Left ? QStringLiteral("左") : QStringLiteral("右");
}

void OnlineWorkflow::connectCameraSignals(CameraController *controller, CameraSide side)
{
    connect(controller, &CameraController::deviceStateChanged, this, [this, side](bool open) {
        emit cameraDeviceStateChanged(side, open);
    });
    connect(controller, &CameraController::captureStateChanged, this, [this, side](bool capturing) {
        emit cameraCaptureStateChanged(side, capturing);
    });
    connect(controller, &CameraController::frameReady, this,
            [this, side](const QImage &image, quint64 frameId, quint64 timestamp) {
        emit cameraFrameReady(side, image, frameId, timestamp);
    });
    connect(controller, &CameraController::saveStatisticsChanged, this,
            [this, side](quint64 generation,
                         quint64 savedCount,
                         quint64 droppedCount,
                         const QString &lastFilePath) {
        emit cameraSaveStatisticsChanged(
            side, generation, savedCount, droppedCount, lastFilePath);
    });
    connect(controller, &CameraController::statusChanged, this, [this, side](const QString &message) {
        emit statusChanged(QStringLiteral("%1相机：%2").arg(cameraName(side), message));
    });
    connect(controller, &CameraController::errorOccurred, this, [this, side](const QString &message) {
        reportCameraError(side, message);
    });
}

void OnlineWorkflow::connectLensSignals(LensController *controller, CameraSide side)
{
    connect(controller, &LensController::deviceStateChanged, this, [this, side](bool open) {
        emit lensDeviceStateChanged(side, open);
    });
    connect(controller, &LensController::parametersChanged, this,
            [this, side](const LensParameterSnapshot &parameters) {
        emit lensParametersChanged(side, toOnlineSnapshot(parameters, true));
    });
    connect(controller, &LensController::statusChanged, this, [this, side](const QString &message) {
        emit statusChanged(QStringLiteral("%1镜头：%2").arg(cameraName(side), message));
    });
    connect(controller, &LensController::errorOccurred, this, [this, side](const QString &message) {
        reportLensError(side, message);
    });
}

void OnlineWorkflow::reportCameraError(CameraSide side, const QString &message)
{
    const QString fullMessage = QStringLiteral("%1相机：%2").arg(cameraName(side), message);
    emit errorOccurred(fullMessage);
    emit statusChanged(fullMessage);
}

void OnlineWorkflow::reportLensError(CameraSide side, const QString &message)
{
    const QString fullMessage = QStringLiteral("%1镜头：%2").arg(cameraName(side), message);
    emit errorOccurred(fullMessage);
    emit statusChanged(fullMessage);
}

void OnlineWorkflow::reportError(const QString &message)
{
    emit errorOccurred(message);
    emit statusChanged(message);
    emit serialLog(QStringLiteral("错误：") + message);
}
