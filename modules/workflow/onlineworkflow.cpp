#include "onlineworkflow.h"

#include "cameracontroller.h"
#include "gimbalcontroller.h"
#include "lenscontroller.h"
#include "synchronizercontroller.h"

#include <QByteArray>

#include <algorithm>

namespace {

constexpr quint16 kZoomMinimum = 3835;
constexpr quint16 kZoomMaximum = 7235;
constexpr quint16 kFocusMinimum = 3007;
constexpr quint16 kFocusMaximum = 9207;
constexpr quint16 kIrisMinimum = 0;
constexpr quint16 kIrisMaximum = 656;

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
    result.initialized = source.initialized;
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

// 参数配置失败时尽力恢复相机原来的状态，并保留原始业务错误作为首要信息。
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
    disconnectAll();
}

QVector<OnlineCameraDeviceInfo> OnlineWorkflow::scanCameras(int timeoutMs)
{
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
        reportCameraError(side, QStringLiteral("请先停止采集，再更换相机。"));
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
        reportLensError(side, QStringLiteral("请先停止采集，再更换镜头。"));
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
    if (captureActive_) {
        stopCapture();
    }
    lensController(side)->closeDevice();
}

void OnlineWorkflow::closeAllLenses()
{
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

bool OnlineWorkflow::initializeLensAxes(CameraSide side,
                                        bool zoom,
                                        bool focus,
                                        bool iris)
{
    if (captureActive_) {
        reportLensError(side, QStringLiteral("请先停止采集，再初始化镜头。"));
        return false;
    }

    QString error;
    if (!lensController(side)->initializeAxes(zoom, focus, iris, &error)) {
        if (error.isEmpty()) {
            reportLensError(side, QStringLiteral("初始化失败。"));
        }
        return false;
    }
    return true;
}

bool OnlineWorkflow::setLensAxis(CameraSide side, LensAxis axis, quint16 value)
{
    if (captureActive_) {
        reportLensError(side, QStringLiteral("采集期间不能调节镜头。"));
        return false;
    }

    const OnlineLensParameterSnapshot snapshot = lensParameters(side);
    const OnlineLensAxisParameters *parameters = nullptr;
    QString name;
    quint16 documentedMinimum = 0;
    quint16 documentedMaximum = 0;
    switch (axis) {
    case LensAxis::Zoom:
        parameters = &snapshot.zoom;
        name = QStringLiteral("Zoom");
        documentedMinimum = kZoomMinimum;
        documentedMaximum = kZoomMaximum;
        break;
    case LensAxis::Focus:
        parameters = &snapshot.focus;
        name = QStringLiteral("Focus");
        documentedMinimum = kFocusMinimum;
        documentedMaximum = kFocusMaximum;
        break;
    case LensAxis::Iris:
        parameters = &snapshot.iris;
        name = QStringLiteral("Iris");
        documentedMinimum = kIrisMinimum;
        documentedMaximum = kIrisMaximum;
        break;
    }

    if (!snapshot.valid || !parameters || !parameters->available) {
        reportLensError(side, QStringLiteral("%1 轴不可用。").arg(name));
        return false;
    }
    if (!parameters->initialized) {
        reportLensError(side, QStringLiteral("请先初始化 %1 轴。").arg(name));
        return false;
    }
    if (value < documentedMinimum || value > documentedMaximum
        || value < parameters->minimum || value > parameters->maximum) {
        reportLensError(side, QStringLiteral("%1 地址超出允许范围。").arg(name));
        return false;
    }

    QString error;
    bool ok = false;
    if (axis == LensAxis::Zoom) {
        ok = lensController(side)->setZoom(value, &error);
    } else if (axis == LensAxis::Focus) {
        ok = lensController(side)->setFocus(value, &error);
    } else {
        ok = lensController(side)->setIris(value, &error);
    }
    if (!ok && error.isEmpty()) {
        reportLensError(side, QStringLiteral("%1 调节失败。").arg(name));
    }
    return ok;
}

bool OnlineWorkflow::validateLensSettings(CameraSide side,
                                          const LensSettings &settings,
                                          QString *errorMessage) const
{
    const OnlineLensParameterSnapshot snapshot = lensParameters(side);
    if (!snapshot.valid) {
        *errorMessage = QStringLiteral("请先打开控制器。");
        return false;
    }

    auto validateAxis = [this, side, errorMessage](const QString &name,
                                                   quint16 value,
                                                   quint16 documentedMinimum,
                                                   quint16 documentedMaximum,
                                                   const OnlineLensAxisParameters &axis) {
        if (!axis.available || !axis.initialized) {
            return true;
        }
        if (value < documentedMinimum || value > documentedMaximum) {
            *errorMessage = QStringLiteral("%1 地址必须位于技术文档范围 %2 到 %3 之间。")
                                .arg(name)
                                .arg(documentedMinimum)
                                .arg(documentedMaximum);
            return false;
        }
        if (value < axis.minimum || value > axis.maximum) {
            *errorMessage = QStringLiteral("%1 地址必须位于设备范围 %2 到 %3 之间。")
                                .arg(name)
                                .arg(axis.minimum)
                                .arg(axis.maximum);
            return false;
        }
        return true;
    };

    return validateAxis(QStringLiteral("Zoom"), settings.zoom,
                        kZoomMinimum, kZoomMaximum, snapshot.zoom)
        && validateAxis(QStringLiteral("Focus"), settings.focus,
                        kFocusMinimum, kFocusMaximum, snapshot.focus)
        && validateAxis(QStringLiteral("Iris"), settings.iris,
                        kIrisMinimum, kIrisMaximum, snapshot.iris);
}

bool OnlineWorkflow::setLensSettings(CameraSide side, const LensSettings &settings)
{
    return applyLensSettings(side, settings);
}

bool OnlineWorkflow::applyLensSettings(CameraSide side, const LensSettings &settings)
{
    QString validationError;
    if (!validateLensSettings(side, settings, &validationError)) {
        reportLensError(side, validationError);
        return false;
    }

    LensController *controller = lensController(side);
    const LensParameterSnapshot oldParameters = controller->parameters();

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
    const bool ok = (!oldParameters.zoom.available || !oldParameters.zoom.initialized
                     || move(controller, 0, oldParameters.zoom.current, settings.zoom))
        && (!oldParameters.focus.available || !oldParameters.focus.initialized
            || move(controller, 1, oldParameters.focus.current, settings.focus))
        && (!oldParameters.iris.available || !oldParameters.iris.initialized
            || move(controller, 2, oldParameters.iris.current, settings.iris));
    if (ok) {
        emit statusChanged(QStringLiteral("%1镜头参数已应用。").arg(cameraName(side)));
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
    const bool leftActive = isCameraOpen(CameraSide::Left);
    const bool rightActive = isCameraOpen(CameraSide::Right);
    if (!leftActive && !rightActive) {
        *errorMessage = QStringLiteral("请至少打开一台相机。");
        return false;
    }

    auto validateOne = [this, &settings, errorMessage](
                           CameraSide side,
                           const OnlineCameraParameterSnapshot &snapshot,
                           double exposure,
                           const QString &externalSource,
                           const QString &externalActivation) {
        const QString sideName = cameraName(side);
        if (!snapshot.valid) {
            *errorMessage = QStringLiteral("无法读取%1相机参数。").arg(sideName);
            return false;
        }
        if (!snapshot.exposure.available || !snapshot.exposure.writable) {
            *errorMessage = QStringLiteral("%1相机当前不能设置曝光时间。").arg(sideName);
            return false;
        }
        if (exposure < snapshot.exposure.minimum
            || exposure > snapshot.exposure.maximum) {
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

    if ((leftActive
         && !validateOne(CameraSide::Left, left, settings.leftExposure,
                         settings.leftTriggerSource, settings.leftTriggerActivation))
        || (rightActive
            && !validateOne(CameraSide::Right, right, settings.rightExposure,
                            settings.rightTriggerSource, settings.rightTriggerActivation))) {
        return false;
    }

    const int leftChannel = leftActive ? settings.leftSynchronizerChannel : 0;
    const int rightChannel = rightActive ? settings.rightSynchronizerChannel : 0;
    const int channels[] = {leftChannel, rightChannel};
    for (const int channel : channels) {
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
    const bool leftActive = isCameraOpen(CameraSide::Left);
    const bool rightActive = isCameraOpen(CameraSide::Right);
    QString leftError;
    QString rightError;
    CameraParameterSnapshot originalLeft;
    CameraParameterSnapshot originalRight;
    if (leftActive) {
        originalLeft = leftCameraController_->readParameters(&leftError);
    }
    if (rightActive) {
        originalRight = rightCameraController_->readParameters(&rightError);
    }
    if (leftActive && !leftError.isEmpty()) {
        reportCameraError(CameraSide::Left, leftError);
        return false;
    }
    if (rightActive && !rightError.isEmpty()) {
        reportCameraError(CameraSide::Right, rightError);
        return false;
    }

    auto restoreActive = [this, &settings, leftActive, rightActive,
                          &originalLeft, &originalRight]() {
        // 软触发配置从未改 TriggerActivation，不应因某些相机的该节点
        // 可读但不可写，把本可恢复的软触发任务误判为失败。
        const bool activationWasConfigured = settings.triggerMode == TriggerMode::External;
        if (leftActive) {
            restoreCameraParameters(
                leftCameraController_, originalLeft, nullptr, activationWasConfigured);
        }
        if (rightActive) {
            restoreCameraParameters(
                rightCameraController_, originalRight, nullptr, activationWasConfigured);
        }
    };
    auto fail = [this, &restoreActive](CameraSide side, const QString &error) {
        restoreActive();
        reportCameraError(side, error);
        return false;
    };

    // 触发源和触发边沿通常只有在 TriggerMode=Off 时可写。
    // 因此先关闭已打开相机的触发，再重新读取一次“当前可写能力”。
    const QString leftOff = matchingValue(originalLeft.triggerMode.values, QStringLiteral("Off"));
    const QString rightOff = matchingValue(originalRight.triggerMode.values, QStringLiteral("Off"));
    if ((leftActive && leftOff.isEmpty()) || (rightActive && rightOff.isEmpty())) {
        reportError(QStringLiteral("已打开的相机必须支持关闭触发模式。"));
        return false;
    }
    if (leftActive && !leftCameraController_->setTriggerMode(leftOff, &leftError)) {
        return fail(CameraSide::Left, leftError);
    }
    if (rightActive && !rightCameraController_->setTriggerMode(rightOff, &rightError)) {
        return fail(CameraSide::Right, rightError);
    }

    CameraParameterSnapshot writableLeft;
    CameraParameterSnapshot writableRight;
    if (leftActive) {
        leftError.clear();
        writableLeft = leftCameraController_->readParameters(&leftError);
    }
    if (rightActive) {
        rightError.clear();
        writableRight = rightCameraController_->readParameters(&rightError);
    }
    if (leftActive && !leftError.isEmpty()) {
        return fail(CameraSide::Left, leftError);
    }
    if (rightActive && !rightError.isEmpty()) {
        return fail(CameraSide::Right, rightError);
    }

    QString validationError;
    if (!validateCameraSettings(settings,
                                toOnlineSnapshot(writableLeft, true),
                                toOnlineSnapshot(writableRight, true),
                                &validationError)) {
        restoreActive();
        reportError(validationError);
        return false;
    }

    auto configureOne = [this, &settings, &fail](CameraSide side,
                                                 CameraController *controller,
                                                 const CameraParameterSnapshot &snapshot,
                                                 double exposure,
                                                 const QString &externalSource,
                                                 const QString &externalActivation) {
        QString error;
        const QString source = settings.triggerMode == TriggerMode::Software
            ? matchingValue(snapshot.triggerSource.values, QStringLiteral("Software"))
            : matchingValue(snapshot.triggerSource.values, externalSource);
        if (!controller->setTriggerSource(source, &error)) {
            return fail(side, error);
        }
        if (settings.triggerMode == TriggerMode::External
            && snapshot.triggerActivation.available
            && !controller->setTriggerActivation(
                matchingValue(snapshot.triggerActivation.values, externalActivation), &error)) {
            return fail(side, error);
        }
        if (!controller->setExposure(exposure, &error)) {
            return fail(side, error);
        }
        const QString onValue = matchingValue(snapshot.triggerMode.values, QStringLiteral("On"));
        if (!controller->setTriggerMode(onValue, &error)) {
            return fail(side, error);
        }
        return true;
    };

    if (leftActive
        && !configureOne(CameraSide::Left, leftCameraController_, writableLeft,
                         settings.leftExposure, settings.leftTriggerSource,
                         settings.leftTriggerActivation)) {
        return false;
    }
    if (rightActive
        && !configureOne(CameraSide::Right, rightCameraController_, writableRight,
                         settings.rightExposure, settings.rightTriggerSource,
                         settings.rightTriggerActivation)) {
        return false;
    }

    emit statusChanged(leftActive && rightActive
                           ? QStringLiteral("左右相机的独立曝光与触发参数已应用。")
                           : QStringLiteral("已打开相机的曝光与触发参数已应用。"));
    return true;
}

bool OnlineWorkflow::startCapture(const CaptureSettings &captureSettings,
                                  const LensSettings &leftLensSettings,
                                  const LensSettings &rightLensSettings)
{
    if (captureActive_) {
        if (activeCaptureSettings_.triggerMode != TriggerMode::Software) {
            reportError(QStringLiteral("外触发采集已经运行，请先停采再重新启动。"));
            return false;
        }

        // 软触发模式下，采集流只启动一次；再次点击按钮只给当前采集相机发送指令。
        if (!triggerSoftwarePair()) {
            stopCapture();
            return false;
        }
        emit statusChanged(QStringLiteral("已再次向采集中的相机发送软件触发指令。"));
        return true;
    }

    const bool leftActive = isCameraOpen(CameraSide::Left);
    const bool rightActive = isCameraOpen(CameraSide::Right);
    if (!leftActive && !rightActive) {
        reportError(QStringLiteral("请至少打开一台相机。"));
        return false;
    }
    if ((leftActive && cameraSaveDirectory(CameraSide::Left).isEmpty())
        || (rightActive && cameraSaveDirectory(CameraSide::Right).isEmpty())) {
        reportError(QStringLiteral("请为每台已打开的相机设置存图目录。"));
        return false;
    }
    if (isCameraCapturing(CameraSide::Left) || isCameraCapturing(CameraSide::Right)) {
        reportError(QStringLiteral("检测到未由在线工作流管理的采集状态，请先停止采集。"));
        return false;
    }

    const int requestedChannels[] = {
        leftActive ? captureSettings.leftSynchronizerChannel : 0,
        rightActive ? captureSettings.rightSynchronizerChannel : 0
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

    const bool leftLensActive = leftActive && isLensOpen(CameraSide::Left);
    const bool rightLensActive = rightActive && isLensOpen(CameraSide::Right);
    const LensParameterSnapshot originalLeftLens = leftLensController_->parameters();
    const LensParameterSnapshot originalRightLens = rightLensController_->parameters();
    if ((leftLensActive && !applyLensSettings(CameraSide::Left, leftLensSettings))
        || (rightLensActive && !applyLensSettings(CameraSide::Right, rightLensSettings))) {
        return false;
    }
    if (!configureCameras(captureSettings)) {
        // 相机配置失败时，分别恢复已调节镜头的原位置。
        QString ignoredError;
        if (leftLensActive
            && leftLensController_->parameters().iris.current != originalLeftLens.iris.current) {
            leftLensController_->setIris(originalLeftLens.iris.current, &ignoredError);
        }
        if (leftLensActive
            && leftLensController_->parameters().focus.current != originalLeftLens.focus.current) {
            leftLensController_->setFocus(originalLeftLens.focus.current, &ignoredError);
        }
        if (leftLensActive
            && leftLensController_->parameters().zoom.current != originalLeftLens.zoom.current) {
            leftLensController_->setZoom(originalLeftLens.zoom.current, &ignoredError);
        }
        if (rightLensActive
            && rightLensController_->parameters().iris.current != originalRightLens.iris.current) {
            rightLensController_->setIris(originalRightLens.iris.current, &ignoredError);
        }
        if (rightLensActive
            && rightLensController_->parameters().focus.current != originalRightLens.focus.current) {
            rightLensController_->setFocus(originalRightLens.focus.current, &ignoredError);
        }
        if (rightLensActive
            && rightLensController_->parameters().zoom.current != originalRightLens.zoom.current) {
            rightLensController_->setZoom(originalRightLens.zoom.current, &ignoredError);
        }
        return false;
    }

    leftCameraController_->setSaveEnabled(leftActive);
    rightCameraController_->setSaveEnabled(rightActive);

    QString error;
    if (leftActive && !leftCameraController_->startCapture(&error)) {
        leftCameraController_->setSaveEnabled(false);
        rightCameraController_->setSaveEnabled(false);
        reportCameraError(CameraSide::Left, error);
        return false;
    }
    if (rightActive && !rightCameraController_->startCapture(&error)) {
        leftCameraController_->stopCapture();
        leftCameraController_->setSaveEnabled(false);
        rightCameraController_->setSaveEnabled(false);
        reportCameraError(CameraSide::Right, error);
        return false;
    }

    activeCaptureSettings_ = captureSettings;
    activeLeftCamera_ = leftActive;
    activeRightCamera_ = rightActive;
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
                           ? QStringLiteral("采集已启动，并已发送第一组软件触发指令。")
                           : QStringLiteral("采集已启动，正在等待外部触发信号。"));
    return true;
}

void OnlineWorkflow::stopCapture()
{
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
        emit statusChanged(QStringLiteral("相机采集已停止。"));
    }
    activeLeftCamera_ = false;
    activeRightCamera_ = false;
}

bool OnlineWorkflow::isCaptureActive() const
{
    return captureActive_;
}

OnlineWorkflow::TriggerMode OnlineWorkflow::activeTriggerMode() const
{
    return activeCaptureSettings_.triggerMode;
}

bool OnlineWorkflow::triggerSoftwarePair()
{
    QString error;
    if (activeLeftCamera_ && !leftCameraController_->softwareTrigger(&error)) {
        reportCameraError(CameraSide::Left, error);
        return false;
    }
    if (activeRightCamera_ && !rightCameraController_->softwareTrigger(&error)) {
        reportCameraError(CameraSide::Right, error);
        return false;
    }
    return true;
}

bool OnlineWorkflow::queueExternalOutputs(bool enabled)
{
    const int channels[] = {
        activeLeftCamera_ ? activeCaptureSettings_.leftSynchronizerChannel : 0,
        activeRightCamera_ ? activeCaptureSettings_.rightSynchronizerChannel : 0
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
