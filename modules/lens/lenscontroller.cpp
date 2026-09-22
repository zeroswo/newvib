#include "lenscontroller.h"

#include "ConfigVal.h"
#include "DefVal.h"
#include "SLABCP2112.h"
#include "devAddr.h"

#include <QElapsedTimer>
#include <QStringList>
#include <QThread>

#include <algorithm>
#include <array>

namespace {

void setError(QString *target, const QString &message)
{
    if (target) {
        *target = message;
    }
}

QString statusText(int status)
{
    switch (status) {
    case HID_SMBUS_SUCCESS:
        return QStringLiteral("成功");
    case HID_SMBUS_DEVICE_NOT_FOUND:
        return QStringLiteral("未找到设备");
    case HID_SMBUS_INVALID_HANDLE:
        return QStringLiteral("设备句柄无效");
    case HID_SMBUS_INVALID_PARAMETER:
        return QStringLiteral("参数无效");
    case HID_SMBUS_READ_ERROR:
        return QStringLiteral("读取失败");
    case HID_SMBUS_WRITE_ERROR:
        return QStringLiteral("写入失败");
    case HID_SMBUS_READ_TIMED_OUT:
        return QStringLiteral("读取超时");
    case HID_SMBUS_WRITE_TIMED_OUT:
        return QStringLiteral("写入超时");
    case HID_SMBUS_DEVICE_ACCESS_ERROR:
        return QStringLiteral("设备访问失败");
    default:
        return QStringLiteral("未知错误");
    }
}

QString operationError(const QString &operation, int status)
{
    return QStringLiteral("%1：%2（0x%3）")
        .arg(operation, statusText(status))
        .arg(status, 2, 16, QLatin1Char('0'));
}

struct AxisDescriptor
{
    quint16 capabilityMask = 0;
    quint16 positionRegister = 0;
    quint16 initializeRegister = 0;
    quint16 minimumRegister = 0;
    quint16 maximumRegister = 0;
    quint16 speedRegister = 0;
    QString name;
};

const AxisDescriptor zoomDescriptor = {
    ZOOM_MASK,
    ZOOM_POSITION_VAL,
    ZOOM_INITIALIZE,
    ZOOM_POSITION_MIN,
    ZOOM_POSITION_MAX,
    ZOOM_SPEED_VAL,
    QStringLiteral("Zoom")
};

const AxisDescriptor focusDescriptor = {
    FOCUS_MASK,
    FOCUS_POSITION_VAL,
    FOCUS_INITIALIZE,
    FOCUS_MECH_STEP_MIN,
    FOCUS_MECH_STEP_MAX,
    FOCUS_SPEED_VAL,
    QStringLiteral("Focus")
};

const AxisDescriptor irisDescriptor = {
    IRIS_MASK,
    IRIS_POSITION_VAL,
    IRIS_INITIALIZE,
    IRIS_MECH_STEP_MIN,
    IRIS_MECH_STEP_MAX,
    IRIS_SPEED_VAL,
    QStringLiteral("Iris")
};

} // namespace

struct LensController::Impl
{
    explicit Impl(LensController *controller)
        : q(controller)
    {
    }

    ~Impl()
    {
        closeDevice();
    }

    LensController *q = nullptr;
    // handle 是厂商 SDK 返回的“设备句柄”，可以把它理解为通往某一台硬件的专用钥匙。
    // 它是成员而不是全局变量，所以左右两个 LensController 不会互相覆盖。
    HID_SMBUS_DEVICE handle = nullptr;
    quint32 currentDeviceIndex = 0;
    QString currentSerialNumber;
    LensParameterSnapshot snapshot;
    quint16 status2 = 0;
    quint16 zoomSpeed = 0;
    quint16 focusSpeed = 0;
    quint16 irisSpeed = 0;

    bool fail(const QString &operation, int status, QString *errorMessage)
    {
        const QString message = operationError(operation, status);
        setError(errorMessage, message);
        emit q->errorOccurred(message);
        return false;
    }

    bool configure(QString *errorMessage)
    {
        int status = HidSmbus_SetSmbusConfig(handle,
                                              BITRATE,
                                              I2CSLAVEADDR * 2,
                                              AUTOREADRESPOND,
                                              WRITETIMEOUT,
                                              READTIMEOUT,
                                              SCLLOWTIMEOUT,
                                              TRANSFARRETRIES);
        if (status != HID_SMBUS_SUCCESS) {
            return fail(QStringLiteral("配置 SMBus"), status, errorMessage);
        }

        status = HidSmbus_SetGpioConfig(handle, DIRECTION, MODE, SPECIAL, CLKDIV);
        if (status != HID_SMBUS_SUCCESS) {
            return fail(QStringLiteral("配置 CP2112 GPIO"), status, errorMessage);
        }

        status = HidSmbus_SetTimeouts(handle, RESPONSETIMEOUT);
        if (status != HID_SMBUS_SUCCESS) {
            return fail(QStringLiteral("配置 CP2112 超时"), status, errorMessage);
        }
        return true;
    }

    bool readBytes(quint16 registerAddress,
                   quint16 byteCount,
                   QByteArray *result,
                   QString *errorMessage)
    {
        if (!handle) {
            setError(errorMessage, QStringLiteral("镜头尚未打开。"));
            return false;
        }

        // 镜头使用 16 位寄存器地址：先告诉设备要读哪个地址，再请求返回数据。
        std::array<BYTE, SEGMENTOFFSET_LENGTH> request = {
            static_cast<BYTE>(registerAddress >> 8),
            static_cast<BYTE>(registerAddress & 0xff)
        };
        int status = HidSmbus_WriteRequest(
            handle, I2CSLAVEADDR * 2, request.data(), static_cast<BYTE>(request.size()));
        if (status != HID_SMBUS_SUCCESS) {
            return fail(QStringLiteral("发送镜头寄存器地址"), status, errorMessage);
        }

        status = HidSmbus_ReadRequest(handle, I2CSLAVEADDR * 2, byteCount);
        if (status != HID_SMBUS_SUCCESS) {
            return fail(QStringLiteral("请求读取镜头寄存器"), status, errorMessage);
        }
        status = HidSmbus_ForceReadResponse(handle, byteCount);
        if (status != HID_SMBUS_SUCCESS) {
            return fail(QStringLiteral("请求镜头立即返回数据"), status, errorMessage);
        }

        // CP2112 可能把一次响应拆成几段，因此循环收集，直到拿到期望字节数或超时。
        QByteArray data;
        data.reserve(byteCount);
        for (int attempt = 0; attempt < 32 && data.size() < byteCount; ++attempt) {
            std::array<BYTE, HID_SMBUS_MAX_READ_RESPONSE_SIZE> buffer{};
            HID_SMBUS_S0 transferStatus = HID_SMBUS_S0_IDLE;
            BYTE bytesRead = 0;
            status = HidSmbus_GetReadResponse(handle,
                                               &transferStatus,
                                               buffer.data(),
                                               static_cast<BYTE>(buffer.size()),
                                               &bytesRead);
            if (status != HID_SMBUS_SUCCESS) {
                return fail(QStringLiteral("读取镜头响应"), status, errorMessage);
            }
            if (transferStatus == HID_SMBUS_S0_ERROR) {
                return fail(QStringLiteral("镜头 SMBus 传输"), HID_SMBUS_READ_ERROR, errorMessage);
            }
            if (bytesRead > 0) {
                const int remaining = byteCount - data.size();
                data.append(reinterpret_cast<const char *>(buffer.data()),
                            std::min<int>(bytesRead, remaining));
            } else {
                QThread::msleep(1);
            }
        }

        if (data.size() != byteCount) {
            return fail(QStringLiteral("等待镜头返回完整数据"),
                        HID_SMBUS_READ_TIMED_OUT,
                        errorMessage);
        }
        *result = data;
        return true;
    }

    bool readU16(quint16 registerAddress, quint16 *value, QString *errorMessage)
    {
        QByteArray data;
        if (!readBytes(registerAddress, DATA_LENGTH, &data, errorMessage)) {
            return false;
        }
        *value = (static_cast<quint8>(data.at(0)) << 8)
            | static_cast<quint8>(data.at(1));
        return true;
    }

    bool writeU16(quint16 registerAddress, quint16 value, QString *errorMessage)
    {
        if (!handle) {
            setError(errorMessage, QStringLiteral("镜头尚未打开。"));
            return false;
        }

        std::array<BYTE, SEGMENTOFFSET_LENGTH + DATA_LENGTH> data = {
            static_cast<BYTE>(registerAddress >> 8),
            static_cast<BYTE>(registerAddress & 0xff),
            static_cast<BYTE>(value >> 8),
            static_cast<BYTE>(value & 0xff)
        };
        const int status = HidSmbus_WriteRequest(
            handle, I2CSLAVEADDR * 2, data.data(), static_cast<BYTE>(data.size()));
        if (status != HID_SMBUS_SUCCESS) {
            return fail(QStringLiteral("写入镜头寄存器"), status, errorMessage);
        }
        return true;
    }

    bool readAxis(const AxisDescriptor &descriptor,
                  LensAxisParameters *axis,
                  quint16 *speed,
                  QString *errorMessage)
    {
        axis->available = true;
        if (!readU16(descriptor.minimumRegister, &axis->minimum, errorMessage)
            || !readU16(descriptor.maximumRegister, &axis->maximum, errorMessage)
            || !readU16(descriptor.speedRegister, speed, errorMessage)
            || !readU16(descriptor.positionRegister, &axis->current, errorMessage)) {
            return false;
        }
        if (axis->maximum < axis->minimum || *speed == 0) {
            const QString message = QStringLiteral("%1 参数范围或速度无效。").arg(descriptor.name);
            setError(errorMessage, message);
            emit q->errorOccurred(message);
            return false;
        }
        return true;
    }

    int movementTimeout(quint16 distance, quint16 speed) const
    {
        if (speed == 0) {
            return MINIMUM_WAIT;
        }
        return std::max<int>(MINIMUM_WAIT,
                             static_cast<int>(WAIT_MAG) * distance / speed);
    }

    bool waitForMotion(quint16 mask, int timeoutMs, QString *errorMessage)
    {
        quint16 status1 = 0;
        bool motionStarted = false;
        for (int attempt = 0; attempt < LOW_HIGH_WAIT; ++attempt) {
            if (!readU16(STATUS1, &status1, errorMessage)) {
                return false;
            }
            if ((status1 & mask) == mask) {
                motionStarted = true;
                break;
            }
            QThread::msleep(1);
        }
        if (!motionStarted) {
            const QString message = QStringLiteral("镜头运动没有进入执行状态。");
            setError(errorMessage, message);
            emit q->errorOccurred(message);
            return false;
        }

        // 先等状态位变成 1（开始移动），再等它回到 0（移动完成）。
        // 加超时是为了防止硬件掉线时界面永远卡在循环里。
        QElapsedTimer timer;
        timer.start();
        while (timer.elapsed() < timeoutMs) {
            if (!readU16(STATUS1, &status1, errorMessage)) {
                return false;
            }
            if ((status1 & mask) == 0) {
                return true;
            }
            QThread::msleep(1);
        }

        const QString message = QStringLiteral("等待镜头运动完成超时。");
        setError(errorMessage, message);
        emit q->errorOccurred(message);
        return false;
    }

    bool initializeAxis(const AxisDescriptor &descriptor,
                        LensAxisParameters *axis,
                        quint16 speed,
                        QString *errorMessage)
    {
        const int timeoutMs = movementTimeout(axis->maximum - axis->minimum, speed);
        if (!writeU16(descriptor.initializeRegister, INIT_RUN_BIT, errorMessage)
            || !waitForMotion(descriptor.capabilityMask, timeoutMs, errorMessage)
            || !readU16(descriptor.positionRegister, &axis->current, errorMessage)
            || !readU16(STATUS2, &status2, errorMessage)) {
            return false;
        }
        axis->initialized = (status2 & descriptor.capabilityMask) == INIT_COMPLETED;
        if (!axis->initialized) {
            const QString message = QStringLiteral("%1 初始化未完成。").arg(descriptor.name);
            setError(errorMessage, message);
            emit q->errorOccurred(message);
            return false;
        }
        return true;
    }

    bool initializeAxes(bool zoom, bool focus, bool iris, QString *errorMessage)
    {
        if (!handle) {
            const QString message = QStringLiteral("镜头尚未打开。");
            setError(errorMessage, message);
            emit q->errorOccurred(message);
            return false;
        }
        if (!zoom && !focus && !iris) {
            const QString message = QStringLiteral("请至少选择一个需要初始化的镜头轴。");
            setError(errorMessage, message);
            emit q->errorOccurred(message);
            return false;
        }

        auto initializeOne = [this, errorMessage](bool selected,
                                                   const AxisDescriptor &descriptor,
                                                   LensAxisParameters *axis,
                                                   quint16 speed) {
            if (!selected) {
                return true;
            }
            if (!axis->available) {
                const QString message = QStringLiteral("当前镜头不支持 %1。").arg(descriptor.name);
                setError(errorMessage, message);
                emit q->errorOccurred(message);
                return false;
            }
            return initializeAxis(descriptor, axis, speed, errorMessage);
        };

        if (!initializeOne(zoom, zoomDescriptor, &snapshot.zoom, zoomSpeed)
            || !initializeOne(focus, focusDescriptor, &snapshot.focus, focusSpeed)
            || !initializeOne(iris, irisDescriptor, &snapshot.iris, irisSpeed)) {
            emit q->parametersChanged(snapshot);
            return false;
        }

        QStringList initializedAxes;
        if (zoom) {
            initializedAxes.push_back(QStringLiteral("Zoom"));
        }
        if (focus) {
            initializedAxes.push_back(QStringLiteral("Focus"));
        }
        if (iris) {
            initializedAxes.push_back(QStringLiteral("Iris"));
        }
        emit q->parametersChanged(snapshot);
        emit q->statusChanged(QStringLiteral("%1 初始化完成。")
                                  .arg(initializedAxes.join(QStringLiteral("、"))));
        return true;
    }

    bool moveAxis(const AxisDescriptor &descriptor,
                  LensAxisParameters *axis,
                  quint16 speed,
                  quint16 position,
                  QString *errorMessage)
    {
        if (!handle || !axis->available) {
            const QString message = QStringLiteral("当前镜头不支持 %1。").arg(descriptor.name);
            setError(errorMessage, message);
            emit q->errorOccurred(message);
            return false;
        }
        if (!axis->initialized || (status2 & descriptor.capabilityMask) != INIT_COMPLETED) {
            const QString message = QStringLiteral("%1 尚未完成初始化。").arg(descriptor.name);
            setError(errorMessage, message);
            emit q->errorOccurred(message);
            return false;
        }
        if (position < axis->minimum || position > axis->maximum) {
            const QString message = QStringLiteral("%1 必须位于 %2 到 %3 之间。")
                                        .arg(descriptor.name)
                                        .arg(axis->minimum)
                                        .arg(axis->maximum);
            setError(errorMessage, message);
            emit q->errorOccurred(message);
            return false;
        }

        const quint16 distance = position > axis->current
            ? position - axis->current
            : axis->current - position;
        if (!writeU16(descriptor.positionRegister, position, errorMessage)
            || !waitForMotion(descriptor.capabilityMask,
                              movementTimeout(distance, speed),
                              errorMessage)
            || !readU16(descriptor.positionRegister, &axis->current, errorMessage)) {
            return false;
        }
        emit q->parametersChanged(snapshot);
        emit q->statusChanged(QStringLiteral("%1 已移动到 %2。")
                                  .arg(descriptor.name)
                                  .arg(axis->current));
        return true;
    }

    bool openDevice(quint32 deviceIndex,
                    const QString &serialNumber,
                    QString *errorMessage)
    {
        closeDevice();

        HID_SMBUS_DEVICE newHandle = nullptr;
        int status = HidSmbus_Open(&newHandle, deviceIndex, VID, PID);
        if (status != HID_SMBUS_SUCCESS) {
            return fail(QStringLiteral("打开镜头控制器"), status, errorMessage);
        }
        handle = newHandle;
        currentDeviceIndex = deviceIndex;
        currentSerialNumber = serialNumber;

        if (!configure(errorMessage)) {
            closeDevice();
            return false;
        }

        quint16 capabilities = 0;
        if (!readU16(CAPABILITIES, &capabilities, errorMessage)
            || !readU16(STATUS2, &status2, errorMessage)) {
            closeDevice();
            return false;
        }

        snapshot = LensParameterSnapshot{};
        if ((capabilities & ZOOM_MASK) != 0
            && !readAxis(zoomDescriptor, &snapshot.zoom, &zoomSpeed, errorMessage)) {
            closeDevice();
            return false;
        }
        if ((capabilities & FOCUS_MASK) != 0
            && !readAxis(focusDescriptor, &snapshot.focus, &focusSpeed, errorMessage)) {
            closeDevice();
            return false;
        }
        if ((capabilities & IRIS_MASK) != 0
            && !readAxis(irisDescriptor, &snapshot.iris, &irisSpeed, errorMessage)) {
            closeDevice();
            return false;
        }

        snapshot.zoom.initialized = snapshot.zoom.available
            && (status2 & ZOOM_MASK) == INIT_COMPLETED;
        snapshot.focus.initialized = snapshot.focus.available
            && (status2 & FOCUS_MASK) == INIT_COMPLETED;
        snapshot.iris.initialized = snapshot.iris.available
            && (status2 & IRIS_MASK) == INIT_COMPLETED;

        emit q->deviceStateChanged(true);
        emit q->parametersChanged(snapshot);
        emit q->statusChanged(QStringLiteral("镜头控制器已打开，未执行自动初始化：%1")
                                  .arg(currentSerialNumber));
        return true;
    }

    void closeDevice()
    {
        if (!handle) {
            return;
        }

        const int status = HidSmbus_Close(handle);
        handle = nullptr;
        currentDeviceIndex = 0;
        currentSerialNumber.clear();
        snapshot = LensParameterSnapshot{};
        status2 = 0;
        zoomSpeed = 0;
        focusSpeed = 0;
        irisSpeed = 0;
        emit q->deviceStateChanged(false);
        if (status == HID_SMBUS_SUCCESS) {
            emit q->statusChanged(QStringLiteral("镜头控制器已关闭。"));
        } else {
            emit q->errorOccurred(operationError(QStringLiteral("关闭镜头控制器"), status));
        }
    }
};

LensController::LensController(QObject *parent)
    : QObject(parent)
    , impl_(new Impl(this))
{
}

LensController::~LensController() = default;

QVector<LensDeviceInfo> LensController::scanDevices(QString *errorMessage)
{
    QVector<LensDeviceInfo> result;
    DWORD deviceCount = 0;
    const int status = HidSmbus_GetNumDevices(&deviceCount, VID, PID);
    if (status != HID_SMBUS_SUCCESS) {
        setError(errorMessage, operationError(QStringLiteral("扫描镜头控制器"), status));
        return result;
    }

    // 厂商 SDK 用“索引”枚举设备；同时读取序列号，页面才能让用户分辨左右设备。
    result.reserve(static_cast<int>(deviceCount));
    for (DWORD index = 0; index < deviceCount; ++index) {
        HID_SMBUS_DEVICE_STR serial = {};
        const int serialStatus = HidSmbus_GetString(
            index, VID, PID, serial, HID_SMBUS_GET_SERIAL_STR);

        LensDeviceInfo info;
        info.index = index;
        info.serialNumber = serialStatus == HID_SMBUS_SUCCESS
            ? QString::fromLocal8Bit(serial)
            : QStringLiteral("序列号读取失败（索引 %1）").arg(index);
        result.push_back(info);
    }
    return result;
}

bool LensController::openDevice(quint32 deviceIndex,
                                const QString &serialNumber,
                                QString *errorMessage)
{
    return impl_->openDevice(deviceIndex, serialNumber, errorMessage);
}

void LensController::closeDevice()
{
    impl_->closeDevice();
}

bool LensController::isOpen() const
{
    return impl_->handle != nullptr;
}

quint32 LensController::deviceIndex() const
{
    return impl_->currentDeviceIndex;
}

QString LensController::serialNumber() const
{
    return impl_->currentSerialNumber;
}

LensParameterSnapshot LensController::parameters() const
{
    return impl_->snapshot;
}

bool LensController::initializeAxes(bool zoom,
                                    bool focus,
                                    bool iris,
                                    QString *errorMessage)
{
    return impl_->initializeAxes(zoom, focus, iris, errorMessage);
}

bool LensController::setZoom(quint16 position, QString *errorMessage)
{
    return impl_->moveAxis(
        zoomDescriptor, &impl_->snapshot.zoom, impl_->zoomSpeed, position, errorMessage);
}

bool LensController::setFocus(quint16 position, QString *errorMessage)
{
    return impl_->moveAxis(
        focusDescriptor, &impl_->snapshot.focus, impl_->focusSpeed, position, errorMessage);
}

bool LensController::setIris(quint16 position, QString *errorMessage)
{
    return impl_->moveAxis(
        irisDescriptor, &impl_->snapshot.iris, impl_->irisSpeed, position, errorMessage);
}
