#include "cameracontroller.h"

#include "GalaxyIncludes.h"

#include <QByteArray>
#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QFileInfo>
#include <QThread>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <utility>

namespace {

std::mutex g_runtimeMutex;
int g_runtimeUsers = 0;

void setError(QString *target, const QString &message)
{
    if (target) {
        *target = message;
    }
}

QString galaxyError(const CGalaxyException &error)
{
    return QString::fromLocal8Bit(error.what());
}

QString standardError(const std::exception &error)
{
    return QString::fromLocal8Bit(error.what());
}

QString fromGxString(const GxIAPICPP::gxstring &value)
{
    return QString::fromLatin1(value.c_str());
}

GxIAPICPP::gxstring toGxString(const QString &value)
{
    const QByteArray bytes = value.toLatin1();
    return GxIAPICPP::gxstring(bytes.constData());
}

bool acquireGalaxyRuntime(QString *errorMessage)
{
    std::lock_guard<std::mutex> lock(g_runtimeMutex);
    try {
        if (g_runtimeUsers == 0) {
            IGXFactory::GetInstance().Init();
        }
        ++g_runtimeUsers;
        return true;
    } catch (const CGalaxyException &error) {
        setError(errorMessage, QStringLiteral("Galaxy SDK 初始化失败：%1").arg(galaxyError(error)));
    } catch (const std::exception &error) {
        setError(errorMessage, QStringLiteral("Galaxy SDK 初始化失败：%1").arg(standardError(error)));
    }
    return false;
}

void releaseGalaxyRuntime()
{
    std::lock_guard<std::mutex> lock(g_runtimeMutex);
    if (g_runtimeUsers <= 0) {
        return;
    }

    --g_runtimeUsers;
    if (g_runtimeUsers == 0) {
        try {
            IGXFactory::GetInstance().Uninit();
        } catch (...) {
        }
    }
}

GX_VALID_BIT_LIST bestValidBits(GX_PIXEL_FORMAT_ENTRY pixelFormat)
{
    switch (pixelFormat) {
    case GX_PIXEL_FORMAT_MONO10:
    case GX_PIXEL_FORMAT_BAYER_GR10:
    case GX_PIXEL_FORMAT_BAYER_RG10:
    case GX_PIXEL_FORMAT_BAYER_GB10:
    case GX_PIXEL_FORMAT_BAYER_BG10:
        return GX_BIT_2_9;

    case GX_PIXEL_FORMAT_MONO12:
    case GX_PIXEL_FORMAT_BAYER_GR12:
    case GX_PIXEL_FORMAT_BAYER_RG12:
    case GX_PIXEL_FORMAT_BAYER_GB12:
    case GX_PIXEL_FORMAT_BAYER_BG12:
        return GX_BIT_4_11;

    default:
        return GX_BIT_0_7;
    }
}

bool isEightBitFormat(GX_PIXEL_FORMAT_ENTRY pixelFormat)
{
    const unsigned int pixelFormatBits = 0x00FF0000;
    const unsigned int value = static_cast<unsigned int>(pixelFormat);
    return (value & pixelFormatBits) == GX_PIXEL_8BIT;
}

QString safeFileComponent(QString value)
{
    for (int index = 0; index < value.size(); ++index) {
        const QChar character = value.at(index);
        if (!character.isLetterOrNumber() && character != QLatin1Char('-') && character != QLatin1Char('_')) {
            value[index] = QLatin1Char('_');
        }
    }
    return value.isEmpty() ? QStringLiteral("camera") : value;
}

} // namespace

struct CameraController::Impl : public ICaptureEventHandler
{
    explicit Impl(CameraController *controller)
        : q(controller)
        , saveThread(&Impl::saveLoop, this)
    {
    }

    ~Impl() override
    {
        stopSaveThread();
        if (runtimeAcquired) {
            releaseGalaxyRuntime();
            runtimeAcquired = false;
        }
    }

    struct SaveTask
    {
        QImage image;
        QString filePath;
        quint64 generation = 0;
    };

    static const std::size_t maxSaveQueueSize = 16;

    CameraController *q = nullptr;
    bool runtimeAcquired = false;
    bool deviceOpen = false;
    bool capturing = false;
    bool callbackRegistered = false;
    bool streamGrabbing = false;
    bool acquisitionStarted = false;
    bool colorCamera = false;
    QString currentSerialNumber;

    CGXDevicePointer device;
    CGXStreamPointer stream;
    CGXFeatureControlPointer featureControl;
    CGXFeatureControlPointer streamFeatureControl;

    std::atomic<std::int64_t> lastPreviewMilliseconds{0};

    // 普通软件触发、自动对焦的阻塞软触发以及 AcquisitionStop 共享这把锁。
    // 它保证停止采集不会和另一个线程正在发送的 TriggerSoftware 命令交叉执行。
    std::mutex softwareTriggerMutex;
    std::atomic<bool> captureCommandsEnabled{false};

    // 自动对焦只允许每台相机同时存在一个阻塞取帧请求。回调先递增内部帧序号，
    // 再把严格晚于触发前基线的第一张有效图交给等待线程。
    std::mutex softwareFrameMutex;
    std::condition_variable softwareFrameCondition;
    std::atomic<unsigned int> softwareFrameWaiterCount{0};
    std::atomic<quint64> softwareFrameSequence{0};
    std::atomic<bool> softwareFrameSaveSuppressionArmed{false};
    bool softwareFrameRequestActive = false;
    bool softwareFrameRequestArmed = false;
    bool softwareFrameReady = false;
    bool softwareFrameInterrupted = false;
    quint64 softwareFrameBaseline = 0;
    quint64 softwareFrameSaveSuppressionBaseline = 0;
    QImage softwareFrameImage;
    QString softwareFrameFailure;

    std::mutex callbackActivityMutex;
    std::condition_variable callbackActivityCondition;
    std::size_t activeCallbacks = 0;
    bool acceptCallbacks = false;

    std::atomic<bool> saving{false};
    std::atomic<quint64> currentSaveGeneration{0};
    std::mutex saveStatisticsMutex;
    mutable std::mutex saveConfigMutex;
    QString outputDirectory;

    std::mutex saveQueueMutex;
    std::condition_variable saveCondition;
    std::deque<SaveTask> saveQueue;
    bool saveThreadStopping = false;
    std::thread saveThread;
    std::atomic<quint64> savedCount{0};
    std::atomic<quint64> droppedCount{0};

    struct CallbackActivityGuard
    {
        explicit CallbackActivityGuard(Impl *implementation)
            : impl(implementation)
            , entered(impl->enterCallback())
        {
        }

        ~CallbackActivityGuard()
        {
            if (entered) {
                impl->leaveCallback();
            }
        }

        Impl *impl = nullptr;
        bool entered = false;
    };

    bool enterCallback()
    {
        std::lock_guard<std::mutex> lock(callbackActivityMutex);
        if (!acceptCallbacks) {
            return false;
        }
        ++activeCallbacks;
        return true;
    }

    void leaveCallback()
    {
        std::lock_guard<std::mutex> lock(callbackActivityMutex);
        if (activeCallbacks > 0) {
            --activeCallbacks;
        }
        if (activeCallbacks == 0) {
            callbackActivityCondition.notify_all();
        }
    }

    void setCallbacksAccepted(bool accepted)
    {
        std::lock_guard<std::mutex> lock(callbackActivityMutex);
        acceptCallbacks = accepted;
    }

    bool callbacksAreAccepted()
    {
        std::lock_guard<std::mutex> lock(callbackActivityMutex);
        return acceptCallbacks;
    }

    void waitForActiveCallbacks()
    {
        std::unique_lock<std::mutex> lock(callbackActivityMutex);
        callbackActivityCondition.wait(lock, [this]() { return activeCallbacks == 0; });
    }

    void cancelSoftwareFrameRequest(const QString &message)
    {
        bool notify = false;
        {
            std::lock_guard<std::mutex> lock(softwareFrameMutex);
            if (softwareFrameRequestActive) {
                // 停采/关闭优先于已经到达但尚未被等待线程取走的帧。
                softwareFrameInterrupted = true;
                softwareFrameReady = false;
                softwareFrameImage = QImage();
                softwareFrameFailure = message;
                notify = true;
            }
        }
        if (notify) {
            softwareFrameCondition.notify_all();
        }
    }

    void failPendingSoftwareFrameRequest(const QString &message)
    {
        bool notify = false;
        {
            std::lock_guard<std::mutex> lock(softwareFrameMutex);
            if (softwareFrameRequestActive && !softwareFrameReady
                && !softwareFrameInterrupted) {
                softwareFrameInterrupted = true;
                softwareFrameFailure = message;
                notify = true;
            }
        }
        if (notify) {
            softwareFrameCondition.notify_all();
        }
    }

    void resetSoftwareFrameRequestLocked()
    {
        softwareFrameRequestActive = false;
        softwareFrameRequestArmed = false;
        softwareFrameReady = false;
        softwareFrameInterrupted = false;
        softwareFrameBaseline = 0;
        softwareFrameImage = QImage();
        softwareFrameFailure.clear();
        softwareFrameWaiterCount.fetch_sub(1, std::memory_order_release);
        softwareFrameCondition.notify_all();
    }

    void clearSoftwareFrameSaveSuppression()
    {
        std::lock_guard<std::mutex> lock(softwareFrameMutex);
        softwareFrameSaveSuppressionArmed.store(false, std::memory_order_release);
        softwareFrameSaveSuppressionBaseline = 0;
    }

    void waitForSoftwareFrameWaiters()
    {
        std::unique_lock<std::mutex> lock(softwareFrameMutex);
        softwareFrameCondition.wait(lock, [this]() {
            return softwareFrameWaiterCount.load(std::memory_order_acquire) == 0;
        });
    }

    bool ensureRuntime(QString *errorMessage)
    {
        if (runtimeAcquired) {
            return true;
        }

        runtimeAcquired = acquireGalaxyRuntime(errorMessage);
        return runtimeAcquired;
    }

    QVector<CameraDeviceInfo> scanDevices(int timeoutMs, QString *errorMessage)
    {
        QVector<CameraDeviceInfo> result;
        if (!ensureRuntime(errorMessage)) {
            return result;
        }

        try {
            GxIAPICPP::gxdeviceinfo_vector devices;
            IGXFactory::GetInstance().UpdateDeviceList(static_cast<uint32_t>(qMax(timeoutMs, 0)), devices);
            result.reserve(static_cast<int>(devices.size()));

            for (std::size_t index = 0; index < devices.size(); ++index) {
                CameraDeviceInfo info;
                info.displayName = fromGxString(devices[index].GetDisplayName());
                info.modelName = fromGxString(devices[index].GetModelName());
                info.serialNumber = fromGxString(devices[index].GetSN());
                info.ipAddress = fromGxString(devices[index].GetIP());
                result.push_back(info);
            }
        } catch (const CGalaxyException &error) {
            setError(errorMessage, QStringLiteral("相机扫描失败：%1").arg(galaxyError(error)));
        } catch (const std::exception &error) {
            setError(errorMessage, QStringLiteral("相机扫描失败：%1").arg(standardError(error)));
        }

        return result;
    }

    bool openDevice(const QString &serialNumber, QString *errorMessage)
    {
        if (serialNumber.trimmed().isEmpty()) {
            setError(errorMessage, QStringLiteral("没有有效的相机序列号。"));
            return false;
        }
        if (!ensureRuntime(errorMessage)) {
            return false;
        }

        if (!closeDevice()) {
            setError(errorMessage, QStringLiteral("上一台相机没有安全关闭，请重试关闭后再打开。"));
            return false;
        }

        try {
            device = IGXFactory::GetInstance().OpenDeviceBySN(toGxString(serialNumber), GX_ACCESS_EXCLUSIVE);
            featureControl = device->GetRemoteFeatureControl();

            const uint32_t streamCount = device->GetStreamCount();
            if (streamCount == 0) {
                throw std::runtime_error("The camera has no image stream");
            }

            stream = device->OpenStream(0);
            streamFeatureControl = stream->GetFeatureControl();

            if (device->GetDeviceInfo().GetDeviceClass() == GX_DEVICE_CLASS_GEV
                && featureControl->IsImplemented("GevSCPSPacketSize")
                && featureControl->IsWritable("GevSCPSPacketSize")) {
                const int packetSize = stream->GetOptimalPacketSize();
                featureControl->GetIntFeature("GevSCPSPacketSize")->SetValue(packetSize);
            }

            if (featureControl->IsImplemented("AcquisitionMode")
                && featureControl->IsWritable("AcquisitionMode")) {
                featureControl->GetEnumFeature("AcquisitionMode")->SetValue("Continuous");
            }

            // 开发者测试默认从最容易理解的连续采集开始。
            if (featureControl->IsImplemented("TriggerMode")
                && featureControl->IsWritable("TriggerMode")) {
                featureControl->GetEnumFeature("TriggerMode")->SetValue("Off");
            }

            QString pixelFormat;
            if (featureControl->IsImplemented("PixelFormat") && featureControl->IsReadable("PixelFormat")) {
                pixelFormat = fromGxString(featureControl->GetEnumFeature("PixelFormat")->GetValue());
            }
            colorCamera = !pixelFormat.startsWith(QStringLiteral("Mono"), Qt::CaseInsensitive)
                && featureControl->IsImplemented("PixelColorFilter");

            currentSerialNumber = serialNumber;
            deviceOpen = true;
            lastPreviewMilliseconds.store(0);
            emit q->deviceStateChanged(true);
            emit q->statusChanged(QStringLiteral("相机已打开：%1").arg(serialNumber));
            return true;
        } catch (const CGalaxyException &error) {
            setError(errorMessage, QStringLiteral("打开相机失败：%1").arg(galaxyError(error)));
        } catch (const std::exception &error) {
            setError(errorMessage, QStringLiteral("打开相机失败：%1").arg(standardError(error)));
        }

        closeDevice();
        return false;
    }

    bool closeDevice()
    {
        const bool wasOpen = deviceOpen;
        bool callbackSafe = stopCapture();
        setSaveEnabled(false);

        QString firstError;
        if (!stream.IsNull()) {
            try {
                stream->Close();
                callbackSafe = true;
                streamGrabbing = false;
                callbackRegistered = false;
            } catch (const CGalaxyException &error) {
                firstError = QStringLiteral("关闭图像流失败：%1").arg(galaxyError(error));
            } catch (const std::exception &error) {
                firstError = QStringLiteral("关闭图像流失败：%1").arg(standardError(error));
            }
        }

        // StopGrab、注销回调或关闭流三者至少有一个建立了“不会再有新回调”的边界，
        // 才能等待在途回调退出并继续释放回调对象。
        if (callbackSafe) {
            waitForActiveCallbacks();
        } else {
            const QString message = QStringLiteral(
                "相机回调尚未安全停止，已保留 SDK 对象以避免悬空回调。请再次点击停止或关闭。");
            if (!firstError.isEmpty()) {
                firstError += QStringLiteral("；");
            }
            firstError += message;
            emit q->errorOccurred(firstError);
            return false;
        }

        if (!device.IsNull()) {
            try {
                device->Close();
            } catch (const CGalaxyException &error) {
                if (firstError.isEmpty()) {
                    firstError = QStringLiteral("关闭相机设备失败：%1").arg(galaxyError(error));
                }
            } catch (const std::exception &error) {
                if (firstError.isEmpty()) {
                    firstError = QStringLiteral("关闭相机设备失败：%1").arg(standardError(error));
                }
            }
        }

        streamFeatureControl = CGXFeatureControlPointer();
        featureControl = CGXFeatureControlPointer();
        stream = CGXStreamPointer();
        device = CGXDevicePointer();
        currentSerialNumber.clear();
        colorCamera = false;
        deviceOpen = false;
        capturing = false;
        acquisitionStarted = false;
        streamGrabbing = false;
        callbackRegistered = false;

        if (wasOpen) {
            emit q->deviceStateChanged(false);
            emit q->statusChanged(QStringLiteral("相机已关闭。"));
        }
        if (!firstError.isEmpty()) {
            emit q->errorOccurred(firstError);
        }
        return true;
    }

    bool startCapture(QString *errorMessage)
    {
        if (!deviceOpen || stream.IsNull() || featureControl.IsNull()) {
            setError(errorMessage, QStringLiteral("请先打开相机。"));
            return false;
        }
        if (capturing) {
            const bool completePipeline = acquisitionStarted
                && streamGrabbing
                && callbackRegistered
                && callbacksAreAccepted();
            if (completePipeline) {
                captureCommandsEnabled.store(true, std::memory_order_release);
                return true;
            }
            setError(errorMessage,
                     QStringLiteral("上一次停止没有完整结束。请再次停止采集，或关闭相机后重试。"));
            return false;
        }

        try {
            if (!streamFeatureControl.IsNull()
                && streamFeatureControl->IsImplemented("StreamBufferHandlingMode")
                && streamFeatureControl->IsWritable("StreamBufferHandlingMode")) {
                streamFeatureControl->GetEnumFeature("StreamBufferHandlingMode")->SetValue("OldestFirst");
            }

            // 必须在 StartGrab/AcquisitionStart 之前完成回调共享状态初始化；
            // 设备启动后，SDK 线程可能立即进入 DoOnImageCaptured()。
            lastPreviewMilliseconds.store(0);
            clearSoftwareFrameSaveSuppression();
            setCallbacksAccepted(true);

            if (!callbackRegistered) {
                stream->RegisterCaptureCallback(this, q);
                callbackRegistered = true;
            }
            if (!streamGrabbing) {
                stream->StartGrab();
                streamGrabbing = true;
            }
            if (!acquisitionStarted) {
                featureControl->GetCommandFeature("AcquisitionStart")->Execute();
                acquisitionStarted = true;
            }
            capturing = true;
            captureCommandsEnabled.store(true, std::memory_order_release);
            emit q->captureStateChanged(true);
            emit q->statusChanged(QStringLiteral("回调采集已开始。"));
            return true;
        } catch (const CGalaxyException &error) {
            setError(errorMessage, QStringLiteral("开始采集失败：%1").arg(galaxyError(error)));
        } catch (const std::exception &error) {
            setError(errorMessage, QStringLiteral("开始采集失败：%1").arg(standardError(error)));
        }

        stopCapture();
        return false;
    }

    bool stopCapture()
    {
        const bool wasCapturing = capturing || acquisitionStarted || streamGrabbing || callbackRegistered;
        QString firstError;

        // 先阻止新的阻塞取帧/软件触发，再唤醒已经等待的自动对焦线程。
        // 随后的命令锁会等待正在执行的 TriggerSoftware 返回，才发送 AcquisitionStop。
        captureCommandsEnabled.store(false, std::memory_order_release);
        cancelSoftwareFrameRequest(QStringLiteral("相机采集已停止，阻塞取帧已取消。"));
        setCallbacksAccepted(false);

        if (acquisitionStarted && !featureControl.IsNull()) {
            std::lock_guard<std::mutex> triggerLock(softwareTriggerMutex);
            try {
                featureControl->GetCommandFeature("AcquisitionStop")->Execute();
                acquisitionStarted = false;
            } catch (const CGalaxyException &error) {
                firstError = QStringLiteral("停止设备采集失败：%1").arg(galaxyError(error));
            } catch (const std::exception &error) {
                firstError = QStringLiteral("停止设备采集失败：%1").arg(standardError(error));
            }
        }

        if (streamGrabbing && !stream.IsNull()) {
            try {
                stream->StopGrab();
                streamGrabbing = false;
            } catch (const CGalaxyException &error) {
                if (firstError.isEmpty()) {
                    firstError = QStringLiteral("停止图像流失败：%1").arg(galaxyError(error));
                }
            } catch (const std::exception &error) {
                if (firstError.isEmpty()) {
                    firstError = QStringLiteral("停止图像流失败：%1").arg(standardError(error));
                }
            }
        }

        if (callbackRegistered && !stream.IsNull()) {
            try {
                stream->UnregisterCaptureCallback();
                callbackRegistered = false;
            } catch (const CGalaxyException &error) {
                if (firstError.isEmpty()) {
                    firstError = QStringLiteral("注销图像回调失败：%1").arg(galaxyError(error));
                }
            } catch (const std::exception &error) {
                if (firstError.isEmpty()) {
                    firstError = QStringLiteral("注销图像回调失败：%1").arg(standardError(error));
                }
            }
        }

        const bool callbackSafe = !streamGrabbing || !callbackRegistered;
        if (callbackSafe) {
            waitForActiveCallbacks();
            // 在途回调全部退出后，旧测量触发不可能再产生可见帧；避免下次启动时
            // 错把第一张普通图当成需要跳过存图的旧测量帧。
            clearSoftwareFrameSaveSuppression();
        }
        capturing = streamGrabbing;

        if (wasCapturing && !capturing) {
            emit q->captureStateChanged(false);
            emit q->statusChanged(QStringLiteral("回调采集已停止。"));
        }
        if (!firstError.isEmpty()) {
            emit q->errorOccurred(firstError);
        }
        return callbackSafe;
    }

    CameraNumericParameter readFloatFeature(const char *featureName)
    {
        CameraNumericParameter parameter;
        if (featureControl.IsNull()
            || !featureControl->IsImplemented(featureName)
            || !featureControl->IsReadable(featureName)) {
            return parameter;
        }

        CFloatFeaturePointer feature = featureControl->GetFloatFeature(featureName);
        parameter.available = true;
        parameter.writable = featureControl->IsWritable(featureName);
        parameter.minimum = feature->GetMin();
        parameter.maximum = feature->GetMax();
        parameter.value = feature->GetValue();
        return parameter;
    }

    CameraEnumParameter readEnumFeature(const char *featureName)
    {
        CameraEnumParameter parameter;
        if (featureControl.IsNull()
            || !featureControl->IsImplemented(featureName)
            || !featureControl->IsReadable(featureName)) {
            return parameter;
        }

        CEnumFeaturePointer feature = featureControl->GetEnumFeature(featureName);
        parameter.available = true;
        parameter.writable = featureControl->IsWritable(featureName);
        parameter.currentValue = fromGxString(feature->GetValue());

        const GxIAPICPP::gxstring_vector entries = feature->GetEnumEntryList();
        for (std::size_t index = 0; index < entries.size(); ++index) {
            parameter.values.push_back(fromGxString(entries[index]));
        }
        return parameter;
    }

    CameraParameterSnapshot readParameters(QString *errorMessage)
    {
        CameraParameterSnapshot snapshot;
        if (!deviceOpen || featureControl.IsNull()) {
            setError(errorMessage, QStringLiteral("相机尚未打开。"));
            return snapshot;
        }

        try {
            snapshot.exposure = readFloatFeature("ExposureTime");
            snapshot.gain = readFloatFeature("Gain");
            snapshot.frameRate = readFloatFeature("AcquisitionFrameRate");
            snapshot.frameRateMode = readEnumFeature("AcquisitionFrameRateMode");
            snapshot.triggerMode = readEnumFeature("TriggerMode");
            snapshot.triggerSource = readEnumFeature("TriggerSource");
            snapshot.triggerActivation = readEnumFeature("TriggerActivation");
            snapshot.color = colorCamera;
            snapshot.softwareTriggerImplemented = featureControl->IsImplemented("TriggerSoftware");

            if (featureControl->IsImplemented("Width") && featureControl->IsReadable("Width")
                && featureControl->IsImplemented("Height") && featureControl->IsReadable("Height")) {
                CIntFeaturePointer widthFeature = featureControl->GetIntFeature("Width");
                CIntFeaturePointer heightFeature = featureControl->GetIntFeature("Height");
                snapshot.frameSize = QSize(
                    static_cast<int>(widthFeature->GetValue()),
                    static_cast<int>(heightFeature->GetValue()));
            }
        } catch (const CGalaxyException &error) {
            setError(errorMessage, QStringLiteral("读取相机参数失败：%1").arg(galaxyError(error)));
        } catch (const std::exception &error) {
            setError(errorMessage, QStringLiteral("读取相机参数失败：%1").arg(standardError(error)));
        }
        return snapshot;
    }

    bool setFloatFeature(const char *featureName, const QString &displayName, double value, QString *errorMessage)
    {
        if (!deviceOpen || featureControl.IsNull()) {
            setError(errorMessage, QStringLiteral("请先打开相机。"));
            return false;
        }

        try {
            if (!featureControl->IsImplemented(featureName)) {
                setError(errorMessage, QStringLiteral("当前相机不支持%1。").arg(displayName));
                return false;
            }
            if (!featureControl->IsWritable(featureName)) {
                setError(errorMessage, QStringLiteral("当前状态下%1不可写。").arg(displayName));
                return false;
            }

            CFloatFeaturePointer feature = featureControl->GetFloatFeature(featureName);
            if (value < feature->GetMin() || value > feature->GetMax()) {
                setError(errorMessage,
                         QStringLiteral("%1必须位于 %2 到 %3 之间。")
                             .arg(displayName)
                             .arg(feature->GetMin())
                             .arg(feature->GetMax()));
                return false;
            }
            feature->SetValue(value);
            return true;
        } catch (const CGalaxyException &error) {
            setError(errorMessage, QStringLiteral("设置%1失败：%2").arg(displayName, galaxyError(error)));
        } catch (const std::exception &error) {
            setError(errorMessage, QStringLiteral("设置%1失败：%2").arg(displayName, standardError(error)));
        }
        return false;
    }

    bool setEnumFeature(const char *featureName,
                        const QString &displayName,
                        const QString &value,
                        QString *errorMessage)
    {
        if (!deviceOpen || featureControl.IsNull()) {
            setError(errorMessage, QStringLiteral("请先打开相机。"));
            return false;
        }
        if (value.isEmpty()) {
            return true;
        }

        try {
            if (!featureControl->IsImplemented(featureName)) {
                setError(errorMessage, QStringLiteral("当前相机不支持%1。").arg(displayName));
                return false;
            }
            if (!featureControl->IsWritable(featureName)) {
                setError(errorMessage, QStringLiteral("当前状态下%1不可写。").arg(displayName));
                return false;
            }

            featureControl->GetEnumFeature(featureName)->SetValue(toGxString(value));
            return true;
        } catch (const CGalaxyException &error) {
            setError(errorMessage, QStringLiteral("设置%1失败：%2").arg(displayName, galaxyError(error)));
        } catch (const std::exception &error) {
            setError(errorMessage, QStringLiteral("设置%1失败：%2").arg(displayName, standardError(error)));
        }
        return false;
    }

    bool softwareTrigger(QString *errorMessage)
    {
        std::lock_guard<std::mutex> triggerLock(softwareTriggerMutex);
        if (!captureCommandsEnabled.load(std::memory_order_acquire)
            || !capturing || featureControl.IsNull()) {
            setError(errorMessage, QStringLiteral("请先开始采集，再发送软件触发。"));
            return false;
        }
        if (softwareFrameWaiterCount.load(std::memory_order_acquire) != 0) {
            setError(errorMessage, QStringLiteral("自动对焦正在等待软件触发帧，不能重复触发同一相机。"));
            return false;
        }

        try {
            if (!featureControl->IsImplemented("TriggerSoftware")
                || !featureControl->IsWritable("TriggerSoftware")) {
                setError(errorMessage, QStringLiteral("当前相机或当前触发设置不支持软件触发。"));
                return false;
            }
            featureControl->GetCommandFeature("TriggerSoftware")->Execute();
            return true;
        } catch (const CGalaxyException &error) {
            setError(errorMessage, QStringLiteral("软件触发失败：%1").arg(galaxyError(error)));
        } catch (const std::exception &error) {
            setError(errorMessage, QStringLiteral("软件触发失败：%1").arg(standardError(error)));
        }
        return false;
    }

    bool captureSoftwareFrame(QImage *outputImage, int timeoutMs, QString *errorMessage)
    {
        if (!outputImage) {
            setError(errorMessage, QStringLiteral("阻塞取帧的输出图像指针不能为空。"));
            return false;
        }
        *outputImage = QImage();

        if (timeoutMs <= 0) {
            setError(errorMessage, QStringLiteral("阻塞取帧超时时间必须大于 0 毫秒。"));
            return false;
        }

        // 本函数会等待 Galaxy SDK 回调线程通知，严禁在 GUI 主线程调用。
        QCoreApplication *application = QCoreApplication::instance();
        if (application && QThread::currentThread() == application->thread()) {
            setError(errorMessage, QStringLiteral("阻塞取帧不能在 GUI 主线程调用。"));
            return false;
        }

        {
            std::lock_guard<std::mutex> frameLock(softwareFrameMutex);
            if (softwareFrameRequestActive
                || softwareFrameWaiterCount.load(std::memory_order_acquire) != 0) {
                setError(errorMessage, QStringLiteral("同一相机已有一个阻塞取帧请求。"));
                return false;
            }

            softwareFrameRequestActive = true;
            softwareFrameRequestArmed = false;
            softwareFrameReady = false;
            softwareFrameInterrupted = false;
            softwareFrameBaseline = 0;
            softwareFrameImage = QImage();
            softwareFrameFailure.clear();
            softwareFrameWaiterCount.fetch_add(1, std::memory_order_release);
        }

        QString triggerError;
        bool triggerSent = false;
        {
            // 与普通 softwareTrigger() 和 stopCapture() 串行，避免停采过程中发出新触发。
            std::lock_guard<std::mutex> triggerLock(softwareTriggerMutex);
            if (!captureCommandsEnabled.load(std::memory_order_acquire)
                || featureControl.IsNull()) {
                triggerError = QStringLiteral("相机当前没有处于可触发的采集状态。");
            } else {
                try {
                    if (!featureControl->IsImplemented("TriggerMode")
                        || !featureControl->IsReadable("TriggerMode")
                        || fromGxString(featureControl->GetEnumFeature("TriggerMode")->GetValue())
                               .compare(QStringLiteral("On"), Qt::CaseInsensitive) != 0) {
                        triggerError = QStringLiteral("相机必须处于 TriggerMode=On 状态。");
                    } else if (!featureControl->IsImplemented("TriggerSource")
                               || !featureControl->IsReadable("TriggerSource")
                               || fromGxString(featureControl->GetEnumFeature("TriggerSource")->GetValue())
                                      .compare(QStringLiteral("Software"), Qt::CaseInsensitive) != 0) {
                        triggerError = QStringLiteral("相机必须处于 TriggerSource=Software 状态。");
                    } else if (!featureControl->IsImplemented("TriggerSoftware")
                               || !featureControl->IsWritable("TriggerSoftware")) {
                        triggerError = QStringLiteral("当前相机或当前触发设置不支持软件触发。");
                    } else {
                        // 只接受严格晚于这一基线的 SDK 回调帧。先布防再执行命令，
                        // 可避免极快设备在 Execute() 返回前就完成回调时丢失通知。
                        {
                            std::lock_guard<std::mutex> frameLock(softwareFrameMutex);
                            softwareFrameBaseline =
                                softwareFrameSequence.load(std::memory_order_acquire);
                            softwareFrameSaveSuppressionBaseline = softwareFrameBaseline;
                            softwareFrameSaveSuppressionArmed.store(
                                true, std::memory_order_release);
                            softwareFrameRequestArmed = true;
                        }
                        featureControl->GetCommandFeature("TriggerSoftware")->Execute();
                        triggerSent = true;
                    }
                } catch (const CGalaxyException &error) {
                    triggerError = QStringLiteral("软件触发失败：%1").arg(galaxyError(error));
                } catch (const std::exception &error) {
                    triggerError = QStringLiteral("软件触发失败：%1").arg(standardError(error));
                }
            }
        }

        if (!triggerSent) {
            std::lock_guard<std::mutex> frameLock(softwareFrameMutex);
            // Execute() 没有成功返回时不应影响后续普通帧的存图。若回调已经先到，
            // 它会自行消费 suppression 标志，此处重复清理也是安全的。
            softwareFrameSaveSuppressionArmed.store(false, std::memory_order_release);
            softwareFrameSaveSuppressionBaseline = 0;
            const QString failure = softwareFrameInterrupted && !softwareFrameFailure.isEmpty()
                ? softwareFrameFailure
                : triggerError;
            resetSoftwareFrameRequestLocked();
            setError(errorMessage,
                     failure.isEmpty() ? QStringLiteral("软件触发失败。") : failure);
            return false;
        }

        std::unique_lock<std::mutex> frameLock(softwareFrameMutex);
        const bool completed = softwareFrameCondition.wait_for(
            frameLock,
            std::chrono::milliseconds(timeoutMs),
            [this]() { return softwareFrameReady || softwareFrameInterrupted; });

        if (!completed) {
            resetSoftwareFrameRequestLocked();
            frameLock.unlock();
            setError(errorMessage,
                     QStringLiteral("等待软件触发帧超时（%1 毫秒）。").arg(timeoutMs));
            return false;
        }

        if (softwareFrameInterrupted) {
            const QString failure = softwareFrameFailure;
            resetSoftwareFrameRequestLocked();
            frameLock.unlock();
            setError(errorMessage,
                     failure.isEmpty() ? QStringLiteral("等待软件触发帧已取消。") : failure);
            return false;
        }

        if (!softwareFrameReady || softwareFrameImage.isNull()) {
            resetSoftwareFrameRequestLocked();
            frameLock.unlock();
            setError(errorMessage, QStringLiteral("软件触发帧为空。"));
            return false;
        }

        // copy() 让调用者拿到与 SDK 缓冲区及控制器内部缓存都独立的像素内存。
        const QImage result = softwareFrameImage.copy();
        resetSoftwareFrameRequestLocked();
        frameLock.unlock();
        *outputImage = result;
        return true;
    }

    QImage copyFrameImage(CImageDataPointer &frame)
    {
        const int width = static_cast<int>(frame->GetWidth());
        const int height = static_cast<int>(frame->GetHeight());
        if (width <= 0 || height <= 0) {
            return QImage();
        }

        const GX_PIXEL_FORMAT_ENTRY pixelFormat = frame->GetPixelFormat();
        const GX_VALID_BIT_LIST validBits = bestValidBits(pixelFormat);
        if (colorCamera) {
            auto *buffer = static_cast<uchar *>(
                frame->ConvertToRGB24(validBits, GX_RAW2RGB_NEIGHBOUR, true));
            if (!buffer) {
                return QImage();
            }
            return QImage(buffer, width, height, width * 3, QImage::Format_RGB888).copy();
        }

        uchar *buffer = nullptr;
        if (isEightBitFormat(pixelFormat)) {
            buffer = static_cast<uchar *>(frame->GetBuffer());
        } else {
            buffer = static_cast<uchar *>(frame->ConvertToRaw8(validBits));
        }
        if (!buffer) {
            return QImage();
        }
        return QImage(buffer, width, height, width, QImage::Format_Grayscale8).copy();
    }

    void DoOnImageCaptured(CImageDataPointer &frame, void *userParameter) override
    {
        Q_UNUSED(userParameter)

        CallbackActivityGuard activity(this);
        if (!activity.entered) {
            return;
        }

        try {
            if (frame.IsNull() || frame->GetStatus() != GX_FRAME_STATUS_SUCCESS) {
                failPendingSoftwareFrameRequest(
                    QStringLiteral("软件触发返回了无效帧。"));
                return;
            }

            const quint64 softwareFrameNumber =
                softwareFrameSequence.fetch_add(1, std::memory_order_acq_rel) + 1;
            const bool hasSoftwareFrameWaiter =
                softwareFrameWaiterCount.load(std::memory_order_acquire) != 0;
            bool suppressSoftwareFrameSave = false;
            if (softwareFrameSaveSuppressionArmed.load(std::memory_order_acquire)) {
                std::lock_guard<std::mutex> frameLock(softwareFrameMutex);
                if (softwareFrameSaveSuppressionArmed.load(std::memory_order_relaxed)
                    && softwareFrameNumber > softwareFrameSaveSuppressionBaseline) {
                    softwareFrameSaveSuppressionArmed.store(
                        false, std::memory_order_release);
                    softwareFrameSaveSuppressionBaseline = 0;
                    suppressSoftwareFrameSave = true;
                }
            }
            const bool shouldSave = saving.load();
            const std::int64_t nowMilliseconds =
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::steady_clock::now().time_since_epoch())
                    .count();
            const std::int64_t lastPreview = lastPreviewMilliseconds.load();
            const bool shouldPreview = lastPreview == 0 || nowMilliseconds - lastPreview >= 33;
            if (!shouldSave && !shouldPreview && !hasSoftwareFrameWaiter) {
                return;
            }

            const QImage image = copyFrameImage(frame);
            if (image.isNull()) {
                failPendingSoftwareFrameRequest(
                    QStringLiteral("软件触发帧转换为 QImage 失败。"));
                return;
            }

            const quint64 frameId = static_cast<quint64>(frame->GetFrameID());
            const quint64 timestamp = static_cast<quint64>(frame->GetTimeStamp());

            bool isSoftwareMeasurementFrame = false;
            if (hasSoftwareFrameWaiter) {
                {
                    std::lock_guard<std::mutex> frameLock(softwareFrameMutex);
                    if (softwareFrameRequestActive
                        && softwareFrameRequestArmed
                        && !softwareFrameReady
                        && !softwareFrameInterrupted
                        && softwareFrameNumber > softwareFrameBaseline) {
                        // copyFrameImage() 已经脱离 SDK Buffer；这里保留该自有 QImage，
                        // 返回给调用者时还会再 copy() 一次，与内部缓存也完全分离。
                        softwareFrameImage = image;
                        softwareFrameReady = true;
                        isSoftwareMeasurementFrame = true;
                    }
                }
                if (isSoftwareMeasurementFrame) {
                    softwareFrameCondition.notify_one();
                }
            }

            if (shouldPreview) {
                lastPreviewMilliseconds.store(nowMilliseconds);
                emit q->frameReady(image, frameId, timestamp);
            }
            // 自动对焦评价帧只走内存返回路径，不进入正常的后台存图队列。
            if (shouldSave && !isSoftwareMeasurementFrame && !suppressSoftwareFrameSave) {
                enqueueSave(image, frameId);
            }
        } catch (const CGalaxyException &error) {
            const QString message =
                QStringLiteral("处理相机回调帧失败：%1").arg(galaxyError(error));
            failPendingSoftwareFrameRequest(message);
            emit q->errorOccurred(message);
        } catch (const std::exception &error) {
            const QString message =
                QStringLiteral("处理相机回调帧失败：%1").arg(standardError(error));
            failPendingSoftwareFrameRequest(message);
            emit q->errorOccurred(message);
        }
    }

    bool setSaveDirectory(const QString &directory, QString *errorMessage)
    {
        const QFileInfo info(directory);
        if (!info.exists() || !info.isDir()) {
            setError(errorMessage, QStringLiteral("存图目录不存在。"));
            return false;
        }
        if (!info.isWritable()) {
            setError(errorMessage, QStringLiteral("存图目录不可写。"));
            return false;
        }

        std::lock_guard<std::mutex> lock(saveConfigMutex);
        outputDirectory = QDir(directory).absolutePath();
        return true;
    }

    QString saveDirectory() const
    {
        std::lock_guard<std::mutex> lock(saveConfigMutex);
        return outputDirectory;
    }

    void setSaveEnabled(bool enabled)
    {
        if (enabled && saveDirectory().isEmpty()) {
            setSaveEnabled(false);
            return;
        }

        if (enabled) {
            quint64 generation = 0;
            {
                std::lock_guard<std::mutex> statisticsLock(saveStatisticsMutex);
                if (saving.load()) {
                    return;
                }
                generation = currentSaveGeneration.fetch_add(1) + 1;
                savedCount.store(0);
                droppedCount.store(0);
                saving.store(true);
            }
            emit q->saveStatisticsChanged(generation, 0, 0, QString());
            return;
        }

        {
            std::lock_guard<std::mutex> statisticsLock(saveStatisticsMutex);
            saving.store(false);
            currentSaveGeneration.fetch_add(1);
        }
        {
            std::lock_guard<std::mutex> queueLock(saveQueueMutex);
            droppedCount.fetch_add(static_cast<quint64>(saveQueue.size()));
            saveQueue.clear();
        }
    }

    void enqueueSave(const QImage &image, quint64 frameId)
    {
        QString directory;
        {
            std::lock_guard<std::mutex> lock(saveConfigMutex);
            directory = outputDirectory;
        }
        if (directory.isEmpty()) {
            return;
        }

        const QString timeText = QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd_HHmmss_zzz"));
        const QString fileName = QStringLiteral("%1_%2_frame_%3.bmp")
                                     .arg(safeFileComponent(currentSerialNumber), timeText)
                                     .arg(frameId, 10, 10, QLatin1Char('0'));
        const quint64 generation = currentSaveGeneration.load();
        SaveTask task{image, QDir(directory).filePath(fileName), generation};

        {
            std::lock_guard<std::mutex> lock(saveQueueMutex);
            // 与 setSaveEnabled(false) 使用同一把队列锁再次确认。
            // 因此关闭存图返回后，旧回调不能把新任务重新塞回队列。
            if (!saving.load() || generation != currentSaveGeneration.load()) {
                return;
            }
            if (saveQueue.size() >= maxSaveQueueSize) {
                droppedCount.fetch_add(1);
                return;
            }
            saveQueue.push_back(std::move(task));
        }
        saveCondition.notify_one();
    }

    void saveLoop()
    {
        while (true) {
            SaveTask task;
            {
                std::unique_lock<std::mutex> lock(saveQueueMutex);
                saveCondition.wait(lock, [this]() { return saveThreadStopping || !saveQueue.empty(); });
                if (saveThreadStopping && saveQueue.empty()) {
                    break;
                }
                task = std::move(saveQueue.front());
                saveQueue.pop_front();
            }

            const bool success = task.image.save(task.filePath, "BMP");
            quint64 saved = 0;
            quint64 dropped = 0;
            {
                std::lock_guard<std::mutex> statisticsLock(saveStatisticsMutex);
                if (task.generation != currentSaveGeneration.load()) {
                    continue;
                }
                if (success) {
                    savedCount.fetch_add(1);
                } else {
                    droppedCount.fetch_add(1);
                }
                saved = savedCount.load();
                dropped = droppedCount.load();
            }
            if (!success) {
                emit q->errorOccurred(QStringLiteral("保存图像失败：%1").arg(task.filePath));
            }
            emit q->saveStatisticsChanged(
                task.generation, saved, dropped, success ? task.filePath : QString());
        }
    }

    void stopSaveThread()
    {
        {
            std::lock_guard<std::mutex> lock(saveQueueMutex);
            saveThreadStopping = true;
        }
        saveCondition.notify_all();
        if (saveThread.joinable()) {
            saveThread.join();
        }
    }

    bool shutdownForDestruction()
    {
        const bool closed = closeDevice();
        // closeDevice()/stopCapture() 已先唤醒等待线程；销毁 Impl 前还要等它们
        // 真正退出 captureSoftwareFrame()，避免释放其正在访问的条件变量和缓存。
        waitForSoftwareFrameWaiters();
        return closed;
    }

    void detachForProcessLifetime()
    {
        // 这是极端失败保护：若 SDK 连 StopGrab、注销回调、Close 都失败，
        // 不能销毁仍被 SDK 持有的回调对象。停止所有业务处理并把 Impl
        // 留到进程退出，代价是只在该故障路径上有意保留 SDK 资源。
        captureCommandsEnabled.store(false, std::memory_order_release);
        cancelSoftwareFrameRequest(QStringLiteral("相机正在异常关闭，阻塞取帧已取消。"));
        setCallbacksAccepted(false);
        setSaveEnabled(false);
        stopSaveThread();
        waitForActiveCallbacks();
        q = nullptr;
    }
};

CameraController::CameraController(QObject *parent)
    : QObject(parent)
    , impl_(new Impl(this))
{
}

CameraController::~CameraController()
{
    if (impl_ && !impl_->shutdownForDestruction()) {
        impl_->detachForProcessLifetime();
        (void)impl_.release();
    }
}

QVector<CameraDeviceInfo> CameraController::scanDevices(int timeoutMs, QString *errorMessage)
{
    return impl_->scanDevices(timeoutMs, errorMessage);
}

bool CameraController::openDevice(const QString &serialNumber, QString *errorMessage)
{
    return impl_->openDevice(serialNumber, errorMessage);
}

void CameraController::closeDevice()
{
    impl_->closeDevice();
}

bool CameraController::startCapture(QString *errorMessage)
{
    return impl_->startCapture(errorMessage);
}

void CameraController::stopCapture()
{
    impl_->stopCapture();
}

bool CameraController::softwareTrigger(QString *errorMessage)
{
    return impl_->softwareTrigger(errorMessage);
}

bool CameraController::captureSoftwareFrame(QImage *image,
                                            int timeoutMs,
                                            QString *errorMessage)
{
    return impl_->captureSoftwareFrame(image, timeoutMs, errorMessage);
}

bool CameraController::isOpen() const
{
    return impl_->deviceOpen;
}

bool CameraController::isCapturing() const
{
    return impl_->capturing;
}

QString CameraController::serialNumber() const
{
    return impl_->currentSerialNumber;
}

CameraParameterSnapshot CameraController::readParameters(QString *errorMessage) const
{
    return impl_->readParameters(errorMessage);
}

bool CameraController::setExposure(double value, QString *errorMessage)
{
    return impl_->setFloatFeature("ExposureTime", QStringLiteral("曝光时间"), value, errorMessage);
}

bool CameraController::setGain(double value, QString *errorMessage)
{
    return impl_->setFloatFeature("Gain", QStringLiteral("增益"), value, errorMessage);
}

bool CameraController::setFrameRate(double value, QString *errorMessage)
{
    return impl_->setFloatFeature("AcquisitionFrameRate", QStringLiteral("采集帧率"), value, errorMessage);
}

bool CameraController::setFrameRateMode(const QString &value, QString *errorMessage)
{
    return impl_->setEnumFeature("AcquisitionFrameRateMode", QStringLiteral("帧率控制模式"), value, errorMessage);
}

bool CameraController::setTriggerMode(const QString &value, QString *errorMessage)
{
    return impl_->setEnumFeature("TriggerMode", QStringLiteral("触发模式"), value, errorMessage);
}

bool CameraController::setTriggerSource(const QString &value, QString *errorMessage)
{
    return impl_->setEnumFeature("TriggerSource", QStringLiteral("触发源"), value, errorMessage);
}

bool CameraController::setTriggerActivation(const QString &value, QString *errorMessage)
{
    return impl_->setEnumFeature("TriggerActivation", QStringLiteral("触发极性"), value, errorMessage);
}

bool CameraController::setSaveDirectory(const QString &directory, QString *errorMessage)
{
    return impl_->setSaveDirectory(directory, errorMessage);
}

QString CameraController::saveDirectory() const
{
    return impl_->saveDirectory();
}

void CameraController::setSaveEnabled(bool enabled)
{
    impl_->setSaveEnabled(enabled);
}

bool CameraController::saveEnabled() const
{
    return impl_->saving.load();
}

quint64 CameraController::saveGeneration() const
{
    return impl_->currentSaveGeneration.load();
}
