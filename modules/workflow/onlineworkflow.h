#ifndef ONLINEWORKFLOW_H
#define ONLINEWORKFLOW_H

#include <QImage>
#include <QObject>
#include <QString>
#include <QStringList>
#include <QVector>

class CameraController;
class GimbalController;
class LensController;
class SynchronizerController;

struct OnlineCameraDeviceInfo
{
    QString displayName;
    QString modelName;
    QString serialNumber;
    QString ipAddress;
};

struct OnlineNumericParameter
{
    bool available = false;
    bool writable = false;
    double minimum = 0.0;
    double maximum = 0.0;
    double value = 0.0;
};

struct OnlineEnumParameter
{
    bool available = false;
    bool writable = false;
    QString currentValue;
    QStringList values;
};

struct OnlineCameraParameterSnapshot
{
    bool valid = false;
    OnlineNumericParameter exposure;
    OnlineEnumParameter triggerMode;
    OnlineEnumParameter triggerSource;
    OnlineEnumParameter triggerActivation;
    bool softwareTriggerImplemented = false;
};

struct OnlineLensDeviceInfo
{
    quint32 index = 0;
    QString serialNumber;
};

struct OnlineLensAxisParameters
{
    bool available = false;
    bool initialized = false;
    quint16 minimum = 0;
    quint16 maximum = 0;
    quint16 current = 0;
};

struct OnlineLensParameterSnapshot
{
    bool valid = false;
    OnlineLensAxisParameters zoom;
    OnlineLensAxisParameters focus;
    OnlineLensAxisParameters iris;
};

// 在线测量的设备流程层。
// 页面只负责收集用户输入和显示结果；设备占用检查、参数校验、回滚和生命周期由这里统一管理。
class OnlineWorkflow : public QObject
{
    Q_OBJECT

public:
    enum class CameraSide {
        Left,
        Right
    };
    Q_ENUM(CameraSide)

    enum class TriggerMode {
        Software,
        External
    };
    Q_ENUM(TriggerMode)

    enum class LensAxis {
        Zoom,
        Focus,
        Iris
    };
    Q_ENUM(LensAxis)

    enum class GimbalDirection {
        Up,
        Down,
        Left,
        Right,
        UpLeft,
        UpRight,
        DownLeft,
        DownRight
    };
    Q_ENUM(GimbalDirection)

    struct CaptureSettings
    {
        double leftExposure = 1000.0;
        double rightExposure = 1000.0;
        TriggerMode triggerMode = TriggerMode::Software;
        QString leftTriggerSource;
        QString rightTriggerSource;
        QString leftTriggerActivation;
        QString rightTriggerActivation;
        // 0 表示同步器输出不由程序控制；1/2 分别表示同步器 CH1/CH2。
        int leftSynchronizerChannel = 0;
        int rightSynchronizerChannel = 0;
    };

    struct LensSettings
    {
        quint16 zoom = 0;
        quint16 focus = 0;
        quint16 iris = 0;
    };

    explicit OnlineWorkflow(QObject *parent = nullptr);
    ~OnlineWorkflow() override;

    QVector<OnlineCameraDeviceInfo> scanCameras(int timeoutMs = 1000);
    bool openCamera(CameraSide side, const QString &serialNumber);
    void closeCamera(CameraSide side);
    void closeAllCameras();
    bool isCameraOpen(CameraSide side) const;
    bool isCameraCapturing(CameraSide side) const;
    QString cameraSerialNumber(CameraSide side) const;
    OnlineCameraParameterSnapshot cameraParameters(CameraSide side);
    bool setCameraSaveDirectory(CameraSide side, const QString &directory);
    QString cameraSaveDirectory(CameraSide side) const;

    QVector<OnlineLensDeviceInfo> scanLenses();
    bool openLens(CameraSide side, quint32 deviceIndex, const QString &serialNumber);
    void closeLens(CameraSide side);
    void closeAllLenses();
    bool isLensOpen(CameraSide side) const;
    quint32 lensDeviceIndex(CameraSide side) const;
    QString lensSerialNumber(CameraSide side) const;
    OnlineLensParameterSnapshot lensParameters(CameraSide side) const;
    bool initializeLensAxes(CameraSide side, bool zoom, bool focus, bool iris);
    bool setLensAxis(CameraSide side, LensAxis axis, quint16 value);
    bool setLensSettings(CameraSide side, const LensSettings &settings);

    bool startCapture(const CaptureSettings &captureSettings,
                      const LensSettings &leftLensSettings,
                      const LensSettings &rightLensSettings);
    void stopCapture();
    bool isCaptureActive() const;
    TriggerMode activeTriggerMode() const;

    QStringList availableSerialPorts() const;

    bool connectGimbal(const QString &portName);
    void disconnectGimbal();
    bool isGimbalConnected() const;
    QString gimbalPortName() const;

    bool connectSynchronizer(const QString &portName);
    void disconnectSynchronizer();
    bool isSynchronizerConnected() const;
    QString synchronizerPortName() const;

    bool moveGimbal(GimbalDirection direction, int speed);
    bool stopGimbal();
    bool setGimbalPosition(double panDegrees, double tiltDegrees);
    bool queryGimbalPosition();

    bool configureSynchronizer(int channel,
                               int waveformIndex,
                               double frequencyHz,
                               double amplitudeVpp,
                               double dutyPercent);
    bool setSynchronizerOutput(int channel, bool enabled);

    void disconnectAll();

signals:
    void cameraDeviceStateChanged(OnlineWorkflow::CameraSide side, bool open);
    void cameraCaptureStateChanged(OnlineWorkflow::CameraSide side, bool capturing);
    void cameraFrameReady(OnlineWorkflow::CameraSide side,
                          const QImage &image,
                          quint64 frameId,
                          quint64 timestamp);
    void cameraSaveStatisticsChanged(OnlineWorkflow::CameraSide side,
                                     quint64 generation,
                                     quint64 savedCount,
                                     quint64 droppedCount,
                                     const QString &lastFilePath);
    void lensDeviceStateChanged(OnlineWorkflow::CameraSide side, bool open);
    void lensParametersChanged(OnlineWorkflow::CameraSide side,
                               const OnlineLensParameterSnapshot &parameters);
    void captureActiveChanged(bool active);
    void gimbalConnectionChanged(bool connected);
    void synchronizerConnectionChanged(bool connected);
    void gimbalPanAngleReceived(double degrees);
    void gimbalTiltAngleReceived(double degrees);
    void statusChanged(const QString &message);
    void errorOccurred(const QString &message);
    void serialLog(const QString &message);

private:
    CameraController *cameraController(CameraSide side) const;
    CameraController *otherCameraController(CameraSide side) const;
    LensController *lensController(CameraSide side) const;
    LensController *otherLensController(CameraSide side) const;
    QString cameraName(CameraSide side) const;
    void connectCameraSignals(CameraController *controller, CameraSide side);
    void connectLensSignals(LensController *controller, CameraSide side);
    bool validateLensSettings(CameraSide side,
                              const LensSettings &settings,
                              QString *errorMessage) const;
    bool applyLensSettings(CameraSide side, const LensSettings &settings);
    bool validateCameraSettings(const CaptureSettings &settings,
                                const OnlineCameraParameterSnapshot &left,
                                const OnlineCameraParameterSnapshot &right,
                                QString *errorMessage) const;
    bool configureCameras(const CaptureSettings &settings);
    bool triggerSoftwarePair();
    bool queueExternalOutputs(bool enabled);
    void reportCameraError(CameraSide side, const QString &message);
    void reportLensError(CameraSide side, const QString &message);
    void reportError(const QString &message);

    CameraController *leftCameraController_ = nullptr;
    CameraController *rightCameraController_ = nullptr;
    LensController *leftLensController_ = nullptr;
    LensController *rightLensController_ = nullptr;
    GimbalController *gimbalController_ = nullptr;
    SynchronizerController *synchronizerController_ = nullptr;
    bool captureActive_ = false;
    bool activeLeftCamera_ = false;
    bool activeRightCamera_ = false;
    CaptureSettings activeCaptureSettings_;
};

#endif // ONLINEWORKFLOW_H
