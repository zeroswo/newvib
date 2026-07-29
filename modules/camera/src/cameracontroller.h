#ifndef CAMERACONTROLLER_H
#define CAMERACONTROLLER_H

#include <QImage>
#include <QObject>
#include <QSize>
#include <QString>
#include <QStringList>
#include <QVector>

#include <memory>

struct CameraDeviceInfo
{
    QString displayName;
    QString modelName;
    QString serialNumber;
    QString ipAddress;
};

struct CameraNumericParameter
{
    bool available = false;
    bool writable = false;
    double minimum = 0.0;
    double maximum = 0.0;
    double value = 0.0;
};

struct CameraEnumParameter
{
    bool available = false;
    bool writable = false;
    QString currentValue;
    QStringList values;
};

struct CameraParameterSnapshot
{
    CameraNumericParameter exposure;
    CameraNumericParameter gain;
    CameraNumericParameter frameRate;
    CameraEnumParameter frameRateMode;
    CameraEnumParameter triggerMode;
    CameraEnumParameter triggerSource;
    CameraEnumParameter triggerActivation;
    QSize frameSize;
    bool color = false;
    bool softwareTriggerImplemented = false;
};

class CameraController : public QObject
{
    Q_OBJECT

public:
    explicit CameraController(QObject *parent = nullptr);
    ~CameraController() override;

    CameraController(const CameraController &) = delete;
    CameraController &operator=(const CameraController &) = delete;

    QVector<CameraDeviceInfo> scanDevices(int timeoutMs, QString *errorMessage = nullptr);
    bool openDevice(const QString &serialNumber, QString *errorMessage = nullptr);
    void closeDevice();

    bool startCapture(QString *errorMessage = nullptr);
    void stopCapture();
    bool softwareTrigger(QString *errorMessage = nullptr);

    // 为自动对焦等后台任务执行一次“软触发 -> 等待新内存帧”。
    // 返回值是脱离 SDK 缓冲区的深拷贝，测量帧不会进入存图队列。
    // 这是阻塞接口，只能从非 GUI 工作线程调用；相机必须已经处于
    // TriggerMode=On、TriggerSource=Software 的采集状态。
    bool captureSoftwareFrame(QImage *image,
                              int timeoutMs,
                              QString *errorMessage = nullptr);

    bool isOpen() const;
    bool isCapturing() const;
    QString serialNumber() const;

    CameraParameterSnapshot readParameters(QString *errorMessage = nullptr) const;
    bool setExposure(double value, QString *errorMessage = nullptr);
    bool setGain(double value, QString *errorMessage = nullptr);
    bool setFrameRate(double value, QString *errorMessage = nullptr);
    bool setFrameRateMode(const QString &value, QString *errorMessage = nullptr);
    bool setTriggerMode(const QString &value, QString *errorMessage = nullptr);
    bool setTriggerSource(const QString &value, QString *errorMessage = nullptr);
    bool setTriggerActivation(const QString &value, QString *errorMessage = nullptr);

    bool setSaveDirectory(const QString &directory, QString *errorMessage = nullptr);
    QString saveDirectory() const;
    void setSaveEnabled(bool enabled);
    bool saveEnabled() const;
    quint64 saveGeneration() const;

signals:
    void frameReady(const QImage &image, quint64 frameId, quint64 timestamp);
    void deviceStateChanged(bool open);
    void captureStateChanged(bool capturing);
    void statusChanged(const QString &message);
    void errorOccurred(const QString &message);
    void saveStatisticsChanged(quint64 generation,
                               quint64 savedCount,
                               quint64 droppedCount,
                               const QString &lastFilePath);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

#endif // CAMERACONTROLLER_H
