#ifndef LENSCONTROLLER_H
#define LENSCONTROLLER_H

#include <QObject>
#include <QString>
#include <QVector>

#include <memory>

struct LensDeviceInfo
{
    // index 是 CP2112 在本次扫描结果中的编号；打开设备时 SDK 需要这个编号。
    quint32 index = 0;
    QString serialNumber;
};

struct LensAxisParameters
{
    // available=false 表示当前镜头没有实现这个轴，页面不能让用户设置它。
    bool available = false;
    bool initialized = false;
    quint16 minimum = 0;
    quint16 maximum = 0;
    quint16 current = 0;
};

struct LensParameterSnapshot
{
    // “快照”表示读取某一时刻的全部镜头参数，调用者拿到的是一份安全副本。
    LensAxisParameters zoom;
    LensAxisParameters focus;
    LensAxisParameters iris;
};

// 每个实例持有独立 CP2112 句柄，供左右镜头同时连接。
// 旧 LEN 类和厂商 C 示例保留不变，新业务工作流只使用本控制器。
class LensController : public QObject
{
    Q_OBJECT

public:
    explicit LensController(QObject *parent = nullptr);
    ~LensController() override;

    LensController(const LensController &) = delete;
    LensController &operator=(const LensController &) = delete;

    // 扫描不会打开设备，只返回当前找到的 CP2112 列表。
    static QVector<LensDeviceInfo> scanDevices(QString *errorMessage = nullptr);

    // 每个 LensController 一次只打开一个设备；左右镜头应各创建一个实例。
    bool openDevice(quint32 deviceIndex,
                    const QString &serialNumber,
                    QString *errorMessage = nullptr);
    void closeDevice();
    bool isOpen() const;
    quint32 deviceIndex() const;
    QString serialNumber() const;

    LensParameterSnapshot parameters() const;
    bool initializeAxes(bool zoom,
                        bool focus,
                        bool iris,
                        QString *errorMessage = nullptr);
    bool setZoom(quint16 position, QString *errorMessage = nullptr);
    bool setFocus(quint16 position, QString *errorMessage = nullptr);
    bool setIris(quint16 position, QString *errorMessage = nullptr);

signals:
    void deviceStateChanged(bool open);
    void parametersChanged(const LensParameterSnapshot &parameters);
    void statusChanged(const QString &message);
    void errorOccurred(const QString &message);

private:
    // PIMPL 把厂商 SDK 的句柄和寄存器细节藏在 .cpp 中，业务代码不需要依赖厂商头文件。
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

#endif // LENSCONTROLLER_H
