#ifndef GIMBALCONTROLLER_H
#define GIMBALCONTROLLER_H

#include <QByteArray>
#include <QObject>
#include <QSerialPort>
#include <QStringList>

// 旧程序所用云台的 Pelco-D 串口控制封装。
// UI 或后续工作流只需要调用动作函数，不需要自行拼接 7 字节协议帧。
class GimbalController : public QObject
{
    Q_OBJECT

public:
    enum class Direction {
        Stop,
        Up,
        Down,
        Left,
        Right,
        UpLeft,
        UpRight,
        DownLeft,
        DownRight
    };
    Q_ENUM(Direction)

    explicit GimbalController(QObject *parent = nullptr);
    ~GimbalController() override;

    static QStringList availablePortNames();

    bool open(const QString &portName);
    void close();
    bool isOpen() const;
    QString portName() const;

    // speed 的协议范围为 0~63；界面默认限制为 1~63。
    bool move(Direction direction, int speed);
    bool stop();

    // 与旧程序保持一致：水平和俯仰均使用 0~360 度的协议角度。
    bool setPanAngle(double degrees);
    bool setTiltAngle(double degrees);
    bool setPosition(double panDegrees, double tiltDegrees);

    bool queryPanAngle();
    bool queryTiltAngle();
    bool queryPosition();

signals:
    void connectionChanged(bool connected);
    void errorOccurred(const QString &message);
    void frameSent(const QByteArray &frame);
    void panAngleReceived(double degrees);
    void tiltAngleReceived(double degrees);

private:
    bool writeFrame(quint8 command2, quint8 data1, quint8 data2);
    QByteArray buildFrame(quint8 command2, quint8 data1, quint8 data2) const;
    bool writeAngleFrame(quint8 command2, double degrees);
    void readPendingData();
    void handleSerialError(QSerialPort::SerialPortError error);

    QSerialPort *serialPort_ = nullptr;
    QByteArray receiveBuffer_;
};

#endif // GIMBALCONTROLLER_H
