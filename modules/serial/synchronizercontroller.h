#ifndef SYNCHRONIZERCONTROLLER_H
#define SYNCHRONIZERCONTROLLER_H

#include <QByteArray>
#include <QObject>
#include <QQueue>
#include <QSerialPort>
#include <QStringList>

class QTimer;

// 同步器 ASCII 串口协议封装。
// 通道 1 使用 WM 前缀，通道 2 使用 WF 前缀，命令统一以换行符结束。
class SynchronizerController : public QObject
{
    Q_OBJECT

public:
    enum class Channel {
        Channel1 = 1,
        Channel2 = 2
    };
    Q_ENUM(Channel)

    explicit SynchronizerController(QObject *parent = nullptr);
    ~SynchronizerController() override;

    static QStringList availablePortNames();

    bool open(const QString &portName);
    void close();
    bool isOpen() const;
    QString portName() const;

    bool setOutput(Channel channel, bool enabled);
    bool setWaveform(Channel channel, int waveformIndex);
    bool setFrequency(Channel channel, double frequencyHz);
    bool setAmplitude(Channel channel, double amplitudeVpp);
    bool setDutyCycle(Channel channel, double dutyPercent);

signals:
    void connectionChanged(bool connected);
    void errorOccurred(const QString &message);
    void commandSent(const QString &command);
    void responseReceived(const QString &response);
    void commandQueueFinished();

private:
    QString commandPrefix(Channel channel) const;
    bool writeCommand(const QString &command);
    bool sendNextCommand();
    void clearCommandQueue();
    void readPendingData();
    void handleResponseTimeout();
    void handleSerialError(QSerialPort::SerialPortError error);

    QSerialPort *serialPort_ = nullptr;
    QTimer *responseTimer_ = nullptr;
    QByteArray receiveBuffer_;
    QQueue<QString> pendingCommands_;
    QString currentCommand_;
    bool waitingForResponse_ = false;
};

#endif // SYNCHRONIZERCONTROLLER_H
