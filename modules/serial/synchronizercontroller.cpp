#include "synchronizercontroller.h"

#include <QLocale>
#include <QSerialPortInfo>
#include <QTimer>
#include <QtGlobal>

#include <cmath>

namespace {

constexpr int kResponseTimeoutMs = 800;

} // namespace

SynchronizerController::SynchronizerController(QObject *parent)
    : QObject(parent)
    , serialPort_(new QSerialPort(this))
    , responseTimer_(new QTimer(this))
{
    responseTimer_->setSingleShot(true);
    responseTimer_->setInterval(kResponseTimeoutMs);

    connect(serialPort_, &QSerialPort::readyRead,
            this, &SynchronizerController::readPendingData);
    connect(serialPort_, &QSerialPort::errorOccurred,
            this, &SynchronizerController::handleSerialError);
    connect(responseTimer_, &QTimer::timeout,
            this, &SynchronizerController::handleResponseTimeout);
}

SynchronizerController::~SynchronizerController()
{
    close();
}

QStringList SynchronizerController::availablePortNames()
{
    QStringList names;
    const auto ports = QSerialPortInfo::availablePorts();
    for (const QSerialPortInfo &port : ports) {
        names.append(port.portName());
    }
    names.sort(Qt::CaseInsensitive);
    return names;
}

bool SynchronizerController::open(const QString &portName)
{
    if (portName.trimmed().isEmpty()) {
        emit errorOccurred(QStringLiteral("同步器串口名称为空。"));
        return false;
    }

    if (serialPort_->isOpen()) {
        close();
    }

    receiveBuffer_.clear();
    clearCommandQueue();
    serialPort_->setPortName(portName);
    serialPort_->setBaudRate(QSerialPort::Baud115200);
    serialPort_->setDataBits(QSerialPort::Data8);
    serialPort_->setParity(QSerialPort::NoParity);
    serialPort_->setStopBits(QSerialPort::OneStop);
    serialPort_->setFlowControl(QSerialPort::NoFlowControl);

    if (!serialPort_->open(QIODevice::ReadWrite)) {
        emit errorOccurred(QStringLiteral("同步器串口打开失败：%1").arg(serialPort_->errorString()));
        return false;
    }

    emit connectionChanged(true);
    return true;
}

void SynchronizerController::close()
{
    if (!serialPort_->isOpen()) {
        return;
    }

    serialPort_->close();
    receiveBuffer_.clear();
    clearCommandQueue();
    emit connectionChanged(false);
}

bool SynchronizerController::isOpen() const
{
    return serialPort_->isOpen();
}

QString SynchronizerController::portName() const
{
    return serialPort_->portName();
}

bool SynchronizerController::setOutput(Channel channel, bool enabled)
{
    return writeCommand(commandPrefix(channel) + QStringLiteral("N")
                        + (enabled ? QStringLiteral("1") : QStringLiteral("0")));
}

bool SynchronizerController::setWaveform(Channel channel, int waveformIndex)
{
    const int limitedIndex = qBound(0, waveformIndex, 99);
    // 说明书示例为 WMW1/WFW1，不对一位波形编号补前导零。
    const QString value = QString::number(limitedIndex);
    return writeCommand(commandPrefix(channel) + QStringLiteral("W") + value);
}

bool SynchronizerController::setFrequency(Channel channel, double frequencyHz)
{
    if (!std::isfinite(frequencyHz) || frequencyHz <= 0.0) {
        emit errorOccurred(QStringLiteral("同步器频率必须大于 0 Hz。"));
        return false;
    }

    // 协议使用小数点作为十进制分隔符，不能随 Windows 区域设置变化。
    const QString value = QLocale::c().toString(frequencyHz, 'f', 6);
    return writeCommand(commandPrefix(channel) + QStringLiteral("F") + value);
}

bool SynchronizerController::setAmplitude(Channel channel, double amplitudeVpp)
{
    if (!std::isfinite(amplitudeVpp) || amplitudeVpp < 0.0) {
        emit errorOccurred(QStringLiteral("同步器幅值不能小于 0 Vpp。"));
        return false;
    }

    const QString value = QLocale::c().toString(amplitudeVpp, 'f', 3);
    return writeCommand(commandPrefix(channel) + QStringLiteral("A") + value);
}

bool SynchronizerController::setDutyCycle(Channel channel, double dutyPercent)
{
    if (!std::isfinite(dutyPercent) || dutyPercent <= 0.0 || dutyPercent >= 100.0) {
        emit errorOccurred(QStringLiteral("同步器占空比必须在 0~100% 之间。"));
        return false;
    }

    const QString value = QLocale::c().toString(dutyPercent, 'f', 1);
    return writeCommand(commandPrefix(channel) + QStringLiteral("D") + value);
}

QString SynchronizerController::commandPrefix(Channel channel) const
{
    return channel == Channel::Channel1 ? QStringLiteral("WM") : QStringLiteral("WF");
}

bool SynchronizerController::writeCommand(const QString &command)
{
    if (!serialPort_->isOpen()) {
        emit errorOccurred(QStringLiteral("同步器串口尚未连接。"));
        return false;
    }

    const bool wasIdle = !waitingForResponse_ && pendingCommands_.isEmpty();
    pendingCommands_.enqueue(command);
    return wasIdle ? sendNextCommand() : true;
}

bool SynchronizerController::sendNextCommand()
{
    if (!serialPort_->isOpen() || waitingForResponse_ || pendingCommands_.isEmpty()) {
        return serialPort_->isOpen();
    }

    currentCommand_ = pendingCommands_.dequeue();
    QByteArray bytes = currentCommand_.toLatin1();
    bytes.append('\n');
    if (serialPort_->write(bytes) != bytes.size()) {
        emit errorOccurred(QStringLiteral("同步器指令发送失败：%1").arg(serialPort_->errorString()));
        clearCommandQueue();
        return false;
    }

    waitingForResponse_ = true;
    responseTimer_->start();
    emit commandSent(currentCommand_);
    return true;
}

void SynchronizerController::clearCommandQueue()
{
    responseTimer_->stop();
    pendingCommands_.clear();
    currentCommand_.clear();
    waitingForResponse_ = false;
}

void SynchronizerController::readPendingData()
{
    receiveBuffer_.append(serialPort_->readAll());

    int lineEnd = receiveBuffer_.indexOf('\n');
    while (lineEnd >= 0) {
        QByteArray line = receiveBuffer_.left(lineEnd);
        receiveBuffer_.remove(0, lineEnd + 1);
        if (line.endsWith('\r')) {
            line.chop(1);
        }
        emit responseReceived(QString::fromLatin1(line));

        // 说明书规定每条设置指令执行后回复一个换行符。
        // 收到本条 ACK 后再发送下一条，保证应用多项参数时严格顺序执行。
        if (waitingForResponse_) {
            responseTimer_->stop();
            waitingForResponse_ = false;
            currentCommand_.clear();
            if (pendingCommands_.isEmpty()) {
                emit commandQueueFinished();
            } else {
                sendNextCommand();
            }
        }
        lineEnd = receiveBuffer_.indexOf('\n');
    }
}

void SynchronizerController::handleResponseTimeout()
{
    const QString timedOutCommand = currentCommand_;
    clearCommandQueue();
    emit errorOccurred(QStringLiteral("同步器等待应答超时，已取消后续指令：%1").arg(timedOutCommand));
}

void SynchronizerController::handleSerialError(QSerialPort::SerialPortError error)
{
    if (error == QSerialPort::NoError || !serialPort_->isOpen()) {
        return;
    }

    emit errorOccurred(QStringLiteral("同步器串口错误：%1").arg(serialPort_->errorString()));

    if (error == QSerialPort::ResourceError
        || error == QSerialPort::DeviceNotFoundError
        || error == QSerialPort::PermissionError) {
        serialPort_->close();
        receiveBuffer_.clear();
        clearCommandQueue();
        emit connectionChanged(false);
    }
}
