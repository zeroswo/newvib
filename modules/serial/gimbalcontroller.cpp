#include "gimbalcontroller.h"

#include <QSerialPortInfo>
#include <QTimer>
#include <QtGlobal>

#include <cmath>

namespace {

constexpr quint8 kPelcoSync = 0xFF;
constexpr quint8 kGimbalAddress = 0x01; // 项目只有一个云台，固定沿用旧程序地址 1。
constexpr quint8 kPanPositionCommand = 0x4B;
constexpr quint8 kTiltPositionCommand = 0x4D;
constexpr quint8 kQueryPanCommand = 0x51;
constexpr quint8 kQueryTiltCommand = 0x53;
constexpr quint8 kPanReplyCommand = 0x59;
constexpr quint8 kTiltReplyCommand = 0x5B;
constexpr int kFrameSize = 7;

quint16 angleToHundredths(double degrees)
{
    const double limitedDegrees = qBound(0.0, degrees, 360.0);
    return static_cast<quint16>(qRound(limitedDegrees * 100.0));
}

} // namespace

GimbalController::GimbalController(QObject *parent)
    : QObject(parent)
    , serialPort_(new QSerialPort(this))
{
    connect(serialPort_, &QSerialPort::readyRead,
            this, &GimbalController::readPendingData);
    connect(serialPort_, &QSerialPort::errorOccurred,
            this, &GimbalController::handleSerialError);
}

GimbalController::~GimbalController()
{
    close();
}

QStringList GimbalController::availablePortNames()
{
    QStringList names;
    const auto ports = QSerialPortInfo::availablePorts();
    for (const QSerialPortInfo &port : ports) {
        names.append(port.portName());
    }
    names.sort(Qt::CaseInsensitive);
    return names;
}

bool GimbalController::open(const QString &portName)
{
    if (portName.trimmed().isEmpty()) {
        emit errorOccurred(QStringLiteral("云台串口名称为空。"));
        return false;
    }

    if (serialPort_->isOpen()) {
        close();
    }

    receiveBuffer_.clear();
    serialPort_->setPortName(portName);
    serialPort_->setBaudRate(QSerialPort::Baud9600);
    serialPort_->setDataBits(QSerialPort::Data8);
    serialPort_->setParity(QSerialPort::NoParity);
    serialPort_->setStopBits(QSerialPort::OneStop);
    serialPort_->setFlowControl(QSerialPort::NoFlowControl);

    if (!serialPort_->open(QIODevice::ReadWrite)) {
        emit errorOccurred(QStringLiteral("云台串口打开失败：%1").arg(serialPort_->errorString()));
        return false;
    }

    emit connectionChanged(true);
    return true;
}

void GimbalController::close()
{
    if (!serialPort_->isOpen()) {
        return;
    }

    // 关闭前先发送停止帧，避免按住方向按钮时直接断开造成云台继续运动。
    stop();
    serialPort_->flush();
    serialPort_->waitForBytesWritten(100);
    serialPort_->close();
    receiveBuffer_.clear();
    emit connectionChanged(false);
}

bool GimbalController::isOpen() const
{
    return serialPort_->isOpen();
}

QString GimbalController::portName() const
{
    return serialPort_->portName();
}

bool GimbalController::move(Direction direction, int speed)
{
    if (direction == Direction::Stop) {
        return stop();
    }

    const quint8 protocolSpeed = static_cast<quint8>(qBound(0, speed, 63));
    quint8 command2 = 0x00;
    quint8 horizontalSpeed = 0x00;
    quint8 verticalSpeed = 0x00;

    // Pelco-D：右/左/上/下分别为 bit1/bit2/bit3/bit4，对角移动按位组合。
    switch (direction) {
    case Direction::Up:
        command2 = 0x08;
        verticalSpeed = protocolSpeed;
        break;
    case Direction::Down:
        command2 = 0x10;
        verticalSpeed = protocolSpeed;
        break;
    case Direction::Left:
        command2 = 0x04;
        horizontalSpeed = protocolSpeed;
        break;
    case Direction::Right:
        command2 = 0x02;
        horizontalSpeed = protocolSpeed;
        break;
    case Direction::UpLeft:
        command2 = 0x08 | 0x04;
        horizontalSpeed = protocolSpeed;
        verticalSpeed = protocolSpeed;
        break;
    case Direction::UpRight:
        command2 = 0x08 | 0x02;
        horizontalSpeed = protocolSpeed;
        verticalSpeed = protocolSpeed;
        break;
    case Direction::DownLeft:
        command2 = 0x10 | 0x04;
        horizontalSpeed = protocolSpeed;
        verticalSpeed = protocolSpeed;
        break;
    case Direction::DownRight:
        command2 = 0x10 | 0x02;
        horizontalSpeed = protocolSpeed;
        verticalSpeed = protocolSpeed;
        break;
    case Direction::Stop:
        return stop();
    }

    return writeFrame(command2, horizontalSpeed, verticalSpeed);
}

bool GimbalController::stop()
{
    return writeFrame(0x00, 0x00, 0x00);
}

bool GimbalController::setPanAngle(double degrees)
{
    return writeAngleFrame(kPanPositionCommand, degrees);
}

bool GimbalController::setTiltAngle(double degrees)
{
    return writeAngleFrame(kTiltPositionCommand, degrees);
}

bool GimbalController::setPosition(double panDegrees, double tiltDegrees)
{
    if (!setPanAngle(panDegrees)) {
        return false;
    }

    // 沿用旧程序的 50 ms 间隔，避免连续定位帧被部分设备丢弃。
    QTimer::singleShot(50, this, [this, tiltDegrees]() {
        setTiltAngle(tiltDegrees);
    });
    return true;
}

bool GimbalController::queryPanAngle()
{
    return writeFrame(kQueryPanCommand, 0x00, 0x00);
}

bool GimbalController::queryTiltAngle()
{
    return writeFrame(kQueryTiltCommand, 0x00, 0x00);
}

bool GimbalController::queryPosition()
{
    if (!queryPanAngle()) {
        return false;
    }

    QTimer::singleShot(50, this, [this]() {
        queryTiltAngle();
    });
    return true;
}

bool GimbalController::writeFrame(quint8 command2, quint8 data1, quint8 data2)
{
    if (!serialPort_->isOpen()) {
        emit errorOccurred(QStringLiteral("云台串口尚未连接。"));
        return false;
    }

    const QByteArray frame = buildFrame(command2, data1, data2);
    if (serialPort_->write(frame) != frame.size()) {
        emit errorOccurred(QStringLiteral("云台指令发送失败：%1").arg(serialPort_->errorString()));
        return false;
    }

    emit frameSent(frame);
    return true;
}

QByteArray GimbalController::buildFrame(quint8 command2, quint8 data1, quint8 data2) const
{
    const quint8 command1 = 0x00;
    const quint8 checksum = static_cast<quint8>(kGimbalAddress + command1 + command2 + data1 + data2);

    QByteArray frame;
    frame.reserve(kFrameSize);
    frame.append(static_cast<char>(kPelcoSync));
    frame.append(static_cast<char>(kGimbalAddress));
    frame.append(static_cast<char>(command1));
    frame.append(static_cast<char>(command2));
    frame.append(static_cast<char>(data1));
    frame.append(static_cast<char>(data2));
    frame.append(static_cast<char>(checksum));
    return frame;
}

bool GimbalController::writeAngleFrame(quint8 command2, double degrees)
{
    if (!std::isfinite(degrees)) {
        emit errorOccurred(QStringLiteral("云台角度不是有效数值。"));
        return false;
    }

    const quint16 value = angleToHundredths(degrees);
    const quint8 highByte = static_cast<quint8>((value >> 8) & 0xFF);
    const quint8 lowByte = static_cast<quint8>(value & 0xFF);
    return writeFrame(command2, highByte, lowByte);
}

void GimbalController::readPendingData()
{
    receiveBuffer_.append(serialPort_->readAll());

    while (true) {
        const int syncIndex = receiveBuffer_.indexOf(static_cast<char>(kPelcoSync));
        if (syncIndex < 0) {
            receiveBuffer_.clear();
            return;
        }
        if (syncIndex > 0) {
            receiveBuffer_.remove(0, syncIndex);
        }
        if (receiveBuffer_.size() < kFrameSize) {
            return;
        }

        const QByteArray frame = receiveBuffer_.left(kFrameSize);
        const quint8 frameAddress = static_cast<quint8>(frame.at(1));
        const quint8 command1 = static_cast<quint8>(frame.at(2));
        const quint8 command2 = static_cast<quint8>(frame.at(3));
        const quint8 data1 = static_cast<quint8>(frame.at(4));
        const quint8 data2 = static_cast<quint8>(frame.at(5));
        const quint8 checksum = static_cast<quint8>(frame.at(6));
        const quint8 expected = static_cast<quint8>(frameAddress + command1 + command2 + data1 + data2);

        if (checksum != expected) {
            // 校验失败时只移除帧头，继续寻找下一个 0xFF，避免错过后续完整帧。
            receiveBuffer_.remove(0, 1);
            continue;
        }

        receiveBuffer_.remove(0, kFrameSize);
        if (frameAddress != kGimbalAddress) {
            continue;
        }

        const quint16 rawAngle = static_cast<quint16>((data1 << 8) | data2);
        const double degrees = rawAngle / 100.0;
        if (command2 == kPanReplyCommand) {
            emit panAngleReceived(degrees);
        } else if (command2 == kTiltReplyCommand) {
            emit tiltAngleReceived(degrees);
        }
    }
}

void GimbalController::handleSerialError(QSerialPort::SerialPortError error)
{
    if (error == QSerialPort::NoError || !serialPort_->isOpen()) {
        return;
    }

    emit errorOccurred(QStringLiteral("云台串口错误：%1").arg(serialPort_->errorString()));

    if (error == QSerialPort::ResourceError
        || error == QSerialPort::DeviceNotFoundError
        || error == QSerialPort::PermissionError) {
        serialPort_->close();
        receiveBuffer_.clear();
        emit connectionChanged(false);
    }
}
