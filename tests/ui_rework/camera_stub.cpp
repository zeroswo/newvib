// UI regression checks must not enumerate or operate real cameras.
#include "cameracontroller.h"
struct CameraController::Impl { QString directory; };
CameraController::CameraController(QObject* parent) : QObject(parent), impl_(new Impl) {}
CameraController::~CameraController() = default;
QVector<CameraDeviceInfo> CameraController::scanDevices(int, QString*) { return {}; }
bool CameraController::openDevice(const QString&, QString* error) { if (error) *error = "UI smoke test: no camera backend"; return false; }
void CameraController::closeDevice() {}
bool CameraController::startCapture(QString*) { return false; }
void CameraController::stopCapture() {}
bool CameraController::softwareTrigger(QString*) { return false; }
bool CameraController::isOpen() const { return false; }
bool CameraController::isCapturing() const { return false; }
QString CameraController::serialNumber() const { return {}; }
CameraParameterSnapshot CameraController::readParameters(QString*) const { return {}; }
bool CameraController::setExposure(double, QString*) { return false; }
bool CameraController::setGain(double, QString*) { return false; }
bool CameraController::setFrameRate(double, QString*) { return false; }
bool CameraController::setFrameRateMode(const QString&, QString*) { return false; }
bool CameraController::setTriggerMode(const QString&, QString*) { return false; }
bool CameraController::setTriggerSource(const QString&, QString*) { return false; }
bool CameraController::setTriggerActivation(const QString&, QString*) { return false; }
bool CameraController::setSaveDirectory(const QString& directory, QString*) { impl_->directory = directory; return true; }
QString CameraController::saveDirectory() const { return impl_->directory; }
void CameraController::setSaveEnabled(bool) {}
bool CameraController::saveEnabled() const { return false; }
quint64 CameraController::saveGeneration() const { return 0; }
