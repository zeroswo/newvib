#ifndef DEVELOPERPAGE_H
#define DEVELOPERPAGE_H

#include <QElapsedTimer>
#include <QImage>
#include <QStringList>
#include <QWidget>

#include <memory>

class CameraController;
class AutoImagingTestWidget;
class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QHideEvent;
class QLabel;
class QLineEdit;
class QPushButton;
class QResizeEvent;
class RoiImageView;

class DeveloperPage : public QWidget
{
    Q_OBJECT

public:
    explicit DeveloperPage(QWidget *parent = nullptr);
    ~DeveloperPage() override;

protected:
    void hideEvent(QHideEvent *event) override;
    void resizeEvent(QResizeEvent *event) override;

private:
    void scanCameras();
    void openSelectedCamera();
    void closeCamera();
    bool loadCameraParameters();
    bool applyCameraParameters();
    void startCameraCapture();
    void stopCameraCapture();
    void sendSoftwareTrigger();
    void chooseCameraSaveDirectory();
    void setCameraSaving(bool enabled);
    void handleCameraFrame(const QImage &image, quint64 frameId, quint64 timestamp);
    void updateCameraUiState();
    void setCameraStatus(const QString &message, bool error = false);

    void chooseContourImage();
    void runContourDetection();
    void chooseMarkerSourceImage();
    void chooseMarkerTargetImage();
    void chooseMarkerCalibrationFile();
    void runMarkerMatching();
    void chooseTemplateImageA();
    void chooseTemplateImageB();
    void handleTemplateRoiSelected(const QRect &roi);
    void runTemplateMatch();
    void setPreviewImage(QLabel *label, const QString &path);
    void setPreviewPixmap(QLabel *label, const QPixmap &pixmap);
    QString latestDebugImage(const QString &relativeDir, const QStringList &nameFilters) const;
    void ensureFindCircleDebugDirs() const;
    QString imageFileFilter() const;

    std::unique_ptr<CameraController> cameraController_;
    AutoImagingTestWidget *autoImagingTestWidget_ = nullptr;
    QComboBox *cameraDeviceCombo_ = nullptr;
    QPushButton *scanCameraButton_ = nullptr;
    QPushButton *openCameraButton_ = nullptr;
    QPushButton *closeCameraButton_ = nullptr;
    QDoubleSpinBox *cameraExposureSpin_ = nullptr;
    QDoubleSpinBox *cameraGainSpin_ = nullptr;
    QDoubleSpinBox *cameraFrameRateSpin_ = nullptr;
    QComboBox *cameraFrameRateModeCombo_ = nullptr;
    QComboBox *cameraTriggerModeCombo_ = nullptr;
    QComboBox *cameraTriggerSourceCombo_ = nullptr;
    QComboBox *cameraTriggerActivationCombo_ = nullptr;
    QPushButton *applyCameraParametersButton_ = nullptr;
    QCheckBox *cameraSaveCheck_ = nullptr;
    QLineEdit *cameraSavePathEdit_ = nullptr;
    QPushButton *chooseCameraSavePathButton_ = nullptr;
    QPushButton *startCameraCaptureButton_ = nullptr;
    QPushButton *stopCameraCaptureButton_ = nullptr;
    QPushButton *softwareTriggerButton_ = nullptr;
    QLabel *cameraPreview_ = nullptr;
    QLabel *cameraFrameInfoLabel_ = nullptr;
    QLabel *cameraSaveInfoLabel_ = nullptr;
    QLabel *cameraStatusLabel_ = nullptr;
    QElapsedTimer cameraPreviewFpsTimer_;
    int cameraPreviewFrameCount_ = 0;
    double cameraPreviewFps_ = 0.0;
    QImage cameraLastFrame_;
    bool cameraSoftwareTriggerImplemented_ = false;
    quint64 cameraSaveGeneration_ = 0;

    // 单图轮廓流水线测试保留五个阶段预览，便于独立调试 findcircle。
    QLineEdit *contourImageEdit_ = nullptr;
    QLabel *edgePointsPreview_ = nullptr;
    QLabel *chainAfterCutPreview_ = nullptr;
    QLabel *finalChainPreview_ = nullptr;
    QLabel *arcClassificationPreview_ = nullptr;
    QLabel *fitEllipsePreview_ = nullptr;
    QLabel *contourStatusLabel_ = nullptr;

    // 双图匹配测试独立存在，不替代上面的单图轮廓测试。
    QLineEdit *markerSourceImageEdit_ = nullptr;
    QLineEdit *markerTargetImageEdit_ = nullptr;
    QLineEdit *markerCalibrationEdit_ = nullptr;
    QComboBox *markerMatchModeCombo_ = nullptr;
    QLabel *markerSourcePreview_ = nullptr;
    QLabel *markerTargetPreview_ = nullptr;
    QLabel *markerStatusLabel_ = nullptr;

    QLineEdit *templateImageAEdit_ = nullptr;
    QLineEdit *templateImageBEdit_ = nullptr;
    RoiImageView *templateImageAView_ = nullptr;
    QLabel *templateImageBPreview_ = nullptr;
    QLabel *templateStatusLabel_ = nullptr;
    QRect templateRoi_;
};

#endif // DEVELOPERPAGE_H
