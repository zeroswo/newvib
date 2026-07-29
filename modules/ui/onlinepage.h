#ifndef ONLINEPAGE_H
#define ONLINEPAGE_H

#include <QImage>
#include <QRect>
#include <QWidget>

class OnlineWorkflow;
class RoiImageView;

class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QProgressBar;
class QResizeEvent;
class QSpinBox;
class QStackedWidget;
class QTextEdit;

class OnlinePage : public QWidget
{
    Q_OBJECT

public:
    explicit OnlinePage(QWidget *parent = nullptr);

protected:
    void resizeEvent(QResizeEvent *event) override;

private:
    QWidget *createCameraLensPanel(QWidget *parent);
    QWidget *createSerialControlPanel(QWidget *parent);

    void scanCameras();
    void toggleCamera(bool leftCamera);
    void scanLenses();
    void toggleLens(bool leftLens);
    void chooseSaveDirectory(QLineEdit *pathEdit, const QString &cameraName, bool leftCamera);
    void refreshCameraParameterUi();
    void refreshLensParameterUi();
    void updateCameraConnectionUi();
    void updateTriggerModeUi();
    void startCapture();
    void stopCapture();
    void captureAutoFocusReference();
    void startAutoFocus();
    void cancelAutoFocus();
    void clearAutoFocusRoi(bool leftCamera);
    void handleAutoFocusRoiChanged(bool leftCamera, const QRect &roi);
    void invalidateAutoFocusResult(const QString &reason = QString());
    void updateAutoFocusUi();
    void handleCameraFrame(bool leftCamera,
                           const QImage &image,
                           quint64 frameId,
                           quint64 timestamp);
    void updatePreview(RoiImageView *view, const QImage &image, const QString &emptyText);
    void showPendingMessage(const QString &message);
    void switchControlPanel();
    void refreshSerialPorts();
    void updateGimbalConnectionUi(bool connected);
    void updateSynchronizerConnectionUi(bool connected);
    void appendSerialLog(const QString &message);

    OnlineWorkflow *workflow_ = nullptr;

    QStackedWidget *controlStack_ = nullptr;
    QLabel *modeLabel_ = nullptr;
    QPushButton *modeSwitchButton_ = nullptr;

    QComboBox *leftCameraCombo_ = nullptr;
    QComboBox *rightCameraCombo_ = nullptr;
    QComboBox *leftLensCombo_ = nullptr;
    QComboBox *rightLensCombo_ = nullptr;
    QPushButton *scanCamerasButton_ = nullptr;
    QPushButton *scanLensesButton_ = nullptr;
    QPushButton *openLeftCameraButton_ = nullptr;
    QPushButton *openRightCameraButton_ = nullptr;
    QPushButton *openLeftLensButton_ = nullptr;
    QPushButton *openRightLensButton_ = nullptr;

    QDoubleSpinBox *exposureSpin_ = nullptr;
    QComboBox *triggerModeCombo_ = nullptr;
    QSpinBox *zoomSpin_ = nullptr;
    QSpinBox *focusSpin_ = nullptr;
    QSpinBox *irisSpin_ = nullptr;
    QWidget *externalTriggerPanel_ = nullptr;
    QComboBox *leftTriggerSourceCombo_ = nullptr;
    QComboBox *rightTriggerSourceCombo_ = nullptr;
    QComboBox *leftTriggerActivationCombo_ = nullptr;
    QComboBox *rightTriggerActivationCombo_ = nullptr;
    QComboBox *leftCaptureChannelCombo_ = nullptr;
    QComboBox *rightCaptureChannelCombo_ = nullptr;
    bool cameraParameterRangesReady_ = false;
    bool lensParameterRangesReady_ = false;
    bool leftSoftwareTriggerReady_ = false;
    bool rightSoftwareTriggerReady_ = false;

    QPushButton *chooseLeftPathButton_ = nullptr;
    QPushButton *chooseRightPathButton_ = nullptr;
    QPushButton *startCaptureButton_ = nullptr;
    QPushButton *stopCaptureButton_ = nullptr;
    QLabel *flowHintLabel_ = nullptr;
    QLineEdit *leftSavePathEdit_ = nullptr;
    QLineEdit *rightSavePathEdit_ = nullptr;
    RoiImageView *leftPreviewView_ = nullptr;
    RoiImageView *rightPreviewView_ = nullptr;
    QImage leftLastFrame_;
    QImage rightLastFrame_;

    QPushButton *captureAutoFocusReferenceButton_ = nullptr;
    QPushButton *clearLeftRoiButton_ = nullptr;
    QPushButton *clearRightRoiButton_ = nullptr;
    QPushButton *startAutoFocusButton_ = nullptr;
    QPushButton *cancelAutoFocusButton_ = nullptr;
    QLabel *autoFocusStatusLabel_ = nullptr;
    QLabel *autoFocusResultLabel_ = nullptr;
    QProgressBar *autoFocusProgressBar_ = nullptr;
    bool autoFocusResultReady_ = false;

    QComboBox *gimbalPortCombo_ = nullptr;
    QComboBox *synchronizerPortCombo_ = nullptr;
    QSpinBox *gimbalSpeedSpin_ = nullptr;
    QPushButton *gimbalConnectButton_ = nullptr;
    QPushButton *synchronizerConnectButton_ = nullptr;
    QLabel *gimbalConnectionLabel_ = nullptr;
    QLabel *synchronizerConnectionLabel_ = nullptr;
    QDoubleSpinBox *panAngleSpin_ = nullptr;
    QDoubleSpinBox *tiltAngleSpin_ = nullptr;
    QLabel *currentPanLabel_ = nullptr;
    QLabel *currentTiltLabel_ = nullptr;

    QComboBox *synchronizerChannelCombo_ = nullptr;
    QComboBox *waveformCombo_ = nullptr;
    QDoubleSpinBox *frequencySpin_ = nullptr;
    QDoubleSpinBox *amplitudeSpin_ = nullptr;
    QDoubleSpinBox *dutyCycleSpin_ = nullptr;
    QTextEdit *serialLogEdit_ = nullptr;

    QLabel *statusLabel_ = nullptr;
};

#endif // ONLINEPAGE_H
