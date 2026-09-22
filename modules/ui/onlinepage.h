#ifndef ONLINEPAGE_H
#define ONLINEPAGE_H

#include <QImage>
#include <QWidget>

class OnlineWorkflow;
class RoiImageView;

class QComboBox;
class QCheckBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QResizeEvent;
class QSlider;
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
    void initializeLensAxes(bool leftLens);
    void applyLensParameter(bool leftLens, int axis);
    void updateCameraConnectionUi();
    void updateTriggerModeUi();
    void startCapture();
    void stopCapture();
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
    QPushButton *twoAOptimizationButton_ = nullptr;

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

    QDoubleSpinBox *leftExposureSpin_ = nullptr;
    QDoubleSpinBox *rightExposureSpin_ = nullptr;
    QComboBox *triggerModeCombo_ = nullptr;
    QSlider *leftZoomSlider_ = nullptr;
    QSlider *leftFocusSlider_ = nullptr;
    QSlider *leftIrisSlider_ = nullptr;
    QSlider *rightZoomSlider_ = nullptr;
    QSlider *rightFocusSlider_ = nullptr;
    QSlider *rightIrisSlider_ = nullptr;
    QCheckBox *leftZoomInitializeCheck_ = nullptr;
    QCheckBox *leftFocusInitializeCheck_ = nullptr;
    QCheckBox *leftIrisInitializeCheck_ = nullptr;
    QCheckBox *rightZoomInitializeCheck_ = nullptr;
    QCheckBox *rightFocusInitializeCheck_ = nullptr;
    QCheckBox *rightIrisInitializeCheck_ = nullptr;
    QPushButton *initializeLeftLensButton_ = nullptr;
    QPushButton *initializeRightLensButton_ = nullptr;
    QLabel *leftLensInitializationLabel_ = nullptr;
    QLabel *rightLensInitializationLabel_ = nullptr;
    QWidget *externalTriggerPanel_ = nullptr;
    QComboBox *leftTriggerSourceCombo_ = nullptr;
    QComboBox *rightTriggerSourceCombo_ = nullptr;
    QComboBox *leftTriggerActivationCombo_ = nullptr;
    QComboBox *rightTriggerActivationCombo_ = nullptr;
    QComboBox *leftCaptureChannelCombo_ = nullptr;
    QComboBox *rightCaptureChannelCombo_ = nullptr;
    bool leftCameraParametersReady_ = false;
    bool rightCameraParametersReady_ = false;
    bool leftLensParametersReady_ = false;
    bool rightLensParametersReady_ = false;
    bool leftZoomAvailable_ = false;
    bool leftFocusAvailable_ = false;
    bool leftIrisAvailable_ = false;
    bool rightZoomAvailable_ = false;
    bool rightFocusAvailable_ = false;
    bool rightIrisAvailable_ = false;
    bool leftZoomInitialized_ = false;
    bool leftFocusInitialized_ = false;
    bool leftIrisInitialized_ = false;
    bool rightZoomInitialized_ = false;
    bool rightFocusInitialized_ = false;
    bool rightIrisInitialized_ = false;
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
