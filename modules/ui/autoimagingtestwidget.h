#ifndef AUTOIMAGINGTESTWIDGET_H
#define AUTOIMAGINGTESTWIDGET_H

#include <QGroupBox>
#include <QPointer>

class AutoImagingTestWorker;
class CameraController;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QPlainTextEdit;
class QProgressBar;
class QPushButton;
class QThread;

class AutoImagingTestWidget : public QGroupBox
{
    Q_OBJECT

public:
    explicit AutoImagingTestWidget(
        CameraController *cameraController,
        QWidget *parent = nullptr);
    ~AutoImagingTestWidget() override;

    bool isRunning() const;
    void stopTestAndWait();

signals:
    void runningChanged(bool running);

private:
    void scanLenses();
    void startTest();
    void requestStop();
    bool prepareContinuousCapture(QString *errorMessage);
    void appendLog(const QString &message);
    void updateUiState();
    void finishThread(QThread *thread);

    CameraController *cameraController_ = nullptr;
    QComboBox *lensDeviceCombo_ = nullptr;
    QDoubleSpinBox *minimumExposureSpin_ = nullptr;
    QDoubleSpinBox *maximumExposureSpin_ = nullptr;
    QPushButton *scanLensButton_ = nullptr;
    QPushButton *startButton_ = nullptr;
    QPushButton *stopButton_ = nullptr;
    QProgressBar *progressBar_ = nullptr;
    QLabel *statusLabel_ = nullptr;
    QPlainTextEdit *logEdit_ = nullptr;

    QPointer<AutoImagingTestWorker> worker_;
    QThread *workerThread_ = nullptr;
    bool running_ = false;
};

#endif // AUTOIMAGINGTESTWIDGET_H
