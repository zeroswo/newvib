#ifndef IMAGINGOPTIMIZATIONWIDGET_H
#define IMAGINGOPTIMIZATIONWIDGET_H
#include <QWidget>
#include <memory>
#include <QJsonObject>
#include <QRect>
#include <QVector>
#include "autoimaging.h"
#include <array>
class ImagingOptimizationWorker;
class OptimizationFrameBuffer;
class CameraController;
class AlgorithmParameterPanel;
class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QPlainTextEdit;
class QProgressBar;
class QPushButton;
class QThread;
class QSpinBox;
class QTableWidget;
class QStackedWidget;
class QVBoxLayout;
class ImagingOptimizationWidget : public QWidget {
    Q_OBJECT
public:
    explicit ImagingOptimizationWidget(CameraController* left, CameraController* right, QWidget* parent = nullptr);
    ~ImagingOptimizationWidget() override;
    bool isRunning() const { return running_; }
    void stopTestAndWait();
    void startOptimization();
    void stopOptimization();
    void setCameraControls(QWidget* controls);
signals:
    void runningChanged(bool running);
    void availabilityChanged(bool canStart);
    void resultReady(int zoom, int focus, int iris, double exposure);
    void summaryReady(const QString& summary);
    void roiChanged(const QRect& left, const QRect& right, int afIndex);
private:
    friend struct ImagingOptimizationTestAccess;
    void scanLenses();
    bool collectParameters(autoimaging::OptimizationParameters* parameters);
    void restoreCapture();
    void loadProfile();
    void saveProfile();
    bool applyProfile(const QJsonObject& object, QString* error);
    QJsonObject profileObject() const;
    void startTest();
    void requestStop();
    bool prepareContinuousCapture(QString* error);
    void appendLog(const QString& message);
    void appendSample(const QJsonObject& sample);
    void finishSampling(const QString& runId, const QString& outcome, qint64 elapsedMs);
    void exportSamples();
    void updateUiState();
    void finishThread(QThread* thread);
    std::array<CameraController*, 2> cameras_{};
    std::array<QComboBox*, 2> lenses_{};
    std::array<QString, 2> originalTrigger_{};
    std::array<bool, 2> originalCapturing_{};
    std::array<bool, 2> capturePrepared_{};
    int activeSides_ = 1;
    QVBoxLayout* deviceLayout_ = nullptr;
    QStackedWidget* stages_ = nullptr;
    QComboBox* stageSelector_ = nullptr;
    QComboBox* afSearchMethod_ = nullptr;
    QWidget* profileControls_ = nullptr;
    QDoubleSpinBox *minimumExposureSpin_ = nullptr, *maximumExposureSpin_ = nullptr, *gammaSpin_ = nullptr, *roiRatioSpin_ = nullptr;
    QSpinBox *irisOpenSpin_ = nullptr, *irisClosedSpin_ = nullptr, *shortAnchorSpin_ = nullptr, *teleAnchorSpin_ = nullptr;
    QSpinBox *fineWindowSpin_ = nullptr, *freshFramesSpin_ = nullptr, *timeoutSpin_ = nullptr, *roiPaddingSpin_ = nullptr;
    QCheckBox* autoRoi_ = nullptr;
    QLineEdit* calibrationPath_ = nullptr;
    QLabel* roiStatus_ = nullptr;
    AlgorithmParameterPanel* algorithms_ = nullptr;
    QTableWidget* afTable_ = nullptr;
    QProgressBar* progressBar_ = nullptr;
    QLabel* statusLabel_ = nullptr;
    QPlainTextEdit* logEdit_ = nullptr;
    QTableWidget* sampleTable_ = nullptr;
    QPushButton* exportSamplesButton_ = nullptr;
    QLabel* sampleCountLabel_ = nullptr;
    QVector<QJsonObject> samples_;
    std::shared_ptr<OptimizationFrameBuffer> frameBuffer_;
    QThread* workerThread_ = nullptr;
    bool running_ = false;
};
#endif
