#ifndef IMAGINGOPTIMIZATIONPAGE_H
#define IMAGINGOPTIMIZATIONPAGE_H
#include <QWidget>
#include <array>
class CameraController;
class ImagingOptimizationWidget;
class QComboBox;
class QPushButton;
class QLabel;
class RoiImageView;
class QHideEvent;
class QShowEvent;
class QResizeEvent;
class QSplitter;
class ImagingOptimizationPage : public QWidget {
    Q_OBJECT
public:
    explicit ImagingOptimizationPage(QWidget* parent = nullptr);
    ~ImagingOptimizationPage() override;
protected:
    void hideEvent(QHideEvent* event) override;
    void showEvent(QShowEvent* event) override;
    void resizeEvent(QResizeEvent* event) override;
private:
    void scanCameras();
    void toggleCamera(int side);
    void releaseDevices();
    std::array<CameraController*, 2> cameras_{};
    ImagingOptimizationWidget* optimization_ = nullptr;
    std::array<QComboBox*, 2> selectors_{};
    std::array<QPushButton*, 2> connects_{}, previews_{};
    std::array<RoiImageView*, 2> images_{};
    std::array<QLabel*, 2> frameLabels_{};
    QPushButton* scan_ = nullptr;
    QLabel *status_ = nullptr, *result_ = nullptr;
    QSplitter* previewSplitter_ = nullptr;
};
#endif
