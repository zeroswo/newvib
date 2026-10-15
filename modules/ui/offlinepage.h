#ifndef OFFLINEPAGE_H
#define OFFLINEPAGE_H

#include "offlineworkflow.h"

#include <QStringList>
#include <QWidget>

class AlgorithmParameterPanel;
class QLabel;
class QLineEdit;
class QListWidget;
class QPushButton;
class RoiImageView;
class QResizeEvent;
class QTableWidget;
class QTextEdit;

namespace QtCharts {
class QChartView;
}

class OfflinePage : public QWidget
{
    Q_OBJECT

public:
    explicit OfflinePage(QWidget *parent = nullptr);

protected:
    void resizeEvent(QResizeEvent *event) override;

private:
    void chooseDataDirectory();
    void chooseCalibrationFile();
    void scanImagePairs(const QString &rootPath);
    void showImagePair(int row);
    void toggleImageSide();
    void handleRoiSelected(const QRect &roi);
    void detectCurrentPair();
    void detectAllPairs();
    void reconstructDisplacement();
    void calculatePcaAmplitude();
    void exportCsv();
    void updateCurrentImagePreview();
    void updateActionState();
    void refreshResultTable();
    void refreshDisplacementCharts();
    void refreshVibrationReport();
    void appendLog(const QString &message);
    QStringList imageNameFilters() const;

    AlgorithmParameterPanel* parameters_ = nullptr;
    QLineEdit *dataDirectoryEdit_ = nullptr;
    QLineEdit *calibrationFileEdit_ = nullptr;
    QListWidget *imagePairList_ = nullptr;
    RoiImageView *currentImageView_ = nullptr;
    QLabel *imageSideLabel_ = nullptr;
    QPushButton *switchImageButton_ = nullptr;
    QPushButton *selectRoiButton_ = nullptr;
    QPushButton *detectSingleButton_ = nullptr;
    QPushButton *detectAllButton_ = nullptr;
    QPushButton *reconstructButton_ = nullptr;
    QPushButton *amplitudeButton_ = nullptr;
    QPushButton *exportButton_ = nullptr;
    QLabel *summaryLabel_ = nullptr;
    QTableWidget *resultTable_ = nullptr;
    QtCharts::QChartView *xDisplacementChartView_ = nullptr;
    QtCharts::QChartView *yDisplacementChartView_ = nullptr;
    QtCharts::QChartView *zDisplacementChartView_ = nullptr;
    QLabel *vibrationSummaryLabel_ = nullptr;
    QTableWidget *vibrationTable_ = nullptr;
    QTextEdit *logBox_ = nullptr;

    QStringList leftImagePaths_;
    QStringList rightImagePaths_;
    int currentPairRow_ = -1;
    bool showingLeftImage_ = true;
    OfflineWorkflow workflow_;
};

#endif // OFFLINEPAGE_H
