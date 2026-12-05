#include "offlinepage.h"
#include "algorithmparameterpanel.h"
#include <QSplitter>
#include "pagescrollarea.h"
#include <QTabWidget>

#include "roiimageview.h"

#include <QAbstractItemView>
#include <QCollator>
#include <QColor>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QFrame>
#include <QFutureWatcher>
#include <QGroupBox>
#include <QHash>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMap>
#include <QMessageBox>
#include <QPainter>
#include <QPixmap>
#include <QPushButton>
#include <QResizeEvent>
#include <QScrollArea>
#include <QSizePolicy>
#include <QTableWidget>
#include <QTableWidgetItem>
#include <QTextEdit>
#include <QVBoxLayout>

#include <QtCharts/QAbstractSeries>
#include <QtCharts/QChart>
#include <QtCharts/QChartView>
#include <QtCharts/QLegend>
#include <QtCharts/QLineSeries>
#include <QtCharts/QValueAxis>
#include <QtConcurrent/QtConcurrentRun>

#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <limits>
#include <optional>
#include <utility>

namespace {

struct OfflineJobResult
{
    WorkflowResult result;
    std::optional<OfflineWorkflow> workflow;
};

QColor markerColor(int markerOrder)
{
    // 同一个标志点在 X/Y/Z 三张图中始终使用同一种颜色。
    // 颜色超过调色板数量后循环，编号仍可从图例中区分。
    static const std::array<QColor, 10> colors = {
        QColor("#2563eb"),
        QColor("#dc2626"),
        QColor("#16a34a"),
        QColor("#9333ea"),
        QColor("#ea580c"),
        QColor("#0891b2"),
        QColor("#ca8a04"),
        QColor("#db2777"),
        QColor("#4f46e5"),
        QColor("#0f766e")
    };
    return colors[static_cast<std::size_t>(markerOrder) % colors.size()];
}

double displacementComponent(const DisplacementResult& result, int component)
{
    if (component == 0) {
        return result.x;
    }
    if (component == 1) {
        return result.y;
    }
    return result.z;
}

void replaceDisplacementChart(QtCharts::QChartView* chartView,
                              const QVector<DisplacementResult>& results,
                              int inputFrameCount,
                              int component,
                              const QString& title)
{
    if (!chartView) {
        return;
    }

    auto* chart = new QtCharts::QChart;
    chart->setTitle(title);
    chart->setAnimationOptions(QtCharts::QChart::NoAnimation);
    chart->legend()->setAlignment(Qt::AlignBottom);

    QMap<int, QVector<DisplacementResult>> resultsByMarker;
    int maximumFrameNumber = std::max(1, inputFrameCount);
    double minimumValue = std::numeric_limits<double>::max();
    double maximumValue = std::numeric_limits<double>::lowest();
    for (const DisplacementResult& result : results) {
        resultsByMarker[result.id].append(result);
        maximumFrameNumber = std::max(maximumFrameNumber, result.frameIndex + 1);
        const double value = displacementComponent(result, component);
        minimumValue = std::min(minimumValue, value);
        maximumValue = std::max(maximumValue, value);
    }

    int markerOrder = 0;
    for (auto iterator = resultsByMarker.cbegin();
         iterator != resultsByMarker.cend();
         ++iterator, ++markerOrder) {
        auto* series = new QtCharts::QLineSeries(chart);
        series->setName(QString("点 %1").arg(iterator.key()));
        series->setColor(markerColor(markerOrder));
        series->setPointsVisible(true);
        for (const DisplacementResult& result : iterator.value()) {
            series->append(result.frameIndex + 1,
                           displacementComponent(result, component));
        }
        chart->addSeries(series);
    }

    auto* frameAxis = new QtCharts::QValueAxis(chart);
    frameAxis->setTitleText("帧序号");
    frameAxis->setLabelFormat("%.0f");
    frameAxis->setRange(1.0, std::max(2, maximumFrameNumber));
    frameAxis->setTickCount(std::min(10, std::max(2, maximumFrameNumber)) + 1);
    chart->addAxis(frameAxis, Qt::AlignBottom);

    auto* displacementAxis = new QtCharts::QValueAxis(chart);
    displacementAxis->setTitleText("位移 (mm)");
    if (results.isEmpty()) {
        displacementAxis->setRange(-1.0, 1.0);
        chart->legend()->setVisible(false);
    } else {
        double span = maximumValue - minimumValue;
        if (span < 1e-9) {
            span = std::max(0.1, std::abs(maximumValue) * 0.2);
        }
        const double margin = span * 0.1;
        displacementAxis->setRange(minimumValue - margin, maximumValue + margin);
    }
    chart->addAxis(displacementAxis, Qt::AlignLeft);

    for (QtCharts::QAbstractSeries* series : chart->series()) {
        series->attachAxis(frameAxis);
        series->attachAxis(displacementAxis);
    }

    QtCharts::QChart* previousChart = chartView->chart();
    chartView->setChart(chart);
    delete previousChart;
}

} // namespace

OfflinePage::OfflinePage(QWidget *parent)
    : QWidget(parent)
{
    // OfflinePage 只负责界面：按钮、图片、表格、日志。
    // 真正的离线测量状态放在 OfflineWorkflow 里，避免 UI 代码越来越臃肿。
    auto *scrollArea = new PageScrollArea(this);
    auto *content = scrollArea->widget();
    auto *rootLayout = static_cast<QVBoxLayout *>(content->layout());
    rootLayout->setContentsMargins(20, 18, 20, 18);
    rootLayout->setSpacing(16);

    auto *title = new QLabel("离线测量", content);
    title->setStyleSheet("font-size: 26px; font-weight: 600; color: #1f2933;");
    rootLayout->addWidget(title);

    // 数据目录行：用户选择包含 L/R 子目录的图片数据根目录。
    auto *pathLayout = new QHBoxLayout;
    pathLayout->setSpacing(12);
    auto *pathLabel = new QLabel("数据目录", content);
    pathLabel->setMinimumWidth(72);

    dataDirectoryEdit_ = new QLineEdit(content);
    dataDirectoryEdit_->setReadOnly(true);
    dataDirectoryEdit_->setMinimumHeight(36);
    dataDirectoryEdit_->setPlaceholderText("请选择包含 L 和 R 子文件夹的数据目录");

    selectFolderButton_ = new QPushButton("选择...", content);
    selectFolderButton_->setMinimumHeight(36);
    pathLayout->addWidget(pathLabel);
    pathLayout->addWidget(dataDirectoryEdit_, 1);
    pathLayout->addWidget(selectFolderButton_);
    rootLayout->addLayout(pathLayout);

    // 标定参数行：三维重建需要相机标定参数，所以这里单独保存文件路径。
    // 它和图片目录分开，是因为同一组标定参数通常可以复用到多个数据目录。
    auto *calibrationLayout = new QHBoxLayout;
    calibrationLayout->setSpacing(12);
    auto *calibrationLabel = new QLabel("标定参数", content);
    calibrationLabel->setMinimumWidth(72);

    calibrationFileEdit_ = new QLineEdit(content);
    calibrationFileEdit_->setReadOnly(true);
    calibrationFileEdit_->setMinimumHeight(36);
    calibrationFileEdit_->setPlaceholderText("请选择相机标定参数文件");

    selectCalibrationButton_ = new QPushButton("选择...", content);
    selectCalibrationButton_->setMinimumHeight(36);
    calibrationLayout->addWidget(calibrationLabel);
    calibrationLayout->addWidget(calibrationFileEdit_, 1);
    calibrationLayout->addWidget(selectCalibrationButton_);
    rootLayout->addLayout(calibrationLayout);

    auto *contentLayout = new QSplitter(Qt::Horizontal, content);
    rootLayout->addWidget(contentLayout, 1);

    auto *controlBox = new QGroupBox("数据与流程", content);
    controlBox->setMinimumWidth(180);
    auto *controlLayout = new QVBoxLayout(controlBox);
    controlLayout->setContentsMargins(16, 20, 16, 16);
    controlLayout->setSpacing(12);

    imagePairList_ = new QListWidget(controlBox);
    imagePairList_->setMinimumHeight(100);
    imagePairList_->setUniformItemSizes(true);
    controlLayout->addWidget(new QLabel("图片组", controlBox));
    controlLayout->addWidget(imagePairList_);

    loadImagesButton_ = new QPushButton("加载选中图片组", controlBox);
    selectRoiButton_ = new QPushButton("手动选取ROI", controlBox);
    detectSingleButton_ = new QPushButton("检测单组图片", controlBox);
    detectAllButton_ = new QPushButton("检测全部图片", controlBox);
    detectAllButton_->setObjectName("primaryButton");
    reconstructButton_ = new QPushButton("重新计算三维位移", controlBox);
    exportButton_ = new QPushButton("导出报告 CSV", controlBox);

    for (QPushButton *button : {loadImagesButton_, selectRoiButton_, detectSingleButton_, detectAllButton_, reconstructButton_, exportButton_}) {
        button->setMinimumHeight(38);
    }

    controlLayout->addWidget(loadImagesButton_);
    controlLayout->addWidget(selectRoiButton_);
    controlLayout->addWidget(detectSingleButton_);
    controlLayout->addWidget(detectAllButton_);
    controlLayout->addWidget(reconstructButton_);
    controlLayout->addWidget(exportButton_);
    jobStatusLabel_ = new QLabel(controlBox);
    jobStatusLabel_->setWordWrap(true);
    controlLayout->addWidget(jobStatusLabel_);
    controlLayout->addStretch();

    auto *hint = new QLabel(
        "建议流程：选择数据目录和标定参数 -> 加载图片组 -> 选取 ROI -> "
        "检测全部图片并查看三维位移（各点首次出现为零点）-> "
        "选择 PCA 振幅或位移分析 -> 导出报告 CSV。",
        controlBox);
    hint->setWordWrap(true);
    hint->setStyleSheet("color: #52606d; line-height: 1.5;");
    controlLayout->addWidget(hint);

    contentLayout->addWidget(controlBox);

    auto *imageBox = new QGroupBox("原始图像预览", content);
    auto *imageLayout = new QVBoxLayout(imageBox);
    imageLayout->setContentsMargins(16, 20, 16, 16);
    imageLayout->setSpacing(14);

    auto *imageToolbar = new QHBoxLayout;
    imageToolbar->setSpacing(12);
    imageSideLabel_ = new QLabel("当前显示：左图", imageBox);
    imageSideLabel_->setStyleSheet("font-size: 16px; font-weight: 600; color: #1f2933;");
    switchImageButton_ = new QPushButton("切换到右图", imageBox);
    switchImageButton_->setMinimumHeight(36);
    imageToolbar->addWidget(imageSideLabel_);
    imageToolbar->addStretch();
    imageToolbar->addWidget(switchImageButton_);
    imageLayout->addLayout(imageToolbar);

    currentImageView_ = new RoiImageView(imageBox);
    currentImageView_->setMinimumSize(240, 140);
    currentImageView_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    imageLayout->addWidget(currentImageView_, 1);

    auto* measurementViews = new QSplitter(Qt::Vertical, contentLayout);
    imageBox->setMinimumHeight(400);
    measurementViews->setChildrenCollapsible(false);
    measurementViews->addWidget(imageBox);
    contentLayout->addWidget(measurementViews);
    parameters_ = new AlgorithmParameterPanel(contentLayout);
    parameters_->setMinimumWidth(320);
    contentLayout->addWidget(parameters_);
    contentLayout->setStretchFactor(0, 0); contentLayout->setStretchFactor(1, 3); contentLayout->setStretchFactor(2, 1);
    contentLayout->setSizes({220, 760, 340});
    auto* reports = new QTabWidget(measurementViews);
    constexpr int defaultReportHeight = 320;
    reports->setMinimumHeight(defaultReportHeight);
    measurementViews->addWidget(reports);
    measurementViews->setStretchFactor(0, 3); measurementViews->setStretchFactor(1, 2);
    measurementViews->setSizes({440, 250});


    // 位移报告横跨页面全宽：第一列固定为标志点编号，后续每一列是一帧。
    // 帧数较多时表格出现水平滚动条，用户可以左右拖动查看完整时序。
    auto *resultBox = new QGroupBox("位移报告（单位：mm）", content);
    auto *resultLayout = new QVBoxLayout(resultBox);
    resultLayout->setContentsMargins(16, 20, 16, 16);
    resultLayout->setSpacing(12);

    summaryLabel_ = new QLabel("状态：未选择数据", resultBox);
    summaryLabel_->setWordWrap(true);
    summaryLabel_->setStyleSheet("color: #1f2933; font-weight: 500;");
    resultLayout->addWidget(summaryLabel_);

    resultTable_ = new QTableWidget(0, 1, resultBox);
    resultTable_->setHorizontalHeaderLabels({"标志点序号"});
    resultTable_->horizontalHeader()->setStretchLastSection(false);
    resultTable_->horizontalHeader()->setSectionResizeMode(QHeaderView::Interactive);
    resultTable_->verticalHeader()->setVisible(false);
    resultTable_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    resultTable_->setHorizontalScrollMode(QAbstractItemView::ScrollPerPixel);
    resultTable_->setMinimumHeight(100);
    resultLayout->addWidget(resultTable_);

    // 三张汇总图分别显示 X/Y/Z 位移。每条折线对应一个标志点，
    // 同一编号在三张图中颜色保持一致。
    auto* chartPage = new QTabWidget(reports);
    chartPage->setDocumentMode(true);
    int chartComponent = 0;
    xDisplacementChartView_ =
        new QtCharts::QChartView(new QtCharts::QChart, resultBox);
    yDisplacementChartView_ =
        new QtCharts::QChartView(new QtCharts::QChart, resultBox);
    zDisplacementChartView_ =
        new QtCharts::QChartView(new QtCharts::QChart, resultBox);
    for (QtCharts::QChartView *chartView :
         {xDisplacementChartView_, yDisplacementChartView_, zDisplacementChartView_}) {
        chartView->setRenderHint(QPainter::Antialiasing);
        chartView->setMinimumSize(120, 120);
        chartPage->addTab(chartView, QStringList{QStringLiteral("X 方向"), QStringLiteral("Y 方向"), QStringLiteral("Z 方向")}[chartComponent++]);
    }
    reports->addTab(resultBox, QStringLiteral("位移数据"));
    reports->addTab(chartPage, QStringLiteral("位移曲线"));

    // 振动报告必须在位移计算之后由用户主动触发。这里展示的振幅是参考
    // vibcalulate.cpp 定义的 PCA RMS 振幅，不与峰峰值混用。
    auto *vibrationBox = new QGroupBox("振动报告（单一模态 PCA）", content);
    auto *vibrationLayout = new QVBoxLayout(vibrationBox);
    vibrationLayout->setContentsMargins(16, 20, 16, 16);
    vibrationLayout->setSpacing(12);

    auto *vibrationToolbar = new QHBoxLayout;
    amplitudeButton_ = new QPushButton("计算 PCA 振幅", vibrationBox);
    amplitudeButton_->setMinimumHeight(38);
    vibrationSummaryLabel_ =
        new QLabel("状态：请先计算三维位移，再计算 PCA 振幅。", vibrationBox);
    vibrationSummaryLabel_->setWordWrap(true);
    vibrationToolbar->addWidget(amplitudeButton_);
    vibrationToolbar->addWidget(vibrationSummaryLabel_, 1);
    vibrationLayout->addLayout(vibrationToolbar);

    vibrationTable_ = new QTableWidget(0, 5, vibrationBox);
    vibrationTable_->setHorizontalHeaderLabels({
        "模态",
        "RMS 振幅 (mm)",
        "方向（单位向量）",
        "RMS 振幅向量 (mm)",
        "方差贡献率"
    });
    vibrationTable_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    vibrationTable_->verticalHeader()->setVisible(false);
    vibrationTable_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    vibrationTable_->setMinimumHeight(110);
    vibrationTable_->setMaximumHeight(150);
    vibrationLayout->addWidget(vibrationTable_);
    reports->addTab(vibrationBox, QStringLiteral("PCA 振幅"));

    auto *analysisBox = new QGroupBox(QStringLiteral("帧间位移与整体线性度"), content);
    auto *analysisLayout = new QVBoxLayout(analysisBox);
    auto *analysisToolbar = new QHBoxLayout;
    displacementAnalysisButton_ = new QPushButton(QStringLiteral("计算位移分析"), analysisBox);
    displacementAnalysisButton_->setMinimumHeight(38);
    displacementAnalysisSummary_ = new QLabel(analysisBox);
    displacementAnalysisSummary_->setWordWrap(true);
    analysisToolbar->addWidget(displacementAnalysisButton_);
    analysisToolbar->addWidget(displacementAnalysisSummary_, 1);
    analysisLayout->addLayout(analysisToolbar);
    auto *analysisHint = new QLabel(QStringLiteral(
        "帧间位移：同一编号相邻输入帧的差值，缺帧不跨越。整体空间线性度："
        "各轨迹去均值后，共享直线方向的方差占比，越接近 100% 越接近同向直线运动；"
        "不表示随时间匀速。正交偏差 RMS 越小越贴近直线。静止轨迹线性度未定义。"), analysisBox);
    analysisHint->setWordWrap(true);
    analysisLayout->addWidget(analysisHint);
    frameDisplacementTable_ = new QTableWidget(0, 7, analysisBox);
    frameDisplacementTable_->setHorizontalHeaderLabels({
        QStringLiteral("标志点"), QStringLiteral("起始帧"), QStringLiteral("结束帧"),
        QStringLiteral("ΔX (mm)"), QStringLiteral("ΔY (mm)"), QStringLiteral("ΔZ (mm)"),
        QStringLiteral("位移量 (mm)")});
    frameDisplacementTable_->horizontalHeader()->setSectionResizeMode(QHeaderView::Interactive);
    frameDisplacementTable_->horizontalHeader()->setStretchLastSection(true);
    frameDisplacementTable_->verticalHeader()->setVisible(false);
    frameDisplacementTable_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    constexpr int visibleStepRows = 12;
    frameDisplacementTable_->setMinimumHeight(
        frameDisplacementTable_->horizontalHeader()->sizeHint().height()
        + visibleStepRows * frameDisplacementTable_->verticalHeader()->defaultSectionSize()
        + 2 * frameDisplacementTable_->frameWidth());
    analysisLayout->addWidget(frameDisplacementTable_, 1);
    reports->addTab(analysisBox, QStringLiteral("位移分析"));

    logBox_ = new QTextEdit(content);
    logBox_->setReadOnly(true);
    logBox_->setMinimumHeight(150);
    logBox_->setMaximumHeight(220);
    reports->addTab(logBox_, QStringLiteral("运行日志"));


    connect(reports, &QTabWidget::currentChanged, this, [reports, analysisBox, defaultReportHeight](int) {
        // Let the analysis tab use its content minimum, including the rows and summary.
        reports->setMinimumHeight(reports->currentWidget() == analysisBox ? 0 : defaultReportHeight);
    });
    scrollArea->setWorkspace(contentLayout, {0, 0, 440});
    workflow_.setAlgorithmSettings(parameters_->settings());
    connect(parameters_, &AlgorithmParameterPanel::settingsApplied, this, [this] {
        const auto result = workflow_.setAlgorithmSettings(parameters_->settings());
        if (jobRunning_ && result.ok) {
            // 其他页面仍可同步参数，旧参数计算出的结果不能覆盖新状态。
            jobOutdated_ = true;
        }
        if (!jobRunning_) {
            summaryLabel_->setText(result.message);
        }
        appendLog(result.message);
        refreshResultTable();
        refreshVibrationReport();
        updateActionState();
    });

    connect(selectFolderButton_, &QPushButton::clicked, this, &OfflinePage::chooseDataDirectory);
    connect(selectCalibrationButton_, &QPushButton::clicked, this, &OfflinePage::chooseCalibrationFile);
    connect(loadImagesButton_, &QPushButton::clicked, this, [this]() {
        showImagePair(imagePairList_->currentRow());
    });
    connect(imagePairList_, &QListWidget::currentRowChanged, this, &OfflinePage::showImagePair);
    connect(switchImageButton_, &QPushButton::clicked, this, &OfflinePage::toggleImageSide);
    connect(selectRoiButton_, &QPushButton::clicked, this, [this]() {
        if (currentPairRow_ < 0) {
            QMessageBox::information(this, "缺少图片", "请先加载一组左右图片。");
            return;
        }
        appendLog(showingLeftImage_
                      ? "请在当前左图上按住鼠标左键拖出 ROI 矩形。"
                      : "请在当前右图上按住鼠标左键拖出 ROI 矩形。");
    });
    connect(currentImageView_, &RoiImageView::roiSelected, this, &OfflinePage::handleRoiSelected);
    connect(detectSingleButton_, &QPushButton::clicked, this, &OfflinePage::detectCurrentPair);
    connect(detectAllButton_, &QPushButton::clicked, this, &OfflinePage::detectAllPairs);
    connect(reconstructButton_, &QPushButton::clicked, this, &OfflinePage::reconstructDisplacement);
    connect(amplitudeButton_, &QPushButton::clicked, this, &OfflinePage::calculatePcaAmplitude);
    connect(displacementAnalysisButton_, &QPushButton::clicked, this, &OfflinePage::calculateDisplacementAnalysis);
    connect(exportButton_, &QPushButton::clicked, this, &OfflinePage::exportCsv);

    appendLog("离线测量页面已就绪。");
    refreshResultTable();
    refreshVibrationReport();
    updateActionState();
}

void OfflinePage::resizeEvent(QResizeEvent *event)
{
    QWidget::resizeEvent(event);
    if (currentPairRow_ >= 0) {
        updateCurrentImagePreview();
    }
}

void OfflinePage::chooseDataDirectory()
{
    const QString dirPath = QFileDialog::getExistingDirectory(
        this,
        "请选择包含 L 和 R 子文件夹的数据目录",
        dataDirectoryEdit_->text(),
        QFileDialog::ShowDirsOnly | QFileDialog::DontResolveSymlinks);

    if (dirPath.isEmpty()) {
        return;
    }

    dataDirectoryEdit_->setText(dirPath);
    scanImagePairs(dirPath);
}

void OfflinePage::chooseCalibrationFile()
{
    // 标定参数通常是 yml / yaml / xml，也可能是你自己保存的 json / txt。
    // 这里不强制具体格式，只负责把用户选择的路径交给工作流层保存。
    const QString filePath = QFileDialog::getOpenFileName(
        this,
        "请选择标定参数文件",
        calibrationFileEdit_->text().isEmpty() ? dataDirectoryEdit_->text() : calibrationFileEdit_->text(),
        "标定参数 (*.yml *.yaml *.xml *.json *.txt *.csv);;所有文件 (*.*)");

    if (filePath.isEmpty()) {
        return;
    }

    const WorkflowResult result = workflow_.setCalibrationFile(filePath);
    if (result.ok) {
        calibrationFileEdit_->setText(workflow_.calibrationFilePath());
    }
    refreshResultTable();
    refreshVibrationReport();

    summaryLabel_->setText("状态：" + result.message);
    appendLog(result.message);
    updateActionState();

    if (!result.ok) {
        QMessageBox::warning(this, "标定参数错误", result.message);
    }
}

void OfflinePage::scanImagePairs(const QString &rootPath)
{
    imagePairList_->clear();
    leftImagePaths_.clear();
    rightImagePaths_.clear();
    workflow_.reset();
    currentPairRow_ = -1;
    showingLeftImage_ = true;
    currentImageView_->setImage(QPixmap());
    refreshResultTable();
    refreshVibrationReport();

    // 如果用户已经选择过标定参数，切换数据目录时继续复用这份标定参数。
    if (!calibrationFileEdit_->text().isEmpty()) {
        workflow_.setCalibrationFile(calibrationFileEdit_->text());
    }

    const QDir leftDir(rootPath + "/L");
    const QDir rightDir(rootPath + "/R");
    if (!leftDir.exists() || !rightDir.exists()) {
        summaryLabel_->setText("状态：目录格式错误，必须包含 L 和 R 子文件夹");
        appendLog("目录格式错误：" + rootPath);
        QMessageBox::warning(this, "目录格式错误", "所选目录下必须包含 L 和 R 两个子文件夹。");
        updateActionState();
        return;
    }

    QFileInfoList leftFiles = leftDir.entryInfoList(imageNameFilters(), QDir::Files, QDir::NoSort);
    QFileInfoList rightFiles = rightDir.entryInfoList(imageNameFilters(), QDir::Files, QDir::NoSort);

    // QDir::Name 是字典序，会把 10.bmp 放在 2.bmp 前面。
    // QCollator 的 numericMode 按文件名中的数字自然排序，确保处理顺序为
    // 1、2、...、10；pictest 即使以后不补零也不会再次乱序。
    QCollator collator;
    collator.setNumericMode(true);
    collator.setCaseSensitivity(Qt::CaseInsensitive);
    const auto naturalFileLess = [&collator](const QFileInfo &first, const QFileInfo &second) {
        return collator.compare(first.fileName(), second.fileName()) < 0;
    };
    std::sort(leftFiles.begin(), leftFiles.end(), naturalFileLess);
    std::sort(rightFiles.begin(), rightFiles.end(), naturalFileLess);
    // 按同名文件建立 L-R 帧对。若某一侧漏了一张，不能再按数组下标硬配，
    // 否则从漏帧位置开始会把所有后续左右图错开。
    QHash<QString, QFileInfo> rightFileByLowerName;
    for (const QFileInfo &rightFile : rightFiles) {
        rightFileByLowerName.insert(rightFile.fileName().toLower(), rightFile);
    }
    QVector<OfflineImagePair> pairs;
    pairs.reserve(qMin(leftFiles.size(), rightFiles.size()));
    for (const QFileInfo &leftFile : leftFiles) {
        const auto rightIterator = rightFileByLowerName.constFind(
            leftFile.fileName().toLower());
        if (rightIterator == rightFileByLowerName.constEnd()) {
            continue;
        }
        const QString leftPath = leftFile.absoluteFilePath();
        const QString rightPath = rightIterator.value().absoluteFilePath();
        leftImagePaths_.append(leftPath);
        rightImagePaths_.append(rightPath);
        pairs.append({leftPath, rightPath});
        imagePairList_->addItem(QString("%1  L:%2  R:%3")
                                    .arg(pairs.size(), 3, 10, QChar('0'))
                                    .arg(leftFile.fileName())
                                    .arg(rightIterator.value().fileName()));
    }
    const int pairCount = pairs.size();

    workflow_.setImagePairs(pairs);
    if (!calibrationFileEdit_->text().isEmpty()) {
        workflow_.setCalibrationFile(calibrationFileEdit_->text());
    }

    summaryLabel_->setText(QString("状态：已找到 %1 组左右图").arg(pairCount));
    appendLog(QString("扫描完成：%1，左右图组数 %2").arg(rootPath).arg(pairCount));
    const int unmatchedFileCount = leftFiles.size() + rightFiles.size() - 2 * pairCount;
    if (unmatchedFileCount > 0) {
        appendLog(QString("有 %1 个文件在另一侧没有同名文件，已跳过，未做错位配对。")
                      .arg(unmatchedFileCount));
    }

    if (pairCount > 0) {
        imagePairList_->setCurrentRow(0);
    }
    updateActionState();
}

void OfflinePage::showImagePair(int row)
{
    if (row < 0 || row >= leftImagePaths_.size() || row >= rightImagePaths_.size()) {
        updateActionState();
        return;
    }

    currentPairRow_ = row;
    showingLeftImage_ = true;
    const WorkflowResult result = workflow_.selectPair(row);
    updateCurrentImagePreview();

    summaryLabel_->setText(QString("状态：已加载第 %1 组原始图像").arg(row + 1));
    appendLog(result.message);
    appendLog(QString("左图：%1").arg(QFileInfo(leftImagePaths_[row]).fileName()));
    appendLog(QString("右图：%1").arg(QFileInfo(rightImagePaths_[row]).fileName()));
    if (workflow_.hasDisplacementResults()) {
        refreshResultTable();
    } else {
        refreshResultTable();
        refreshVibrationReport();
    }
    updateActionState();
}

void OfflinePage::toggleImageSide()
{
    if (currentPairRow_ < 0) {
        return;
    }

    showingLeftImage_ = !showingLeftImage_;
    updateCurrentImagePreview();
}

void OfflinePage::handleRoiSelected(const QRect &roi)
{
    if (jobRunning_) {
        return;
    }

    // RoiImageView 发来的 roi 已经是“原始图片坐标”，可以直接交给工作流。
    // 当前显示左图，就把它当成左图 ROI；当前显示右图，就把它当成右图 ROI。
    const WorkflowResult result = showingLeftImage_
        ? workflow_.setLeftRoi(roi)
        : workflow_.setRightRoi(roi);

    summaryLabel_->setText("状态：" + result.message);
    appendLog(result.message);
    if (workflow_.hasLeftRoi() && workflow_.hasRightRoi()) {
        appendLog("左右图 ROI 都已手动选择，检测时将跳过模板匹配。");
    } else if (workflow_.hasLeftRoi()) {
        appendLog("目前只有左图 ROI，检测时会用模板匹配自动寻找右图 ROI。");
    }
    refreshResultTable();
    refreshVibrationReport();
    updateActionState();
}

void OfflinePage::detectCurrentPair()
{
    runWorkflowJob("检测单组图片", &OfflineWorkflow::detectCurrentPair);
}

void OfflinePage::detectAllPairs()
{
    runWorkflowJob("批量检测", &OfflineWorkflow::detectAllPairs);
}

void OfflinePage::reconstructDisplacement()
{
    runWorkflowJob("计算三维位移", &OfflineWorkflow::reconstructDisplacement);
}

void OfflinePage::calculatePcaAmplitude()
{
    runWorkflowJob("计算 PCA 振幅", &OfflineWorkflow::calculatePcaAmplitude, JobReport::Pca);
}

void OfflinePage::calculateDisplacementAnalysis()
{
    runWorkflowJob("计算位移分析", &OfflineWorkflow::calculateDisplacementAnalysis, JobReport::Analysis);
}

void OfflinePage::runWorkflowJob(const QString& action,
                                 std::function<WorkflowResult(OfflineWorkflow&)> task,
                                 JobReport report)
{
    if (jobRunning_) {
        return;
    }
    jobRunning_ = true;
    jobOutdated_ = false;
    const QString runningMessage = QString("正在%1…").arg(action);
    jobStatusLabel_->setText(runningMessage);
    summaryLabel_->setText("状态：" + runningMessage);
    updateActionState();

    auto* watcher = new QFutureWatcher<OfflineJobResult>(this);
    connect(watcher, &QFutureWatcher<OfflineJobResult>::finished, this, [this, watcher, action, report] {
        auto completed = watcher->result();
        watcher->deleteLater();
        jobRunning_ = false;

        if (jobOutdated_ && report != JobReport::Export) {
            const QString message = "算法参数已更新，请使用新参数重新检测。";
            summaryLabel_->setText("状态：" + message);
            appendLog(message);
            updateActionState();
            return;
        }

        if (completed.workflow && report != JobReport::Export) {
            workflow_ = std::move(*completed.workflow);
        }
        const auto& result = completed.result;
        summaryLabel_->setText("状态：" + result.message);
        appendLog(result.message);
        if (report == JobReport::Measurement) {
            refreshResultTable();
        }
        if (report == JobReport::Measurement || report == JobReport::Pca) {
            refreshVibrationReport();
        } else if (report == JobReport::Analysis) {
            refreshDisplacementAnalysis();
            if (!result.ok) {
                displacementAnalysisSummary_->setText(result.message);
            }
        }
        updateActionState();
        if (!result.ok && isVisible()) {
            QMessageBox::warning(this, action + "失败", result.message);
        }
    });
    // 后台任务只持有工作流快照，窗口销毁时也不会访问界面对象。
    watcher->setFuture(QtConcurrent::run([workflow = workflow_, task = std::move(task)]() mutable {
        try {
            auto result = task(workflow);
            return OfflineJobResult{std::move(result), std::move(workflow)};
        } catch (const std::exception& error) {
            return OfflineJobResult{{false, "后台任务异常：" + QString::fromLocal8Bit(error.what())}, {}};
        } catch (...) {
            return OfflineJobResult{{false, "后台任务发生未知异常。"}, {}};
        }
    }));
}

void OfflinePage::refreshDisplacementAnalysis()
{
    frameDisplacementTable_->setRowCount(0);
    if (!workflow_.hasDisplacementAnalysisResult()) {
        displacementAnalysisSummary_->setText(workflow_.hasDisplacementResults()
            ? QStringLiteral("位移已就绪，点击“计算位移分析”。")
            : QStringLiteral("请先计算三维位移。"));
        return;
    }
    const auto result = workflow_.displacementAnalysisResult();
    const QString linearity = result.hasLinearity
        ? QStringLiteral("%1%；正交偏差 RMS %2 mm")
              .arg(result.linearity * 100.0, 0, 'f', 2)
              .arg(result.orthogonalRms, 0, 'f', 6)
        : QStringLiteral("未定义（静止轨迹）");
    displacementAnalysisSummary_->setText(QStringLiteral(
        "%1 个测点，%2 条轨迹观测，%3 个相邻帧位移；平均 %4 mm，最大 %5 mm；"
        "整体空间线性度 %6；跳过 %7 处缺帧间隔。")
        .arg(result.markerCount).arg(result.observationCount).arg(result.steps.size())
        .arg(result.meanStep, 0, 'f', 6).arg(result.maximumStep, 0, 'f', 6)
        .arg(linearity).arg(result.skippedGapCount));
    frameDisplacementTable_->setRowCount(result.steps.size());
    int row = 0;
    for (const auto& step : result.steps) {
        const QStringList values = {QString::number(step.id), QString::number(step.fromFrame + 1),
            QString::number(step.toFrame + 1), QString::number(step.x, 'f', 6),
            QString::number(step.y, 'f', 6), QString::number(step.z, 'f', 6),
            QString::number(step.magnitude, 'f', 6)};
        for (int column = 0; column < values.size(); ++column) {
            auto *item = new QTableWidgetItem(values[column]);
            item->setTextAlignment(Qt::AlignCenter);
            frameDisplacementTable_->setItem(row, column, item);
        }
        ++row;
    }
}

void OfflinePage::exportCsv()
{
    const QString filePath = QFileDialog::getSaveFileName(
        this,
        "导出 CSV",
        dataDirectoryEdit_->text().isEmpty() ? QString() : dataDirectoryEdit_->text() + "/measurement_result.csv",
        "CSV 文件 (*.csv)");
    if (filePath.isEmpty()) {
        return;
    }

    runWorkflowJob("导出 CSV", [filePath](const OfflineWorkflow& workflow) {
        return workflow.exportCsv(filePath);
    }, JobReport::Export);
}

void OfflinePage::updateCurrentImagePreview()
{
    if (currentPairRow_ < 0 || currentPairRow_ >= leftImagePaths_.size() || currentPairRow_ >= rightImagePaths_.size()) {
        return;
    }

    const QString imagePath = showingLeftImage_ ? leftImagePaths_[currentPairRow_] : rightImagePaths_[currentPairRow_];
    const QPixmap pixmap(imagePath);
    if (pixmap.isNull()) {
        appendLog(QString("图片加载失败：第 %1 组 %2")
                      .arg(currentPairRow_ + 1)
                      .arg(showingLeftImage_ ? "左图" : "右图"));
        return;
    }

    const QString sideName = showingLeftImage_ ? "左图" : "右图";
    imageSideLabel_->setText("当前显示：" + sideName);
    switchImageButton_->setText(showingLeftImage_ ? "切换到右图" : "切换到左图");
    currentImageView_->setImage(pixmap);

    // setImage 会先清空红框，避免旧图的红框误显示到新图上。
    // 然后这里再把“当前这张图自己保存过的 ROI”画回来。
    currentImageView_->setSelectedImageRoi(showingLeftImage_ ? workflow_.leftRoi() : workflow_.rightRoi());
}

void OfflinePage::updateActionState()
{
    // 按钮启用状态就是工作流状态的可视化：
    // 空间匹配本身就需要重投影误差，所以检测阶段也必须已经有标定参数。
    const bool hasPair = currentPairRow_ >= 0 && workflow_.hasCurrentPair();
    const bool idle = !jobRunning_;
    jobStatusLabel_->setVisible(!idle);
    selectFolderButton_->setEnabled(idle);
    selectCalibrationButton_->setEnabled(idle);
    loadImagesButton_->setEnabled(idle && hasPair);
    imagePairList_->setEnabled(idle);
    parameters_->setEnabled(idle);
    currentImageView_->setSelectionEnabled(idle && hasPair);
    switchImageButton_->setEnabled(hasPair);
    selectRoiButton_->setEnabled(idle && hasPair);
    detectSingleButton_->setEnabled(
        idle && hasPair && workflow_.hasRoi() && workflow_.hasCalibrationFile());
    detectAllButton_->setEnabled(
        idle && workflow_.hasPairs() && workflow_.hasRoi() && workflow_.hasCalibrationFile());
    reconstructButton_->setEnabled(idle && workflow_.hasDetections());
    amplitudeButton_->setEnabled(idle && workflow_.hasDisplacementResults());
    displacementAnalysisButton_->setEnabled(idle && workflow_.hasDisplacementResults());
    exportButton_->setEnabled(idle && workflow_.hasDisplacementResults());
}

void OfflinePage::refreshResultTable()
{
    const QVector<DisplacementResult> results = workflow_.displacementResults();
    QMap<int, int> rowByMarkerId;
    // 即使某一整帧检测失败，也保留该输入帧的列，以“—”表示缺测。
    int maximumFrameIndex = leftImagePaths_.size() - 1;
    for (const DisplacementResult& result : results) {
        rowByMarkerId.insert(result.id, -1);
        maximumFrameIndex = std::max(maximumFrameIndex, result.frameIndex);
    }

    QStringList headers;
    headers.append("标志点序号");
    for (int frameIndex = 0; frameIndex <= maximumFrameIndex; ++frameIndex) {
        headers.append(QString("第%1帧位移 (mm)").arg(frameIndex + 1));
    }
    resultTable_->clear();
    resultTable_->setColumnCount(headers.size());
    resultTable_->setHorizontalHeaderLabels(headers);
    resultTable_->setRowCount(rowByMarkerId.size());
    resultTable_->setColumnWidth(0, 110);

    int row = 0;
    for (auto iterator = rowByMarkerId.begin();
         iterator != rowByMarkerId.end();
         ++iterator, ++row) {
        iterator.value() = row;
        auto* idItem = new QTableWidgetItem(QString::number(iterator.key()));
        idItem->setTextAlignment(Qt::AlignCenter);
        resultTable_->setItem(row, 0, idItem);

        // “—”明确表示这一帧漏点或没有成功空间匹配，不把它误写成零位移。
        for (int frameIndex = 0; frameIndex <= maximumFrameIndex; ++frameIndex) {
            auto* missingItem = new QTableWidgetItem("—");
            missingItem->setTextAlignment(Qt::AlignCenter);
            resultTable_->setItem(row, frameIndex + 1, missingItem);
            resultTable_->setColumnWidth(frameIndex + 1, 185);
        }
    }

    for (const DisplacementResult& result : results) {
        const int resultRow = rowByMarkerId.value(result.id, -1);
        if (resultRow < 0) {
            continue;
        }
        auto* displacementItem = new QTableWidgetItem(
            QString("(%1, %2, %3)")
                .arg(result.x, 0, 'f', 3)
                .arg(result.y, 0, 'f', 3)
                .arg(result.z, 0, 'f', 3));
        displacementItem->setTextAlignment(Qt::AlignCenter);
        displacementItem->setToolTip(
            QString("X=%1 mm\nY=%2 mm\nZ=%3 mm")
                .arg(result.x, 0, 'f', 6)
                .arg(result.y, 0, 'f', 6)
                .arg(result.z, 0, 'f', 6));
        resultTable_->setItem(
            resultRow, result.frameIndex + 1, displacementItem);
    }

    refreshDisplacementCharts();
}

void OfflinePage::refreshDisplacementCharts()
{
    const QVector<DisplacementResult> results = workflow_.displacementResults();
    replaceDisplacementChart(
        xDisplacementChartView_, results, leftImagePaths_.size(),
        0, "X 方向位移汇总");
    replaceDisplacementChart(
        yDisplacementChartView_, results, leftImagePaths_.size(),
        1, "Y 方向位移汇总");
    replaceDisplacementChart(
        zDisplacementChartView_, results, leftImagePaths_.size(),
        2, "Z 方向位移汇总");
}

void OfflinePage::refreshVibrationReport()
{
    refreshDisplacementAnalysis();
    vibrationTable_->setRowCount(0);
    if (!workflow_.hasPcaAmplitudeResult()) {
        vibrationSummaryLabel_->setText(
            workflow_.hasDisplacementResults()
                ? "状态：位移已就绪，点击“计算 PCA 振幅”。"
                : "状态：请先计算三维位移，再计算 PCA 振幅。");
        return;
    }

    const PcaAmplitudeResult result = workflow_.pcaAmplitudeResult();
    vibrationTable_->setRowCount(1);
    vibrationTable_->setItem(0, 0, new QTableWidgetItem("主模态 1"));
    vibrationTable_->setItem(
        0, 1,
        new QTableWidgetItem(QString::number(result.rmsAmplitude, 'f', 6)));
    vibrationTable_->setItem(
        0, 2,
        new QTableWidgetItem(
            QString("(%1, %2, %3)")
                .arg(result.directionX, 0, 'f', 6)
                .arg(result.directionY, 0, 'f', 6)
                .arg(result.directionZ, 0, 'f', 6)));
    vibrationTable_->setItem(
        0, 3,
        new QTableWidgetItem(
            QString("(%1, %2, %3)")
                .arg(result.amplitudeX, 0, 'f', 6)
                .arg(result.amplitudeY, 0, 'f', 6)
                .arg(result.amplitudeZ, 0, 'f', 6)));
    vibrationTable_->setItem(
        0, 4,
        new QTableWidgetItem(
            QString("%1%").arg(
                result.explainedVarianceRatio * 100.0, 0, 'f', 2)));

    for (int column = 0; column < vibrationTable_->columnCount(); ++column) {
        if (QTableWidgetItem* item = vibrationTable_->item(0, column)) {
            item->setTextAlignment(Qt::AlignCenter);
        }
    }
    vibrationSummaryLabel_->setText(
        QString("状态：使用 %1 个标志点、%2 条观测；"
                "RMS 振幅 %3 mm。")
            .arg(result.markerCount)
            .arg(result.observationCount)
            .arg(result.rmsAmplitude, 0, 'f', 6));
}

void OfflinePage::appendLog(const QString &message)
{
    if (logBox_) {
        logBox_->append(message);
    }
}

QStringList OfflinePage::imageNameFilters() const
{
    return {"*.bmp", "*.png", "*.jpg", "*.jpeg", "*.tif", "*.tiff"};
}
