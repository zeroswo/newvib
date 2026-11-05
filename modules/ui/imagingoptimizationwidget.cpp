#include "imagingoptimizationwidget.h"
#include "imagingoptimizationworker.h"
#include "algorithmparameterpanel.h"
#include "cameracontroller.h"
#include "lenscontroller.h"
#include "optimizationsamples.h"
#include <QCheckBox>
#include <QComboBox>
#include <QCoreApplication>
#include <QDateTime>
#include <QDoubleSpinBox>
#include <QEventLoop>
#include <QFile>
#include <QFileDialog>
#include <QFormLayout>
#include <QHeaderView>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QProgressBar>
#include <QPushButton>
#include <QSaveFile>
#include <QScrollArea>
#include <QSettings>
#include <QSpinBox>
#include <QStackedWidget>
#include <QTableWidget>
#include <QThread>
#include <QVBoxLayout>
#include <cmath>
#include <type_traits>
namespace {
QLabel* hint(const QString& text, QWidget* parent) { auto* label = new QLabel(text, parent); label->setWordWrap(true); return label; }
}
ImagingOptimizationWidget::ImagingOptimizationWidget(CameraController* left, CameraController* right, QWidget* parent)
    : QWidget(parent), cameras_{{left, right}}
{
    auto* layout = new QVBoxLayout(this); layout->setContentsMargins(12, 12, 12, 12); layout->setSpacing(12);
    layout->addWidget(hint(QStringLiteral("优化流程与参数"), this));
    stageSelector_ = new QComboBox(this); stageSelector_->setObjectName("optimizationStageSelector");
    stageSelector_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon); stageSelector_->setMinimumContentsLength(14); layout->addWidget(stageSelector_);
    stages_ = new QStackedWidget(this); stages_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Ignored); layout->addWidget(stages_, 1);
    connect(stageSelector_, QOverload<int>::of(&QComboBox::currentIndexChanged), stages_, &QStackedWidget::setCurrentIndex);
    auto stage = [&](const QString& name) {
        auto* scroll = new QScrollArea(stages_); scroll->setWidgetResizable(true); scroll->setFrameShape(QFrame::NoFrame);
        auto* page = new QWidget(scroll); auto* content = new QVBoxLayout(page); content->setContentsMargins(10, 14, 10, 14); content->setSpacing(14); content->setAlignment(Qt::AlignTop);
        scroll->setWidget(page); stages_->addWidget(scroll); stageSelector_->addItem(name); return content;
    };
    auto form = [](QVBoxLayout* content) { auto* f = new QFormLayout; f->setRowWrapPolicy(QFormLayout::WrapLongRows); f->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow); f->setVerticalSpacing(14); content->addLayout(f); return f; };
    auto integer = [this](QFormLayout* f, const QString& label, int value, int low, int high) { auto* s = new QSpinBox(this); s->setRange(low, high); s->setValue(value); s->setKeyboardTracking(false); f->addRow(label, s); return s; };
    auto real = [this](QFormLayout* f, const QString& label, double value, double low, double high, const QString& suffix = QString()) { auto* s = new QDoubleSpinBox(this); s->setDecimals(3); s->setRange(low, high); s->setValue(value); s->setSuffix(suffix); s->setKeyboardTracking(false); f->addRow(label, s); return s; };
    deviceLayout_ = stage(QStringLiteral("1 · 连接设备与取帧")); auto* devices = form(deviceLayout_);
    for (int side = 0; side < 2; ++side) {
        lenses_[side] = new QComboBox(this); lenses_[side]->setMinimumContentsLength(10); lenses_[side]->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon); lenses_[side]->addItem(QStringLiteral("请扫描镜头"));
        devices->addRow(side == 0 ? QStringLiteral("左镜头") : QStringLiteral("右镜头"), lenses_[side]); connect(lenses_[side], QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this] { updateUiState(); });
    }
    auto* scan = new QPushButton(QStringLiteral("扫描镜头"), this); deviceLayout_->addWidget(scan); connect(scan, &QPushButton::clicked, this, &ImagingOptimizationWidget::scanLenses);
    auto* acquisition = form(deviceLayout_); freshFramesSpin_ = integer(acquisition, QStringLiteral("写入后等待新帧数"), 2, 1, 100); timeoutSpin_ = integer(acquisition, QStringLiteral("取帧超时（ms）"), 8000, 100, 120000);
    deviceLayout_->addWidget(hint(QStringLiteral("左右使用相同 AF / AE 地址。等待两侧新帧后取最新图像；连续采集不保证严格同步。"), this));
    auto* coarse = stage(QStringLiteral("2 · 粗 AE 曝光优化")); auto* ae = form(coarse);
    minimumExposureSpin_ = real(ae, QStringLiteral("最低曝光"), 20, .001, 1e9, QStringLiteral(" µs")); maximumExposureSpin_ = real(ae, QStringLiteral("最高曝光"), 5000, .001, 1e9, QStringLiteral(" µs")); gammaSpin_ = real(ae, QStringLiteral("曝光曲线 γ"), .75, .001, 20);
    irisOpenSpin_ = integer(ae, QStringLiteral("光圈打开地址"), 0, 0, 656); irisClosedSpin_ = integer(ae, QStringLiteral("光圈关闭地址"), 656, 0, 656);
    shortAnchorSpin_ = integer(ae, QStringLiteral("短焦 AF 锚点"), 3, 0, 12); teleAnchorSpin_ = integer(ae, QStringLiteral("长焦 AF 锚点"), 9, 0, 12);
    coarse->addWidget(hint(QStringLiteral("两锚点分别进行黄金分割。ROI 建立前，每新增 3 次评价检查一次双目标志点；建立后重启当前锚点搜索。"), this));
    auto* roi = stage(QStringLiteral("3 · 自动 ROI 适应"));
    autoRoi_ = new QCheckBox(QStringLiteral("启用自动 ROI 适应（双目）"), this); autoRoi_->setObjectName("autoRoiEnabled"); autoRoi_->setChecked(true); roi->addWidget(autoRoi_); connect(autoRoi_, &QCheckBox::toggled, this, [this] { updateUiState(); });
    auto* roiForm = form(roi); roiPaddingSpin_ = integer(roiForm, QStringLiteral("点集边界基础留白（px）"), 64, 0, 10000); roiRatioSpin_ = real(roiForm, QStringLiteral("点集跨度附加留白比例"), .15, 0, 5);
    roi->addWidget(hint(QStringLiteral("左右非空点集全部一一匹配后启用 ROI，并按实测内参传播。AF 结束仍无 ROI 时使用全图完成细 AE。ROI 仅供过程评分与预览，最终结果只返回优化参数。"), this));
    roiStatus_ = hint(QStringLiteral("ROI：尚未建立"), this); roi->addWidget(roiStatus_); roi->addWidget(hint(QStringLiteral("关闭此功能可做全图调试，并允许只连接左侧设备。"), this));
    auto* af = stage(QStringLiteral("4 · 联合 AF 与逐挡标定"));
    auto* afForm = form(af);
    afSearchMethod_ = new QComboBox(this); afSearchMethod_->setObjectName("optimizationAfSearchMethod");
    afSearchMethod_->addItem(QStringLiteral("斐波那契搜索"), "fibonacci");
    afSearchMethod_->addItem(QStringLiteral("全量程扫描（12→0）"), "full_scan");
    afForm->addRow(QStringLiteral("AF 搜索方法"), afSearchMethod_);
    af->addWidget(hint(QStringLiteral("全扫描逐档停稳评价全部 13 档；斐波那契依赖单峰假设。两种方法共用两锚点粗 AE 和最终细 AE。左右写入相同地址，取最近的粗 AE 锚点，等距离取短焦。新建 ROI 后均从完整区间重启。"), this));
    afTable_ = new QTableWidget(13, 2, this); afTable_->setObjectName("optimizationAfTable"); afTable_->setHorizontalHeaderLabels({QStringLiteral("Zoom 地址"), QStringLiteral("Focus 地址")}); afTable_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    QStringList rows;
    for (int i = 0; i < 13; ++i) { rows << QString::number(i); for (int col = 0; col < 2; ++col) { auto* s = new QSpinBox(afTable_); s->setRange(col == 0 ? 3835 : 3007, col == 0 ? 7235 : 9207); s->setValue(col == 0 ? autoimaging::defaultAfTable()[i].zoom : autoimaging::defaultAfTable()[i].focus); afTable_->setCellWidget(i, col, s); } }
    afTable_->setVerticalHeaderLabels(rows); afTable_->verticalHeader()->setDefaultSectionSize(42); afTable_->setMinimumHeight(290); af->addWidget(afTable_);
    af->addWidget(hint(QStringLiteral("逐挡标定清单（13 组 K1 / D1 / K2 / D2，共用固定 R / T）"), this));
    calibrationPath_ = new QLineEdit(this); calibrationPath_->setObjectName("afCalibrationManifest"); calibrationPath_->setPlaceholderText(QStringLiteral("选择 stereo-af-calibration JSON")); af->addWidget(calibrationPath_);
    auto* importCalibration = new QPushButton(QStringLiteral("选择标定清单并校验"), this); af->addWidget(importCalibration); auto* example = new QPushButton(QStringLiteral("导出标定清单模板"), this); af->addWidget(example);
    connect(importCalibration, &QPushButton::clicked, this, [this] {
        const auto path = QFileDialog::getOpenFileName(this, QStringLiteral("逐挡标定清单"), {}, QStringLiteral("JSON (*.json)")); if (path.isEmpty()) return;
        autoimaging::OptimizationParameters p; if (!collectParameters(&p)) return;
        autoimaging::AfCalibrations models; QString error;
        if (!autoimaging::loadAfCalibrations(path, p.af, &models, &error)) { QMessageBox::warning(this, QStringLiteral("标定无效"), error); return; }
        calibrationPath_->setText(path); QSettings().setValue("imaging/profile", QJsonDocument(profileObject()).toJson(QJsonDocument::Compact)); statusLabel_->setText(QStringLiteral("标定：13 个档位校验通过。"));
    });
    connect(example, &QPushButton::clicked, this, [this] {
        autoimaging::OptimizationParameters p; if (!collectParameters(&p)) return;
        const auto path = QFileDialog::getSaveFileName(this, QStringLiteral("导出标定清单模板"), "af-calibrations.json", QStringLiteral("JSON (*.json)")); if (path.isEmpty()) return;
        QString error; if (!autoimaging::saveAfCalibrationExample(path, p.af, &error)) QMessageBox::warning(this, QStringLiteral("导出失败"), error);
        else statusLabel_->setText(QStringLiteral("模板已导出；请填写实测标定文件与图像尺寸。"));
    });
    auto* fine = stage(QStringLiteral("5 · 细 AE 曝光优化")); auto* fineForm = form(fine); fineWindowSpin_ = integer(fineForm, QStringLiteral("AE 索引窗口跨度"), 328, 1, 65535);
    fine->addWidget(hint(QStringLiteral("固定最佳 AF 档位，在相应粗 AE 附近搜索。已有 ROI 时评价 ROI，否则评价全图；使用双方向 Brenner，左右等权平均。"), this));
    algorithms_ = new AlgorithmParameterPanel(this); algorithms_->showRoiStagesOnly(); stages_->addWidget(algorithms_); stageSelector_->addItem(QStringLiteral("6 · ROI 标志点检测与空间匹配"));
    auto* records = new QWidget(this); auto* recordsLayout = new QVBoxLayout(records);
    auto* recordActions = new QHBoxLayout;
    exportSamplesButton_ = new QPushButton(QStringLiteral("导出采样 CSV"), records);
    exportSamplesButton_->setObjectName("exportOptimizationSamples"); exportSamplesButton_->setEnabled(false);
    sampleCountLabel_ = new QLabel(QStringLiteral("已记录 0 次采样"), records);
    recordActions->addWidget(exportSamplesButton_); recordActions->addWidget(sampleCountLabel_, 1); recordsLayout->addLayout(recordActions);
    recordsLayout->addWidget(hint(QStringLiteral("本页会话内累积多次运行，包含粗 AE、AF、细 AE、重拍和失败记录；退出程序前请导出。ROI 重启前后的分数分属不同评价域。"), records));
    sampleTable_ = new QTableWidget(0, 9, records); sampleTable_->setObjectName("optimizationSamples");
    sampleTable_->setHorizontalHeaderLabels({QStringLiteral("运行 / 序号"), QStringLiteral("AF 方法"), QStringLiteral("阶段"), QStringLiteral("AF / AE"), QStringLiteral("评价域"), QStringLiteral("联合评分"), QStringLiteral("采样 ms"), QStringLiteral("状态"), QStringLiteral("运行结果")});
    sampleTable_->setEditTriggers(QAbstractItemView::NoEditTriggers); sampleTable_->setSelectionBehavior(QAbstractItemView::SelectRows);
    sampleTable_->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents); recordsLayout->addWidget(sampleTable_, 2);
    logEdit_ = new QPlainTextEdit(records); logEdit_->setReadOnly(true); logEdit_->setMaximumBlockCount(1200); recordsLayout->addWidget(logEdit_, 1);
    stages_->addWidget(records); stageSelector_->addItem(QStringLiteral("7 · 评价记录与 CSV"));
    connect(exportSamplesButton_, &QPushButton::clicked, this, &ImagingOptimizationWidget::exportSamples);
    profileControls_ = new QWidget(this); auto* profile = new QHBoxLayout(profileControls_); profile->setContentsMargins(0, 0, 0, 0);
    auto* load = new QPushButton(QStringLiteral("导入参数"), this); auto* save = new QPushButton(QStringLiteral("导出参数"), this); auto* defaults = new QPushButton(QStringLiteral("恢复默认"), this); profile->addWidget(load); profile->addWidget(save); profile->addWidget(defaults); layout->addWidget(profileControls_);
    connect(load, &QPushButton::clicked, this, &ImagingOptimizationWidget::loadProfile); connect(save, &QPushButton::clicked, this, &ImagingOptimizationWidget::saveProfile);
    connect(defaults, &QPushButton::clicked, this, [this] {
        const autoimaging::OptimizationParameters p;
#define OPT_PARAMETER(field, editor) editor->setValue(p.field);
#include "optimizationfields.inc"
#undef OPT_PARAMETER
        autoRoi_->setChecked(true); calibrationPath_->clear();
        afSearchMethod_->setCurrentIndex(0);
        for (int i = 0; i < 13; ++i) for (int c = 0; c < 2; ++c) qobject_cast<QSpinBox*>(afTable_->cellWidget(i, c))->setValue(c == 0 ? p.af[i].zoom : p.af[i].focus);
    });
    progressBar_ = new QProgressBar(this); progressBar_->setRange(0, 1); progressBar_->setValue(0); progressBar_->setTextVisible(false); progressBar_->setFixedHeight(6); layout->addWidget(progressBar_);
    statusLabel_ = hint(QStringLiteral("状态：请先连接左右相机、选择镜头，并导入逐挡标定。"), this); layout->addWidget(statusLabel_);
    connect(stageSelector_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int index) {
        profileControls_->setVisible(index != 5);
        statusLabel_->setVisible(index != 5);
    });
    for (int side = 0; side < 2; ++side) {
        if (!cameras_[side]) continue;
        connect(cameras_[side], &CameraController::deviceStateChanged, this, [this](bool) { updateUiState(); });
        connect(cameras_[side], &CameraController::frameReady, this, [this, side](const QImage& image, quint64, quint64) { if (frameBuffer_) frameBuffer_->submitFrame(side, image); });
        connect(cameras_[side], &CameraController::errorOccurred, this, [this](const QString& text) { if (running_) { appendLog(QStringLiteral("设备错误：") + text); requestStop(); } });
    }
    QString error; applyProfile(QJsonDocument::fromJson(QSettings().value("imaging/profile").toByteArray()).object(), &error); updateUiState();
}
ImagingOptimizationWidget::~ImagingOptimizationWidget() { stopTestAndWait(); }
void ImagingOptimizationWidget::setCameraControls(QWidget* controls) { deviceLayout_->insertWidget(0, controls); }
void ImagingOptimizationWidget::startOptimization() { startTest(); }
void ImagingOptimizationWidget::stopOptimization() { requestStop(); }
void ImagingOptimizationWidget::stopTestAndWait() {
    if (frameBuffer_) frameBuffer_->requestCancel();
    while (workerThread_ && workerThread_->isRunning()) { QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents, 20); if (workerThread_) workerThread_->wait(20); }
    if (workerThread_) finishThread(workerThread_);
}
void ImagingOptimizationWidget::scanLenses() {
    QString error; const auto devices = LensController::scanDevices(&error);
    for (int side = 0; side < 2; ++side) {
        const auto selected = lenses_[side]->currentData(); lenses_[side]->clear();
        for (const auto& device : devices) { lenses_[side]->addItem(QStringLiteral("%1 (#%2)").arg(device.serialNumber).arg(device.index), device.index); lenses_[side]->setItemData(lenses_[side]->count() - 1, device.serialNumber, Qt::UserRole + 1); }
        if (devices.isEmpty()) lenses_[side]->addItem(QStringLiteral("未发现镜头"));
        else { const int old = lenses_[side]->findData(selected); lenses_[side]->setCurrentIndex(old >= 0 ? old : qMin(side, devices.size() - 1)); }
    }
    statusLabel_->setText(error.isEmpty() ? QStringLiteral("发现 %1 个镜头；请选择对应左右相机的设备。").arg(devices.size()) : error); updateUiState();
}
void ImagingOptimizationWidget::startTest() {
    if (running_) return;
    autoimaging::OptimizationParameters p; if (!collectParameters(&p)) return;
    activeSides_ = cameras_[1] && cameras_[1]->isOpen() ? 2 : 1; QString error;
    auto reject = [&](const QString& text) { statusLabel_->setText(text); QMessageBox::warning(this, QStringLiteral("无法开始优化"), text); };
    if (!cameras_[0] || !cameras_[0]->isOpen() || (p.autoRoi && activeSides_ != 2)) { reject(QStringLiteral("自动 ROI 需要左右相机均已连接；全图调试至少需要左相机。")); return; }
    std::array<quint32, 2> indices{}; std::array<QString, 2> serials;
    for (int side = 0; side < activeSides_; ++side) {
        if (!lenses_[side]->currentData().isValid()) { reject(QStringLiteral("请选择两侧对应镜头。")); return; }
        indices[side] = lenses_[side]->currentData().toUInt(); serials[side] = lenses_[side]->currentData(Qt::UserRole + 1).toString();
    }
    if (activeSides_ == 2 && (indices[0] == indices[1] || cameras_[0]->serialNumber() == cameras_[1]->serialNumber())) { reject(QStringLiteral("左右必须选择不同的相机和镜头。")); return; }
    autoimaging::AfCalibrations models;
    if (p.autoRoi && !autoimaging::loadAfCalibrations(calibrationPath_->text(), p.af, &models, &error)) { reject(QStringLiteral("逐挡标定未通过：%1").arg(error)); stageSelector_->setCurrentIndex(3); return; }
    for (int side = 0; side < activeSides_; ++side) {
        const auto c = cameras_[side]->readParameters(&error);
        if (!error.isEmpty() || !c.exposure.available || !c.exposure.writable || p.ae.exposureMinUs < c.exposure.minimum || p.ae.exposureMaxUs > c.exposure.maximum) { reject(QStringLiteral("曝光范围必须落在两侧相机可写范围内。%1").arg(error)); return; }
        originalTrigger_[side] = c.triggerMode.currentValue; originalCapturing_[side] = cameras_[side]->isCapturing();
    }
    if (!prepareContinuousCapture(&error)) { restoreCapture(); reject(error); return; }
    frameBuffer_ = std::make_shared<OptimizationFrameBuffer>();
    auto* thread = new QThread(this); auto* worker = new ImagingOptimizationWorker(cameras_, activeSides_, indices, serials, p, algorithms_->settings(), std::move(models), frameBuffer_); worker->moveToThread(thread);
    workerThread_ = thread; running_ = true;
    logEdit_->clear(); roiStatus_->setText(QStringLiteral("ROI：尚未建立")); emit roiChanged({}, {}, -1);
    appendLog(QStringLiteral("开始优化：%1；%2；连续采集新帧配对，不保证严格同步。").arg(p.autoRoi ? QStringLiteral("双目自动 ROI") : QStringLiteral("全图调试"), afSearchMethod_->currentText()));
    statusLabel_->setText(QStringLiteral("状态：成像优化正在运行……")); progressBar_->setRange(0, 0); emit runningChanged(true); updateUiState();
    connect(thread, &QThread::started, worker, &ImagingOptimizationWorker::run);
    connect(worker, &ImagingOptimizationWorker::phaseChanged, this, [this](const QString& text) { statusLabel_->setText(text); appendLog(text); });
    connect(worker, &ImagingOptimizationWorker::evaluationReady, this, &ImagingOptimizationWidget::appendLog);
    connect(worker, &ImagingOptimizationWorker::sampleReady, this, &ImagingOptimizationWidget::appendSample);
    connect(worker, &ImagingOptimizationWorker::samplingFinished, this, &ImagingOptimizationWidget::finishSampling);
    connect(worker, &ImagingOptimizationWorker::roiChanged, this, [this](const QRect& left, const QRect& right, int index) { roiStatus_->setText(QStringLiteral("ROI 已启用 · AF[%1]\n左 %2×%3 · 右 %4×%5").arg(index).arg(left.width()).arg(left.height()).arg(right.width()).arg(right.height())); emit roiChanged(left, right, index); });
    connect(worker, &ImagingOptimizationWorker::succeeded, this, [this](const QString& text) { statusLabel_->setText(QStringLiteral("状态：完成")); appendLog(text); progressBar_->setRange(0, 1); progressBar_->setValue(1); emit summaryReady(text); });
    auto ended = [this](const QString& text) { statusLabel_->setText(text); appendLog(text); progressBar_->setRange(0, 1); progressBar_->setValue(0); emit summaryReady(text); };
    connect(worker, &ImagingOptimizationWorker::failed, this, [ended](const QString& text) { ended(QStringLiteral("优化失败：") + text); }); connect(worker, &ImagingOptimizationWorker::cancelled, this, ended);
    connect(worker, &ImagingOptimizationWorker::optimized, this, &ImagingOptimizationWidget::resultReady);
    connect(worker, &ImagingOptimizationWorker::finished, thread, &QThread::quit);
    connect(thread, &QThread::finished, worker, &QObject::deleteLater);
    connect(thread, &QThread::finished, this, [this, thread] { finishThread(thread); }); thread->start();
}
void ImagingOptimizationWidget::requestStop() { if (frameBuffer_) { statusLabel_->setText(QStringLiteral("正在停止，等待当前镜头动作返回……")); frameBuffer_->requestCancel(); } }
bool ImagingOptimizationWidget::prepareContinuousCapture(QString* error) {
    for (int side = 0; side < activeSides_; ++side) {
        capturePrepared_[side] = true; auto* c = cameras_[side];
        if (originalTrigger_[side].compare("Off", Qt::CaseInsensitive) != 0) { c->stopCapture(); if (!c->setTriggerMode("Off", error)) return false; }
        if (!c->isCapturing() && !c->startCapture(error)) return false;
    } return true;
}
void ImagingOptimizationWidget::restoreCapture() {
    for (int side = 0; side < 2; ++side) {
        if (!capturePrepared_[side]) continue; capturePrepared_[side] = false; auto* c = cameras_[side]; if (!c || !c->isOpen()) continue;
        c->stopCapture(); QString error;
        if ((!originalTrigger_[side].isEmpty() && !c->setTriggerMode(originalTrigger_[side], &error)) || (originalCapturing_[side] && !c->startCapture(&error))) { appendLog(QStringLiteral("恢复采集失败：") + error); statusLabel_->setText(QStringLiteral("恢复采集失败：") + error); }
    }
}
void ImagingOptimizationWidget::appendLog(const QString& message) { logEdit_->appendPlainText(QStringLiteral("[%1] %2").arg(QDateTime::currentDateTime().toString("HH:mm:ss.zzz"), message)); }
void ImagingOptimizationWidget::appendSample(const QJsonObject& sample) {
    samples_.append(sample);
    const int row = sampleTable_->rowCount(); sampleTable_->insertRow(row);
    const QString method = sample.value("af_method").toString() == "full_scan" ? QStringLiteral("全扫描") : QStringLiteral("斐波那契");
    const QString domain = sample.value("score_domain").toString() == "roi" ? QStringLiteral("ROI") : QStringLiteral("全图");
    const QMap<QString, QString> phaseNames{{"coarse_ae_short", QStringLiteral("短焦粗 AE")}, {"coarse_ae_tele", QStringLiteral("长焦粗 AE")}, {"af", QStringLiteral("联合 AF")}, {"fine_ae", QStringLiteral("细 AE")}, {"final_check", QStringLiteral("最终确认")}};
    const QMap<QString, QString> stateNames{{"ok", QStringLiteral("有效")}, {"roi_discovered_restart", QStringLiteral("建立 ROI，重启")}, {"failed", QStringLiteral("失败")}, {"cancelled", QStringLiteral("取消")}};
    const QStringList values{
        sample.value("run_id").toString().left(8) + " / " + QString::number(sample.value("sample_index").toInt()),
        method, phaseNames.value(sample.value("phase").toString(), sample.value("phase").toString()),
        QStringLiteral("%1 / %2").arg(sample.value("af_index").toInt()).arg(sample.value("ae_index").toInt()),
        domain, sample.contains("joint_score") ? QString::number(sample.value("joint_score").toDouble(), 'g', 10) : QString(),
        QString::number(sample.value("sample_ms").toDouble(), 'f', 0), stateNames.value(sample.value("sample_status").toString(), sample.value("sample_status").toString()), QStringLiteral("运行中")};
    for (int col = 0; col < values.size(); ++col) {
        auto* item = new QTableWidgetItem(values[col]);
        item->setToolTip(sample.value("error").toString()); sampleTable_->setItem(row, col, item);
    }
    sampleTable_->scrollToBottom();
    sampleCountLabel_->setText(QStringLiteral("已记录 %1 次采样").arg(samples_.size()));
    exportSamplesButton_->setEnabled(!running_);
}
void ImagingOptimizationWidget::finishSampling(const QString& runId, const QString& outcome, qint64 elapsedMs) {
    const QString text = outcome == "succeeded" ? QStringLiteral("完成") : outcome == "cancelled" ? QStringLiteral("已取消") : QStringLiteral("失败");
    for (int row = 0; row < samples_.size(); ++row) {
        if (samples_[row].value("run_id").toString() != runId) continue;
        samples_[row].insert("run_status", outcome); samples_[row].insert("run_elapsed_ms", double(elapsedMs));
        sampleTable_->item(row, 8)->setText(text);
    }
    appendLog(QStringLiteral("本次运行总耗时 %1 ms（含初始化与最终回位）；采样记录已保留。").arg(elapsedMs));
}
void ImagingOptimizationWidget::exportSamples() {
    if (running_ || samples_.isEmpty()) return;
    QString path = QFileDialog::getSaveFileName(this, QStringLiteral("导出成像优化采样记录"),
        QStringLiteral("imaging-samples-%1.csv").arg(QDateTime::currentDateTime().toString("yyyyMMdd-HHmmss")), QStringLiteral("CSV (*.csv)"));
    if (path.isEmpty()) return;
    if (!path.endsWith(".csv", Qt::CaseInsensitive)) path += ".csv";
    QString error;
    if (!optimizationlog::writeCsv(path, samples_, &error)) {
        QMessageBox::warning(this, QStringLiteral("导出失败"), error); return;
    }
    appendLog(QStringLiteral("已导出 %1 次采样：%2").arg(samples_.size()).arg(path));
    statusLabel_->setText(QStringLiteral("采样 CSV 已导出：%1").arg(path));
}
void ImagingOptimizationWidget::updateUiState() {
    if (!stages_ || !profileControls_) return;
    for (int i = 0; i < stages_->count() - 1; ++i) stages_->widget(i)->setEnabled(!running_);
    profileControls_->setEnabled(!running_);
    exportSamplesButton_->setEnabled(!running_ && !samples_.isEmpty());
    const bool ready = !running_ && cameras_[0] && cameras_[0]->isOpen() && lenses_[0]->currentData().isValid()
        && (!autoRoi_->isChecked() || (cameras_[1] && cameras_[1]->isOpen() && lenses_[1]->currentData().isValid()));
    emit availabilityChanged(ready);
}
void ImagingOptimizationWidget::finishThread(QThread* thread) {
    if (workerThread_ != thread) return;
    frameBuffer_.reset(); workerThread_ = nullptr; running_ = false; restoreCapture(); emit runningChanged(false); updateUiState(); thread->deleteLater();
}
bool ImagingOptimizationWidget::collectParameters(autoimaging::OptimizationParameters* p) {
#define OPT_PARAMETER(field, editor) p->field = static_cast<decltype(p->field)>(editor->value());
#include "optimizationfields.inc"
#undef OPT_PARAMETER
    p->autoRoi = autoRoi_->isChecked();
    p->afSearchMethod = afSearchMethod_->currentData().toString() == "full_scan"
        ? autoimaging::AfSearchMethod::FullScan : autoimaging::AfSearchMethod::Fibonacci;
    for (int i = 0; i < 13; ++i) p->af[i] = {qobject_cast<QSpinBox*>(afTable_->cellWidget(i, 0))->value(), qobject_cast<QSpinBox*>(afTable_->cellWidget(i, 1))->value()};
    if (!autoimaging::validateOptimizationParameters(*p)) { QMessageBox::warning(this, QStringLiteral("参数无效"), QStringLiteral("请检查曝光、光圈范围，并确保短焦锚点 < 长焦锚点。")); return false; }
    QSettings().setValue("imaging/profile", QJsonDocument(profileObject()).toJson(QJsonDocument::Compact)); return true;
}
QJsonObject ImagingOptimizationWidget::profileObject() const {
    QJsonObject object{{"schemaVersion", 3}, {"kind", "imaging-optimization"}, {"autoRoi", autoRoi_->isChecked()}, {"calibrationManifest", calibrationPath_->text()}, {"afSearchMethod", afSearchMethod_->currentData().toString()}};
#define OPT_PARAMETER(field, editor) object.insert(QStringLiteral(#field), editor->value());
#include "optimizationfields.inc"
#undef OPT_PARAMETER
    QJsonArray table; for (int i = 0; i < 13; ++i) table.append(QJsonArray{qobject_cast<QSpinBox*>(afTable_->cellWidget(i, 0))->value(), qobject_cast<QSpinBox*>(afTable_->cellWidget(i, 1))->value()}); object.insert("afTable", table); return object;
}
bool ImagingOptimizationWidget::applyProfile(const QJsonObject& object, QString* error) {
    const int version = object.value("schemaVersion").toInt(-1);
    if ((version != 1 && version != 2 && version != 3) || object.value("kind").toString() != "imaging-optimization") { *error = QStringLiteral("参数文件格式不正确"); return false; }
    autoimaging::OptimizationParameters candidate; QJsonObject migrated = object;
    if (version == 1) { migrated.insert("roiPaddingPixels", candidate.roiPaddingPixels); migrated.insert("roiPaddingRatio", candidate.roiPaddingRatio); }
#define OPT_PARAMETER(field, editor) \
    { const auto value = migrated.value(QStringLiteral(#field)); const double v = value.toDouble(); \
      if (!value.isDouble() || !std::isfinite(v) || v < editor->minimum() || v > editor->maximum() || (std::is_integral<decltype(candidate.field)>::value && std::floor(v) != v)) { *error = QStringLiteral("无效参数：" #field); return false; } candidate.field = static_cast<decltype(candidate.field)>(v); }
#include "optimizationfields.inc"
#undef OPT_PARAMETER
    if (version >= 2 && (!object.value("autoRoi").isBool() || !object.value("calibrationManifest").isString())) { *error = QStringLiteral("ROI 配置缺失"); return false; }
    const QString afMethod = version >= 3 ? object.value("afSearchMethod").toString() : QStringLiteral("fibonacci");
    if (afMethod != "fibonacci" && afMethod != "full_scan") { *error = QStringLiteral("AF 搜索方法无效"); return false; }
    candidate.afSearchMethod = afMethod == "full_scan" ? autoimaging::AfSearchMethod::FullScan : autoimaging::AfSearchMethod::Fibonacci;
    const auto table = object.value("afTable").toArray(); if (table.size() != 13) { *error = QStringLiteral("AF 表必须有 13 行"); return false; }
    for (int i = 0; i < 13; ++i) {
        const auto row = table[i].toArray(); if (row.size() != 2) { *error = QStringLiteral("AF 行无效"); return false; }
        for (const auto& value : row) { const double v = value.toDouble(); if (!value.isDouble() || !std::isfinite(v) || v < 0 || v > 65535 || std::floor(v) != v) { *error = QStringLiteral("AF 地址无效"); return false; } }
        candidate.af[i] = {row[0].toInt(), row[1].toInt()};
    }
    if (!autoimaging::validateOptimizationParameters(candidate)) { *error = QStringLiteral("参数间约束无效"); return false; }
#define OPT_PARAMETER(field, editor) editor->setValue(candidate.field);
#include "optimizationfields.inc"
#undef OPT_PARAMETER
    for (int i = 0; i < 13; ++i) for (int col = 0; col < 2; ++col) qobject_cast<QSpinBox*>(afTable_->cellWidget(i, col))->setValue(col == 0 ? candidate.af[i].zoom : candidate.af[i].focus);
    afSearchMethod_->setCurrentIndex(afSearchMethod_->findData(afMethod));
    autoRoi_->setChecked(version >= 2 ? object.value("autoRoi").toBool() : true); calibrationPath_->setText(object.value("calibrationManifest").toString()); return true;
}
void ImagingOptimizationWidget::loadProfile() {
    const auto path = QFileDialog::getOpenFileName(this, QStringLiteral("导入成像优化参数"), {}, QStringLiteral("JSON (*.json)")); if (path.isEmpty()) return;
    QFile file(path); QString error;
    if (!file.open(QIODevice::ReadOnly) || !applyProfile(QJsonDocument::fromJson(file.readAll()).object(), &error)) QMessageBox::warning(this, QStringLiteral("导入失败"), error.isEmpty() ? file.errorString() : error);
}
void ImagingOptimizationWidget::saveProfile() {
    autoimaging::OptimizationParameters p; if (!collectParameters(&p)) return;
    const auto path = QFileDialog::getSaveFileName(this, QStringLiteral("导出成像优化参数"), "imaging-optimization.json", QStringLiteral("JSON (*.json)")); if (path.isEmpty()) return;
    QSaveFile file(path); const auto bytes = QJsonDocument(profileObject()).toJson();
    if (!file.open(QIODevice::WriteOnly) || file.write(bytes) != bytes.size() || !file.commit()) QMessageBox::warning(this, QStringLiteral("导出失败"), file.errorString());
}
