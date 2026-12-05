#include "imagingoptimizationpage.h"
#include "imagingoptimizationwidget.h"
#include "cameracontroller.h"
#include "roiimageview.h"
#include <QComboBox>
#include <QHideEvent>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QResizeEvent>
#include <QShowEvent>
#include <QSplitter>
#include "pagescrollarea.h"
#include <QVBoxLayout>
ImagingOptimizationPage::ImagingOptimizationPage(QWidget* parent) : QWidget(parent) {
    setObjectName("imagingOptimizationPage");
    for (auto& camera : cameras_) camera = new CameraController(this);
    auto* scrollArea = new PageScrollArea(this);
    auto* layout = static_cast<QVBoxLayout*>(scrollArea->widget()->layout()); layout->setContentsMargins(20, 18, 20, 18); layout->setSpacing(12);
    auto* title = new QLabel(QStringLiteral("成像优化模块"), this); title->setObjectName("pageTitle");
    auto* toolbar = new QHBoxLayout;
    auto* start = new QPushButton(QStringLiteral("开始优化"), this); start->setObjectName("primaryButton"); start->setEnabled(false);
    auto* stop = new QPushButton(QStringLiteral("停止优化"), this); stop->setEnabled(false);
    toolbar->addWidget(title); toolbar->addStretch(); toolbar->addWidget(start); toolbar->addWidget(stop); layout->addLayout(toolbar);
    auto* hint = new QLabel(QStringLiteral("粗 AE → 自动 ROI 适应 → 联合 AF → 细 AE。左右等权评价，ROI 随 AF 档位的实测内参变化。"), this); hint->setWordWrap(true); layout->addWidget(hint);
    auto* splitter = new QSplitter(Qt::Horizontal, this); splitter->setChildrenCollapsible(false);
    auto* view = new QWidget(splitter); auto* vl = new QVBoxLayout(view); vl->setContentsMargins(0, 0, 0, 0); vl->setSpacing(12);
    previewSplitter_ = new QSplitter(Qt::Vertical, view); previewSplitter_->setChildrenCollapsible(false); vl->addWidget(previewSplitter_, 1);
    for (int side = 0; side < 2; ++side) {
        auto* preview = new QWidget(previewSplitter_); auto* pl = new QVBoxLayout(preview); pl->setContentsMargins(0, 0, 0, 0); pl->setSpacing(6);
        frameLabels_[side] = new QLabel(side == 0 ? QStringLiteral("左相机 · 未连接") : QStringLiteral("右相机 · 未连接"), preview); frameLabels_[side]->setWordWrap(true); pl->addWidget(frameLabels_[side]);
        images_[side] = new RoiImageView(preview); images_[side]->setObjectName(side == 0 ? "optimizationLeftPreview" : "optimizationRightPreview"); images_[side]->setSelectionEnabled(false); images_[side]->setMinimumSize(200, 120); images_[side]->setPlaceholderText(side == 0 ? QStringLiteral("左相机实时预览 / ROI") : QStringLiteral("右相机实时预览 / ROI")); pl->addWidget(images_[side], 1);
    }
    result_ = new QLabel(QStringLiteral("优化结果：尚未运行"), view); result_->setWordWrap(true); result_->setObjectName("resultSummary"); vl->addWidget(result_);
    optimization_ = new ImagingOptimizationWidget(cameras_[0], cameras_[1], splitter); optimization_->setMinimumWidth(360);
    splitter->addWidget(view); splitter->addWidget(optimization_); splitter->setStretchFactor(0, 3); splitter->setStretchFactor(1, 2); splitter->setSizes({760, 440}); layout->addWidget(splitter, 1);
    status_ = new QLabel(QStringLiteral("请在“连接设备与取帧”中连接设备。"), this); status_->setWordWrap(true); layout->addWidget(status_);
    auto* controls = new QWidget; auto* cl = new QVBoxLayout(controls); cl->setContentsMargins(0, 0, 0, 0); cl->setSpacing(12);
    scan_ = new QPushButton(QStringLiteral("扫描相机"), controls); cl->addWidget(scan_); connect(scan_, &QPushButton::clicked, this, &ImagingOptimizationPage::scanCameras);
    for (int side = 0; side < 2; ++side) {
        cl->addWidget(new QLabel(side == 0 ? QStringLiteral("左相机") : QStringLiteral("右相机"), controls));
        selectors_[side] = new QComboBox(controls); selectors_[side]->setMinimumContentsLength(10); selectors_[side]->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon); cl->addWidget(selectors_[side]);
        auto* buttons = new QHBoxLayout; connects_[side] = new QPushButton(QStringLiteral("连接"), controls); previews_[side] = new QPushButton(QStringLiteral("开始预览"), controls); previews_[side]->setEnabled(false); buttons->addWidget(connects_[side]); buttons->addWidget(previews_[side]); cl->addLayout(buttons);
        connect(connects_[side], &QPushButton::clicked, this, [this, side] { toggleCamera(side); });
        connect(previews_[side], &QPushButton::clicked, this, [this, side] { auto* c = cameras_[side]; if (c->isCapturing()) { c->stopCapture(); return; } QString error; if (!c->setTriggerMode("Off", &error) || !c->startCapture(&error)) status_->setText(error); });
        connect(cameras_[side], &CameraController::frameReady, this, [this, side](const QImage& frame, quint64 id, quint64) {
            images_[side]->updateImagePreservingSelection(QPixmap::fromImage(frame)); frameLabels_[side]->setText(QStringLiteral("%1 · 帧 %2 · %3×%4").arg(side == 0 ? QStringLiteral("左相机") : QStringLiteral("右相机")).arg(id).arg(frame.width()).arg(frame.height()));
        });
        connect(cameras_[side], &CameraController::captureStateChanged, this, [this, side](bool active) { previews_[side]->setText(active ? QStringLiteral("停止预览") : QStringLiteral("开始预览")); });
        connect(cameras_[side], &CameraController::errorOccurred, this, [this](const QString& text) { status_->setText(QStringLiteral("设备错误：") + text); });
        connect(cameras_[side], &CameraController::deviceStateChanged, this, [this, side](bool open) {
            connects_[side]->setText(open ? QStringLiteral("断开") : QStringLiteral("连接")); previews_[side]->setEnabled(open && !optimization_->isRunning());
            if (!open) { images_[side]->setImage(QPixmap()); frameLabels_[side]->setText(side == 0 ? QStringLiteral("左相机 · 未连接") : QStringLiteral("右相机 · 未连接")); }
        });
    }
    optimization_->setCameraControls(controls);
    scrollArea->setWorkspace(splitter, {440, 600});
    connect(start, &QPushButton::clicked, optimization_, &ImagingOptimizationWidget::startOptimization); connect(stop, &QPushButton::clicked, optimization_, &ImagingOptimizationWidget::stopOptimization);
    connect(optimization_, &ImagingOptimizationWidget::availabilityChanged, start, &QPushButton::setEnabled); connect(optimization_, &ImagingOptimizationWidget::runningChanged, stop, &QPushButton::setEnabled);
    connect(optimization_, &ImagingOptimizationWidget::runningChanged, this, [this](bool running) {
        scan_->setEnabled(!running); for (int s = 0; s < 2; ++s) { connects_[s]->setEnabled(!running); selectors_[s]->setEnabled(!running); previews_[s]->setEnabled(!running && cameras_[s]->isOpen()); }
        if (running) result_->setText(QStringLiteral("优化进行中……"));
    });
    connect(optimization_, &ImagingOptimizationWidget::summaryReady, result_, &QLabel::setText);
    connect(optimization_, &ImagingOptimizationWidget::roiChanged, this, [this](const QRect& left, const QRect& right, int index) { images_[0]->setSelectedImageRoi(left); images_[1]->setSelectedImageRoi(right); status_->setText(index < 0 ? QStringLiteral("ROI 等待双目完整匹配") : QStringLiteral("ROI 已适应 AF[%1] · 左 %2×%3 · 右 %4×%5").arg(index).arg(left.width()).arg(left.height()).arg(right.width()).arg(right.height())); });
}
ImagingOptimizationPage::~ImagingOptimizationPage() { releaseDevices(); }
void ImagingOptimizationPage::releaseDevices() { optimization_->stopTestAndWait(); for (auto* c : cameras_) { c->setSaveEnabled(false); c->stopCapture(); c->closeDevice(); } }
void ImagingOptimizationPage::hideEvent(QHideEvent* event) { if (!event->spontaneous()) { releaseDevices(); status_->setText(QStringLiteral("已离开成像优化模块，设备已释放。")); } QWidget::hideEvent(event); }
void ImagingOptimizationPage::showEvent(QShowEvent* event) {
    QWidget::showEvent(event);
    if (!cameras_[0]->isOpen() && !cameras_[1]->isOpen()) status_->setText(QStringLiteral("请在“连接设备与取帧”中连接设备。"));
}
void ImagingOptimizationPage::resizeEvent(QResizeEvent* event) { QWidget::resizeEvent(event); previewSplitter_->setOrientation(width() >= 800 ? Qt::Horizontal : Qt::Vertical); }
void ImagingOptimizationPage::scanCameras() {
    QString error; const auto devices = cameras_[0]->scanDevices(1000, &error);
    for (int s = 0; s < 2; ++s) { const auto old = cameras_[s]->isOpen() ? cameras_[s]->serialNumber() : selectors_[s]->currentData().toString(); selectors_[s]->clear(); for (const auto& d : devices) selectors_[s]->addItem(d.displayName, d.serialNumber); const int index = selectors_[s]->findData(old); selectors_[s]->setCurrentIndex(index >= 0 ? index : qMin(s, devices.size() - 1)); }
    status_->setText(error.isEmpty() ? QStringLiteral("发现 %1 台相机").arg(devices.size()) : error);
}
void ImagingOptimizationPage::toggleCamera(int side) {
    auto* c = cameras_[side]; if (c->isOpen()) { optimization_->stopTestAndWait(); c->setSaveEnabled(false); c->stopCapture(); c->closeDevice(); status_->setText(QStringLiteral("相机已断开")); return; }
    const auto serial = selectors_[side]->currentData().toString(); if (serial.isEmpty()) { status_->setText(QStringLiteral("请先扫描并选择相机")); return; }
    if (cameras_[1 - side]->isOpen() && cameras_[1 - side]->serialNumber() == serial) { status_->setText(QStringLiteral("左右不能选择同一相机")); return; }
    QString error; if (!c->openDevice(serial, &error)) { status_->setText(error); return; }
    result_->setText(QStringLiteral("当前设备尚未优化")); status_->setText(QStringLiteral("相机已连接；请配置对应镜头与逐挡标定。"));
}
