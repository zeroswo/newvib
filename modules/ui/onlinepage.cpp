#include "onlinepage.h"

#include "onlineworkflow.h"
#include "roiimageview.h"

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QFrame>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QList>
#include <QPixmap>
#include <QProgressBar>
#include <QPushButton>
#include <QResizeEvent>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QSpinBox>
#include <QStackedWidget>
#include <QStringList>
#include <QTextDocument>
#include <QTextEdit>
#include <QVariant>
#include <QVBoxLayout>

#include <algorithm>

namespace {

void refillPortCombo(QComboBox *combo, const QStringList &portNames, const QString &preferredPort)
{
    combo->clear();
    for (const QString &portName : portNames) {
        combo->addItem(portName, portName);
    }

    // 设备刚刚掉线时仍保留原串口名，便于排查和重新连接。
    if (!preferredPort.isEmpty() && combo->findData(preferredPort) < 0) {
        combo->addItem(preferredPort + QStringLiteral("（当前）"), preferredPort);
    }

    if (combo->count() == 0) {
        combo->addItem(QStringLiteral("未发现串口"), QString());
        return;
    }

    const int preferredIndex = combo->findData(preferredPort);
    combo->setCurrentIndex(preferredIndex >= 0 ? preferredIndex : 0);
}

void refillCameraCombo(QComboBox *combo,
                       const QVector<OnlineCameraDeviceInfo> &devices,
                       const QString &preferredSerial,
                       bool preserveMissingDevice)
{
    const QSignalBlocker blocker(combo);
    combo->clear();

    for (const OnlineCameraDeviceInfo &device : devices) {
        QString displayName = device.modelName;
        if (displayName.isEmpty()) {
            displayName = device.displayName;
        }
        if (displayName.isEmpty()) {
            displayName = QStringLiteral("Galaxy 相机");
        }
        displayName += QStringLiteral(" | SN: %1").arg(device.serialNumber);
        if (!device.ipAddress.isEmpty()) {
            displayName += QStringLiteral(" | IP: %1").arg(device.ipAddress);
        }
        combo->addItem(displayName, device.serialNumber);
    }

    if (preserveMissingDevice
        && !preferredSerial.isEmpty()
        && combo->findData(preferredSerial) < 0) {
        combo->addItem(QStringLiteral("已打开 | SN: %1").arg(preferredSerial), preferredSerial);
    }

    if (combo->count() == 0) {
        combo->addItem(QStringLiteral("未发现相机"), QString());
        return;
    }

    const int preferredIndex = combo->findData(preferredSerial);
    combo->setCurrentIndex(preferredIndex >= 0 ? preferredIndex : 0);
}

constexpr int lensSerialRole = Qt::UserRole + 1;

void refillLensCombo(QComboBox *combo,
                     const QVector<OnlineLensDeviceInfo> &devices,
                     bool hasPreferredDevice,
                     bool preserveMissingDevice,
                     quint32 preferredIndex,
                     const QString &preferredSerial)
{
    const QSignalBlocker blocker(combo);
    combo->clear();

    for (const OnlineLensDeviceInfo &device : devices) {
        const QString serial = device.serialNumber.isEmpty()
            ? QStringLiteral("未知序列号") : device.serialNumber;
        combo->addItem(QStringLiteral("CP2112 #%1 | SN: %2").arg(device.index).arg(serial),
                       QVariant::fromValue(device.index));
        combo->setItemData(combo->count() - 1, serial, lensSerialRole);
    }

    int preferredComboIndex = hasPreferredDevice
        ? combo->findData(QVariant::fromValue(preferredIndex)) : -1;
    if (preserveMissingDevice && preferredComboIndex < 0) {
        combo->addItem(QStringLiteral("已打开 CP2112 #%1 | SN: %2")
                           .arg(preferredIndex)
                           .arg(preferredSerial),
                       QVariant::fromValue(preferredIndex));
        combo->setItemData(combo->count() - 1, preferredSerial, lensSerialRole);
        preferredComboIndex = combo->count() - 1;
    }

    if (combo->count() == 0) {
        combo->addItem(QStringLiteral("未发现镜头控制器"), QVariant());
        return;
    }
    combo->setCurrentIndex(preferredComboIndex >= 0 ? preferredComboIndex : 0);
}

void refillStringCombo(QComboBox *combo,
                       const QStringList &values,
                       const QString &preferredValue,
                       const QString &emptyText,
                       bool excludeSoftware = false)
{
    const QSignalBlocker blocker(combo);
    combo->clear();
    for (const QString &value : values) {
        if (excludeSoftware && value.compare(QStringLiteral("Software"), Qt::CaseInsensitive) == 0) {
            continue;
        }
        combo->addItem(value, value);
    }

    if (combo->count() == 0) {
        combo->addItem(emptyText, QString());
        return;
    }
    const int preferredIndex = combo->findData(preferredValue);
    combo->setCurrentIndex(preferredIndex >= 0 ? preferredIndex : 0);
}

bool containsValue(const QStringList &values, const QString &wanted)
{
    for (const QString &value : values) {
        if (value.compare(wanted, Qt::CaseInsensitive) == 0) {
            return true;
        }
    }
    return false;
}

void setSpinRangeKeepingValue(QSpinBox *spin, int minimum, int maximum)
{
    const int oldValue = spin->value();
    const QSignalBlocker blocker(spin);
    spin->setRange(minimum, maximum);
    spin->setValue(std::max(minimum, std::min(maximum, oldValue)));
}

} // namespace

OnlinePage::OnlinePage(QWidget *parent)
    : QWidget(parent)
    , workflow_(new OnlineWorkflow(this))
{
    auto *outerLayout = new QVBoxLayout(this);
    outerLayout->setContentsMargins(0, 0, 0, 0);

    auto *scrollArea = new QScrollArea(this);
    scrollArea->setWidgetResizable(true);
    scrollArea->setFrameShape(QFrame::NoFrame);
    outerLayout->addWidget(scrollArea);

    auto *content = new QWidget(scrollArea);
    content->setMinimumWidth(1660);

    auto *rootLayout = new QVBoxLayout(content);
    rootLayout->setContentsMargins(40, 32, 40, 28);
    rootLayout->setSpacing(16);

    // 标题栏中的单个按钮只切换上半区，下方双图像区始终保持原位置和伸缩比例。
    auto *titleLayout = new QHBoxLayout;
    auto *title = new QLabel(QStringLiteral("在线测量"), content);
    title->setStyleSheet(QStringLiteral("font-size: 26px; font-weight: 600; color: #1f2933;"));
    titleLayout->addWidget(title);
    titleLayout->addStretch();

    modeLabel_ = new QLabel(QStringLiteral("当前调整：相机和镜头"), content);
    modeLabel_->setStyleSheet(QStringLiteral("color: #52606d;"));
    titleLayout->addWidget(modeLabel_);

    modeSwitchButton_ = new QPushButton(QStringLiteral("切换到：同步器和云台"), content);
    modeSwitchButton_->setMinimumSize(230, 42);
    modeSwitchButton_->setAccessibleName(QStringLiteral("切换在线测量上半区控制面板"));
    titleLayout->addWidget(modeSwitchButton_);
    rootLayout->addLayout(titleLayout);

    controlStack_ = new QStackedWidget(content);
    controlStack_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
    controlStack_->addWidget(createCameraLensPanel(controlStack_));
    controlStack_->addWidget(createSerialControlPanel(controlStack_));
    rootLayout->addWidget(controlStack_);

    // 双路图像显示不属于切换栈，切换硬件控制页时不会被隐藏或重新创建。
    auto *previewBox = new QGroupBox(QStringLiteral("双路采集画面"), content);
    auto *previewLayout = new QGridLayout(previewBox);
    previewLayout->setContentsMargins(16, 20, 16, 16);
    previewLayout->setSpacing(16);

    previewLayout->addWidget(new QLabel(QStringLiteral("左相机（可拖框选择 ROI）"), previewBox), 0, 0);
    previewLayout->addWidget(new QLabel(QStringLiteral("右相机（可拖框选择 ROI）"), previewBox), 0, 1);
    leftPreviewView_ = new RoiImageView(previewBox);
    rightPreviewView_ = new RoiImageView(previewBox);
    leftPreviewView_->setPlaceholderText(QStringLiteral("左相机预览"));
    rightPreviewView_->setPlaceholderText(QStringLiteral("右相机预览"));
    leftPreviewView_->setAccessibleName(QStringLiteral("左相机预览与 ROI 选择区"));
    rightPreviewView_->setAccessibleName(QStringLiteral("右相机预览与 ROI 选择区"));
    const QList<RoiImageView *> previewViews = {leftPreviewView_, rightPreviewView_};
    for (int i = 0; i < previewViews.size(); ++i) {
        RoiImageView *view = previewViews.at(i);
        view->setMinimumSize(680, 430);
        view->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
        previewLayout->addWidget(view, 1, i);
    }
    previewLayout->setColumnStretch(0, 1);
    previewLayout->setColumnStretch(1, 1);
    rootLayout->addWidget(previewBox, 1);

    statusLabel_ = new QLabel(
        QStringLiteral("状态：请扫描并打开左右相机与镜头，然后设置参数和存图目录。"), content);
    statusLabel_->setWordWrap(true);
    statusLabel_->setStyleSheet(QStringLiteral("color: #52606d; line-height: 1.5;"));
    rootLayout->addWidget(statusLabel_);

    content->setStyleSheet(QStringLiteral(
        "QGroupBox { font-size: 16px; font-weight: 600; color: #1f2933; }"
        "QLabel, QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox, QTextEdit { font-size: 15px; }"
        "QPushButton { font-size: 15px; padding: 7px 12px; }"));

    scrollArea->setWidget(content);

    connect(modeSwitchButton_, &QPushButton::clicked,
            this, &OnlinePage::switchControlPanel);

    connect(workflow_, &OnlineWorkflow::gimbalConnectionChanged,
            this, &OnlinePage::updateGimbalConnectionUi);
    connect(workflow_, &OnlineWorkflow::gimbalPanAngleReceived, this, [this](double degrees) {
        currentPanLabel_->setText(QString::number(degrees, 'f', 2) + QStringLiteral("°"));
    });
    connect(workflow_, &OnlineWorkflow::gimbalTiltAngleReceived, this, [this](double degrees) {
        currentTiltLabel_->setText(QString::number(degrees, 'f', 2) + QStringLiteral("°"));
    });

    connect(workflow_, &OnlineWorkflow::synchronizerConnectionChanged,
            this, &OnlinePage::updateSynchronizerConnectionUi);
    connect(workflow_, &OnlineWorkflow::cameraDeviceStateChanged, this,
            [this](OnlineWorkflow::CameraSide side, bool open) {
        invalidateAutoFocusResult();
        if (!open) {
            if (side == OnlineWorkflow::CameraSide::Left) {
                leftLastFrame_ = QImage();
                updatePreview(leftPreviewView_, leftLastFrame_, QStringLiteral("左相机预览"));
            } else {
                rightLastFrame_ = QImage();
                updatePreview(rightPreviewView_, rightLastFrame_, QStringLiteral("右相机预览"));
            }
        }
        refreshCameraParameterUi();
        updateCameraConnectionUi();
    });
    connect(workflow_, &OnlineWorkflow::cameraCaptureStateChanged,
            this, [this](OnlineWorkflow::CameraSide, bool) { updateCameraConnectionUi(); });
    connect(workflow_, &OnlineWorkflow::cameraFrameReady, this,
            [this](OnlineWorkflow::CameraSide side,
                   const QImage &image,
                   quint64 frameId,
                   quint64 timestamp) {
        handleCameraFrame(side == OnlineWorkflow::CameraSide::Left,
                          image,
                           frameId,
                           timestamp);
    });
    connect(workflow_, &OnlineWorkflow::lensDeviceStateChanged, this,
            [this](OnlineWorkflow::CameraSide, bool) {
        invalidateAutoFocusResult();
        refreshLensParameterUi();
        updateCameraConnectionUi();
    });
    connect(workflow_, &OnlineWorkflow::lensParametersChanged, this,
            [this](OnlineWorkflow::CameraSide, const OnlineLensParameterSnapshot &) {
        // 镜头移动后重新检查能力快照；参数框仍表示“下一次要应用的目标值”。
        // 自动对焦工作线程正在独占镜头时，主线程不同时读控制器状态。
        if (!workflow_->isAutoFocusActive()) {
            refreshLensParameterUi();
        }
        updateCameraConnectionUi();
    });
    connect(workflow_, &OnlineWorkflow::captureActiveChanged,
            this, [this](bool) { updateCameraConnectionUi(); });
    connect(workflow_, &OnlineWorkflow::statusChanged,
            this, &OnlinePage::showPendingMessage);
    connect(workflow_, &OnlineWorkflow::serialLog,
            this, &OnlinePage::appendSerialLog);

    connect(leftPreviewView_, &RoiImageView::roiSelected,
            this, [this](const QRect &roi) { handleAutoFocusRoiChanged(true, roi); });
    connect(rightPreviewView_, &RoiImageView::roiSelected,
            this, [this](const QRect &roi) { handleAutoFocusRoiChanged(false, roi); });
    connect(workflow_, &OnlineWorkflow::autoFocusActiveChanged, this, [this](bool active) {
        autoFocusProgressBar_->setVisible(active);
        if (active) {
            autoFocusStatusLabel_->setText(QStringLiteral("自动对焦正在准备软触发采集……"));
        }
        updateCameraConnectionUi();
    });
    connect(workflow_, &OnlineWorkflow::autoFocusReferenceCaptured, this,
            [this](const QImage &leftImage, const QImage &rightImage) {
        leftLastFrame_ = leftImage;
        rightLastFrame_ = rightImage;
        // 新的参考帧与旧 ROI 不再是同一次选择，明确清空避免误用。
        leftPreviewView_->setImage(QPixmap::fromImage(leftImage));
        rightPreviewView_->setImage(QPixmap::fromImage(rightImage));
        invalidateAutoFocusResult();
        autoFocusStatusLabel_->setText(QStringLiteral(
            "ROI 参考帧已更新：可在左右图上拖框，也可不选 ROI 直接使用整图。"));
        updateAutoFocusUi();
    });
    connect(workflow_, &OnlineWorkflow::autoFocusProgress, this,
            [this](OnlineWorkflow::CameraSide side,
                   const QString &stage,
                   quint16 candidate,
                   double score) {
        const QString sideName = side == OnlineWorkflow::CameraSide::Left
            ? QStringLiteral("左侧") : QStringLiteral("右侧");
        autoFocusStatusLabel_->setText(
            QStringLiteral("%1：%2，候选地址 %3，评价值 %4")
                .arg(sideName, stage)
                .arg(candidate)
                .arg(score, 0, 'g', 8));
    });
    connect(workflow_, &OnlineWorkflow::autoFocusCompleted, this,
            [this](const OnlineAutoFocusResult &result) {
        auto sideText = [](const QString &name, const OnlineAutoFocusSideResult &side) {
            const QString matchText = side.roiMatchedFromOtherSide
                ? QStringLiteral("，模板峰值=%1，峰差=%2")
                      .arg(side.roiMatchScore, 0, 'f', 3)
                      .arg(side.roiMatchPeakMargin, 0, 'f', 3)
                : QString();
            const QString roiText = side.evaluationRoi.isValid()
                ? QStringLiteral("ROI=(%1,%2,%3×%4)%5%6")
                      .arg(side.evaluationRoi.x())
                      .arg(side.evaluationRoi.y())
                      .arg(side.evaluationRoi.width())
                      .arg(side.evaluationRoi.height())
                      .arg(side.roiMatchedFromOtherSide ? QStringLiteral("，模板匹配")
                                                        : QStringLiteral("，直接选区"))
                      .arg(matchText)
                : QStringLiteral("整图评价");
            return QStringLiteral(
                       "%1：Zoom=%2，Focus 范围=[%3,%4]，最佳 Focus=%5，"
                       "最佳 Iris=%6，Brenner=%7，%8")
                .arg(name)
                .arg(side.zoom)
                .arg(side.focusMinimum)
                .arg(side.focusMaximum)
                .arg(side.bestFocus)
                .arg(side.bestIris)
                .arg(side.finalScore, 0, 'g', 8)
                .arg(roiText);
        };

        autoFocusResultReady_ = result.left.valid && result.right.valid;
        autoFocusResultLabel_->setText(
            sideText(QStringLiteral("左镜头"), result.left)
            + QLatin1Char('\n')
            + sideText(QStringLiteral("右镜头"), result.right));
        autoFocusStatusLabel_->setText(QStringLiteral(
            "左右自动对焦已完成；开始正式采集时将保留两侧独立的 Focus/Iris 位置。"));
        refreshLensParameterUi();
        updateCameraConnectionUi();
    });
    connect(workflow_, &OnlineWorkflow::autoFocusFailed, this, [this](const QString &message) {
        autoFocusResultReady_ = false;
        autoFocusStatusLabel_->setText(message);
        autoFocusResultLabel_->setText(QStringLiteral("暂无有效自动对焦结果。"));
        refreshCameraParameterUi();
        refreshLensParameterUi();
        updateCameraConnectionUi();
    });

    refreshSerialPorts();
    refreshCameraParameterUi();
    refreshLensParameterUi();
    updateCameraConnectionUi();
    updateAutoFocusUi();
    updateGimbalConnectionUi(false);
    updateSynchronizerConnectionUi(false);
}

QWidget *OnlinePage::createCameraLensPanel(QWidget *parent)
{
    auto *page = new QWidget(parent);
    auto *pageLayout = new QVBoxLayout(page);
    pageLayout->setContentsMargins(0, 0, 0, 0);
    pageLayout->setSpacing(16);

    // 相机和镜头分开扫描。镜头初始化可能需要几秒，状态栏会显示当前进度。
    auto *deviceBox = new QGroupBox(QStringLiteral("设备选择"), page);
    auto *deviceLayout = new QVBoxLayout(deviceBox);
    deviceLayout->setContentsMargins(16, 20, 16, 16);
    deviceLayout->setSpacing(14);

    auto *scanLayout = new QHBoxLayout;
    scanLayout->setSpacing(12);
    scanCamerasButton_ = new QPushButton(QStringLiteral("扫描相机列表"), deviceBox);
    scanLensesButton_ = new QPushButton(QStringLiteral("扫描镜头列表"), deviceBox);
    scanCamerasButton_->setMinimumHeight(38);
    scanLensesButton_->setMinimumHeight(38);
    scanLayout->addWidget(scanCamerasButton_);
    scanLayout->addWidget(scanLensesButton_);
    scanLayout->addStretch();
    deviceLayout->addLayout(scanLayout);

    leftCameraCombo_ = new QComboBox(deviceBox);
    rightCameraCombo_ = new QComboBox(deviceBox);
    leftLensCombo_ = new QComboBox(deviceBox);
    rightLensCombo_ = new QComboBox(deviceBox);

    leftCameraCombo_->addItem(QStringLiteral("请先扫描相机"), QString());
    rightCameraCombo_->addItem(QStringLiteral("请先扫描相机"), QString());
    leftLensCombo_->addItem(QStringLiteral("请先扫描镜头"), QVariant());
    rightLensCombo_->addItem(QStringLiteral("请先扫描镜头"), QVariant());

    for (QComboBox *combo : {leftCameraCombo_, rightCameraCombo_, leftLensCombo_, rightLensCombo_}) {
        combo->setMinimumHeight(36);
        combo->setMinimumWidth(230);
    }

    openLeftCameraButton_ = new QPushButton(QStringLiteral("打开左相机"), deviceBox);
    openRightCameraButton_ = new QPushButton(QStringLiteral("打开右相机"), deviceBox);
    openLeftLensButton_ = new QPushButton(QStringLiteral("打开左镜头"), deviceBox);
    openRightLensButton_ = new QPushButton(QStringLiteral("打开右镜头"), deviceBox);
    for (QPushButton *button : {openLeftCameraButton_, openRightCameraButton_,
                                openLeftLensButton_, openRightLensButton_}) {
        button->setMinimumHeight(36);
        button->setEnabled(false);
    }

    auto *deviceGrid = new QGridLayout;
    deviceGrid->setHorizontalSpacing(12);
    deviceGrid->setVerticalSpacing(12);
    deviceGrid->addWidget(new QLabel(QStringLiteral("设备位置"), deviceBox), 0, 0);
    deviceGrid->addWidget(new QLabel(QStringLiteral("相机"), deviceBox), 0, 1);
    deviceGrid->addWidget(new QLabel(QStringLiteral("相机操作"), deviceBox), 0, 2);
    deviceGrid->addWidget(new QLabel(QStringLiteral("镜头"), deviceBox), 0, 3);
    deviceGrid->addWidget(new QLabel(QStringLiteral("镜头操作"), deviceBox), 0, 4);
    deviceGrid->addWidget(new QLabel(QStringLiteral("左侧"), deviceBox), 1, 0);
    deviceGrid->addWidget(leftCameraCombo_, 1, 1);
    deviceGrid->addWidget(openLeftCameraButton_, 1, 2);
    deviceGrid->addWidget(leftLensCombo_, 1, 3);
    deviceGrid->addWidget(openLeftLensButton_, 1, 4);
    deviceGrid->addWidget(new QLabel(QStringLiteral("右侧"), deviceBox), 2, 0);
    deviceGrid->addWidget(rightCameraCombo_, 2, 1);
    deviceGrid->addWidget(openRightCameraButton_, 2, 2);
    deviceGrid->addWidget(rightLensCombo_, 2, 3);
    deviceGrid->addWidget(openRightLensButton_, 2, 4);
    deviceGrid->setColumnStretch(1, 1);
    deviceGrid->setColumnStretch(3, 1);
    deviceLayout->addLayout(deviceGrid);
    pageLayout->addWidget(deviceBox);

    auto *settingsLayout = new QHBoxLayout;
    settingsLayout->setSpacing(20);
    pageLayout->addLayout(settingsLayout);

    auto *parameterBox = new QGroupBox(QStringLiteral("采集参数"), page);
    auto *parameterForm = new QFormLayout(parameterBox);
    parameterForm->setContentsMargins(16, 20, 16, 16);
    parameterForm->setHorizontalSpacing(14);
    parameterForm->setVerticalSpacing(12);

    exposureSpin_ = new QDoubleSpinBox(parameterBox);
    exposureSpin_->setRange(1.0, 1000000.0);
    exposureSpin_->setDecimals(3);
    exposureSpin_->setValue(1000.0);
    exposureSpin_->setSuffix(QStringLiteral(" μs"));
    exposureSpin_->setMinimumHeight(36);

    triggerModeCombo_ = new QComboBox(parameterBox);
    triggerModeCombo_->addItem(QStringLiteral("软触发（按钮发送指令）"),
                               static_cast<int>(OnlineWorkflow::TriggerMode::Software));
    triggerModeCombo_->addItem(QStringLiteral("外触发（等待硬件脉冲）"),
                               static_cast<int>(OnlineWorkflow::TriggerMode::External));
    triggerModeCombo_->setMinimumHeight(36);

    zoomSpin_ = new QSpinBox(parameterBox);
    focusSpin_ = new QSpinBox(parameterBox);
    irisSpin_ = new QSpinBox(parameterBox);
    for (QSpinBox *spin : {zoomSpin_, focusSpin_, irisSpin_}) {
        spin->setRange(0, 65535);
        spin->setMinimumHeight(36);
    }
    zoomSpin_->setValue(5000);
    focusSpin_->setValue(5000);
    irisSpin_->setValue(300);

    parameterForm->addRow(QStringLiteral("曝光时间"), exposureSpin_);
    parameterForm->addRow(QStringLiteral("触发模式"), triggerModeCombo_);
    parameterForm->addRow(QStringLiteral("Zoom"), zoomSpin_);
    parameterForm->addRow(QStringLiteral("Focus"), focusSpin_);
    parameterForm->addRow(QStringLiteral("Iris"), irisSpin_);

    externalTriggerPanel_ = new QWidget(parameterBox);
    auto *externalGrid = new QGridLayout(externalTriggerPanel_);
    externalGrid->setContentsMargins(0, 0, 0, 0);
    externalGrid->setHorizontalSpacing(8);
    externalGrid->setVerticalSpacing(6);
    leftTriggerSourceCombo_ = new QComboBox(externalTriggerPanel_);
    rightTriggerSourceCombo_ = new QComboBox(externalTriggerPanel_);
    leftTriggerActivationCombo_ = new QComboBox(externalTriggerPanel_);
    rightTriggerActivationCombo_ = new QComboBox(externalTriggerPanel_);
    leftCaptureChannelCombo_ = new QComboBox(externalTriggerPanel_);
    rightCaptureChannelCombo_ = new QComboBox(externalTriggerPanel_);

    for (QComboBox *combo : {leftCaptureChannelCombo_, rightCaptureChannelCombo_}) {
        combo->addItem(QStringLiteral("不由程序控制"), 0);
        combo->addItem(QStringLiteral("同步器 CH1"), 1);
        combo->addItem(QStringLiteral("同步器 CH2"), 2);
    }
    externalGrid->addWidget(new QLabel(QStringLiteral("参数"), externalTriggerPanel_), 0, 0);
    externalGrid->addWidget(new QLabel(QStringLiteral("左相机"), externalTriggerPanel_), 0, 1);
    externalGrid->addWidget(new QLabel(QStringLiteral("右相机"), externalTriggerPanel_), 0, 2);
    externalGrid->addWidget(new QLabel(QStringLiteral("输入源"), externalTriggerPanel_), 1, 0);
    externalGrid->addWidget(leftTriggerSourceCombo_, 1, 1);
    externalGrid->addWidget(rightTriggerSourceCombo_, 1, 2);
    externalGrid->addWidget(new QLabel(QStringLiteral("触发边沿"), externalTriggerPanel_), 2, 0);
    externalGrid->addWidget(leftTriggerActivationCombo_, 2, 1);
    externalGrid->addWidget(rightTriggerActivationCombo_, 2, 2);
    externalGrid->addWidget(new QLabel(QStringLiteral("输出通道"), externalTriggerPanel_), 3, 0);
    externalGrid->addWidget(leftCaptureChannelCombo_, 3, 1);
    externalGrid->addWidget(rightCaptureChannelCombo_, 3, 2);
    externalGrid->setColumnStretch(1, 1);
    externalGrid->setColumnStretch(2, 1);
    parameterForm->addRow(QStringLiteral("外触发设置"), externalTriggerPanel_);
    settingsLayout->addWidget(parameterBox, 1);

    auto *storageBox = new QGroupBox(QStringLiteral("存图路径"), page);
    auto *storageLayout = new QGridLayout(storageBox);
    storageLayout->setContentsMargins(16, 20, 16, 16);
    storageLayout->setHorizontalSpacing(12);
    storageLayout->setVerticalSpacing(12);

    leftSavePathEdit_ = new QLineEdit(storageBox);
    rightSavePathEdit_ = new QLineEdit(storageBox);
    leftSavePathEdit_->setReadOnly(true);
    rightSavePathEdit_->setReadOnly(true);
    leftSavePathEdit_->setPlaceholderText(QStringLiteral("请选择左相机存图目录"));
    rightSavePathEdit_->setPlaceholderText(QStringLiteral("请选择右相机存图目录"));
    leftSavePathEdit_->setMinimumHeight(36);
    rightSavePathEdit_->setMinimumHeight(36);

    chooseLeftPathButton_ = new QPushButton(QStringLiteral("选择..."), storageBox);
    chooseRightPathButton_ = new QPushButton(QStringLiteral("选择..."), storageBox);
    chooseLeftPathButton_->setMinimumHeight(36);
    chooseRightPathButton_->setMinimumHeight(36);
    storageLayout->addWidget(new QLabel(QStringLiteral("左相机"), storageBox), 0, 0);
    storageLayout->addWidget(leftSavePathEdit_, 0, 1);
    storageLayout->addWidget(chooseLeftPathButton_, 0, 2);
    storageLayout->addWidget(new QLabel(QStringLiteral("右相机"), storageBox), 1, 0);
    storageLayout->addWidget(rightSavePathEdit_, 1, 1);
    storageLayout->addWidget(chooseRightPathButton_, 1, 2);
    storageLayout->setColumnStretch(1, 1);

    auto *pathHint = new QLabel(
        QStringLiteral("左右相机分别存图；当前不会仅凭文件名宣称左右帧已严格配对。"), storageBox);
    pathHint->setWordWrap(true);
    pathHint->setStyleSheet(QStringLiteral("color: #52606d;"));
    storageLayout->addWidget(pathHint, 2, 0, 1, 3);
    settingsLayout->addWidget(storageBox, 2);

    auto *flowBox = new QGroupBox(QStringLiteral("工作过程"), page);
    flowBox->setMinimumWidth(250);
    flowBox->setMaximumWidth(310);
    auto *flowLayout = new QVBoxLayout(flowBox);
    flowLayout->setContentsMargins(16, 20, 16, 16);
    flowLayout->setSpacing(12);

    startCaptureButton_ = new QPushButton(QStringLiteral("同时采集"), flowBox);
    stopCaptureButton_ = new QPushButton(QStringLiteral("同时停采"), flowBox);
    startCaptureButton_->setMinimumHeight(44);
    stopCaptureButton_->setMinimumHeight(44);
    startCaptureButton_->setEnabled(false);
    stopCaptureButton_->setEnabled(false);
    flowLayout->addWidget(startCaptureButton_);
    flowLayout->addWidget(stopCaptureButton_);
    flowLayout->addStretch();
    flowHintLabel_ = new QLabel(
        QStringLiteral("请先打开左右相机和镜头，并设置两条存图路径。"), flowBox);
    flowHintLabel_->setWordWrap(true);
    flowHintLabel_->setStyleSheet(QStringLiteral("color: #52606d;"));
    flowLayout->addWidget(flowHintLabel_);
    settingsLayout->addWidget(flowBox);

    auto *autoFocusBox = new QGroupBox(QStringLiteral("自动对焦与曝光"), page);
    auto *autoFocusLayout = new QVBoxLayout(autoFocusBox);
    autoFocusLayout->setContentsMargins(16, 20, 16, 16);
    autoFocusLayout->setSpacing(10);

    auto *autoFocusHint = new QLabel(
        QStringLiteral(
            "这里的“曝光”寻优调节镜头 Iris，相机曝光时间在搜索中保持上方设定值。"
            "ROI 规则：两侧都不选则用整图；只选一侧则在另一侧做模板匹配；"
            "两侧都选则各自直接使用。"),
        autoFocusBox);
    autoFocusHint->setWordWrap(true);
    autoFocusHint->setStyleSheet(QStringLiteral("color: #52606d;"));
    autoFocusLayout->addWidget(autoFocusHint);

    auto *autoFocusButtons = new QHBoxLayout;
    autoFocusButtons->setSpacing(10);
    captureAutoFocusReferenceButton_ = new QPushButton(QStringLiteral("获取 ROI 参考帧"), autoFocusBox);
    clearLeftRoiButton_ = new QPushButton(QStringLiteral("清除左 ROI"), autoFocusBox);
    clearRightRoiButton_ = new QPushButton(QStringLiteral("清除右 ROI"), autoFocusBox);
    startAutoFocusButton_ = new QPushButton(QStringLiteral("开始左右自动对焦"), autoFocusBox);
    cancelAutoFocusButton_ = new QPushButton(QStringLiteral("取消"), autoFocusBox);
    for (QPushButton *button : {captureAutoFocusReferenceButton_, clearLeftRoiButton_,
                                clearRightRoiButton_, startAutoFocusButton_,
                                cancelAutoFocusButton_}) {
        button->setMinimumHeight(38);
        autoFocusButtons->addWidget(button);
    }
    autoFocusButtons->addStretch();
    autoFocusLayout->addLayout(autoFocusButtons);

    autoFocusProgressBar_ = new QProgressBar(autoFocusBox);
    autoFocusProgressBar_->setRange(0, 0);
    autoFocusProgressBar_->setTextVisible(false);
    autoFocusProgressBar_->setVisible(false);
    autoFocusLayout->addWidget(autoFocusProgressBar_);

    autoFocusStatusLabel_ = new QLabel(
        QStringLiteral("可先获取参考帧再拖框，也可不选 ROI 直接开始。"), autoFocusBox);
    autoFocusStatusLabel_->setWordWrap(true);
    autoFocusStatusLabel_->setStyleSheet(QStringLiteral("color: #52606d;"));
    autoFocusLayout->addWidget(autoFocusStatusLabel_);

    autoFocusResultLabel_ = new QLabel(QStringLiteral("暂无有效自动对焦结果。"), autoFocusBox);
    autoFocusResultLabel_->setWordWrap(true);
    autoFocusResultLabel_->setTextInteractionFlags(Qt::TextSelectableByMouse);
    autoFocusResultLabel_->setStyleSheet(QStringLiteral(
        "background: #f8fafc; border: 1px solid #d9e2ec; border-radius: 4px; padding: 8px;"));
    autoFocusLayout->addWidget(autoFocusResultLabel_);
    pageLayout->addWidget(autoFocusBox);

    connect(chooseLeftPathButton_, &QPushButton::clicked, this, [this]() {
        chooseSaveDirectory(leftSavePathEdit_, QStringLiteral("左相机"), true);
    });
    connect(chooseRightPathButton_, &QPushButton::clicked, this, [this]() {
        chooseSaveDirectory(rightSavePathEdit_, QStringLiteral("右相机"), false);
    });
    connect(scanCamerasButton_, &QPushButton::clicked, this, &OnlinePage::scanCameras);
    connect(openLeftCameraButton_, &QPushButton::clicked,
            this, [this]() { toggleCamera(true); });
    connect(openRightCameraButton_, &QPushButton::clicked,
            this, [this]() { toggleCamera(false); });
    connect(leftCameraCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this](int) { updateCameraConnectionUi(); });
    connect(rightCameraCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this](int) { updateCameraConnectionUi(); });
    connect(scanLensesButton_, &QPushButton::clicked, this, &OnlinePage::scanLenses);
    connect(openLeftLensButton_, &QPushButton::clicked,
            this, [this]() { toggleLens(true); });
    connect(openRightLensButton_, &QPushButton::clicked,
            this, [this]() { toggleLens(false); });
    connect(leftLensCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this](int) { updateCameraConnectionUi(); });
    connect(rightLensCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this](int) { updateCameraConnectionUi(); });
    connect(triggerModeCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this](int) { updateTriggerModeUi(); });
    for (QComboBox *combo : {leftTriggerSourceCombo_, rightTriggerSourceCombo_,
                            leftTriggerActivationCombo_, rightTriggerActivationCombo_,
                            leftCaptureChannelCombo_, rightCaptureChannelCombo_}) {
        connect(combo, QOverload<int>::of(&QComboBox::currentIndexChanged),
                this, [this](int) { updateCameraConnectionUi(); });
    }
    connect(startCaptureButton_, &QPushButton::clicked,
            this, &OnlinePage::startCapture);
    connect(stopCaptureButton_, &QPushButton::clicked,
            this, &OnlinePage::stopCapture);
    connect(captureAutoFocusReferenceButton_, &QPushButton::clicked,
            this, &OnlinePage::captureAutoFocusReference);
    connect(clearLeftRoiButton_, &QPushButton::clicked,
            this, [this]() { clearAutoFocusRoi(true); });
    connect(clearRightRoiButton_, &QPushButton::clicked,
            this, [this]() { clearAutoFocusRoi(false); });
    connect(startAutoFocusButton_, &QPushButton::clicked,
            this, &OnlinePage::startAutoFocus);
    connect(cancelAutoFocusButton_, &QPushButton::clicked,
            this, &OnlinePage::cancelAutoFocus);
    connect(exposureSpin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, [this](double) { invalidateAutoFocusResult(); });
    for (QSpinBox *spin : {zoomSpin_, focusSpin_, irisSpin_}) {
        connect(spin, QOverload<int>::of(&QSpinBox::valueChanged),
                this, [this](int) { invalidateAutoFocusResult(); });
    }

    updateTriggerModeUi();

    return page;
}

QWidget *OnlinePage::createSerialControlPanel(QWidget *parent)
{
    auto *page = new QWidget(parent);
    auto *pageLayout = new QVBoxLayout(page);
    pageLayout->setContentsMargins(0, 0, 0, 0);
    pageLayout->setSpacing(16);

    auto *connectionBox = new QGroupBox(QStringLiteral("串口连接"), page);
    auto *connectionGrid = new QGridLayout(connectionBox);
    connectionGrid->setContentsMargins(16, 20, 16, 16);
    connectionGrid->setHorizontalSpacing(12);
    connectionGrid->setVerticalSpacing(10);

    gimbalPortCombo_ = new QComboBox(connectionBox);
    synchronizerPortCombo_ = new QComboBox(connectionBox);
    gimbalPortCombo_->setMinimumWidth(210);
    synchronizerPortCombo_->setMinimumWidth(210);

    gimbalConnectButton_ = new QPushButton(QStringLiteral("连接云台"), connectionBox);
    synchronizerConnectButton_ = new QPushButton(QStringLiteral("连接同步器"), connectionBox);
    auto *refreshPortsButton = new QPushButton(QStringLiteral("刷新串口"), connectionBox);

    gimbalConnectionLabel_ = new QLabel(QStringLiteral("未连接"), connectionBox);
    synchronizerConnectionLabel_ = new QLabel(QStringLiteral("未连接"), connectionBox);

    connectionGrid->addWidget(new QLabel(QStringLiteral("云台（9600 / 8N1）"), connectionBox), 0, 0);
    connectionGrid->addWidget(gimbalPortCombo_, 0, 1);
    connectionGrid->addWidget(gimbalConnectButton_, 0, 2);
    connectionGrid->addWidget(gimbalConnectionLabel_, 0, 3);
    connectionGrid->addWidget(new QLabel(QStringLiteral("同步器（115200 / 8N1）"), connectionBox), 1, 0);
    connectionGrid->addWidget(synchronizerPortCombo_, 1, 1);
    connectionGrid->addWidget(synchronizerConnectButton_, 1, 2);
    connectionGrid->addWidget(synchronizerConnectionLabel_, 1, 3);
    connectionGrid->addWidget(refreshPortsButton, 0, 4, 2, 1);
    connectionGrid->setColumnStretch(1, 1);
    pageLayout->addWidget(connectionBox);

    auto *hardwareLayout = new QHBoxLayout;
    hardwareLayout->setSpacing(20);
    pageLayout->addLayout(hardwareLayout);

    auto *gimbalBox = new QGroupBox(QStringLiteral("云台调整（Pelco-D）"), page);
    auto *gimbalLayout = new QHBoxLayout(gimbalBox);
    gimbalLayout->setContentsMargins(16, 20, 16, 16);
    gimbalLayout->setSpacing(18);

    auto *directionColumn = new QVBoxLayout;
    auto *directionGrid = new QGridLayout;
    directionGrid->setSpacing(8);

    auto makeDirectionButton = [gimbalBox](const QString &text, const QString &accessibleName) {
        auto *button = new QPushButton(text, gimbalBox);
        button->setMinimumSize(54, 42);
        button->setAccessibleName(accessibleName);
        return button;
    };

    auto *upLeftButton = makeDirectionButton(QStringLiteral("↖"), QStringLiteral("云台左上"));
    auto *upButton = makeDirectionButton(QStringLiteral("↑"), QStringLiteral("云台向上"));
    auto *upRightButton = makeDirectionButton(QStringLiteral("↗"), QStringLiteral("云台右上"));
    auto *leftButton = makeDirectionButton(QStringLiteral("←"), QStringLiteral("云台向左"));
    auto *stopButton = makeDirectionButton(QStringLiteral("停止"), QStringLiteral("停止云台"));
    auto *rightButton = makeDirectionButton(QStringLiteral("→"), QStringLiteral("云台向右"));
    auto *downLeftButton = makeDirectionButton(QStringLiteral("↙"), QStringLiteral("云台左下"));
    auto *downButton = makeDirectionButton(QStringLiteral("↓"), QStringLiteral("云台向下"));
    auto *downRightButton = makeDirectionButton(QStringLiteral("↘"), QStringLiteral("云台右下"));

    directionGrid->addWidget(upLeftButton, 0, 0);
    directionGrid->addWidget(upButton, 0, 1);
    directionGrid->addWidget(upRightButton, 0, 2);
    directionGrid->addWidget(leftButton, 1, 0);
    directionGrid->addWidget(stopButton, 1, 1);
    directionGrid->addWidget(rightButton, 1, 2);
    directionGrid->addWidget(downLeftButton, 2, 0);
    directionGrid->addWidget(downButton, 2, 1);
    directionGrid->addWidget(downRightButton, 2, 2);
    directionColumn->addLayout(directionGrid);

    auto *speedLayout = new QHBoxLayout;
    speedLayout->addWidget(new QLabel(QStringLiteral("移动速度"), gimbalBox));
    gimbalSpeedSpin_ = new QSpinBox(gimbalBox);
    gimbalSpeedSpin_->setRange(1, 63);
    gimbalSpeedSpin_->setValue(20);
    speedLayout->addWidget(gimbalSpeedSpin_);
    directionColumn->addLayout(speedLayout);
    gimbalLayout->addLayout(directionColumn, 1);

    auto *positionColumn = new QVBoxLayout;
    auto *positionForm = new QFormLayout;
    panAngleSpin_ = new QDoubleSpinBox(gimbalBox);
    tiltAngleSpin_ = new QDoubleSpinBox(gimbalBox);
    for (QDoubleSpinBox *spin : {panAngleSpin_, tiltAngleSpin_}) {
        spin->setRange(0.0, 360.0);
        spin->setDecimals(2);
        spin->setSingleStep(1.0);
        spin->setSuffix(QStringLiteral("°"));
        spin->setMinimumHeight(34);
    }

    currentPanLabel_ = new QLabel(QStringLiteral("--"), gimbalBox);
    currentTiltLabel_ = new QLabel(QStringLiteral("--"), gimbalBox);
    positionForm->addRow(QStringLiteral("水平定位"), panAngleSpin_);
    positionForm->addRow(QStringLiteral("俯仰定位"), tiltAngleSpin_);
    positionForm->addRow(QStringLiteral("当前水平"), currentPanLabel_);
    positionForm->addRow(QStringLiteral("当前俯仰"), currentTiltLabel_);
    positionColumn->addLayout(positionForm);

    auto *positionButtons = new QHBoxLayout;
    auto *setPositionButton = new QPushButton(QStringLiteral("发送定位"), gimbalBox);
    auto *queryPositionButton = new QPushButton(QStringLiteral("查询位置"), gimbalBox);
    positionButtons->addWidget(setPositionButton);
    positionButtons->addWidget(queryPositionButton);
    positionColumn->addLayout(positionButtons);
    positionColumn->addStretch();
    gimbalLayout->addLayout(positionColumn, 1);
    hardwareLayout->addWidget(gimbalBox, 1);

    auto *synchronizerBox = new QGroupBox(QStringLiteral("同步器调整"), page);
    auto *synchronizerLayout = new QVBoxLayout(synchronizerBox);
    synchronizerLayout->setContentsMargins(16, 20, 16, 16);
    synchronizerLayout->setSpacing(10);

    auto *synchronizerForm = new QFormLayout;
    synchronizerChannelCombo_ = new QComboBox(synchronizerBox);
    synchronizerChannelCombo_->addItem(QStringLiteral("通道 1"), 1);
    synchronizerChannelCombo_->addItem(QStringLiteral("通道 2"), 2);

    waveformCombo_ = new QComboBox(synchronizerBox);
    waveformCombo_->addItem(QStringLiteral("正弦波（0）"), 0);
    waveformCombo_->addItem(QStringLiteral("方波（1）"), 1);
    waveformCombo_->addItem(QStringLiteral("CMOS/PWM 波（2）"), 2);
    waveformCombo_->setCurrentIndex(1);

    frequencySpin_ = new QDoubleSpinBox(synchronizerBox);
    frequencySpin_->setRange(0.000001, 60000000.0);
    frequencySpin_->setDecimals(6);
    frequencySpin_->setValue(100.0);
    frequencySpin_->setSuffix(QStringLiteral(" Hz"));

    amplitudeSpin_ = new QDoubleSpinBox(synchronizerBox);
    amplitudeSpin_->setRange(0.0, 20.0);
    amplitudeSpin_->setDecimals(3);
    amplitudeSpin_->setValue(5.0);
    amplitudeSpin_->setSuffix(QStringLiteral(" Vpp"));

    dutyCycleSpin_ = new QDoubleSpinBox(synchronizerBox);
    dutyCycleSpin_->setRange(0.1, 99.9);
    dutyCycleSpin_->setDecimals(1);
    dutyCycleSpin_->setValue(50.0);
    dutyCycleSpin_->setSuffix(QStringLiteral(" %"));

    synchronizerForm->addRow(QStringLiteral("输出通道"), synchronizerChannelCombo_);
    synchronizerForm->addRow(QStringLiteral("波形"), waveformCombo_);
    synchronizerForm->addRow(QStringLiteral("频率"), frequencySpin_);
    synchronizerForm->addRow(QStringLiteral("幅值"), amplitudeSpin_);
    synchronizerForm->addRow(QStringLiteral("占空比"), dutyCycleSpin_);
    synchronizerLayout->addLayout(synchronizerForm);

    auto *synchronizerButtons = new QHBoxLayout;
    auto *applySynchronizerButton = new QPushButton(QStringLiteral("应用参数"), synchronizerBox);
    auto *enableOutputButton = new QPushButton(QStringLiteral("打开输出"), synchronizerBox);
    auto *disableOutputButton = new QPushButton(QStringLiteral("关闭输出"), synchronizerBox);
    synchronizerButtons->addWidget(applySynchronizerButton);
    synchronizerButtons->addWidget(enableOutputButton);
    synchronizerButtons->addWidget(disableOutputButton);
    synchronizerLayout->addLayout(synchronizerButtons);

    serialLogEdit_ = new QTextEdit(synchronizerBox);
    serialLogEdit_->setReadOnly(true);
    serialLogEdit_->setPlaceholderText(QStringLiteral("云台与同步器串口收发记录"));
    serialLogEdit_->setMaximumHeight(76);
    serialLogEdit_->document()->setMaximumBlockCount(100);
    synchronizerLayout->addWidget(serialLogEdit_);
    hardwareLayout->addWidget(synchronizerBox, 1);

    connect(refreshPortsButton, &QPushButton::clicked,
            this, &OnlinePage::refreshSerialPorts);
    connect(gimbalConnectButton_, &QPushButton::clicked, this, [this]() {
        if (workflow_->isGimbalConnected()) {
            workflow_->disconnectGimbal();
            return;
        }

        const QString portName = gimbalPortCombo_->currentData().toString();
        if (portName.isEmpty()) {
            showPendingMessage(QStringLiteral("未发现可用的云台串口。"));
            return;
        }
        workflow_->connectGimbal(portName);
    });
    connect(synchronizerConnectButton_, &QPushButton::clicked, this, [this]() {
        if (workflow_->isSynchronizerConnected()) {
            workflow_->disconnectSynchronizer();
            return;
        }

        const QString portName = synchronizerPortCombo_->currentData().toString();
        if (portName.isEmpty()) {
            showPendingMessage(QStringLiteral("未发现可用的同步器串口。"));
            return;
        }
        workflow_->connectSynchronizer(portName);
    });

    auto bindMoveButton = [this](QPushButton *button, OnlineWorkflow::GimbalDirection direction) {
        connect(button, &QPushButton::pressed, this, [this, direction]() {
            workflow_->moveGimbal(direction, gimbalSpeedSpin_->value());
        });
        connect(button, &QPushButton::released, this, [this]() {
            if (workflow_->isGimbalConnected()) {
                workflow_->stopGimbal();
            }
        });
    };
    bindMoveButton(upLeftButton, OnlineWorkflow::GimbalDirection::UpLeft);
    bindMoveButton(upButton, OnlineWorkflow::GimbalDirection::Up);
    bindMoveButton(upRightButton, OnlineWorkflow::GimbalDirection::UpRight);
    bindMoveButton(leftButton, OnlineWorkflow::GimbalDirection::Left);
    bindMoveButton(rightButton, OnlineWorkflow::GimbalDirection::Right);
    bindMoveButton(downLeftButton, OnlineWorkflow::GimbalDirection::DownLeft);
    bindMoveButton(downButton, OnlineWorkflow::GimbalDirection::Down);
    bindMoveButton(downRightButton, OnlineWorkflow::GimbalDirection::DownRight);
    connect(stopButton, &QPushButton::clicked, workflow_, &OnlineWorkflow::stopGimbal);

    connect(setPositionButton, &QPushButton::clicked, this, [this]() {
        workflow_->setGimbalPosition(panAngleSpin_->value(), tiltAngleSpin_->value());
    });
    connect(queryPositionButton, &QPushButton::clicked, this, [this]() {
        workflow_->queryGimbalPosition();
    });

    auto currentChannel = [this]() {
        return synchronizerChannelCombo_->currentData().toInt();
    };

    connect(applySynchronizerButton, &QPushButton::clicked, this, [this, currentChannel]() {
        workflow_->configureSynchronizer(currentChannel(),
                                         waveformCombo_->currentData().toInt(),
                                         frequencySpin_->value(),
                                         amplitudeSpin_->value(),
                                         dutyCycleSpin_->value());
    });
    connect(enableOutputButton, &QPushButton::clicked, this, [this, currentChannel]() {
        workflow_->setSynchronizerOutput(currentChannel(), true);
    });
    connect(disableOutputButton, &QPushButton::clicked, this, [this, currentChannel]() {
        workflow_->setSynchronizerOutput(currentChannel(), false);
    });

    return page;
}

void OnlinePage::scanCameras()
{
    const bool leftOpen = workflow_->isCameraOpen(OnlineWorkflow::CameraSide::Left);
    const bool rightOpen = workflow_->isCameraOpen(OnlineWorkflow::CameraSide::Right);
    const QString preferredLeft = leftOpen
        ? workflow_->cameraSerialNumber(OnlineWorkflow::CameraSide::Left)
        : leftCameraCombo_->currentData().toString();
    const QString preferredRight = rightOpen
        ? workflow_->cameraSerialNumber(OnlineWorkflow::CameraSide::Right)
        : rightCameraCombo_->currentData().toString();

    scanCamerasButton_->setEnabled(false);
    showPendingMessage(QStringLiteral("正在扫描相机，请稍候……"));
    const QVector<OnlineCameraDeviceInfo> devices = workflow_->scanCameras();
    refillCameraCombo(leftCameraCombo_, devices, preferredLeft, leftOpen);
    refillCameraCombo(rightCameraCombo_, devices, preferredRight, rightOpen);
    refreshCameraParameterUi();
    updateCameraConnectionUi();
}

void OnlinePage::toggleCamera(bool leftCamera)
{
    const OnlineWorkflow::CameraSide side = leftCamera
        ? OnlineWorkflow::CameraSide::Left
        : OnlineWorkflow::CameraSide::Right;
    QComboBox *combo = leftCamera ? leftCameraCombo_ : rightCameraCombo_;

    if (workflow_->isCameraOpen(side)) {
        workflow_->closeCamera(side);
    } else {
        workflow_->openCamera(side, combo->currentData().toString());
    }
    updateCameraConnectionUi();
}

void OnlinePage::scanLenses()
{
    const bool leftOpen = workflow_->isLensOpen(OnlineWorkflow::CameraSide::Left);
    const bool rightOpen = workflow_->isLensOpen(OnlineWorkflow::CameraSide::Right);
    const bool leftHadSelection = leftLensCombo_->currentData().isValid();
    const bool rightHadSelection = rightLensCombo_->currentData().isValid();
    const quint32 preferredLeftIndex = leftOpen
        ? workflow_->lensDeviceIndex(OnlineWorkflow::CameraSide::Left)
        : leftLensCombo_->currentData().toUInt();
    const quint32 preferredRightIndex = rightOpen
        ? workflow_->lensDeviceIndex(OnlineWorkflow::CameraSide::Right)
        : rightLensCombo_->currentData().toUInt();
    const QString preferredLeftSerial = leftOpen
        ? workflow_->lensSerialNumber(OnlineWorkflow::CameraSide::Left)
        : leftLensCombo_->currentData(lensSerialRole).toString();
    const QString preferredRightSerial = rightOpen
        ? workflow_->lensSerialNumber(OnlineWorkflow::CameraSide::Right)
        : rightLensCombo_->currentData(lensSerialRole).toString();

    scanLensesButton_->setEnabled(false);
    showPendingMessage(QStringLiteral("正在扫描镜头控制器，请稍候……"));
    const QVector<OnlineLensDeviceInfo> devices = workflow_->scanLenses();
    refillLensCombo(leftLensCombo_, devices,
                    leftOpen || leftHadSelection, leftOpen,
                    preferredLeftIndex, preferredLeftSerial);
    refillLensCombo(rightLensCombo_, devices,
                    rightOpen || rightHadSelection, rightOpen,
                    preferredRightIndex, preferredRightSerial);
    refreshLensParameterUi();
    updateCameraConnectionUi();
}

void OnlinePage::toggleLens(bool leftLens)
{
    const OnlineWorkflow::CameraSide side = leftLens
        ? OnlineWorkflow::CameraSide::Left
        : OnlineWorkflow::CameraSide::Right;
    QComboBox *combo = leftLens ? leftLensCombo_ : rightLensCombo_;

    if (workflow_->isLensOpen(side)) {
        workflow_->closeLens(side);
    } else {
        if (!combo->currentData().isValid()) {
            showPendingMessage(QStringLiteral("请先扫描并选择镜头控制器。"));
            return;
        }

        // 打开镜头时控制器可能自动执行回零初始化，耗时比打开相机更长。
        showPendingMessage(QStringLiteral("正在打开并初始化%1镜头，请稍候……")
                               .arg(leftLens ? QStringLiteral("左") : QStringLiteral("右")));
        workflow_->openLens(side,
                            combo->currentData().toUInt(),
                            combo->currentData(lensSerialRole).toString());
    }
    refreshLensParameterUi();
    updateCameraConnectionUi();
}

void OnlinePage::chooseSaveDirectory(QLineEdit *pathEdit,
                                     const QString &cameraName,
                                     bool leftCamera)
{
    const QString directory = QFileDialog::getExistingDirectory(
        this,
        QStringLiteral("请选择%1存图目录").arg(cameraName),
        pathEdit->text(),
        QFileDialog::ShowDirsOnly | QFileDialog::DontResolveSymlinks);

    if (directory.isEmpty()) {
        return;
    }

    const OnlineWorkflow::CameraSide side = leftCamera
        ? OnlineWorkflow::CameraSide::Left
        : OnlineWorkflow::CameraSide::Right;
    if (!workflow_->setCameraSaveDirectory(side, directory)) {
        return;
    }

    pathEdit->setText(directory);
    updateCameraConnectionUi();
}

void OnlinePage::refreshCameraParameterUi()
{
    if (!exposureSpin_ || !leftTriggerSourceCombo_ || !rightTriggerSourceCombo_) {
        return;
    }

    const bool leftOpen = workflow_->isCameraOpen(OnlineWorkflow::CameraSide::Left);
    const bool rightOpen = workflow_->isCameraOpen(OnlineWorkflow::CameraSide::Right);
    const OnlineCameraParameterSnapshot left = leftOpen
        ? workflow_->cameraParameters(OnlineWorkflow::CameraSide::Left)
        : OnlineCameraParameterSnapshot{};
    const OnlineCameraParameterSnapshot right = rightOpen
        ? workflow_->cameraParameters(OnlineWorkflow::CameraSide::Right)
        : OnlineCameraParameterSnapshot{};

    const QString previousLeftSource = leftTriggerSourceCombo_->currentData().toString();
    const QString previousRightSource = rightTriggerSourceCombo_->currentData().toString();
    refillStringCombo(leftTriggerSourceCombo_, left.triggerSource.values,
                      previousLeftSource.isEmpty() ? left.triggerSource.currentValue
                                                   : previousLeftSource,
                      leftOpen ? QStringLiteral("无可用外触发源")
                               : QStringLiteral("请先打开左相机"),
                      true);
    refillStringCombo(rightTriggerSourceCombo_, right.triggerSource.values,
                      previousRightSource.isEmpty() ? right.triggerSource.currentValue
                                                    : previousRightSource,
                      rightOpen ? QStringLiteral("无可用外触发源")
                                : QStringLiteral("请先打开右相机"),
                      true);

    auto refillActivation = [](QComboBox *combo,
                               const OnlineCameraParameterSnapshot &snapshot,
                               bool open,
                               const QString &sideName) {
        const QString previous = combo->currentData().toString();
        if (snapshot.triggerActivation.available) {
            refillStringCombo(combo,
                              snapshot.triggerActivation.values,
                              previous.isEmpty() ? snapshot.triggerActivation.currentValue : previous,
                              QStringLiteral("无可用边沿"));
            combo->setProperty("parameterAvailable", true);
        } else {
            const QSignalBlocker blocker(combo);
            combo->clear();
            combo->addItem(open ? QStringLiteral("使用相机默认边沿")
                                : QStringLiteral("请先打开%1相机").arg(sideName),
                           QString());
            combo->setProperty("parameterAvailable", false);
        }
    };
    refillActivation(leftTriggerActivationCombo_, left, leftOpen, QStringLiteral("左"));
    refillActivation(rightTriggerActivationCombo_, right, rightOpen, QStringLiteral("右"));

    leftSoftwareTriggerReady_ = left.valid
        && left.softwareTriggerImplemented
        && containsValue(left.triggerSource.values, QStringLiteral("Software"))
        && containsValue(left.triggerMode.values, QStringLiteral("On"))
        && containsValue(left.triggerMode.values, QStringLiteral("Off"));
    rightSoftwareTriggerReady_ = right.valid
        && right.softwareTriggerImplemented
        && containsValue(right.triggerSource.values, QStringLiteral("Software"))
        && containsValue(right.triggerMode.values, QStringLiteral("On"))
        && containsValue(right.triggerMode.values, QStringLiteral("Off"));

    cameraParameterRangesReady_ = left.valid && right.valid
        && left.exposure.available && right.exposure.available;
    if (cameraParameterRangesReady_) {
        const double commonMinimum = std::max(left.exposure.minimum, right.exposure.minimum);
        const double commonMaximum = std::min(left.exposure.maximum, right.exposure.maximum);
        cameraParameterRangesReady_ = commonMinimum <= commonMaximum;
        if (cameraParameterRangesReady_) {
            const double oldValue = exposureSpin_->value();
            const QSignalBlocker blocker(exposureSpin_);
            exposureSpin_->setRange(commonMinimum, commonMaximum);
            exposureSpin_->setValue(std::max(commonMinimum, std::min(commonMaximum, oldValue)));
        }
    }
}

void OnlinePage::refreshLensParameterUi()
{
    if (!zoomSpin_ || !focusSpin_ || !irisSpin_) {
        return;
    }

    const OnlineLensParameterSnapshot left =
        workflow_->lensParameters(OnlineWorkflow::CameraSide::Left);
    const OnlineLensParameterSnapshot right =
        workflow_->lensParameters(OnlineWorkflow::CameraSide::Right);
    lensParameterRangesReady_ = left.valid && right.valid;

    auto applyCommonRange = [this](QSpinBox *spin,
                                   const OnlineLensAxisParameters &leftAxis,
                                   const OnlineLensAxisParameters &rightAxis) {
        if (!leftAxis.available || !rightAxis.available) {
            lensParameterRangesReady_ = false;
            return;
        }
        const int commonMinimum = std::max<int>(leftAxis.minimum, rightAxis.minimum);
        const int commonMaximum = std::min<int>(leftAxis.maximum, rightAxis.maximum);
        if (commonMinimum > commonMaximum) {
            lensParameterRangesReady_ = false;
            return;
        }
        setSpinRangeKeepingValue(spin, commonMinimum, commonMaximum);
    };

    if (lensParameterRangesReady_) {
        applyCommonRange(zoomSpin_, left.zoom, right.zoom);
        applyCommonRange(focusSpin_, left.focus, right.focus);
        applyCommonRange(irisSpin_, left.iris, right.iris);
    }
}

void OnlinePage::updateTriggerModeUi()
{
    if (!triggerModeCombo_ || !externalTriggerPanel_) {
        return;
    }
    const auto mode = static_cast<OnlineWorkflow::TriggerMode>(
        triggerModeCombo_->currentData().toInt());
    externalTriggerPanel_->setEnabled(
        mode == OnlineWorkflow::TriggerMode::External
        && !workflow_->isCaptureActive()
        && !workflow_->isAutoFocusActive());
    updateCameraConnectionUi();
}

void OnlinePage::updateCameraConnectionUi()
{
    if (!leftCameraCombo_ || !rightCameraCombo_ || !leftLensCombo_ || !rightLensCombo_) {
        return;
    }

    const bool autoFocusActive = workflow_->isAutoFocusActive();
    if (autoFocusActive) {
        // 工作线程正在独占两台相机和两个镜头。此时不仅禁用操作，
        // 也不从 GUI 线程读设备控制器的非原子状态，避免与镜头移动并发。
        modeSwitchButton_->setEnabled(false);
        for (QComboBox *combo : {leftCameraCombo_, rightCameraCombo_,
                                 leftLensCombo_, rightLensCombo_, triggerModeCombo_}) {
            combo->setEnabled(false);
        }
        for (QPushButton *button : {scanCamerasButton_, scanLensesButton_,
                                    openLeftCameraButton_, openRightCameraButton_,
                                    openLeftLensButton_, openRightLensButton_,
                                    chooseLeftPathButton_, chooseRightPathButton_,
                                    startCaptureButton_, stopCaptureButton_}) {
            button->setEnabled(false);
        }
        exposureSpin_->setEnabled(false);
        zoomSpin_->setEnabled(false);
        focusSpin_->setEnabled(false);
        irisSpin_->setEnabled(false);
        externalTriggerPanel_->setEnabled(false);
        startCaptureButton_->setText(QStringLiteral("自动对焦中"));
        flowHintLabel_->setText(QStringLiteral(
            "自动对焦正在使用临时软触发且不存盘；如需停止，请使用下方“取消”。"));
        updateAutoFocusUi();
        return;
    }

    const bool leftOpen = workflow_->isCameraOpen(OnlineWorkflow::CameraSide::Left);
    const bool rightOpen = workflow_->isCameraOpen(OnlineWorkflow::CameraSide::Right);
    const bool leftLensOpen = workflow_->isLensOpen(OnlineWorkflow::CameraSide::Left);
    const bool rightLensOpen = workflow_->isLensOpen(OnlineWorkflow::CameraSide::Right);
    const bool leftCapturing = workflow_->isCameraCapturing(OnlineWorkflow::CameraSide::Left);
    const bool rightCapturing = workflow_->isCameraCapturing(OnlineWorkflow::CameraSide::Right);
    const bool anyCapturing = leftCapturing || rightCapturing;
    const bool captureActive = workflow_->isCaptureActive();
    const auto triggerMode = static_cast<OnlineWorkflow::TriggerMode>(
        triggerModeCombo_->currentData().toInt());

    modeSwitchButton_->setEnabled(!autoFocusActive);
    leftCameraCombo_->setEnabled(!leftOpen && !anyCapturing && !autoFocusActive);
    rightCameraCombo_->setEnabled(!rightOpen && !anyCapturing && !autoFocusActive);
    leftLensCombo_->setEnabled(!leftLensOpen && !anyCapturing && !autoFocusActive);
    rightLensCombo_->setEnabled(!rightLensOpen && !anyCapturing && !autoFocusActive);
    openLeftCameraButton_->setText(
        leftOpen ? QStringLiteral("关闭左相机") : QStringLiteral("打开左相机"));
    openRightCameraButton_->setText(
        rightOpen ? QStringLiteral("关闭右相机") : QStringLiteral("打开右相机"));
    openLeftLensButton_->setText(
        leftLensOpen ? QStringLiteral("关闭左镜头") : QStringLiteral("打开左镜头"));
    openRightLensButton_->setText(
        rightLensOpen ? QStringLiteral("关闭右镜头") : QStringLiteral("打开右镜头"));
    openLeftCameraButton_->setEnabled(
        !autoFocusActive && !anyCapturing
        && (leftOpen || !leftCameraCombo_->currentData().toString().isEmpty()));
    openRightCameraButton_->setEnabled(
        !autoFocusActive && !anyCapturing
        && (rightOpen || !rightCameraCombo_->currentData().toString().isEmpty()));
    openLeftLensButton_->setEnabled(
        !autoFocusActive && !anyCapturing
        && (leftLensOpen || leftLensCombo_->currentData().isValid()));
    openRightLensButton_->setEnabled(
        !autoFocusActive && !anyCapturing
        && (rightLensOpen || rightLensCombo_->currentData().isValid()));
    scanCamerasButton_->setEnabled(!autoFocusActive && !anyCapturing);
    scanLensesButton_->setEnabled(!autoFocusActive && !anyCapturing);

    chooseLeftPathButton_->setEnabled(!captureActive && !autoFocusActive);
    chooseRightPathButton_->setEnabled(!captureActive && !autoFocusActive);
    triggerModeCombo_->setEnabled(!captureActive && !autoFocusActive && leftOpen && rightOpen);
    exposureSpin_->setEnabled(!captureActive && !autoFocusActive && cameraParameterRangesReady_);
    zoomSpin_->setEnabled(!captureActive && !autoFocusActive && lensParameterRangesReady_);
    focusSpin_->setEnabled(!captureActive && !autoFocusActive && lensParameterRangesReady_);
    irisSpin_->setEnabled(!captureActive && !autoFocusActive && lensParameterRangesReady_);
    externalTriggerPanel_->setEnabled(
        !captureActive && !autoFocusActive
        && triggerMode == OnlineWorkflow::TriggerMode::External);

    const bool leftActivationReady =
        !leftTriggerActivationCombo_->property("parameterAvailable").toBool()
        || !leftTriggerActivationCombo_->currentData().toString().isEmpty();
    const bool rightActivationReady =
        !rightTriggerActivationCombo_->property("parameterAvailable").toBool()
        || !rightTriggerActivationCombo_->currentData().toString().isEmpty();
    const bool externalParametersReady =
        !leftTriggerSourceCombo_->currentData().toString().isEmpty()
        && !rightTriggerSourceCombo_->currentData().toString().isEmpty()
        && leftActivationReady && rightActivationReady;
    const bool softwareParametersReady = leftSoftwareTriggerReady_ && rightSoftwareTriggerReady_;
    const bool synchronizerReady =
        (leftCaptureChannelCombo_->currentData().toInt() == 0
         && rightCaptureChannelCombo_->currentData().toInt() == 0)
        || workflow_->isSynchronizerConnected();
    const bool triggerReady = triggerMode == OnlineWorkflow::TriggerMode::Software
        ? softwareParametersReady
        : externalParametersReady && synchronizerReady;
    const bool devicesReady = leftOpen && rightOpen && leftLensOpen && rightLensOpen;
    const bool pathsReady = !leftSavePathEdit_->text().isEmpty()
        && !rightSavePathEdit_->text().isEmpty();
    const bool readyToStart = devicesReady && pathsReady
        && cameraParameterRangesReady_ && lensParameterRangesReady_ && triggerReady;

    if (captureActive && triggerMode == OnlineWorkflow::TriggerMode::Software) {
        startCaptureButton_->setText(QStringLiteral("再次软触发"));
        startCaptureButton_->setEnabled(!autoFocusActive);
    } else {
        startCaptureButton_->setText(captureActive
                                         ? QStringLiteral("采集中")
                                         : QStringLiteral("同时采集"));
        startCaptureButton_->setEnabled(!captureActive && !autoFocusActive && readyToStart);
    }
    // 自动对焦的临时采集只能通过“取消”收尾，不走正式停采按钮。
    stopCaptureButton_->setEnabled(!autoFocusActive && (captureActive || anyCapturing));

    if (captureActive && triggerMode == OnlineWorkflow::TriggerMode::Software) {
        flowHintLabel_->setText(QStringLiteral(
            "软触发采集中：点击“再次软触发”会依次向左右相机各发送一条指令。"));
    } else if (captureActive) {
        flowHintLabel_->setText(QStringLiteral(
            "外触发采集中：相机已进入等待状态；程序只控制已选择的同步器通道。"));
    } else if (!devicesReady) {
        flowHintLabel_->setText(QStringLiteral(
            "请扫描并打开左右不同的相机和镜头控制器。"));
    } else if (!pathsReady) {
        flowHintLabel_->setText(QStringLiteral("请设置左右相机各自的存图目录。"));
    } else if (!cameraParameterRangesReady_ || !lensParameterRangesReady_) {
        flowHintLabel_->setText(QStringLiteral(
            "左右设备没有可用的共同参数范围，请查看状态信息并检查设备型号。"));
    } else if (!triggerReady) {
        flowHintLabel_->setText(triggerMode == OnlineWorkflow::TriggerMode::External
            ? QStringLiteral("请选择左右外触发输入源/边沿；选择同步器通道时还需连接同步器。")
            : QStringLiteral("至少一台相机不支持当前软触发设置。"));
    } else {
        flowHintLabel_->setText(QStringLiteral(
            "设备和参数已就绪，可以开始双路采集。"));
    }

    updateAutoFocusUi();
}

void OnlinePage::startCapture()
{
    OnlineWorkflow::CaptureSettings captureSettings;
    captureSettings.exposure = exposureSpin_->value();
    captureSettings.triggerMode = static_cast<OnlineWorkflow::TriggerMode>(
        triggerModeCombo_->currentData().toInt());
    captureSettings.leftTriggerSource = leftTriggerSourceCombo_->currentData().toString();
    captureSettings.rightTriggerSource = rightTriggerSourceCombo_->currentData().toString();
    captureSettings.leftTriggerActivation =
        leftTriggerActivationCombo_->currentData().toString();
    captureSettings.rightTriggerActivation =
        rightTriggerActivationCombo_->currentData().toString();
    captureSettings.leftSynchronizerChannel = leftCaptureChannelCombo_->currentData().toInt();
    captureSettings.rightSynchronizerChannel = rightCaptureChannelCombo_->currentData().toInt();

    OnlineWorkflow::LensSettings lensSettings;
    lensSettings.zoom = static_cast<quint16>(zoomSpin_->value());
    lensSettings.focus = static_cast<quint16>(focusSpin_->value());
    lensSettings.iris = static_cast<quint16>(irisSpin_->value());
    lensSettings.keepCurrentPositions = autoFocusResultReady_;

    workflow_->startCapture(captureSettings, lensSettings);
    updateCameraConnectionUi();
}

void OnlinePage::stopCapture()
{
    workflow_->stopCapture();
    updateCameraConnectionUi();
}

void OnlinePage::captureAutoFocusReference()
{
    if (workflow_->captureAutoFocusReference(exposureSpin_->value())) {
        invalidateAutoFocusResult();
        autoFocusStatusLabel_->setText(QStringLiteral("正在软触发获取左右 ROI 参考帧……"));
    }
    updateCameraConnectionUi();
}

void OnlinePage::startAutoFocus()
{
    OnlineAutoFocusRequest request;
    request.cameraExposure = exposureSpin_->value();
    request.leftRoi = leftPreviewView_->selectedImageRoi();
    request.rightRoi = rightPreviewView_->selectedImageRoi();
    request.leftReferenceFrame = leftLastFrame_;
    request.rightReferenceFrame = rightLastFrame_;

    invalidateAutoFocusResult();
    if (workflow_->startAutoFocus(request)) {
        autoFocusStatusLabel_->setText(QStringLiteral(
            "已启动：将按左镜头、右镜头的顺序执行粗曝光、粗对焦、细曝光、细对焦。"));
    }
    updateCameraConnectionUi();
}

void OnlinePage::cancelAutoFocus()
{
    workflow_->cancelAutoFocus();
    autoFocusStatusLabel_->setText(QStringLiteral("正在取消，等待当前镜头移动或取帧安全结束……"));
    updateAutoFocusUi();
}

void OnlinePage::clearAutoFocusRoi(bool leftCamera)
{
    RoiImageView *view = leftCamera ? leftPreviewView_ : rightPreviewView_;
    view->setSelectedImageRoi(QRect());
    handleAutoFocusRoiChanged(leftCamera, QRect());
}

void OnlinePage::handleAutoFocusRoiChanged(bool leftCamera, const QRect &roi)
{
    invalidateAutoFocusResult();
    const QString sideName = leftCamera ? QStringLiteral("左") : QStringLiteral("右");
    if (roi.isValid()) {
        autoFocusStatusLabel_->setText(
            QStringLiteral("已选%1 ROI：(%2,%3,%4×%5)。%6")
                .arg(sideName)
                .arg(roi.x())
                .arg(roi.y())
                .arg(roi.width())
                .arg(roi.height())
                .arg(QStringLiteral("只选一侧时会在另一侧做模板匹配。")));
    } else {
        autoFocusStatusLabel_->setText(
            QStringLiteral("已清除%1 ROI。").arg(sideName));
    }
    updateAutoFocusUi();
}

void OnlinePage::invalidateAutoFocusResult(const QString &reason)
{
    if (!autoFocusResultReady_) {
        return;
    }
    autoFocusResultReady_ = false;
    autoFocusResultLabel_->setText(reason.isEmpty()
        ? QStringLiteral("设备、参数或 ROI 已改变，上次自动对焦结果已失效。")
        : reason);
}

void OnlinePage::updateAutoFocusUi()
{
    if (!captureAutoFocusReferenceButton_ || !leftPreviewView_ || !rightPreviewView_) {
        return;
    }

    const bool active = workflow_->isAutoFocusActive();
    if (active) {
        captureAutoFocusReferenceButton_->setEnabled(false);
        startAutoFocusButton_->setEnabled(false);
        cancelAutoFocusButton_->setEnabled(true);
        clearLeftRoiButton_->setEnabled(false);
        clearRightRoiButton_->setEnabled(false);
        leftPreviewView_->setSelectionEnabled(false);
        rightPreviewView_->setSelectionEnabled(false);
        return;
    }

    const bool captureActive = workflow_->isCaptureActive();
    const bool leftCameraOpen = workflow_->isCameraOpen(OnlineWorkflow::CameraSide::Left);
    const bool rightCameraOpen = workflow_->isCameraOpen(OnlineWorkflow::CameraSide::Right);
    const bool leftLensOpen = workflow_->isLensOpen(OnlineWorkflow::CameraSide::Left);
    const bool rightLensOpen = workflow_->isLensOpen(OnlineWorkflow::CameraSide::Right);
    const bool camerasIdle = !workflow_->isCameraCapturing(OnlineWorkflow::CameraSide::Left)
        && !workflow_->isCameraCapturing(OnlineWorkflow::CameraSide::Right);
    const bool camerasReady = leftCameraOpen && rightCameraOpen
        && cameraParameterRangesReady_ && leftSoftwareTriggerReady_ && rightSoftwareTriggerReady_;
    const bool lensesReady = leftLensOpen && rightLensOpen && lensParameterRangesReady_;
    const bool hasLeftRoi = leftPreviewView_->selectedImageRoi().isValid();
    const bool hasRightRoi = rightPreviewView_->selectedImageRoi().isValid();
    const bool oneSidedRoiHasReferences = hasLeftRoi == hasRightRoi
        || (!leftLastFrame_.isNull() && !rightLastFrame_.isNull());

    captureAutoFocusReferenceButton_->setEnabled(
        !active && !captureActive && camerasIdle && camerasReady);
    startAutoFocusButton_->setEnabled(
        !active && !captureActive && camerasIdle && camerasReady && lensesReady
        && oneSidedRoiHasReferences);
    cancelAutoFocusButton_->setEnabled(active);
    clearLeftRoiButton_->setEnabled(!active && hasLeftRoi);
    clearRightRoiButton_->setEnabled(!active && hasRightRoi);
    leftPreviewView_->setSelectionEnabled(!active);
    rightPreviewView_->setSelectionEnabled(!active);
}

void OnlinePage::handleCameraFrame(bool leftCamera,
                                   const QImage &image,
                                   quint64 frameId,
                                   quint64 timestamp)
{
    Q_UNUSED(frameId)
    Q_UNUSED(timestamp)

    if (leftCamera) {
        leftLastFrame_ = image;
        updatePreview(leftPreviewView_, leftLastFrame_, QStringLiteral("左相机预览"));
    } else {
        rightLastFrame_ = image;
        updatePreview(rightPreviewView_, rightLastFrame_, QStringLiteral("右相机预览"));
    }
    updateAutoFocusUi();
}

void OnlinePage::updatePreview(RoiImageView *view, const QImage &image, const QString &emptyText)
{
    if (!view) {
        return;
    }
    view->setPlaceholderText(emptyText);
    if (image.isNull()) {
        view->setImage(QPixmap());
        return;
    }

    // ROI 保存原图坐标，在连续预览帧之间不应每帧被清空。
    view->updateImagePreservingSelection(QPixmap::fromImage(image));
}

void OnlinePage::resizeEvent(QResizeEvent *event)
{
    QWidget::resizeEvent(event);
}

void OnlinePage::showPendingMessage(const QString &message)
{
    statusLabel_->setText(QStringLiteral("状态：") + message);
}

void OnlinePage::switchControlPanel()
{
    const bool showSerialPanel = controlStack_->currentIndex() == 0;
    controlStack_->setCurrentIndex(showSerialPanel ? 1 : 0);

    if (showSerialPanel) {
        modeLabel_->setText(QStringLiteral("当前调整：同步器和云台"));
        modeSwitchButton_->setText(QStringLiteral("切换到：相机和镜头"));
        showPendingMessage(QStringLiteral("已切换到同步器和云台调整。"));
    } else {
        // 离开云台页面时主动停止运动，但保留串口连接，方便再次切回继续调整。
        if (workflow_->isGimbalConnected()) {
            workflow_->stopGimbal();
        }
        modeLabel_->setText(QStringLiteral("当前调整：相机和镜头"));
        modeSwitchButton_->setText(QStringLiteral("切换到：同步器和云台"));
        showPendingMessage(QStringLiteral("已切换到相机和镜头调整。"));
    }
}

void OnlinePage::refreshSerialPorts()
{
    const QString currentGimbalPort = workflow_->isGimbalConnected()
        ? workflow_->gimbalPortName() : gimbalPortCombo_->currentData().toString();
    const QString currentSynchronizerPort = workflow_->isSynchronizerConnected()
        ? workflow_->synchronizerPortName() : synchronizerPortCombo_->currentData().toString();

    const QStringList portNames = workflow_->availableSerialPorts();
    refillPortCombo(gimbalPortCombo_, portNames, currentGimbalPort);
    refillPortCombo(synchronizerPortCombo_, portNames, currentSynchronizerPort);

    updateGimbalConnectionUi(workflow_->isGimbalConnected());
    updateSynchronizerConnectionUi(workflow_->isSynchronizerConnected());
    appendSerialLog(QStringLiteral("已刷新串口列表，共发现 %1 个串口。").arg(portNames.size()));
}

void OnlinePage::updateGimbalConnectionUi(bool connected)
{
    gimbalPortCombo_->setEnabled(!connected);
    gimbalConnectButton_->setText(connected ? QStringLiteral("断开云台") : QStringLiteral("连接云台"));
    gimbalConnectButton_->setEnabled(connected || !gimbalPortCombo_->currentData().toString().isEmpty());
    gimbalConnectionLabel_->setText(connected ? QStringLiteral("已连接") : QStringLiteral("未连接"));
    gimbalConnectionLabel_->setStyleSheet(connected
        ? QStringLiteral("color: #166534; font-weight: 600;")
        : QStringLiteral("color: #52606d;"));
}

void OnlinePage::updateSynchronizerConnectionUi(bool connected)
{
    synchronizerPortCombo_->setEnabled(!connected);
    synchronizerConnectButton_->setText(
        connected ? QStringLiteral("断开同步器") : QStringLiteral("连接同步器"));
    synchronizerConnectButton_->setEnabled(
        connected || !synchronizerPortCombo_->currentData().toString().isEmpty());
    synchronizerConnectionLabel_->setText(connected ? QStringLiteral("已连接") : QStringLiteral("未连接"));
    synchronizerConnectionLabel_->setStyleSheet(connected
        ? QStringLiteral("color: #166534; font-weight: 600;")
        : QStringLiteral("color: #52606d;"));
    // 外触发若选择了 CH1/CH2，开始按钮是否可用会依赖同步器连接状态。
    updateCameraConnectionUi();
}

void OnlinePage::appendSerialLog(const QString &message)
{
    if (serialLogEdit_) {
        serialLogEdit_->append(message);
    }
}
