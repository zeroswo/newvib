#include "onlinepage.h"

#include "onlineworkflow.h"
#include "roiimageview.h"

#include <QCheckBox>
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
#include <QPushButton>
#include <QResizeEvent>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QSlider>
#include <QSpinBox>
#include <QStackedWidget>
#include <QStringList>
#include <QTextDocument>
#include <QTextEdit>
#include <QVariant>
#include <QVBoxLayout>

#include <algorithm>

namespace {

constexpr int kZoomMinimum = 3835;
constexpr int kZoomMaximum = 7235;
constexpr int kFocusMinimum = 3007;
constexpr int kFocusMaximum = 9207;
constexpr int kIrisMinimum = 0;
constexpr int kIrisMaximum = 656;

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

    twoAOptimizationButton_ = new QPushButton(QStringLiteral("2A优化"), content);
    twoAOptimizationButton_->setMinimumSize(110, 42);
    twoAOptimizationButton_->setAccessibleName(QStringLiteral("在线测量2A优化"));
    titleLayout->addWidget(twoAOptimizationButton_);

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
    auto *previewBox = new QGroupBox(QStringLiteral("设备采集画面"), content);
    auto *previewLayout = new QGridLayout(previewBox);
    previewLayout->setContentsMargins(16, 20, 16, 16);
    previewLayout->setSpacing(16);

    previewLayout->addWidget(new QLabel(QStringLiteral("左相机"), previewBox), 0, 0);
    previewLayout->addWidget(new QLabel(QStringLiteral("右相机"), previewBox), 0, 1);
    leftPreviewView_ = new RoiImageView(previewBox);
    rightPreviewView_ = new RoiImageView(previewBox);
    leftPreviewView_->setPlaceholderText(QStringLiteral("左相机预览"));
    rightPreviewView_->setPlaceholderText(QStringLiteral("右相机预览"));
    leftPreviewView_->setAccessibleName(QStringLiteral("左相机预览区"));
    rightPreviewView_->setAccessibleName(QStringLiteral("右相机预览区"));
    leftPreviewView_->setSelectionEnabled(false);
    rightPreviewView_->setSelectionEnabled(false);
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
        QStringLiteral("状态：请扫描设备；打开任意一侧相机即可独立调试。"), content);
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
    connect(twoAOptimizationButton_, &QPushButton::clicked, this, [this]() {
        showPendingMessage(QStringLiteral("2A优化入口已保留在在线测量页面。"));
    });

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
        refreshLensParameterUi();
        updateCameraConnectionUi();
    });
    connect(workflow_, &OnlineWorkflow::lensParametersChanged, this,
            [this](OnlineWorkflow::CameraSide, const OnlineLensParameterSnapshot &) {
        // 镜头移动后重新检查能力快照；参数框仍表示“下一次要应用的目标值”。
        refreshLensParameterUi();
        updateCameraConnectionUi();
    });
    connect(workflow_, &OnlineWorkflow::captureActiveChanged,
            this, [this](bool) { updateCameraConnectionUi(); });
    connect(workflow_, &OnlineWorkflow::statusChanged,
            this, &OnlinePage::showPendingMessage);
    connect(workflow_, &OnlineWorkflow::serialLog,
            this, &OnlinePage::appendSerialLog);

    refreshSerialPorts();
    refreshCameraParameterUi();
    refreshLensParameterUi();
    updateCameraConnectionUi();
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

    auto *parameterBox = new QGroupBox(QStringLiteral("设备独立参数"), page);
    auto *parameterLayout = new QVBoxLayout(parameterBox);
    parameterLayout->setContentsMargins(16, 20, 16, 16);
    parameterLayout->setSpacing(12);

    auto *triggerLayout = new QHBoxLayout;
    triggerLayout->addWidget(new QLabel(QStringLiteral("触发模式"), parameterBox));
    triggerModeCombo_ = new QComboBox(parameterBox);
    triggerModeCombo_->addItem(QStringLiteral("软触发（按钮发送指令）"),
                               static_cast<int>(OnlineWorkflow::TriggerMode::Software));
    triggerModeCombo_->addItem(QStringLiteral("外触发（等待硬件脉冲）"),
                               static_cast<int>(OnlineWorkflow::TriggerMode::External));
    triggerModeCombo_->setMinimumHeight(36);
    triggerLayout->addWidget(triggerModeCombo_, 1);
    parameterLayout->addLayout(triggerLayout);

    auto *sideParametersLayout = new QHBoxLayout;
    sideParametersLayout->setSpacing(14);
    parameterLayout->addLayout(sideParametersLayout);

    auto makeSideParameters = [this, parameterBox, sideParametersLayout](
                                  const QString &title,
                                  bool leftSide,
                                  QDoubleSpinBox *&exposureSpin,
                                  QSlider *&zoomSlider,
                                  QSlider *&focusSlider,
                                  QSlider *&irisSlider,
                                  QCheckBox *&zoomInitializeCheck,
                                  QCheckBox *&focusInitializeCheck,
                                  QCheckBox *&irisInitializeCheck,
                                  QPushButton *&initializeButton,
                                  QLabel *&initializationLabel) {
        auto *sideBox = new QGroupBox(title, parameterBox);
        auto *form = new QFormLayout(sideBox);
        form->setContentsMargins(12, 18, 12, 12);
        form->setHorizontalSpacing(10);
        form->setVerticalSpacing(9);

        exposureSpin = new QDoubleSpinBox(sideBox);
        exposureSpin->setRange(1.0, 1000000.0);
        exposureSpin->setDecimals(3);
        exposureSpin->setValue(1000.0);
        exposureSpin->setSuffix(QStringLiteral(" μs"));
        exposureSpin->setMinimumHeight(34);
        form->addRow(QStringLiteral("曝光时间"), exposureSpin);

        auto addLensSlider = [this, form, sideBox, leftSide](
                                 const QString &name,
                                 int minimum,
                                 int maximum,
                                 int initialValue,
                                 int axis,
                                 QSlider *&slider) {
            auto *row = new QWidget(sideBox);
            auto *rowLayout = new QHBoxLayout(row);
            rowLayout->setContentsMargins(0, 0, 0, 0);
            rowLayout->setSpacing(8);
            slider = new QSlider(Qt::Horizontal, row);
            slider->setRange(minimum, maximum);
            slider->setValue(initialValue);
            slider->setPageStep(std::max(1, (maximum - minimum) / 20));
            slider->setAccessibleName(
                QStringLiteral("%1镜头%2地址").arg(leftSide ? QStringLiteral("左")
                                                            : QStringLiteral("右"),
                                                   name));
            auto *valueLabel = new QLabel(QString::number(initialValue), row);
            valueLabel->setMinimumWidth(50);
            valueLabel->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
            rowLayout->addWidget(slider, 1);
            rowLayout->addWidget(valueLabel);
            form->addRow(QStringLiteral("%1（%2–%3）")
                             .arg(name)
                             .arg(minimum)
                             .arg(maximum),
                         row);

            connect(slider, &QSlider::valueChanged, this,
                    [this, valueLabel, slider, leftSide, axis](int value) {
                valueLabel->setText(QString::number(value));
                if (!slider->isSliderDown()
                    && !slider->property("refreshing").toBool()) {
                    applyLensParameter(leftSide, axis);
                }
            });
            connect(slider, &QSlider::sliderReleased, this,
                    [this, leftSide, axis]() { applyLensParameter(leftSide, axis); });
        };

        addLensSlider(QStringLiteral("Zoom"), kZoomMinimum, kZoomMaximum,
                      5000, 0, zoomSlider);
        addLensSlider(QStringLiteral("Focus"), kFocusMinimum, kFocusMaximum,
                      5000, 1, focusSlider);
        addLensSlider(QStringLiteral("Iris"), kIrisMinimum, kIrisMaximum,
                      300, 2, irisSlider);

        auto *initializeRow = new QWidget(sideBox);
        auto *initializeLayout = new QHBoxLayout(initializeRow);
        initializeLayout->setContentsMargins(0, 0, 0, 0);
        initializeLayout->setSpacing(8);
        zoomInitializeCheck = new QCheckBox(QStringLiteral("Zoom"), initializeRow);
        focusInitializeCheck = new QCheckBox(QStringLiteral("Focus"), initializeRow);
        irisInitializeCheck = new QCheckBox(QStringLiteral("Iris"), initializeRow);
        for (QCheckBox *check : {zoomInitializeCheck, focusInitializeCheck,
                                 irisInitializeCheck}) {
            check->setChecked(true);
            connect(check, &QCheckBox::toggled, this,
                    [this](bool) { updateCameraConnectionUi(); });
        }
        initializeButton = new QPushButton(QStringLiteral("初始化选中轴"), initializeRow);
        initializeButton->setMinimumHeight(36);
        initializeButton->setAccessibleName(
            leftSide ? QStringLiteral("初始化左镜头选中轴")
                     : QStringLiteral("初始化右镜头选中轴"));
        connect(initializeButton, &QPushButton::clicked, this,
                [this, leftSide]() { initializeLensAxes(leftSide); });
        initializeLayout->addWidget(zoomInitializeCheck);
        initializeLayout->addWidget(focusInitializeCheck);
        initializeLayout->addWidget(irisInitializeCheck);
        initializeLayout->addStretch();
        initializeLayout->addWidget(initializeButton);
        form->addRow(QStringLiteral("初始化选项"), initializeRow);

        initializationLabel = new QLabel(QStringLiteral("初始化状态：镜头未连接"), sideBox);
        initializationLabel->setWordWrap(true);
        initializationLabel->setStyleSheet(QStringLiteral("color: #52606d;"));
        form->addRow(QString(), initializationLabel);
        sideParametersLayout->addWidget(sideBox, 1);
    };

    makeSideParameters(QStringLiteral("左设备"), true,
                       leftExposureSpin_, leftZoomSlider_, leftFocusSlider_, leftIrisSlider_,
                       leftZoomInitializeCheck_, leftFocusInitializeCheck_,
                       leftIrisInitializeCheck_, initializeLeftLensButton_,
                       leftLensInitializationLabel_);
    makeSideParameters(QStringLiteral("右设备"), false,
                       rightExposureSpin_, rightZoomSlider_, rightFocusSlider_, rightIrisSlider_,
                       rightZoomInitializeCheck_, rightFocusInitializeCheck_,
                       rightIrisInitializeCheck_, initializeRightLensButton_,
                       rightLensInitializationLabel_);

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
    parameterLayout->addWidget(new QLabel(QStringLiteral("外触发设置"), parameterBox));
    parameterLayout->addWidget(externalTriggerPanel_);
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

    startCaptureButton_ = new QPushButton(QStringLiteral("开始采集"), flowBox);
    stopCaptureButton_ = new QPushButton(QStringLiteral("停止采集"), flowBox);
    startCaptureButton_->setMinimumHeight(44);
    stopCaptureButton_->setMinimumHeight(44);
    startCaptureButton_->setEnabled(false);
    stopCaptureButton_->setEnabled(false);
    flowLayout->addWidget(startCaptureButton_);
    flowLayout->addWidget(stopCaptureButton_);
    flowLayout->addStretch();
    flowHintLabel_ = new QLabel(
        QStringLiteral("打开任意一侧相机并设置该侧存图路径后即可调试。"), flowBox);
    flowHintLabel_->setWordWrap(true);
    flowHintLabel_->setStyleSheet(QStringLiteral("color: #52606d;"));
    flowLayout->addWidget(flowHintLabel_);
    settingsLayout->addWidget(flowBox);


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

        showPendingMessage(QStringLiteral("正在打开%1镜头控制器（不会自动初始化）……")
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
    if (!leftExposureSpin_ || !rightExposureSpin_
        || !leftTriggerSourceCombo_ || !rightTriggerSourceCombo_) {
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

    auto applyExposureRange = [](QDoubleSpinBox *spin,
                                 const OnlineCameraParameterSnapshot &snapshot,
                                 bool open,
                                 bool &ready) {
        ready = open && snapshot.valid
            && snapshot.exposure.available && snapshot.exposure.writable
            && snapshot.exposure.minimum <= snapshot.exposure.maximum;
        if (!ready) {
            return;
        }
        const double oldValue = spin->value();
        const QSignalBlocker blocker(spin);
        spin->setRange(snapshot.exposure.minimum, snapshot.exposure.maximum);
        spin->setValue(std::max(snapshot.exposure.minimum,
                                std::min(snapshot.exposure.maximum, oldValue)));
    };
    applyExposureRange(leftExposureSpin_, left, leftOpen, leftCameraParametersReady_);
    applyExposureRange(rightExposureSpin_, right, rightOpen, rightCameraParametersReady_);
}

void OnlinePage::refreshLensParameterUi()
{
    if (!leftZoomSlider_ || !leftFocusSlider_ || !leftIrisSlider_
        || !rightZoomSlider_ || !rightFocusSlider_ || !rightIrisSlider_) {
        return;
    }

    const OnlineLensParameterSnapshot left =
        workflow_->lensParameters(OnlineWorkflow::CameraSide::Left);
    const OnlineLensParameterSnapshot right =
        workflow_->lensParameters(OnlineWorkflow::CameraSide::Right);
    auto applySnapshot = [](const OnlineLensParameterSnapshot &snapshot,
                            QSlider *zoom,
                            QSlider *focus,
                            QSlider *iris,
                            QLabel *initializationLabel,
                            bool &ready,
                            bool &zoomAvailable,
                            bool &focusAvailable,
                            bool &irisAvailable,
                            bool &zoomInitialized,
                            bool &focusInitialized,
                            bool &irisInitialized) {
        const bool zoomReady = snapshot.zoom.available
            && snapshot.zoom.minimum <= kZoomMinimum
            && snapshot.zoom.maximum >= kZoomMaximum;
        const bool focusReady = snapshot.focus.available
            && snapshot.focus.minimum <= kFocusMinimum
            && snapshot.focus.maximum >= kFocusMaximum;
        const bool irisReady = snapshot.iris.available
            && snapshot.iris.minimum <= kIrisMinimum
            && snapshot.iris.maximum >= kIrisMaximum;
        zoomAvailable = snapshot.valid && zoomReady;
        focusAvailable = snapshot.valid && focusReady;
        irisAvailable = snapshot.valid && irisReady;
        ready = snapshot.valid && (zoomAvailable || focusAvailable || irisAvailable);
        zoomInitialized = zoomAvailable && snapshot.zoom.initialized;
        focusInitialized = focusAvailable && snapshot.focus.initialized;
        irisInitialized = irisAvailable && snapshot.iris.initialized;
        initializationLabel->setText(snapshot.valid
            ? QStringLiteral("初始化状态：Zoom %1｜Focus %2｜Iris %3")
                  .arg(zoomInitialized ? QStringLiteral("已完成") : QStringLiteral("未完成"),
                       focusInitialized ? QStringLiteral("已完成") : QStringLiteral("未完成"),
                       irisInitialized ? QStringLiteral("已完成") : QStringLiteral("未完成"))
            : QStringLiteral("初始化状态：镜头未连接"));
        if (!ready) {
            return;
        }

        zoom->setProperty("refreshing", true);
        focus->setProperty("refreshing", true);
        iris->setProperty("refreshing", true);
        zoom->setValue(std::max(kZoomMinimum,
                                std::min(kZoomMaximum, static_cast<int>(snapshot.zoom.current))));
        focus->setValue(std::max(kFocusMinimum,
                                 std::min(kFocusMaximum, static_cast<int>(snapshot.focus.current))));
        iris->setValue(std::max(kIrisMinimum,
                                std::min(kIrisMaximum, static_cast<int>(snapshot.iris.current))));
        zoom->setProperty("refreshing", false);
        focus->setProperty("refreshing", false);
        iris->setProperty("refreshing", false);
    };

    applySnapshot(left, leftZoomSlider_, leftFocusSlider_, leftIrisSlider_,
                  leftLensInitializationLabel_, leftLensParametersReady_,
                  leftZoomAvailable_, leftFocusAvailable_, leftIrisAvailable_,
                  leftZoomInitialized_, leftFocusInitialized_, leftIrisInitialized_);
    applySnapshot(right, rightZoomSlider_, rightFocusSlider_, rightIrisSlider_,
                  rightLensInitializationLabel_, rightLensParametersReady_,
                  rightZoomAvailable_, rightFocusAvailable_, rightIrisAvailable_,
                  rightZoomInitialized_, rightFocusInitialized_, rightIrisInitialized_);
}

void OnlinePage::initializeLensAxes(bool leftLens)
{
    const OnlineWorkflow::CameraSide side = leftLens
        ? OnlineWorkflow::CameraSide::Left
        : OnlineWorkflow::CameraSide::Right;
    QCheckBox *zoomCheck = leftLens ? leftZoomInitializeCheck_ : rightZoomInitializeCheck_;
    QCheckBox *focusCheck = leftLens ? leftFocusInitializeCheck_ : rightFocusInitializeCheck_;
    QCheckBox *irisCheck = leftLens ? leftIrisInitializeCheck_ : rightIrisInitializeCheck_;
    const bool initializeZoom = zoomCheck->isChecked()
        && (leftLens ? leftZoomAvailable_ : rightZoomAvailable_);
    const bool initializeFocus = focusCheck->isChecked()
        && (leftLens ? leftFocusAvailable_ : rightFocusAvailable_);
    const bool initializeIris = irisCheck->isChecked()
        && (leftLens ? leftIrisAvailable_ : rightIrisAvailable_);
    if (!workflow_->isLensOpen(side)
        || (!initializeZoom && !initializeFocus && !initializeIris)) {
        return;
    }

    showPendingMessage(QStringLiteral("正在初始化%1镜头的选中轴，请稍候……")
                           .arg(leftLens ? QStringLiteral("左") : QStringLiteral("右")));
    workflow_->initializeLensAxes(
        side, initializeZoom, initializeFocus, initializeIris);
    refreshLensParameterUi();
    updateCameraConnectionUi();
}

void OnlinePage::applyLensParameter(bool leftLens, int axis)
{
    const OnlineWorkflow::CameraSide side = leftLens
        ? OnlineWorkflow::CameraSide::Left
        : OnlineWorkflow::CameraSide::Right;
    const bool ready = leftLens ? leftLensParametersReady_ : rightLensParametersReady_;
    if (!ready || workflow_->isCaptureActive() || !workflow_->isLensOpen(side)) {
        return;
    }

    QSlider *slider = nullptr;
    OnlineWorkflow::LensAxis lensAxis = OnlineWorkflow::LensAxis::Zoom;
    if (axis == 0) {
        slider = leftLens ? leftZoomSlider_ : rightZoomSlider_;
    } else if (axis == 1) {
        slider = leftLens ? leftFocusSlider_ : rightFocusSlider_;
        lensAxis = OnlineWorkflow::LensAxis::Focus;
    } else {
        slider = leftLens ? leftIrisSlider_ : rightIrisSlider_;
        lensAxis = OnlineWorkflow::LensAxis::Iris;
    }

    workflow_->setLensAxis(side, lensAxis, static_cast<quint16>(slider->value()));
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
        && !workflow_->isCaptureActive());
    updateCameraConnectionUi();
}

void OnlinePage::updateCameraConnectionUi()
{
    if (!leftCameraCombo_ || !rightCameraCombo_ || !leftLensCombo_ || !rightLensCombo_) {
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

    modeSwitchButton_->setEnabled(true);
    leftCameraCombo_->setEnabled(!leftOpen && !anyCapturing);
    rightCameraCombo_->setEnabled(!rightOpen && !anyCapturing);
    leftLensCombo_->setEnabled(!leftLensOpen && !anyCapturing);
    rightLensCombo_->setEnabled(!rightLensOpen && !anyCapturing);
    openLeftCameraButton_->setText(
        leftOpen ? QStringLiteral("关闭左相机") : QStringLiteral("打开左相机"));
    openRightCameraButton_->setText(
        rightOpen ? QStringLiteral("关闭右相机") : QStringLiteral("打开右相机"));
    openLeftLensButton_->setText(
        leftLensOpen ? QStringLiteral("关闭左镜头") : QStringLiteral("打开左镜头"));
    openRightLensButton_->setText(
        rightLensOpen ? QStringLiteral("关闭右镜头") : QStringLiteral("打开右镜头"));
    openLeftCameraButton_->setEnabled(
        !anyCapturing
        && (leftOpen || !leftCameraCombo_->currentData().toString().isEmpty()));
    openRightCameraButton_->setEnabled(
        !anyCapturing
        && (rightOpen || !rightCameraCombo_->currentData().toString().isEmpty()));
    openLeftLensButton_->setEnabled(
        !anyCapturing
        && (leftLensOpen || leftLensCombo_->currentData().isValid()));
    openRightLensButton_->setEnabled(
        !anyCapturing
        && (rightLensOpen || rightLensCombo_->currentData().isValid()));
    scanCamerasButton_->setEnabled(!anyCapturing);
    scanLensesButton_->setEnabled(!anyCapturing);

    chooseLeftPathButton_->setEnabled(!captureActive);
    chooseRightPathButton_->setEnabled(!captureActive);
    triggerModeCombo_->setEnabled(!captureActive && (leftOpen || rightOpen));
    leftExposureSpin_->setEnabled(
        !captureActive && leftOpen && leftCameraParametersReady_);
    rightExposureSpin_->setEnabled(
        !captureActive && rightOpen && rightCameraParametersReady_);
    leftZoomSlider_->setEnabled(
        !captureActive && leftLensOpen && leftLensParametersReady_ && leftZoomInitialized_);
    leftFocusSlider_->setEnabled(
        !captureActive && leftLensOpen && leftLensParametersReady_ && leftFocusInitialized_);
    leftIrisSlider_->setEnabled(
        !captureActive && leftLensOpen && leftLensParametersReady_ && leftIrisInitialized_);
    rightZoomSlider_->setEnabled(
        !captureActive && rightLensOpen && rightLensParametersReady_ && rightZoomInitialized_);
    rightFocusSlider_->setEnabled(
        !captureActive && rightLensOpen && rightLensParametersReady_ && rightFocusInitialized_);
    rightIrisSlider_->setEnabled(
        !captureActive && rightLensOpen && rightLensParametersReady_ && rightIrisInitialized_);

    leftZoomInitializeCheck_->setEnabled(
        !captureActive && leftLensOpen && leftZoomAvailable_);
    leftFocusInitializeCheck_->setEnabled(
        !captureActive && leftLensOpen && leftFocusAvailable_);
    leftIrisInitializeCheck_->setEnabled(
        !captureActive && leftLensOpen && leftIrisAvailable_);
    rightZoomInitializeCheck_->setEnabled(
        !captureActive && rightLensOpen && rightZoomAvailable_);
    rightFocusInitializeCheck_->setEnabled(
        !captureActive && rightLensOpen && rightFocusAvailable_);
    rightIrisInitializeCheck_->setEnabled(
        !captureActive && rightLensOpen && rightIrisAvailable_);
    const bool leftInitializationSelected =
        (leftZoomAvailable_ && leftZoomInitializeCheck_->isChecked())
        || (leftFocusAvailable_ && leftFocusInitializeCheck_->isChecked())
        || (leftIrisAvailable_ && leftIrisInitializeCheck_->isChecked());
    const bool rightInitializationSelected =
        (rightZoomAvailable_ && rightZoomInitializeCheck_->isChecked())
        || (rightFocusAvailable_ && rightFocusInitializeCheck_->isChecked())
        || (rightIrisAvailable_ && rightIrisInitializeCheck_->isChecked());
    initializeLeftLensButton_->setEnabled(
        !captureActive && leftLensOpen && leftLensParametersReady_
        && leftInitializationSelected);
    initializeRightLensButton_->setEnabled(
        !captureActive && rightLensOpen && rightLensParametersReady_
        && rightInitializationSelected);
    externalTriggerPanel_->setEnabled(
        !captureActive
        && triggerMode == OnlineWorkflow::TriggerMode::External);
    for (QComboBox *combo : {leftTriggerSourceCombo_, leftTriggerActivationCombo_,
                             leftCaptureChannelCombo_}) {
        combo->setEnabled(externalTriggerPanel_->isEnabled() && leftOpen);
    }
    for (QComboBox *combo : {rightTriggerSourceCombo_, rightTriggerActivationCombo_,
                             rightCaptureChannelCombo_}) {
        combo->setEnabled(externalTriggerPanel_->isEnabled() && rightOpen);
    }

    const bool leftActivationReady =
        !leftTriggerActivationCombo_->property("parameterAvailable").toBool()
        || !leftTriggerActivationCombo_->currentData().toString().isEmpty();
    const bool rightActivationReady =
        !rightTriggerActivationCombo_->property("parameterAvailable").toBool()
        || !rightTriggerActivationCombo_->currentData().toString().isEmpty();
    const bool externalParametersReady =
        (!leftOpen
         || (!leftTriggerSourceCombo_->currentData().toString().isEmpty()
             && leftActivationReady))
        && (!rightOpen
            || (!rightTriggerSourceCombo_->currentData().toString().isEmpty()
                && rightActivationReady));
    const bool softwareParametersReady =
        (!leftOpen || leftSoftwareTriggerReady_)
        && (!rightOpen || rightSoftwareTriggerReady_);
    const bool synchronizerReady =
        ((!leftOpen || leftCaptureChannelCombo_->currentData().toInt() == 0)
         && (!rightOpen || rightCaptureChannelCombo_->currentData().toInt() == 0))
        || workflow_->isSynchronizerConnected();
    const bool triggerReady = triggerMode == OnlineWorkflow::TriggerMode::Software
        ? softwareParametersReady
        : externalParametersReady && synchronizerReady;
    const bool devicesReady = leftOpen || rightOpen;
    const bool pathsReady = (!leftOpen || !leftSavePathEdit_->text().isEmpty())
        && (!rightOpen || !rightSavePathEdit_->text().isEmpty());
    const bool cameraParametersReady =
        (!leftOpen || leftCameraParametersReady_)
        && (!rightOpen || rightCameraParametersReady_);
    const bool lensParametersReady =
        (!leftOpen || !leftLensOpen || leftLensParametersReady_)
        && (!rightOpen || !rightLensOpen || rightLensParametersReady_);
    const bool readyToStart = devicesReady && pathsReady
        && cameraParametersReady && lensParametersReady && triggerReady;

    if (captureActive && triggerMode == OnlineWorkflow::TriggerMode::Software) {
        startCaptureButton_->setText(QStringLiteral("再次软触发"));
        startCaptureButton_->setEnabled(true);
    } else {
        startCaptureButton_->setText(captureActive
                                         ? QStringLiteral("采集中")
                                         : QStringLiteral("开始采集"));
        startCaptureButton_->setEnabled(!captureActive && readyToStart);
    }
    stopCaptureButton_->setEnabled((captureActive || anyCapturing));

    if (captureActive && triggerMode == OnlineWorkflow::TriggerMode::Software) {
        flowHintLabel_->setText(QStringLiteral(
            "软触发采集中：点击“再次软触发”会向当前采集相机发送指令。"));
    } else if (captureActive) {
        flowHintLabel_->setText(QStringLiteral(
            "外触发采集中：相机已进入等待状态；程序只控制已选择的同步器通道。"));
    } else if (!devicesReady) {
        flowHintLabel_->setText(QStringLiteral(
            "请扫描并打开任意一侧相机；镜头控制器可按需单独连接。"));
    } else if (!pathsReady) {
        flowHintLabel_->setText(QStringLiteral("请为每台已打开的相机设置存图目录。"));
    } else if (!cameraParametersReady || !lensParametersReady) {
        flowHintLabel_->setText(QStringLiteral(
            "已连接设备的参数不可用，请查看状态信息并检查设备型号。"));
    } else if (!triggerReady) {
        flowHintLabel_->setText(triggerMode == OnlineWorkflow::TriggerMode::External
            ? QStringLiteral("请为已打开相机选择外触发输入源/边沿；使用同步器通道时还需连接同步器。")
            : QStringLiteral("已打开的相机不支持当前软触发设置。"));
    } else {
        flowHintLabel_->setText(leftOpen && rightOpen
            ? QStringLiteral("两侧设备和独立参数已就绪，可以开始双路采集。")
            : QStringLiteral("单侧设备和参数已就绪，可以开始调试采集。"));
    }

}

void OnlinePage::startCapture()
{
    OnlineWorkflow::CaptureSettings captureSettings;
    captureSettings.leftExposure = leftExposureSpin_->value();
    captureSettings.rightExposure = rightExposureSpin_->value();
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

    OnlineWorkflow::LensSettings leftLensSettings;
    leftLensSettings.zoom = static_cast<quint16>(leftZoomSlider_->value());
    leftLensSettings.focus = static_cast<quint16>(leftFocusSlider_->value());
    leftLensSettings.iris = static_cast<quint16>(leftIrisSlider_->value());

    OnlineWorkflow::LensSettings rightLensSettings;
    rightLensSettings.zoom = static_cast<quint16>(rightZoomSlider_->value());
    rightLensSettings.focus = static_cast<quint16>(rightFocusSlider_->value());
    rightLensSettings.iris = static_cast<quint16>(rightIrisSlider_->value());

    workflow_->startCapture(captureSettings, leftLensSettings, rightLensSettings);
    updateCameraConnectionUi();
}

void OnlinePage::stopCapture()
{
    workflow_->stopCapture();
    updateCameraConnectionUi();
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

    view->setImage(QPixmap::fromImage(image));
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
