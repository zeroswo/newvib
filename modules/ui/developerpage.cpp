#include "developerpage.h"

#include "algorithmparameterpanel.h"
#include <QSplitter>
#include <QTabWidget>
#include "cameracontroller.h"
#include "findcircle.h"
#include "markermatcher.h"
#include "reconstruct.h"
#include "roiimageview.h"
#include "templatematch.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDir>
#include <QDialog>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFrame>
#include <QGridLayout>
#include <QGroupBox>
#include <QHideEvent>
#include <QHBoxLayout>
#include <QImage>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPainter>
#include <QPixmap>
#include <QPushButton>
#include <QResizeEvent>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QVBoxLayout>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <array>
#include <vector>

namespace {

std::string toLocalPath(const QString &path)
{
    // OpenCV 的 imread 接收 std::string。
    // Windows 路径里可能有中文，所以这里使用本地编码，避免直接 toStdString 造成乱码。
    return QFileInfo(path).absoluteFilePath().toLocal8Bit().constData();
}

class ZoomablePreviewLabel : public QLabel
{
public:
    explicit ZoomablePreviewLabel(QWidget *parent = nullptr)
        : QLabel(parent)
    {
    }

    void setOriginalPixmap(const QPixmap &pixmap)
    {
        // QLabel 里显示的是缩略图，这里额外保存一份原始图。
        // 用户点击预览框时，弹窗里显示这份原始图，细节会更清楚。
        originalPixmap_ = pixmap;
        setCursor(originalPixmap_.isNull() ? Qt::ArrowCursor : Qt::PointingHandCursor);
        setToolTip(originalPixmap_.isNull() ? QString() : "点击放大查看");
    }

protected:
    void mousePressEvent(QMouseEvent *event) override
    {
        if (event->button() != Qt::LeftButton || originalPixmap_.isNull()) {
            QLabel::mousePressEvent(event);
            return;
        }

        auto *dialog = new QDialog(this);
        dialog->setAttribute(Qt::WA_DeleteOnClose);
        dialog->setWindowTitle("图片放大预览");
        dialog->resize(qMin(originalPixmap_.width() + 80, 1500),
                       qMin(originalPixmap_.height() + 100, 950));

        auto *layout = new QVBoxLayout(dialog);
        layout->setContentsMargins(10, 10, 10, 10);

        auto *scrollArea = new QScrollArea(dialog);
        scrollArea->setWidgetResizable(false);

        auto *imageLabel = new QLabel(scrollArea);
        imageLabel->setAlignment(Qt::AlignCenter);
        imageLabel->setPixmap(originalPixmap_);
        imageLabel->resize(originalPixmap_.size());

        scrollArea->setWidget(imageLabel);
        layout->addWidget(scrollArea);

        dialog->show();
    }

private:
    QPixmap originalPixmap_;
};

QLabel *createPreviewLabel(QWidget *parent)
{
    // 统一创建预览图控件：灰色背景、固定最小高度、图片居中显示。
    auto *label = new ZoomablePreviewLabel(parent);
    label->setMinimumSize(220, 180);
    label->setAlignment(Qt::AlignCenter);
    label->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    label->setStyleSheet("background: #eef2f7; color: #52606d; border: 1px solid #cbd5e1;");
    label->setText("未生成");
    return label;
}

std::vector<MarkerMatchPoint> toMatchPoints(const std::vector<Point2D> &markers)
{
    std::vector<MarkerMatchPoint> points;
    points.reserve(markers.size());
    for (const Point2D &marker : markers) {
        points.push_back({marker.x, marker.y, marker.type});
    }
    return points;
}

const char *shortMarkerTypeName(EllipseMarkerType type)
{
    switch (type) {
    case EllipseMarkerType::ClockwiseSingleEllipse:
        return "CW";
    case EllipseMarkerType::CounterClockwiseSingleEllipse:
        return "CCW";
    case EllipseMarkerType::ConcentricEllipse:
        return "D";
    }
    return "?";
}

QPixmap createMatchedMarkerPixmap(const cv::Mat &grayImage,
                                  const std::vector<Point2D> &markers,
                                  const MarkerMatchResult &matchResult,
                                  bool sourceSide)
{
    // 两张输出图使用同一个 pairIndex+1 作为显示编号。
    // 未被 Hungarian 保留的点标 U，方便直接检查漏配和虚拟点过滤结果。
    cv::Mat annotated;
    cv::cvtColor(grayImage, annotated, cv::COLOR_GRAY2BGR);

    std::vector<int> displayedIds(markers.size(), 0);
    for (int pairIndex = 0; pairIndex < static_cast<int>(matchResult.pairs.size()); ++pairIndex) {
        const MarkerMatchPair &pair = matchResult.pairs[pairIndex];
        const int markerIndex = sourceSide ? pair.sourceIndex : pair.targetIndex;
        if (markerIndex >= 0 && markerIndex < static_cast<int>(displayedIds.size())) {
            displayedIds[markerIndex] = pairIndex + 1;
        }
    }

    const std::array<cv::Scalar, 8> colors = {
        cv::Scalar(66, 135, 245),
        cv::Scalar(80, 180, 80),
        cv::Scalar(220, 110, 60),
        cv::Scalar(180, 80, 210),
        cv::Scalar(40, 190, 210),
        cv::Scalar(200, 160, 40),
        cv::Scalar(120, 210, 160),
        cv::Scalar(220, 90, 140)
    };
    const int radius = std::max(7, std::min(grayImage.cols, grayImage.rows) / 100);
    const double fontScale = std::max(0.55, radius / 12.0);

    for (int index = 0; index < static_cast<int>(markers.size()); ++index) {
        const Point2D &marker = markers[index];
        const cv::Point center(
            cvRound(marker.x),
            cvRound(marker.y));
        const int displayedId = displayedIds[index];
        const cv::Scalar color = displayedId > 0
            ? colors[(displayedId - 1) % colors.size()]
            : cv::Scalar(40, 40, 230);
        cv::circle(annotated, center, radius, color, 3, cv::LINE_AA);

        const std::string text = displayedId > 0
            ? std::to_string(displayedId) + ":" + shortMarkerTypeName(marker.type)
            : std::string("U:") + shortMarkerTypeName(marker.type);
        const cv::Point textOrigin(center.x + radius + 3, center.y - radius - 2);
        cv::putText(annotated, text, textOrigin, cv::FONT_HERSHEY_SIMPLEX,
                    fontScale, cv::Scalar(20, 20, 20), 5, cv::LINE_AA);
        cv::putText(annotated, text, textOrigin, cv::FONT_HERSHEY_SIMPLEX,
                    fontScale, color, 2, cv::LINE_AA);
    }

    cv::Mat rgb;
    cv::cvtColor(annotated, rgb, cv::COLOR_BGR2RGB);
    const QImage image(
        rgb.data, rgb.cols, rgb.rows, static_cast<int>(rgb.step), QImage::Format_RGB888);
    return QPixmap::fromImage(image.copy());
}

} // namespace

DeveloperPage::DeveloperPage(QWidget *parent)
    : QWidget(parent)
    , cameraController_(new CameraController)
{
    // 开发者测试页是给你自己验证算法模块用的。
    // 所以这里保留操作入口、图像预览和状态文字，不再放一堆暂时不能点击的旧按钮。
    auto *outerLayout = new QVBoxLayout(this);
    outerLayout->setContentsMargins(0, 0, 0, 0);

    auto *scrollArea = new QScrollArea(this);
    scrollArea->setWidgetResizable(true);
    scrollArea->setFrameShape(QFrame::NoFrame);
    outerLayout->addWidget(scrollArea);

    auto *content = new QWidget(scrollArea);
    content->setMinimumWidth(0);
    content->setObjectName("pageSurface");

    auto *rootLayout = new QVBoxLayout(content);
    rootLayout->setContentsMargins(20, 18, 20, 18);
    rootLayout->setSpacing(18);

    auto *title = new QLabel("开发者测试", content);
    title->setStyleSheet("font-size: 26px; font-weight: 600; color: #1f2933;");
    rootLayout->addWidget(title);
    auto* workspace = new QSplitter(Qt::Horizontal, content);
    auto* experiments = new QTabWidget(workspace);
    parameters_ = new AlgorithmParameterPanel(workspace);
    parameters_->setMinimumWidth(320);
    workspace->addWidget(experiments); workspace->addWidget(parameters_);
    workspace->setStretchFactor(0, 3); workspace->setStretchFactor(1, 1); workspace->setSizes({1000, 340});
    rootLayout->addWidget(workspace, 1);
    auto addExperiment = [experiments](QWidget* widget, const QString& title) {
        auto* scroll = new QScrollArea(experiments); scroll->setWidgetResizable(true); scroll->setFrameShape(QFrame::NoFrame);
        scroll->setWidget(widget); experiments->addTab(scroll, title);
    };


    auto *cameraBox = new QGroupBox("单相机回调内存取图测试", content);
    auto *cameraLayout = new QVBoxLayout(cameraBox);
    cameraLayout->setContentsMargins(16, 20, 16, 16);
    cameraLayout->setSpacing(12);

    auto *cameraSteps = new QLabel(
        "操作顺序：① 扫描  ② 选择并打开  ③ 设置参数（可先应用回读，开始采集也会自动应用）  "
        "④ 按需选择存图  ⑤ 开始回调采集。"
        "连续预览请选择 TriggerMode=Off；软件触发请选择 On + Software。",
        cameraBox);
    cameraSteps->setWordWrap(true);
    cameraSteps->setStyleSheet("color: #334155; background: #f1f5f9; border-radius: 4px; padding: 8px;");
    cameraLayout->addWidget(cameraSteps);

    auto *cameraDeviceLayout = new QHBoxLayout;
    cameraDeviceLayout->setSpacing(10);
    cameraDeviceLayout->addWidget(new QLabel("相机设备", cameraBox));
    cameraDeviceCombo_ = new QComboBox(cameraBox);
    cameraDeviceCombo_->addItem("请先扫描相机", QString());
    cameraDeviceCombo_->setMinimumWidth(120);
    scanCameraButton_ = new QPushButton("扫描相机", cameraBox);
    openCameraButton_ = new QPushButton("打开相机", cameraBox);
    closeCameraButton_ = new QPushButton("关闭相机", cameraBox);
    cameraDeviceLayout->addWidget(cameraDeviceCombo_, 1);
    cameraDeviceLayout->addWidget(scanCameraButton_);
    cameraDeviceLayout->addWidget(openCameraButton_);
    cameraDeviceLayout->addWidget(closeCameraButton_);
    cameraLayout->addLayout(cameraDeviceLayout);

    auto *cameraBodyLayout = new QVBoxLayout;
    cameraBodyLayout->setSpacing(16);

    auto *cameraControlBox = new QGroupBox("采集参数与操作", cameraBox);
    cameraControlBox->setMinimumWidth(240);
    cameraControlBox->setMaximumWidth(16777215);
    auto *cameraControlLayout = new QVBoxLayout(cameraControlBox);
    cameraControlLayout->setContentsMargins(14, 18, 14, 14);
    cameraControlLayout->setSpacing(12);

    auto *cameraParameterGrid = new QGridLayout;
    cameraParameterGrid->setHorizontalSpacing(10);
    cameraParameterGrid->setVerticalSpacing(10);

    cameraExposureSpin_ = new QDoubleSpinBox(cameraControlBox);
    cameraGainSpin_ = new QDoubleSpinBox(cameraControlBox);
    cameraFrameRateSpin_ = new QDoubleSpinBox(cameraControlBox);
    for (QDoubleSpinBox *spin : {cameraExposureSpin_, cameraGainSpin_, cameraFrameRateSpin_}) {
        spin->setDecimals(3);
        spin->setRange(0.0, 1000000000.0);
        spin->setKeyboardTracking(false);
        spin->setMinimumWidth(180);
        spin->setProperty("cameraWritable", false);
    }
    cameraExposureSpin_->setSuffix(" µs");
    cameraGainSpin_->setSuffix(" dB");
    cameraFrameRateSpin_->setSuffix(" fps");

    cameraFrameRateModeCombo_ = new QComboBox(cameraControlBox);
    cameraTriggerModeCombo_ = new QComboBox(cameraControlBox);
    cameraTriggerSourceCombo_ = new QComboBox(cameraControlBox);
    cameraTriggerActivationCombo_ = new QComboBox(cameraControlBox);
    for (QComboBox *combo : {cameraFrameRateModeCombo_, cameraTriggerModeCombo_,
                             cameraTriggerSourceCombo_, cameraTriggerActivationCombo_}) {
        combo->setMinimumWidth(180);
        combo->setProperty("cameraWritable", false);
    }

    cameraParameterGrid->addWidget(new QLabel("曝光时间", cameraControlBox), 0, 0);
    cameraParameterGrid->addWidget(cameraExposureSpin_, 0, 1);
    cameraParameterGrid->addWidget(new QLabel("增益", cameraControlBox), 1, 0);
    cameraParameterGrid->addWidget(cameraGainSpin_, 1, 1);
    cameraParameterGrid->addWidget(new QLabel("目标帧率", cameraControlBox), 2, 0);
    cameraParameterGrid->addWidget(cameraFrameRateSpin_, 2, 1);
    cameraParameterGrid->addWidget(new QLabel("帧率控制模式", cameraControlBox), 3, 0);
    cameraParameterGrid->addWidget(cameraFrameRateModeCombo_, 3, 1);
    cameraParameterGrid->addWidget(new QLabel("触发模式", cameraControlBox), 4, 0);
    cameraParameterGrid->addWidget(cameraTriggerModeCombo_, 4, 1);
    cameraParameterGrid->addWidget(new QLabel("触发源", cameraControlBox), 5, 0);
    cameraParameterGrid->addWidget(cameraTriggerSourceCombo_, 5, 1);
    cameraParameterGrid->addWidget(new QLabel("触发极性", cameraControlBox), 6, 0);
    cameraParameterGrid->addWidget(cameraTriggerActivationCombo_, 6, 1);
    cameraControlLayout->addLayout(cameraParameterGrid);

    applyCameraParametersButton_ = new QPushButton("应用相机参数", cameraControlBox);
    cameraControlLayout->addWidget(applyCameraParametersButton_);

    auto *cameraSaveLayout = new QGridLayout;
    cameraSaveLayout->setHorizontalSpacing(8);
    cameraSaveLayout->setVerticalSpacing(8);
    cameraSaveCheck_ = new QCheckBox("保存回调图像", cameraControlBox);
    cameraSavePathEdit_ = new QLineEdit(cameraControlBox);
    cameraSavePathEdit_->setReadOnly(true);
    cameraSavePathEdit_->setPlaceholderText("选择存图目录后再勾选保存");
    chooseCameraSavePathButton_ = new QPushButton("选择目录", cameraControlBox);
    cameraSaveLayout->addWidget(cameraSaveCheck_, 0, 0, 1, 2);
    cameraSaveLayout->addWidget(cameraSavePathEdit_, 1, 0);
    cameraSaveLayout->addWidget(chooseCameraSavePathButton_, 1, 1);
    cameraControlLayout->addLayout(cameraSaveLayout);

    auto *cameraActionLayout = new QHBoxLayout;
    cameraActionLayout->setSpacing(8);
    startCameraCaptureButton_ = new QPushButton("开始回调采集", cameraControlBox);
    stopCameraCaptureButton_ = new QPushButton("停止采集", cameraControlBox);
    softwareTriggerButton_ = new QPushButton("发送软件触发", cameraControlBox);
    cameraActionLayout->addWidget(startCameraCaptureButton_);
    cameraActionLayout->addWidget(stopCameraCaptureButton_);
    cameraActionLayout->addWidget(softwareTriggerButton_);
    cameraControlLayout->addLayout(cameraActionLayout);

    auto *memoryHint = new QLabel(
        "预览帧由 SDK 回调直接从内存复制，不经过硬盘。存图使用独立、有界队列；磁盘过慢时会丢弃待保存帧，但不会阻塞相机回调。",
        cameraControlBox);
    memoryHint->setWordWrap(true);
    memoryHint->setStyleSheet("color: #52606d;");
    cameraControlLayout->addWidget(memoryHint);
    cameraControlLayout->addStretch();
    cameraBodyLayout->addWidget(cameraControlBox);

    auto *cameraPreviewBox = new QGroupBox("实时预览", cameraBox);
    auto *cameraPreviewLayout = new QVBoxLayout(cameraPreviewBox);
    cameraPreviewLayout->setContentsMargins(12, 18, 12, 12);
    cameraPreviewLayout->setSpacing(8);
    cameraPreview_ = new QLabel("相机打开并开始采集后，在这里显示回调图像", cameraPreviewBox);
    cameraPreview_->setAlignment(Qt::AlignCenter);
    cameraPreview_->setMinimumSize(220, 180);
    cameraPreview_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    cameraPreview_->setStyleSheet("background: #111827; color: #cbd5e1; border: 1px solid #334155;");
    cameraFrameInfoLabel_ = new QLabel("帧信息：尚未收到图像", cameraPreviewBox);
    cameraFrameInfoLabel_->setWordWrap(true);
    cameraPreviewLayout->addWidget(cameraPreview_, 1);
    cameraPreviewLayout->addWidget(cameraFrameInfoLabel_);
    cameraBodyLayout->addWidget(cameraPreviewBox, 1);
    cameraLayout->addLayout(cameraBodyLayout, 1);

    cameraSaveInfoLabel_ = new QLabel("存图统计：未启用", cameraBox);
    cameraStatusLabel_ = new QLabel("状态：请先扫描相机。", cameraBox);
    cameraStatusLabel_->setWordWrap(true);
    cameraLayout->addWidget(cameraSaveInfoLabel_);
    cameraLayout->addWidget(cameraStatusLabel_);
    addExperiment(cameraBox, QStringLiteral("相机测试"));


    // 单图轮廓测试与双图匹配解决的是两个不同问题，必须同时保留：
    // 前者逐阶段观察 findcircle 的边缘、链、弧段分类和拟合结果；
    // 后者只检查两张图片最终标志点之间的对应关系。
    auto *contourBox = new QGroupBox("单图轮廓识别测试", content);
    auto *contourLayout = new QVBoxLayout(contourBox);
    contourLayout->setContentsMargins(16, 20, 16, 16);
    contourLayout->setSpacing(12);

    auto *contourPathLayout = new QHBoxLayout;
    contourPathLayout->setSpacing(10);
    contourImageEdit_ = new QLineEdit(contourBox);
    contourImageEdit_->setReadOnly(true);
    contourImageEdit_->setPlaceholderText("请选择一张待识别图片");
    auto *chooseContourButton = new QPushButton("选择图片", contourBox);
    auto *runContourButton = new QPushButton("识别并显示全流程", contourBox);
    contourPathLayout->addWidget(contourImageEdit_, 1);
    contourPathLayout->addWidget(chooseContourButton);
    contourPathLayout->addWidget(runContourButton);
    contourLayout->addLayout(contourPathLayout);

    auto *contourGrid = new QGridLayout;
    contourGrid->setSpacing(12);
    edgePointsPreview_ = createPreviewLabel(contourBox);
    chainAfterCutPreview_ = createPreviewLabel(contourBox);
    finalChainPreview_ = createPreviewLabel(contourBox);
    arcClassificationPreview_ = createPreviewLabel(contourBox);
    fitEllipsePreview_ = createPreviewLabel(contourBox);
    contourGrid->addWidget(new QLabel("1. 亚像素边缘点", contourBox), 0, 0);
    contourGrid->addWidget(new QLabel("2. 裁剪后边缘链", contourBox), 0, 1);
    contourGrid->addWidget(edgePointsPreview_, 1, 0);
    contourGrid->addWidget(chainAfterCutPreview_, 1, 1);
    contourGrid->addWidget(new QLabel("3. 最终有效边缘链", contourBox), 2, 0);
    contourGrid->addWidget(
        new QLabel(
            "4. CPU 弧段初筛（顺弧：绿色；逆弧：蓝色；UNKNOWN：红色）",
            contourBox),
        2,
        1);
    contourGrid->addWidget(finalChainPreview_, 3, 0);
    contourGrid->addWidget(arcClassificationPreview_, 3, 1);
    contourGrid->addWidget(new QLabel("5. 椭圆拟合与三类标志点结果", contourBox),
                           4, 0, 1, 2);
    contourGrid->addWidget(fitEllipsePreview_, 5, 0, 1, 2);
    contourLayout->addLayout(contourGrid);

    contourStatusLabel_ = new QLabel("状态：请选择一张图片。", contourBox);
    contourStatusLabel_->setWordWrap(true);
    contourLayout->addWidget(contourStatusLabel_);
    addExperiment(contourBox, QStringLiteral("轮廓检测"));

    auto *markerBox = new QGroupBox("双图标志点匹配测试", content);
    auto *markerLayout = new QVBoxLayout(markerBox);
    markerLayout->setContentsMargins(16, 20, 16, 16);
    markerLayout->setSpacing(12);

    auto *markerHint = new QLabel(
        "空间模式：图1=左相机、图2=右相机，并使用标定参数计算重投影误差；"
        "时间模式：图1=前一时刻、图2=后一时刻，不使用运动模型。"
        "两张结果图中相同数字表示同一个匹配点，U 表示被虚拟点过滤。",
        markerBox);
    markerHint->setWordWrap(true);
    markerHint->setStyleSheet("color: #334155; background: #f1f5f9; border-radius: 4px; padding: 8px;");
    markerLayout->addWidget(markerHint);

    auto *markerSourceLayout = new QHBoxLayout;
    markerSourceLayout->setSpacing(10);
    markerSourceLayout->addWidget(new QLabel("图1", markerBox));
    markerSourceImageEdit_ = new QLineEdit(markerBox);
    markerSourceImageEdit_->setReadOnly(true);
    markerSourceImageEdit_->setPlaceholderText("空间模式选择左图；时间模式选择前一时刻图片");
    auto *chooseMarkerSourceButton = new QPushButton("选择图1", markerBox);
    markerSourceLayout->addWidget(markerSourceImageEdit_, 1);
    markerSourceLayout->addWidget(chooseMarkerSourceButton);
    markerLayout->addLayout(markerSourceLayout);

    auto *markerTargetLayout = new QHBoxLayout;
    markerTargetLayout->setSpacing(10);
    markerTargetLayout->addWidget(new QLabel("图2", markerBox));
    markerTargetImageEdit_ = new QLineEdit(markerBox);
    markerTargetImageEdit_->setReadOnly(true);
    markerTargetImageEdit_->setPlaceholderText("空间模式选择右图；时间模式选择后一时刻图片");
    auto *chooseMarkerTargetButton = new QPushButton("选择图2", markerBox);
    markerTargetLayout->addWidget(markerTargetImageEdit_, 1);
    markerTargetLayout->addWidget(chooseMarkerTargetButton);
    markerLayout->addLayout(markerTargetLayout);

    auto *markerModeLayout = new QHBoxLayout;
    markerModeLayout->setSpacing(10);
    markerModeLayout->addWidget(new QLabel("匹配模式", markerBox));
    markerMatchModeCombo_ = new QComboBox(markerBox);
    markerMatchModeCombo_->addItem("空间匹配（左右相机）",
                                   static_cast<int>(MarkerMatchMode::SpatialStereo));
    markerMatchModeCombo_->addItem("时间匹配（同一相机不同时刻）",
                                   static_cast<int>(MarkerMatchMode::Temporal));
    markerCalibrationEdit_ = new QLineEdit(markerBox);
    markerCalibrationEdit_->setReadOnly(true);
    markerCalibrationEdit_->setPlaceholderText("空间模式必须选择标定参数；时间模式忽略此项");
    auto *chooseMarkerCalibrationButton = new QPushButton("选择标定参数", markerBox);
    auto *runMarkerButton = new QPushButton("识别并匹配", markerBox);
    markerModeLayout->addWidget(markerMatchModeCombo_);
    markerModeLayout->addWidget(markerCalibrationEdit_, 1);
    markerModeLayout->addWidget(chooseMarkerCalibrationButton);
    markerModeLayout->addWidget(runMarkerButton);
    markerLayout->addLayout(markerModeLayout);

    auto *markerGrid = new QGridLayout;
    markerGrid->setSpacing(12);
    markerSourcePreview_ = createPreviewLabel(markerBox);
    markerTargetPreview_ = createPreviewLabel(markerBox);
    markerSourcePreview_->setMinimumSize(220, 180);
    markerTargetPreview_->setMinimumSize(220, 180);
    markerGrid->addWidget(new QLabel("图1：检测点与匹配序号", markerBox), 0, 0);
    markerGrid->addWidget(new QLabel("图2：检测点与对应匹配序号", markerBox), 0, 1);
    markerGrid->addWidget(markerSourcePreview_, 1, 0);
    markerGrid->addWidget(markerTargetPreview_, 1, 1);
    markerLayout->addLayout(markerGrid);

    markerStatusLabel_ = new QLabel("状态：请选择两张图片和匹配模式。", markerBox);
    markerStatusLabel_->setWordWrap(true);
    markerLayout->addWidget(markerStatusLabel_);
    addExperiment(markerBox, QStringLiteral("标志点匹配"));

    auto *templateBox = new QGroupBox("双图模板匹配测试", content);
    auto *templateLayout = new QVBoxLayout(templateBox);
    templateLayout->setContentsMargins(16, 20, 16, 16);
    templateLayout->setSpacing(12);

    auto *pathALayout = new QHBoxLayout;
    pathALayout->setSpacing(10);
    templateImageAEdit_ = new QLineEdit(templateBox);
    templateImageAEdit_->setReadOnly(true);
    templateImageAEdit_->setPlaceholderText("请选择 A 图片：用于手动框选 ROI");
    auto *chooseAButton = new QPushButton("选择 A 图", templateBox);
    pathALayout->addWidget(templateImageAEdit_, 1);
    pathALayout->addWidget(chooseAButton);
    templateLayout->addLayout(pathALayout);

    auto *pathBLayout = new QHBoxLayout;
    pathBLayout->setSpacing(10);
    templateImageBEdit_ = new QLineEdit(templateBox);
    templateImageBEdit_->setReadOnly(true);
    templateImageBEdit_->setPlaceholderText("请选择 B 图片：用于搜索 A 图 ROI 模板");
    auto *chooseBButton = new QPushButton("选择 B 图", templateBox);
    auto *runTemplateButton = new QPushButton("执行模板匹配", templateBox);
    pathBLayout->addWidget(templateImageBEdit_, 1);
    pathBLayout->addWidget(chooseBButton);
    pathBLayout->addWidget(runTemplateButton);
    templateLayout->addLayout(pathBLayout);

    auto *templateImageLayout = new QHBoxLayout;
    templateImageLayout->setSpacing(12);

    auto *aPanel = new QVBoxLayout;
    aPanel->addWidget(new QLabel("A 图：在这里手动框选 ROI", templateBox));
    templateImageAView_ = new RoiImageView(templateBox);
    templateImageAView_->setMinimumSize(220, 180);
    aPanel->addWidget(templateImageAView_, 1);
    templateImageLayout->addLayout(aPanel, 1);

    auto *bPanel = new QVBoxLayout;
    bPanel->addWidget(new QLabel("B 图：显示模板匹配到的位置", templateBox));
    templateImageBPreview_ = createPreviewLabel(templateBox);
    templateImageBPreview_->setMinimumSize(220, 180);
    bPanel->addWidget(templateImageBPreview_, 1);
    templateImageLayout->addLayout(bPanel, 1);
    templateLayout->addLayout(templateImageLayout);

    templateStatusLabel_ = new QLabel("状态：请选择 A 图和 B 图，然后在 A 图上拖出 ROI。", templateBox);
    templateStatusLabel_->setWordWrap(true);
    templateLayout->addWidget(templateStatusLabel_);
    addExperiment(templateBox, QStringLiteral("模板匹配"));

    rootLayout->addStretch();
    scrollArea->setWidget(content);

    connect(chooseContourButton, &QPushButton::clicked,
            this, &DeveloperPage::chooseContourImage);
    connect(runContourButton, &QPushButton::clicked,
            this, &DeveloperPage::runContourDetection);
    connect(chooseMarkerSourceButton, &QPushButton::clicked,
            this, &DeveloperPage::chooseMarkerSourceImage);
    connect(chooseMarkerTargetButton, &QPushButton::clicked,
            this, &DeveloperPage::chooseMarkerTargetImage);
    connect(chooseMarkerCalibrationButton, &QPushButton::clicked,
            this, &DeveloperPage::chooseMarkerCalibrationFile);
    connect(runMarkerButton, &QPushButton::clicked,
            this, &DeveloperPage::runMarkerMatching);
    connect(chooseAButton, &QPushButton::clicked, this, &DeveloperPage::chooseTemplateImageA);
    connect(chooseBButton, &QPushButton::clicked, this, &DeveloperPage::chooseTemplateImageB);
    connect(runTemplateButton, &QPushButton::clicked, this, &DeveloperPage::runTemplateMatch);
    connect(templateImageAView_, &RoiImageView::roiSelected, this, &DeveloperPage::handleTemplateRoiSelected);

    connect(scanCameraButton_, &QPushButton::clicked, this, &DeveloperPage::scanCameras);
    connect(openCameraButton_, &QPushButton::clicked, this, &DeveloperPage::openSelectedCamera);
    connect(closeCameraButton_, &QPushButton::clicked, this, &DeveloperPage::closeCamera);
    connect(applyCameraParametersButton_, &QPushButton::clicked,
            this, [this]() { applyCameraParameters(); });
    connect(startCameraCaptureButton_, &QPushButton::clicked, this, &DeveloperPage::startCameraCapture);
    connect(stopCameraCaptureButton_, &QPushButton::clicked, this, &DeveloperPage::stopCameraCapture);
    connect(softwareTriggerButton_, &QPushButton::clicked, this, &DeveloperPage::sendSoftwareTrigger);
    connect(chooseCameraSavePathButton_, &QPushButton::clicked, this, &DeveloperPage::chooseCameraSaveDirectory);
    connect(cameraSaveCheck_, &QCheckBox::toggled, this, &DeveloperPage::setCameraSaving);
    connect(cameraFrameRateModeCombo_, &QComboBox::currentTextChanged,
            this, [this](const QString &) { updateCameraUiState(); });
    connect(cameraTriggerModeCombo_, &QComboBox::currentTextChanged,
            this, [this](const QString &) { updateCameraUiState(); });
    connect(cameraTriggerSourceCombo_, &QComboBox::currentTextChanged,
            this, [this](const QString &) { updateCameraUiState(); });

    connect(cameraController_.get(), &CameraController::frameReady,
            this, &DeveloperPage::handleCameraFrame);
    connect(cameraController_.get(), &CameraController::deviceStateChanged,
            this, [this](bool) { updateCameraUiState(); });
    connect(cameraController_.get(), &CameraController::captureStateChanged,
            this, [this](bool) { updateCameraUiState(); });
    connect(cameraController_.get(), &CameraController::statusChanged,
            this, [this](const QString &message) { setCameraStatus(message); });
    connect(cameraController_.get(), &CameraController::errorOccurred,
            this, [this](const QString &message) { setCameraStatus(message, true); });
    connect(cameraController_.get(), &CameraController::saveStatisticsChanged,
            this, [this](quint64 generation, quint64 saved, quint64 dropped, const QString &lastPath) {
                if (!cameraSaveCheck_->isChecked()
                    || !cameraController_->saveEnabled()
                    || generation != cameraSaveGeneration_) {
                    return;
                }
                cameraSaveInfoLabel_->setText(
                    QString("存图统计：已保存 %1 张，丢弃/失败 %2 张%3")
                        .arg(saved)
                        .arg(dropped)
                        .arg(lastPath.isEmpty() ? QString() : QString("；最近文件：%1").arg(lastPath)));
            });

    connect(parameters_, &AlgorithmParameterPanel::settingsApplied, this, [this] {
        contourStatusLabel_->setText(QStringLiteral("参数已更新，请重新运行轮廓检测。"));
        markerStatusLabel_->setText(QStringLiteral("参数已更新，请重新运行匹配。"));
        for (auto* label : {edgePointsPreview_, chainAfterCutPreview_, finalChainPreview_, arcClassificationPreview_, fitEllipsePreview_, markerSourcePreview_, markerTargetPreview_}) { label->clear(); label->setText(QStringLiteral("参数已更新，等待重新计算")); }
    });
    for (auto* label : content->findChildren<QLabel*>()) if (label->text().size() > 30) label->setWordWrap(true);
    updateCameraUiState();
}

DeveloperPage::~DeveloperPage()
{
    if (cameraController_) {
        disconnect(cameraController_.get(), nullptr, this, nullptr);
        cameraController_->setSaveEnabled(false);
        cameraController_->stopCapture();
        cameraController_->closeDevice();
    }
}

void DeveloperPage::hideEvent(QHideEvent *event)
{
    if (cameraController_ && cameraController_->isOpen() && !event->spontaneous()) {
        closeCamera();
        if (!cameraController_->isOpen()) {
            setCameraStatus("已离开开发者测试页，相机已自动停止并释放独占句柄。请重新扫描后继续。");
        }
    } else if (cameraController_ && cameraController_->isCapturing()) {
        cameraController_->stopCapture();
        setCameraStatus("窗口暂时隐藏，采集已自动停止。");
    }
    QWidget::hideEvent(event);
}

void DeveloperPage::resizeEvent(QResizeEvent *event)
{
    QWidget::resizeEvent(event);
    if (!cameraLastFrame_.isNull() && cameraPreview_) {
        cameraPreview_->setPixmap(
            QPixmap::fromImage(cameraLastFrame_).scaled(
                cameraPreview_->size(), Qt::KeepAspectRatio, Qt::FastTransformation));
    }
}

void DeveloperPage::scanCameras()
{
    scanCameraButton_->setEnabled(false);
    setCameraStatus("正在扫描相机，请稍候……");

    QString error;
    const QVector<CameraDeviceInfo> devices = cameraController_->scanDevices(1000, &error);

    cameraDeviceCombo_->clear();
    for (const CameraDeviceInfo &device : devices) {
        QString display = device.modelName;
        if (display.isEmpty()) {
            display = device.displayName;
        }
        if (display.isEmpty()) {
            display = "Galaxy 相机";
        }
        display += QString(" | SN: %1").arg(device.serialNumber);
        if (!device.ipAddress.isEmpty()) {
            display += QString(" | IP: %1").arg(device.ipAddress);
        }
        cameraDeviceCombo_->addItem(display, device.serialNumber);
    }

    if (!error.isEmpty()) {
        cameraDeviceCombo_->addItem("扫描失败", QString());
        setCameraStatus(error, true);
    } else if (devices.isEmpty()) {
        cameraDeviceCombo_->addItem("未发现相机", QString());
        setCameraStatus("没有发现相机。请检查电源、数据线、网卡和 Galaxy 驱动。", true);
    } else {
        setCameraStatus(QString("扫描完成，共发现 %1 台相机。请选择一台并打开。").arg(devices.size()));
    }

    updateCameraUiState();
}

void DeveloperPage::openSelectedCamera()
{
    const QString serialNumber = cameraDeviceCombo_->currentData().toString();
    if (serialNumber.isEmpty()) {
        setCameraStatus("请先扫描并选择一台有效相机。", true);
        return;
    }

    setCameraStatus(QString("正在打开相机 %1……").arg(serialNumber));
    QString error;
    if (!cameraController_->openDevice(serialNumber, &error)) {
        setCameraStatus(error, true);
        updateCameraUiState();
        return;
    }

    cameraLastFrame_ = QImage();
    cameraPreview_->setPixmap(QPixmap());
    cameraPreview_->setText("相机已打开，点击“开始回调采集”显示图像");
    cameraFrameInfoLabel_->setText("帧信息：等待开始采集");
    if (loadCameraParameters()) {
        setCameraStatus(QString("相机 %1 已打开，参数已从设备读取。").arg(serialNumber));
    }
    updateCameraUiState();
}

void DeveloperPage::closeCamera()
{
    if (!cameraController_->isOpen()) {
        return;
    }

    {
        const QSignalBlocker blocker(cameraSaveCheck_);
        cameraSaveCheck_->setChecked(false);
    }
    cameraController_->setSaveEnabled(false);
    cameraSaveGeneration_ = cameraController_->saveGeneration();
    cameraController_->closeDevice();
    if (cameraController_->isOpen()) {
        updateCameraUiState();
        return;
    }

    cameraLastFrame_ = QImage();
    cameraSoftwareTriggerImplemented_ = false;
    cameraPreview_->setPixmap(QPixmap());
    cameraPreview_->setText("相机已关闭");
    cameraFrameInfoLabel_->setText("帧信息：尚未收到图像");
    cameraSaveInfoLabel_->setText("存图统计：未启用");
    updateCameraUiState();
}

bool DeveloperPage::loadCameraParameters()
{
    QString error;
    const CameraParameterSnapshot parameters = cameraController_->readParameters(&error);
    if (!error.isEmpty()) {
        setCameraStatus(error, true);
    }

    const auto configureNumeric = [](QDoubleSpinBox *spin, const CameraNumericParameter &parameter) {
        const QSignalBlocker blocker(spin);
        spin->setProperty("cameraAvailable", parameter.available);
        spin->setProperty("cameraWritable", parameter.available && parameter.writable);
        if (!parameter.available) {
            spin->setValue(0.0);
            return;
        }

        spin->setRange(parameter.minimum, parameter.maximum);
        const double span = parameter.maximum - parameter.minimum;
        spin->setSingleStep(qMax(span / 1000.0, 0.001));
        spin->setValue(parameter.value);
    };

    const auto configureEnum = [](QComboBox *combo, const CameraEnumParameter &parameter) {
        const QSignalBlocker blocker(combo);
        combo->clear();
        combo->setProperty("cameraAvailable", parameter.available);
        combo->setProperty("cameraWritable", parameter.available && parameter.writable);
        if (!parameter.available) {
            combo->addItem("当前相机不支持");
            return;
        }

        combo->addItems(parameter.values);
        int currentIndex = combo->findText(parameter.currentValue, Qt::MatchFixedString);
        if (currentIndex < 0 && !parameter.currentValue.isEmpty()) {
            combo->addItem(parameter.currentValue);
            currentIndex = combo->count() - 1;
        }
        combo->setCurrentIndex(qMax(currentIndex, 0));
    };

    configureNumeric(cameraExposureSpin_, parameters.exposure);
    configureNumeric(cameraGainSpin_, parameters.gain);
    configureNumeric(cameraFrameRateSpin_, parameters.frameRate);
    configureEnum(cameraFrameRateModeCombo_, parameters.frameRateMode);
    configureEnum(cameraTriggerModeCombo_, parameters.triggerMode);
    configureEnum(cameraTriggerSourceCombo_, parameters.triggerSource);
    configureEnum(cameraTriggerActivationCombo_, parameters.triggerActivation);
    cameraSoftwareTriggerImplemented_ = parameters.softwareTriggerImplemented;

    if (parameters.frameSize.isValid()) {
        cameraFrameInfoLabel_->setText(
            QString("帧信息：设备尺寸 %1 × %2，%3")
                .arg(parameters.frameSize.width())
                .arg(parameters.frameSize.height())
                .arg(parameters.color ? "彩色" : "黑白"));
    }
    updateCameraUiState();
    return error.isEmpty();
}

bool DeveloperPage::applyCameraParameters()
{
    if (!cameraController_->isOpen() || cameraController_->isCapturing()) {
        setCameraStatus("请在相机已打开且停止采集时应用参数。", true);
        return false;
    }

    const QString desiredFrameRateMode = cameraFrameRateModeCombo_->currentText();
    const QString desiredTriggerMode = cameraTriggerModeCombo_->currentText();
    const QString desiredTriggerSource = cameraTriggerSourceCombo_->currentText();
    const QString desiredTriggerActivation = cameraTriggerActivationCombo_->currentText();
    const double desiredExposure = cameraExposureSpin_->value();
    const double desiredGain = cameraGainSpin_->value();
    const double desiredFrameRate = cameraFrameRateSpin_->value();

    QString error;
    const CameraParameterSnapshot original = cameraController_->readParameters(&error);
    if (!error.isEmpty()) {
        setCameraStatus(error, true);
        loadCameraParameters();
        return false;
    }

    const bool triggerModeWritable = original.triggerMode.available && original.triggerMode.writable;
    bool triggerConfigurationTouched = false;

    const auto abortApply = [this, &original, &triggerConfigurationTouched](const QString &message) {
        QStringList rollbackErrors;
        if (triggerConfigurationTouched && original.triggerMode.available && original.triggerMode.writable) {
            QString rollbackError;
            if (!cameraController_->setTriggerMode("Off", &rollbackError)) {
                rollbackErrors.push_back(rollbackError);
            }

            rollbackError.clear();
            if (original.triggerSource.available && !original.triggerSource.currentValue.isEmpty()
                && !cameraController_->setTriggerSource(original.triggerSource.currentValue, &rollbackError)) {
                rollbackErrors.push_back(rollbackError);
            }

            rollbackError.clear();
            if (original.triggerActivation.available
                && !original.triggerActivation.currentValue.isEmpty()
                && original.triggerSource.currentValue.compare("Software", Qt::CaseInsensitive) != 0
                && !cameraController_->setTriggerActivation(
                    original.triggerActivation.currentValue, &rollbackError)) {
                rollbackErrors.push_back(rollbackError);
            }

            rollbackError.clear();
            if (!original.triggerMode.currentValue.isEmpty()
                && !cameraController_->setTriggerMode(original.triggerMode.currentValue, &rollbackError)) {
                rollbackErrors.push_back(rollbackError);
            }
        }

        QString status = QString("应用未完成，部分已成功写入的非触发参数可能保留：%1").arg(message);
        if (!rollbackErrors.isEmpty()) {
            status += QString("；恢复原触发配置也未完全成功：%1").arg(rollbackErrors.join("；"));
        }
        setCameraStatus(status, true);
        loadCameraParameters();
        return false;
    };

    const auto writeParameter = [&error, &abortApply](bool success) {
        return success ? true : abortApply(error);
    };

    if (original.frameRateMode.available && original.frameRateMode.writable
        && !writeParameter(cameraController_->setFrameRateMode(desiredFrameRateMode, &error))) {
        return false;
    }

    // GenICam 相机通常要求先关闭触发，才能安全修改触发源和极性。
    // 最后再恢复用户选择的 On/Off，避免依赖参数出现“要点两次应用”的情况。
    if (triggerModeWritable
        && cameraTriggerModeCombo_->findText("Off", Qt::MatchFixedString) >= 0
        && !writeParameter(cameraController_->setTriggerMode("Off", &error))) {
        return false;
    } else if (triggerModeWritable) {
        triggerConfigurationTouched = true;
    }

    CameraParameterSnapshot capabilities = cameraController_->readParameters(&error);
    if (!error.isEmpty()) {
        return abortApply(error);
    }

    if (capabilities.triggerSource.available) {
        if (capabilities.triggerSource.writable) {
            if (!writeParameter(cameraController_->setTriggerSource(desiredTriggerSource, &error))) {
                return false;
            }
            triggerConfigurationTouched = true;
        } else if (desiredTriggerSource.compare(
                       capabilities.triggerSource.currentValue, Qt::CaseSensitive) != 0) {
            return abortApply("触发模式关闭后，当前相机的触发源仍不可写。");
        }
    }

    // 软件触发没有上升沿/下降沿概念；切到软件源以后不要再写 TriggerActivation。
    if (desiredTriggerSource.compare("Software", Qt::CaseInsensitive) != 0) {
        capabilities = cameraController_->readParameters(&error);
        if (!error.isEmpty()) {
            return abortApply(error);
        }
        if (capabilities.triggerActivation.available) {
            if (capabilities.triggerActivation.writable) {
                if (!writeParameter(
                        cameraController_->setTriggerActivation(desiredTriggerActivation, &error))) {
                    return false;
                }
                triggerConfigurationTouched = true;
            } else if (desiredTriggerActivation.compare(
                           capabilities.triggerActivation.currentValue, Qt::CaseSensitive) != 0) {
                return abortApply("选择触发源后，当前相机的触发极性仍不可写。");
            }
        }
    }

    if (triggerModeWritable
        && !writeParameter(cameraController_->setTriggerMode(desiredTriggerMode, &error))) {
        return false;
    }

    if (original.exposure.available && original.exposure.writable
        && !writeParameter(cameraController_->setExposure(desiredExposure, &error))) {
        return false;
    }
    if (original.gain.available && original.gain.writable
        && !writeParameter(cameraController_->setGain(desiredGain, &error))) {
        return false;
    }

    const bool frameRateModeOff = desiredFrameRateMode.compare("Off", Qt::CaseInsensitive) == 0;
    if (!frameRateModeOff) {
        capabilities = cameraController_->readParameters(&error);
        if (!error.isEmpty()) {
            return abortApply(error);
        }
        if (capabilities.frameRate.available) {
            if (capabilities.frameRate.writable) {
                if (!writeParameter(cameraController_->setFrameRate(desiredFrameRate, &error))) {
                    return false;
                }
            } else if (!qFuzzyCompare(desiredFrameRate + 1.0, capabilities.frameRate.value + 1.0)) {
                return abortApply("开启帧率控制后，目标帧率节点仍不可写。");
            }
        }
    }

    if (!loadCameraParameters()) {
        return false;
    }
    setCameraStatus("相机参数已写入设备，并已回读实际值。");
    return true;
}

void DeveloperPage::startCameraCapture()
{
    if (!cameraController_->isOpen()) {
        setCameraStatus("请先打开相机。", true);
        return;
    }
    if (cameraSaveCheck_->isChecked() && cameraSavePathEdit_->text().isEmpty()) {
        setCameraStatus("已勾选存图，但尚未选择存图目录。", true);
        return;
    }
    if (!applyCameraParameters()) {
        return;
    }

    cameraController_->setSaveEnabled(cameraSaveCheck_->isChecked());
    cameraSaveGeneration_ = cameraController_->saveGeneration();
    cameraPreviewFrameCount_ = 0;
    cameraPreviewFps_ = 0.0;
    cameraPreviewFpsTimer_.restart();

    QString error;
    if (!cameraController_->startCapture(&error)) {
        setCameraStatus(error, true);
        updateCameraUiState();
        return;
    }
    updateCameraUiState();
}

void DeveloperPage::stopCameraCapture()
{
    cameraController_->stopCapture();
    updateCameraUiState();
}

void DeveloperPage::sendSoftwareTrigger()
{
    QString error;
    if (!cameraController_->softwareTrigger(&error)) {
        setCameraStatus(error, true);
        return;
    }
    setCameraStatus("软件触发命令已发送，等待相机回调一帧图像。");
}

void DeveloperPage::chooseCameraSaveDirectory()
{
    const QString startDirectory = cameraSavePathEdit_->text().isEmpty()
        ? QDir::homePath()
        : cameraSavePathEdit_->text();
    const QString directory = QFileDialog::getExistingDirectory(this, "选择相机存图目录", startDirectory);
    if (directory.isEmpty()) {
        return;
    }

    QString error;
    if (!cameraController_->setSaveDirectory(directory, &error)) {
        setCameraStatus(error, true);
        return;
    }
    cameraSavePathEdit_->setText(QDir(directory).absolutePath());
    setCameraStatus(QString("存图目录已设置：%1").arg(cameraSavePathEdit_->text()));
}

void DeveloperPage::setCameraSaving(bool enabled)
{
    if (enabled && cameraSavePathEdit_->text().isEmpty()) {
        chooseCameraSaveDirectory();
        if (cameraSavePathEdit_->text().isEmpty()) {
            const QSignalBlocker blocker(cameraSaveCheck_);
            cameraSaveCheck_->setChecked(false);
            cameraController_->setSaveEnabled(false);
            cameraSaveGeneration_ = cameraController_->saveGeneration();
            return;
        }
    }

    cameraController_->setSaveEnabled(enabled);
    cameraSaveGeneration_ = cameraController_->saveGeneration();
    if (enabled) {
        cameraSaveInfoLabel_->setText("存图统计：已保存 0 张，丢弃/失败 0 张");
        setCameraStatus("存图已开启；采集时会把拥有独立内存的回调帧交给后台线程保存。");
    } else {
        cameraSaveInfoLabel_->setText("存图统计：已停止接收新帧");
        setCameraStatus("存图已关闭；已进入磁盘写入的一张图可能仍会完成，预览继续使用内存帧。");
    }
}

void DeveloperPage::handleCameraFrame(const QImage &image, quint64 frameId, quint64 timestamp)
{
    if (image.isNull()) {
        return;
    }

    cameraLastFrame_ = image;
    ++cameraPreviewFrameCount_;
    const qint64 elapsed = cameraPreviewFpsTimer_.elapsed();
    if (elapsed >= 1000) {
        cameraPreviewFps_ = cameraPreviewFrameCount_ * 1000.0 / elapsed;
        cameraPreviewFrameCount_ = 0;
        cameraPreviewFpsTimer_.restart();
    }

    cameraPreview_->setText(QString());
    cameraPreview_->setPixmap(
        QPixmap::fromImage(image).scaled(
            cameraPreview_->size(), Qt::KeepAspectRatio, Qt::FastTransformation));
    cameraFrameInfoLabel_->setText(
        QString("帧信息：ID %1，SDK 时间戳 %2，尺寸 %3 × %4，预览 %5 fps")
            .arg(frameId)
            .arg(timestamp)
            .arg(image.width())
            .arg(image.height())
            .arg(cameraPreviewFps_, 0, 'f', 1));
}

void DeveloperPage::updateCameraUiState()
{
    const bool open = cameraController_ && cameraController_->isOpen();
    const bool capturing = cameraController_ && cameraController_->isCapturing();
    const bool autoTestRunning = false;
    const bool hasSelection = cameraDeviceCombo_ && !cameraDeviceCombo_->currentData().toString().isEmpty();

    scanCameraButton_->setEnabled(!open && !autoTestRunning);
    cameraDeviceCombo_->setEnabled(!open && !autoTestRunning);
    openCameraButton_->setEnabled(!open && hasSelection && !autoTestRunning);
    closeCameraButton_->setEnabled(open && !autoTestRunning);

    const bool canEditParameters = open && !capturing && !autoTestRunning;
    for (QWidget *widget : {static_cast<QWidget *>(cameraExposureSpin_),
                            static_cast<QWidget *>(cameraGainSpin_),
                            static_cast<QWidget *>(cameraFrameRateSpin_),
                            static_cast<QWidget *>(cameraFrameRateModeCombo_),
                            static_cast<QWidget *>(cameraTriggerModeCombo_),
                            static_cast<QWidget *>(cameraTriggerSourceCombo_),
                            static_cast<QWidget *>(cameraTriggerActivationCombo_)}) {
        bool enabled = canEditParameters && widget->property("cameraWritable").toBool();
        if (widget == cameraFrameRateSpin_) {
            const bool frameRateModeOn =
                cameraFrameRateModeCombo_->currentText().compare("Off", Qt::CaseInsensitive) != 0;
            enabled = canEditParameters
                && frameRateModeOn
                && widget->property("cameraAvailable").toBool();
        } else if (widget == cameraTriggerSourceCombo_) {
            // applyCameraParameters() 会先临时关闭触发再验证实际 writable，
            // 因此停采时可先选择 SDK 已公布的触发源，不必手工应用两次。
            enabled = canEditParameters && widget->property("cameraAvailable").toBool();
        } else if (widget == cameraTriggerActivationCombo_) {
            const bool externalTriggerSource =
                cameraTriggerSourceCombo_->currentText().compare("Software", Qt::CaseInsensitive) != 0;
            enabled = canEditParameters
                && externalTriggerSource
                && widget->property("cameraAvailable").toBool();
        }
        widget->setEnabled(enabled);
    }
    applyCameraParametersButton_->setEnabled(canEditParameters);

    cameraSaveCheck_->setEnabled(open && !autoTestRunning);
    cameraSavePathEdit_->setEnabled(open && !autoTestRunning);
    chooseCameraSavePathButton_->setEnabled(open && !autoTestRunning);
    startCameraCaptureButton_->setEnabled(open && !capturing && !autoTestRunning);
    stopCameraCaptureButton_->setEnabled(capturing && !autoTestRunning);
    const bool softwareTriggerSelected = cameraTriggerModeCombo_->currentText().compare("On", Qt::CaseInsensitive) == 0
        && cameraTriggerSourceCombo_->currentText().compare("Software", Qt::CaseInsensitive) == 0;
    softwareTriggerButton_->setEnabled(
        capturing && !autoTestRunning && cameraSoftwareTriggerImplemented_ && softwareTriggerSelected);
    softwareTriggerButton_->setToolTip(
        softwareTriggerSelected
            ? QStringLiteral("向正在采集的相机发送 TriggerSoftware 命令")
            : QStringLiteral("先把触发模式设为 On、触发源设为 Software，再应用参数并开始采集"));
}

void DeveloperPage::setCameraStatus(const QString &message, bool error)
{
    const QString text = message.startsWith("状态：") ? message : QString("状态：%1").arg(message);
    cameraStatusLabel_->setText(text);
    cameraStatusLabel_->setStyleSheet(error ? "color: #b42318;" : "color: #52606d;");
}

void DeveloperPage::chooseContourImage()
{
    const QString path = QFileDialog::getOpenFileName(
        this,
        "选择单图轮廓识别图片",
        contourImageEdit_->text(),
        imageFileFilter());
    if (path.isEmpty()) {
        return;
    }

    contourImageEdit_->setText(path);
    contourStatusLabel_->setText(
        "状态：已选择图片，点击“识别并显示全流程”开始测试。");
}

void DeveloperPage::runContourDetection()
{
    if (contourImageEdit_->text().isEmpty()) {
        QMessageBox::information(this, "缺少图片", "请先选择一张图片。");
        return;
    }

    ensureFindCircleDebugDirs();
    cv::Mat image = cv::imread(
        toLocalPath(contourImageEdit_->text()), cv::IMREAD_GRAYSCALE);
    if (image.empty()) {
        QMessageBox::warning(this, "读取失败", "OpenCV 无法读取这张图片。");
        return;
    }

    // findcircle_test 会运行完整识别链，并把五个关键阶段写入 debug_* 目录。
    // 页面不复制算法，只读取这次运行后各目录中最新的图，保证开发者看到的
    // 中间结果与离线流程调用的同一套 findcircle 实现一致。
    std::vector<Point2D> markers;
    const int count = findcircle_test(image, parameters_->settings().detection, markers);

    setPreviewImage(
        edgePointsPreview_,
        latestDebugImage("debug_edge_points", {"edge_*.png"}));
    setPreviewImage(
        chainAfterCutPreview_,
        latestDebugImage("debug_chain_after_cut", {"chain_after_cut_*.png"}));
    setPreviewImage(
        finalChainPreview_,
        latestDebugImage("debug_chain_final", {"final_chain_*.png"}));
    setPreviewImage(
        arcClassificationPreview_,
        latestDebugImage(
            "debug_arc_classification", {"arc_classification_*.png"}));
    setPreviewImage(
        fitEllipsePreview_,
        latestDebugImage("debug_cpufit", {"contour_cpufit_*.png"}));

    int clockwiseCount = 0;
    int counterClockwiseCount = 0;
    int concentricCount = 0;
    for (const Point2D& marker : markers) {
        switch (marker.type) {
        case EllipseMarkerType::ClockwiseSingleEllipse:
            ++clockwiseCount;
            break;
        case EllipseMarkerType::CounterClockwiseSingleEllipse:
            ++counterClockwiseCount;
            break;
        case EllipseMarkerType::ConcentricEllipse:
            ++concentricCount;
            break;
        }
    }

    contourStatusLabel_->setText(
        QString("状态：识别完成，共 %1 个标志点；顺弧单圆 %2、"
                "逆弧单圆 %3、同心圆 %4。五幅图可点击放大。")
            .arg(count)
            .arg(clockwiseCount)
            .arg(counterClockwiseCount)
            .arg(concentricCount));
}

void DeveloperPage::chooseMarkerSourceImage()
{
    const QString path = QFileDialog::getOpenFileName(
        this,
        "选择匹配图1",
        markerSourceImageEdit_->text(),
        imageFileFilter());
    if (path.isEmpty()) {
        return;
    }

    markerSourceImageEdit_->setText(path);
    markerStatusLabel_->setText("状态：已选择图1，请继续选择图2。");
}

void DeveloperPage::chooseMarkerTargetImage()
{
    const QString path = QFileDialog::getOpenFileName(
        this,
        "选择匹配图2",
        markerTargetImageEdit_->text().isEmpty()
            ? markerSourceImageEdit_->text()
            : markerTargetImageEdit_->text(),
        imageFileFilter());
    if (path.isEmpty()) {
        return;
    }

    markerTargetImageEdit_->setText(path);
    markerStatusLabel_->setText("状态：两张图片已选择，请确认匹配模式后执行。");
}

void DeveloperPage::chooseMarkerCalibrationFile()
{
    const QString path = QFileDialog::getOpenFileName(
        this,
        "选择双目标定参数",
        markerCalibrationEdit_->text(),
        "标定参数 (*.yml *.yaml *.xml *.json *.txt *.csv);;所有文件 (*.*)");
    if (path.isEmpty()) {
        return;
    }

    markerCalibrationEdit_->setText(path);
    markerStatusLabel_->setText("状态：标定参数已选择，可执行空间匹配。");
}

void DeveloperPage::runMarkerMatching()
{
    if (markerSourceImageEdit_->text().isEmpty()
        || markerTargetImageEdit_->text().isEmpty()) {
        QMessageBox::information(this, "缺少图片", "请先选择图1和图2。");
        return;
    }

    const MarkerMatchMode mode = static_cast<MarkerMatchMode>(
        markerMatchModeCombo_->currentData().toInt());
    if (mode == MarkerMatchMode::SpatialStereo
        && markerCalibrationEdit_->text().isEmpty()) {
        QMessageBox::information(
            this,
            "缺少标定参数",
            "空间匹配的代价包含重投影误差，请先选择双目标定参数。");
        return;
    }

    cv::Mat sourceImage = cv::imread(
        toLocalPath(markerSourceImageEdit_->text()), cv::IMREAD_GRAYSCALE);
    cv::Mat targetImage = cv::imread(
        toLocalPath(markerTargetImageEdit_->text()), cv::IMREAD_GRAYSCALE);
    if (sourceImage.empty() || targetImage.empty()) {
        QMessageBox::warning(this, "读取失败", "OpenCV 无法读取图1或图2。");
        return;
    }

    ensureFindCircleDebugDirs();
    // 开发者页继续调用 findcircle_test，因而详细阶段日志和调试图仍会写入
    // debug_* 目录；页面主体改为直接显示最终匹配编号。
    std::vector<Point2D> sourceMarkers;
    std::vector<Point2D> targetMarkers;
    const int sourceCount =
        findcircle_test(sourceImage, parameters_->settings().detection, sourceMarkers);
    const int targetCount =
        findcircle_test(targetImage, parameters_->settings().detection, targetMarkers);
    if (sourceCount <= 0 || targetCount <= 0
        || sourceMarkers.empty() || targetMarkers.empty()) {
        markerStatusLabel_->setText(
            QString("状态：标志点识别不足，图1 %1 点、图2 %2 点，无法匹配。")
                .arg(sourceCount)
                .arg(targetCount));
        setPreviewPixmap(
            markerSourcePreview_,
            createMatchedMarkerPixmap(
                sourceImage, sourceMarkers, MarkerMatchResult(), true));
        setPreviewPixmap(
            markerTargetPreview_,
            createMatchedMarkerPixmap(
                targetImage, targetMarkers, MarkerMatchResult(), false));
        return;
    }

    StereoMatchContext stereoContext;
    const StereoMatchContext *stereoContextPointer = nullptr;
    if (mode == MarkerMatchMode::SpatialStereo) {
        double projectionLeft[12] = {0.0};
        double projectionRight[12] = {0.0};
        if (!load_camerapara(
                toLocalPath(markerCalibrationEdit_->text()),
                projectionLeft,
                projectionRight,
                &stereoContext.cameraParameters)) {
            QMessageBox::warning(this, "标定参数错误", "无法读取双目标定参数。");
            return;
        }
        std::copy_n(projectionLeft, 12, stereoContext.projectionLeft.begin());
        std::copy_n(projectionRight, 12, stereoContext.projectionRight.begin());
        stereoContextPointer = &stereoContext;
    }

    // matchMarkerPoints 内部只执行一次 Hungarian。空间模式会对全部候选
    // 三角化并加入重投影项；时间模式不会读取标定参数或运动信息。
    const MarkerMatchResult result = matchMarkerPoints(
        toMatchPoints(sourceMarkers),
        toMatchPoints(targetMarkers),
        mode,
        mode == MarkerMatchMode::Temporal ? parameters_->settings().temporal : parameters_->settings().spatial,
        stereoContextPointer);
    if (!result.ok) {
        markerStatusLabel_->setText(
            "状态：匹配失败：" + QString::fromStdString(result.message));
        QMessageBox::warning(
            this, "匹配失败", QString::fromStdString(result.message));
        return;
    }

    setPreviewPixmap(
        markerSourcePreview_,
        createMatchedMarkerPixmap(sourceImage, sourceMarkers, result, true));
    setPreviewPixmap(
        markerTargetPreview_,
        createMatchedMarkerPixmap(targetImage, targetMarkers, result, false));

    double averageCost = 0.0;
    for (const MarkerMatchPair &pair : result.pairs) {
        averageCost += pair.cost.total;
    }
    if (!result.pairs.empty()) {
        averageCost /= result.pairs.size();
    }

    markerStatusLabel_->setText(
        QString("状态：%1完成。图1/图2识别 %2/%3 点，保留 %4 对，"
                "图1未匹配 %5 点、图2未匹配 %6 点，平均总代价 %7。"
                "相同数字是同一匹配；U 是 Hungarian 虚拟点过滤结果。")
            .arg(mode == MarkerMatchMode::SpatialStereo ? "空间匹配" : "时间匹配")
            .arg(sourceMarkers.size())
            .arg(targetMarkers.size())
            .arg(result.pairs.size())
            .arg(result.unmatchedSourceIndices.size())
            .arg(result.unmatchedTargetIndices.size())
            .arg(averageCost, 0, 'f', 4));
}

void DeveloperPage::chooseTemplateImageA()
{
    const QString path = QFileDialog::getOpenFileName(this, "选择 A 图片", templateImageAEdit_->text(), imageFileFilter());
    if (path.isEmpty()) {
        return;
    }

    templateImageAEdit_->setText(path);
    templateRoi_ = QRect();
    templateImageAView_->setImage(QPixmap(path));
    templateStatusLabel_->setText("状态：已选择 A 图，请在 A 图上按住鼠标左键拖出 ROI。");
}

void DeveloperPage::chooseTemplateImageB()
{
    const QString path = QFileDialog::getOpenFileName(this, "选择 B 图片", templateImageBEdit_->text(), imageFileFilter());
    if (path.isEmpty()) {
        return;
    }

    templateImageBEdit_->setText(path);
    setPreviewImage(templateImageBPreview_, path);
    templateStatusLabel_->setText("状态：已选择 B 图。A 图 ROI 选好后即可执行模板匹配。");
}

void DeveloperPage::handleTemplateRoiSelected(const QRect &roi)
{
    // RoiImageView 发出的 ROI 已经是 A 图原始像素坐标。
    // 模板匹配时会用这个矩形从 A 图裁剪出 temp 图片。
    templateRoi_ = roi.normalized();
    templateStatusLabel_->setText(QString("状态：A 图 ROI 已选择：x=%1, y=%2, w=%3, h=%4。")
                                      .arg(templateRoi_.x())
                                      .arg(templateRoi_.y())
                                      .arg(templateRoi_.width())
                                      .arg(templateRoi_.height()));
}

void DeveloperPage::runTemplateMatch()
{
    if (templateImageAEdit_->text().isEmpty() || templateImageBEdit_->text().isEmpty()) {
        QMessageBox::information(this, "缺少图片", "请先选择 A 图和 B 图。");
        return;
    }
    if (!templateRoi_.isValid() || templateRoi_.width() <= 0 || templateRoi_.height() <= 0) {
        QMessageBox::information(this, "缺少 ROI", "请先在 A 图上手动框选 ROI。");
        return;
    }

    cv::Mat imageA = cv::imread(toLocalPath(templateImageAEdit_->text()), cv::IMREAD_GRAYSCALE);
    cv::Mat imageB = cv::imread(toLocalPath(templateImageBEdit_->text()), cv::IMREAD_GRAYSCALE);
    if (imageA.empty() || imageB.empty()) {
        QMessageBox::warning(this, "读取失败", "OpenCV 无法读取 A 图或 B 图。");
        return;
    }

    const QRect imageRect(0, 0, imageA.cols, imageA.rows);
    const QRect clippedRoi = templateRoi_.intersected(imageRect);
    if (clippedRoi.isEmpty()) {
        QMessageBox::warning(this, "ROI 无效", "A 图 ROI 超出了图片范围。");
        return;
    }

    const cv::Rect roi(clippedRoi.x(), clippedRoi.y(), clippedRoi.width(), clippedRoi.height());
    cv::Mat tempImage = imageA(roi).clone();
    if (tempImage.empty()) {
        QMessageBox::warning(this, "ROI 无效", "A 图 ROI 裁剪失败。");
        return;
    }

    // matchTemplateCUDA 的语义是：在第一张完整图里，寻找第二张模板图。
    // 所以这里传入 B 完整图 + A 图裁剪出来的 temp 小图。
    const cv::Rect matchedRect = matchTemplateCUDA(imageB, tempImage, nullptr, nullptr, parameters_->settings().templateMatching);
    if (matchedRect.empty()) {
        QMessageBox::warning(this, "匹配失败", "模板匹配没有在 B 图中找到有效区域。");
        return;
    }

    QPixmap resultPixmap(templateImageBEdit_->text());
    QPainter painter(&resultPixmap);
    painter.setRenderHint(QPainter::Antialiasing, true);
    QPen pen(QColor("#e11d48"));
    pen.setWidth(4);
    painter.setPen(pen);
    painter.setBrush(QColor(225, 29, 72, 35));
    painter.drawRect(QRect(matchedRect.x, matchedRect.y, matchedRect.width, matchedRect.height));
    painter.end();

    setPreviewPixmap(templateImageBPreview_, resultPixmap);
    templateStatusLabel_->setText(QString("状态：模板匹配完成。B 图位置：x=%1, y=%2, w=%3, h=%4。")
                                      .arg(matchedRect.x)
                                      .arg(matchedRect.y)
                                      .arg(matchedRect.width)
                                      .arg(matchedRect.height));
}

void DeveloperPage::setPreviewImage(QLabel *label, const QString &path)
{
    if (!label) {
        return;
    }
    if (path.isEmpty()) {
        if (auto *previewLabel = dynamic_cast<ZoomablePreviewLabel *>(label)) {
            previewLabel->setOriginalPixmap(QPixmap());
        }
        label->setPixmap(QPixmap());
        label->setText("未找到输出图");
        return;
    }

    setPreviewPixmap(label, QPixmap(path));
}

void DeveloperPage::setPreviewPixmap(QLabel *label, const QPixmap &pixmap)
{
    if (!label) {
        return;
    }
    if (pixmap.isNull()) {
        if (auto *previewLabel = dynamic_cast<ZoomablePreviewLabel *>(label)) {
            previewLabel->setOriginalPixmap(QPixmap());
        }
        label->setPixmap(QPixmap());
        label->setText("图片加载失败");
        return;
    }

    if (auto *previewLabel = dynamic_cast<ZoomablePreviewLabel *>(label)) {
        previewLabel->setOriginalPixmap(pixmap);
    }

    // QLabel 不会自动等比例缩放 pixmap，所以这里手动缩放，保证预览图不会把布局撑爆。
    label->setText(QString());
    label->setPixmap(pixmap.scaled(label->size(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
}

QString DeveloperPage::latestDebugImage(
    const QString &relativeDir,
    const QStringList &nameFilters) const
{
    // 调试图文件名带递增序号，测试页不猜测具体编号，只取本次运行后目录里
    // 修改时间最新的文件。若算法没有生成该阶段图，调用方会显示“未找到输出图”。
    QDir dir(relativeDir);
    const QFileInfoList files =
        dir.entryInfoList(nameFilters, QDir::Files, QDir::Time);
    return files.isEmpty() ? QString() : files.first().absoluteFilePath();
}

void DeveloperPage::ensureFindCircleDebugDirs() const
{
    // findcircle.cu 使用相对目录写图。如果目录不存在，cv::imwrite 通常会失败。
    // 所以每次运行识别前，测试页先把这些目录创建好。
    QDir currentDir;
    currentDir.mkpath("debug_edge_points");
    currentDir.mkpath("debug_chain_after_cut");
    currentDir.mkpath("debug_chain_final");
    currentDir.mkpath("debug_arc_classification");
    currentDir.mkpath("debug_cpufit");
}

QString DeveloperPage::imageFileFilter() const
{
    return "图片文件 (*.bmp *.png *.jpg *.jpeg *.tif *.tiff);;所有文件 (*.*)";
}
