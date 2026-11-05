#include "algorithmparameterpanel.h"
#include <QDoubleSpinBox>
#include <QCheckBox>
#include <QFile>
#include <QFileDialog>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QJsonDocument>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QSaveFile>
#include <QScrollArea>
#include <QSettings>
#include <QComboBox>
#include <QStackedWidget>
#include <QTabWidget>
#include <QStringList>
#include <QVBoxLayout>
#include <cmath>
#include <type_traits>

AlgorithmParameterPanel::AlgorithmParameterPanel(QWidget* parent) : QWidget(parent)
{
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(8, 8, 8, 8);
    auto* title = new QLabel(QStringLiteral("算法流程与参数"), this);
    title->setObjectName("sectionTitle");
    layout->addWidget(title);
    tabs_ = new QTabWidget(this);
    tabs_->setObjectName("algorithmFlowTabs");
    flowScroll_ = new QScrollArea(tabs_);
    flowScroll_->setWidgetResizable(true);
    flowScroll_->setFrameShape(QFrame::NoFrame);
    tabs_->addTab(flowScroll_, QStringLiteral("流程总览"));
    auto* parameterPage = new QWidget(tabs_);
    auto* parameterLayout = new QVBoxLayout(parameterPage);
    parameterLayout->setContentsMargins(0, 8, 0, 0);
    tabs_->addTab(parameterPage, QStringLiteral("参数与开关"));
    layout->addWidget(tabs_, 1);
    stages_ = new QComboBox(this);
    stages_->setObjectName("algorithmStageSelector");
    stages_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    stages_->setMinimumContentsLength(12);
    parameterLayout->addWidget(stages_);
    stageDescription_ = new QLabel(this);
    stageDescription_->setWordWrap(true);
    stageDescription_->setTextInteractionFlags(Qt::TextSelectableByMouse);
    parameterLayout->addWidget(stageDescription_);
    groups_ = new QStackedWidget(this);
    connect(stages_, QOverload<int>::of(&QComboBox::currentIndexChanged), groups_, &QStackedWidget::setCurrentIndex);
    groups_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Ignored);
    parameterLayout->addWidget(groups_, 1);
    connect(stages_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this] { refreshFlowOverview(); });
    addSwitch("template.enableMinimumScore", QStringLiteral("模板定位"), QStringLiteral("启用最低相关得分过滤"),
        [](const AlgorithmSettings& s) { return s.templateMatching.enableMinimumScore; },
        [](AlgorithmSettings& s, bool v) { s.templateMatching.enableMinimumScore = v; });
    addSwitch("template.enableMinimumPeakGap", QStringLiteral("模板定位"), QStringLiteral("启用主次峰差值过滤"),
        [](const AlgorithmSettings& s) { return s.templateMatching.enableMinimumPeakGap; },
        [](AlgorithmSettings& s, bool v) { s.templateMatching.enableMinimumPeakGap = v; });
    addField("template.minimumScore", QStringLiteral("模板定位"), QStringLiteral("最低相关得分"), 0, 1, .01, false, {},
        [](const AlgorithmSettings& s) { return s.templateMatching.minimumScore; },
        [](AlgorithmSettings& s, double v) { s.templateMatching.minimumScore = v; }, "template.enableMinimumScore");
    addField("template.minimumPeakGap", QStringLiteral("模板定位"), QStringLiteral("主次峰最小差值"), 0, 2, .01, false, {},
        [](const AlgorithmSettings& s) { return s.templateMatching.minimumPeakGap; },
        [](AlgorithmSettings& s, double v) { s.templateMatching.minimumPeakGap = v; }, "template.enableMinimumPeakGap");
#define FC_SWITCH(name, initial, group, label) \
    addSwitch(QStringLiteral("detection." #name), QString::fromUtf8(group), QString::fromUtf8(label), \
              [](const AlgorithmSettings& s) { return s.detection.name; }, \
              [](AlgorithmSettings& s, bool v) { s.detection.name = v; });
#include "findcircleswitches.inc"
#undef FC_SWITCH
#define FC_PARAMETER(type, name, initial, minimum, maximum, step, group, label, unit, control) \
    addField(QStringLiteral("detection." #name), QString::fromUtf8(group), QString::fromUtf8(label), \
             minimum, maximum, step, std::is_integral<type>::value, QString::fromUtf8(unit), \
             [](const AlgorithmSettings& s) { return double(s.detection.name); }, \
             [](AlgorithmSettings& s, double v) { s.detection.name = static_cast<type>(v); }, QStringLiteral("detection." #control));
#include "findcircleparameters.inc"
#undef FC_PARAMETER
    for (bool temporal : {false, true}) {
        const QString group = temporal ? QStringLiteral("时间匹配") : QStringLiteral("空间匹配");
        const QString prefix = temporal ? QStringLiteral("temporal.") : QStringLiteral("spatial.");
        auto member = [temporal](AlgorithmSettings& s) -> MarkerMatchParameters& { return temporal ? s.temporal : s.spatial; };
        auto constant = [temporal](const AlgorithmSettings& s) -> const MarkerMatchParameters& { return temporal ? s.temporal : s.spatial; };
#define MATCH_SWITCH(name, label) \
        addSwitch(prefix + QStringLiteral(#name), group, QStringLiteral(label), \
                  [constant](const AlgorithmSettings& s) { return constant(s).name; }, \
                  [member](AlgorithmSettings& s, bool v) { member(s).name = v; });
        MATCH_SWITCH(enableTypeCosts, "启用类型匹配代价")
        MATCH_SWITCH(enableNormalizedDistance, "启用邻距代价")
        MATCH_SWITCH(enableNeighborhoodAngle, "启用角度代价")
        MATCH_SWITCH(enableMissingNeighborPenalty, "启用缺失邻居惩罚")
        if (!temporal) { MATCH_SWITCH(enableReprojectionCost, "启用重投影代价") }
#undef MATCH_SWITCH
#define MATCH_FIELD(name, label, min, max, step, integer, unit, control) \
        addField(prefix + QStringLiteral(#name), group, QStringLiteral(label), min, max, step, integer, QStringLiteral(unit), \
                 [constant](const AlgorithmSettings& s) { return double(constant(s).name); }, \
                 [member](AlgorithmSettings& s, double v) { member(s).name = static_cast<decltype(member(s).name)>(v); }, prefix + QStringLiteral(#control));
        MATCH_FIELD(neighborCount, "最近邻数量", 1, 1000, 1, true, "", always)
        MATCH_FIELD(normalizedDistanceWeight, "邻距代价权重", 0, 1000, .05, false, "", enableNormalizedDistance)
        MATCH_FIELD(neighborhoodAngleWeight, "角度代价权重", 0, 1000, .05, false, "", enableNeighborhoodAngle)
        MATCH_FIELD(missingNeighborPenalty, "缺失邻居惩罚", 0, 1000, .05, false, "", enableMissingNeighborPenalty)
        MATCH_FIELD(sourceUnmatchedCost, "源点未匹配代价", 0, 1000, .05, false, "", always)
        MATCH_FIELD(targetUnmatchedCost, "目标点未匹配代价", 0, 1000, .05, false, "", always)
        MATCH_FIELD(typeCosts.clockwiseToClockwise, "顺时针 → 顺时针", 0, 1000, .05, false, "", enableTypeCosts)
        MATCH_FIELD(typeCosts.counterClockwiseToCounterClockwise, "逆时针 → 逆时针", 0, 1000, .05, false, "", enableTypeCosts)
        MATCH_FIELD(typeCosts.concentricToConcentric, "同心 → 同心", 0, 1000, .05, false, "", enableTypeCosts)
        MATCH_FIELD(typeCosts.clockwiseToCounterClockwise, "顺时针 ↔ 逆时针", 0, 1000, .05, false, "", enableTypeCosts)
        MATCH_FIELD(typeCosts.clockwiseToConcentric, "顺时针 ↔ 同心", 0, 1000, .05, false, "", enableTypeCosts)
        MATCH_FIELD(typeCosts.counterClockwiseToConcentric, "逆时针 ↔ 同心", 0, 1000, .05, false, "", enableTypeCosts)
        if (!temporal) {
            MATCH_FIELD(maxEpipolarErrorPixels, "极线误差上限（0 关闭）", 0, 1000, .1, false, "px", always)
            MATCH_FIELD(reprojectionWeight, "重投影代价权重", 0, 1000, .05, false, "", enableReprojectionCost)
            MATCH_FIELD(reprojectionScalePixels, "重投影归一化尺度", .001, 1000, .1, false, "px", enableReprojectionCost)
        }
#undef MATCH_FIELD
    }
    buildFlowOverview();
    state_ = new QLabel(QStringLiteral("已应用当前参数"), this);
    state_->setWordWrap(true);
    layout->addWidget(state_);
    auto* apply = new QPushButton(QStringLiteral("应用参数"), this);
    apply->setObjectName("primaryButton");
    layout->addWidget(apply);
    auto* row = new QHBoxLayout;
    auto* defaults = new QPushButton(QStringLiteral("恢复默认"), this);
    auto* load = new QPushButton(QStringLiteral("导入"), this);
    auto* save = new QPushButton(QStringLiteral("导出"), this);
    row->addWidget(defaults); row->addWidget(load); row->addWidget(save);
    layout->addLayout(row);
    save->setToolTip(QStringLiteral("导出已应用的参数快照"));
    connect(defaults, &QPushButton::clicked, this, [this] { display(AlgorithmSettings{}); state_->setText(QStringLiteral("默认值已填入，点击应用生效")); });
    connect(apply, &QPushButton::clicked, this, [this] {
        AlgorithmSettings candidate = active_;
        for (const auto& b : bindings_) b.set(candidate, b.editor->value());
        for (const auto& b : switches_) b.set(candidate, b.editor->isChecked());
        QString error;
        if (!validate(candidate, &error)) { QMessageBox::warning(this, QStringLiteral("参数无效"), error); return; }
        if (encode(candidate) == encode(active_)) { state_->setText(QStringLiteral("参数未变化")); return; }
        active_ = candidate;
        QSettings().setValue(QStringLiteral("algorithm/profile"), QJsonDocument(encode(active_)).toJson(QJsonDocument::Compact));
        state_->setText(QStringLiteral("已应用；旧计算结果失效"));
        emit settingsApplied();
    });
    connect(load, &QPushButton::clicked, this, [this] {
        const auto path = QFileDialog::getOpenFileName(this, QStringLiteral("导入算法参数"), {}, QStringLiteral("JSON (*.json)"));
        if (path.isEmpty()) return;
        QFile file(path);
        QString error;
        AlgorithmSettings candidate;
        if (!file.open(QIODevice::ReadOnly) || !decode(QJsonDocument::fromJson(file.readAll()).object(), &candidate, &error)) {
            QMessageBox::warning(this, QStringLiteral("导入失败"), error.isEmpty() ? file.errorString() : error); return;
        }
        display(candidate); state_->setText(QStringLiteral("已导入，点击应用生效"));
    });
    connect(save, &QPushButton::clicked, this, [this] {
        const auto path = QFileDialog::getSaveFileName(this, QStringLiteral("导出算法参数"), "algorithm-parameters.json", QStringLiteral("JSON (*.json)"));
        if (path.isEmpty()) return;
        QSaveFile file(path);
        const auto bytes = QJsonDocument(encode(active_)).toJson();
        if (!file.open(QIODevice::WriteOnly) || file.write(bytes) != bytes.size() || !file.commit()) QMessageBox::warning(this, QStringLiteral("导出失败"), file.errorString());
    });
    QString error;
    AlgorithmSettings stored;
    if (decode(QJsonDocument::fromJson(QSettings().value(QStringLiteral("algorithm/profile")).toByteArray()).object(), &stored, &error)) active_ = stored;
    display(active_);
    state_->setText(QStringLiteral("已应用当前参数"));
    groups_->setCurrentIndex(0);
}

void AlgorithmParameterPanel::buildFlowOverview()
{
    flow_.clear();
    auto* content = new QWidget;
    auto* layout = new QVBoxLayout(content);
    layout->setContentsMargins(8, 12, 8, 12);
    layout->setSpacing(12);
    auto* hint = new QLabel(QStringLiteral("按处理顺序查看各阶段。点击阶段标题进入参数；开关状态随当前编辑更新，点击“应用参数”后生效。"), content);
    hint->setWordWrap(true);
    layout->addWidget(hint);
    int number = 0;
    auto stage = [this, layout, content, &number](const QString& title, const QString& group, const QString& description) {
        auto* card = new QFrame(content);
        card->setFrameShape(QFrame::StyledPanel);
        auto* row = new QVBoxLayout(card);
        const auto heading = QStringLiteral("%1 · %2").arg(++number).arg(title);
        if (!group.isEmpty()) {
            auto* jump = new QPushButton(heading, card);
            jump->setToolTip(QStringLiteral("查看“%1”的参数与开关").arg(group));
            row->addWidget(jump);
            connect(jump, &QPushButton::clicked, this, [this, group] {
                const int index = stages_->findText(group);
                if (index < 0) return;
                stages_->setCurrentIndex(index);
                tabs_->setCurrentIndex(1);
            });
        } else {
            auto* headingLabel = new QLabel(heading, card);
            headingLabel->setWordWrap(true);
            row->addWidget(headingLabel);
        }
        auto* detail = new QLabel(description, card);
        detail->setWordWrap(true);
        detail->setTextInteractionFlags(Qt::TextSelectableByMouse);
        row->addWidget(detail);
        auto* status = new QLabel(card);
        status->setWordWrap(true);
        row->addWidget(status);
        flow_.push_back({group, description, status});
        layout->addWidget(card);
    };
    if (roiStagesOnly_) {
        stage(QStringLiteral("双目图像输入"), {}, QStringLiteral("成像优化评价时获取左右灰度图，检测并匹配标志点，为自动 ROI 建立提供点集。"));
    } else {
        stage(QStringLiteral("图像、标定与 ROI"), {}, QStringLiteral("离线流程加载左右图像与双目标定，框选左 ROI；右 ROI 可手动指定或通过模板定位。开发者页可独立运行单图检测、双图匹配和模板定位。"));
        stage(QStringLiteral("右图模板定位"), QStringLiteral("模板定位"), QStringLiteral("未指定右 ROI 时，以左 ROI 为模板搜索右图；可按相关得分和主次峰差值过滤定位结果。"));
    }
    stage(QStringLiteral("高斯平滑"), QStringLiteral("平滑预处理"), QStringLiteral("灰度图按 σ 和尾部衰减量平滑；关闭平滑后直接计算原图梯度。"));
    stage(QStringLiteral("亚像素边缘与轮廓"), QStringLiteral("边缘与轮廓"), QStringLiteral("计算梯度和亚像素边缘点 → 连链、裁剪及互反连接清理 → 双阈值滞后筛选 → 按点数导出轮廓及闭合状态。"));
    stage(QStringLiteral("短弧初筛与目标尺寸"), QStringLiteral("目标尺寸约束"), QStringLiteral("分类前按最小半轴估算 30° 短弧点数下限。半轴约束同时用于重连圆半径、搜索范围和最终椭圆尺寸验收。"));
    stage(QStringLiteral("顺逆方向分类"), QStringLiteral("弧段方向"), QStringLiteral("闭合轮廓按有向面积判断方向；开放弧按窗口累计转角和转向一致性分类，保留顺时针、逆时针或未知方向。"));
    stage(QStringLiteral("碎弧重连"), QStringLiteral("弧段重连"), QStringLiteral("搜索可兼容的开放弧，联合 Kasa 拟合并按 RMS 验收；合并后按圆心极角整理点序。关闭时直接使用原弧段。"));
    stage(QStringLiteral("方向预筛与椭圆初拟合"), QStringLiteral("椭圆拟合"), QStringLiteral("拒绝未知方向，按开关检查重心极角方向；最小二乘求解二次曲线，判别式 Δ=B²−4AC<0 时为椭圆类型。保留最少点数、有限值和非零分母保护。"));
    stage(QStringLiteral("内点迭代重拟合"), QStringLiteral("内点迭代拟合"), QStringLiteral("根据 Sampson 残差的中位数与 MAD 选择内点并重新拟合，直至稳定或达到轮数。关闭后保留初拟合；最终仍按已启用的尺寸和轴比约束验收。"));
    stage(QStringLiteral("同心配对与中心融合"), QStringLiteral("同心配对与中心融合"), QStringLiteral("枚举顺时针内圈与逆时针外圈，按圆心距离筛选并互斥配对；按支撑点数及可选残差权重融合中心，输出顺时针单椭圆、逆时针单椭圆和同心椭圆三类点。"));
    stage(QStringLiteral("左右空间匹配与三角化"), QStringLiteral("空间匹配"), QStringLiteral("去畸变并构建对称 k 近邻描述。用标定极线排除不合格候选，再计算类型、邻距、角度和三角化重投影代价，最后用带未匹配选项的 Hungarian 做一一分配。"));
    if (roiStagesOnly_) {
        stage(QStringLiteral("建立与传播自动 ROI"), {}, QStringLiteral("左右非空点集全部一一匹配后，按点集范围及留白建立 ROI，并使用逐挡实测内参传播到后续评价。自动 ROI 总开关位于成像优化的“自动 ROI 适应”阶段。"));
    } else {
        stage(QStringLiteral("跨帧时间匹配"), QStringLiteral("时间匹配"), QStringLiteral("批处理以首个成功帧左点为固定参考，后续帧按邻域与类型代价匹配并继承编号；时间匹配使用二维点，不计算重投影代价。"));
        stage(QStringLiteral("位移、PCA 与报告"), {}, QStringLiteral("同一编号相对首次三维位置计算 XYZ 位移；随后可独立选择 PCA 振幅，或分析相邻帧位移量与整体空间线性度，最后导出 CSV 报告。"));
    }
    layout->addStretch();
    flowScroll_->setWidget(content);
    refreshFlowOverview();
}
void AlgorithmParameterPanel::refreshFlowOverview()
{
    stageDescription_->clear();
    for (const auto& stage : flow_) {
        int total = 0;
        int enabled = 0;
        QStringList disabled;
        for (const auto& b : switches_) {
            if (b.group != stage.group) continue;
            ++total;
            if (b.editor->isChecked()) ++enabled;
            else disabled.append(b.editor->text());
        }
        QString status = total > 0 ? QStringLiteral("当前启用 %1 / %2 项条件").arg(enabled).arg(total)
                                   : QStringLiteral("固定处理步骤");
        if (!disabled.isEmpty()) status += QStringLiteral("\n已关闭：") + disabled.join(QStringLiteral("；"));
        stage.status->setText(status);
        if (!stage.group.isEmpty() && stage.group == stages_->currentText())
            stageDescription_->setText(stage.description);
    }
}

QFormLayout* AlgorithmParameterPanel::groupForm(const QString& group)
{
    QFormLayout* form = nullptr;
    for (int i = 0; i < groups_->count(); ++i) {
        if (stages_->itemText(i) == group) form = qobject_cast<QFormLayout*>(qobject_cast<QScrollArea*>(groups_->widget(i))->widget()->layout());
    }
    if (!form) {
        auto* scroll = new QScrollArea(groups_);
        scroll->setWidgetResizable(true); scroll->setFrameShape(QFrame::NoFrame);
        auto* page = new QWidget(scroll);
        form = new QFormLayout(page);
        form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
        form->setRowWrapPolicy(QFormLayout::WrapLongRows);
        form->setContentsMargins(12, 16, 12, 16);
        form->setVerticalSpacing(14);
        scroll->setWidget(page);
        groups_->addWidget(scroll);
        stages_->addItem(group);
    }
    return form;
}
void AlgorithmParameterPanel::addSwitch(const QString& key, const QString& group, const QString& label,
    std::function<bool(const AlgorithmSettings&)> get, std::function<void(AlgorithmSettings&, bool)> set)
{
    auto* editor = new QCheckBox(label, this);
    editor->setObjectName(key);
    editor->setToolTip(QStringLiteral("取消勾选可停用此条件；参数值会保留。点击“应用参数”生效。"));
    editor->setChecked(get(AlgorithmSettings{}));
    groupForm(group)->addRow(editor);
    switches_.push_back({key, group, editor, std::move(get), std::move(set)});
    connect(editor, &QCheckBox::toggled, this, [this] {
        if (state_) state_->setText(QStringLiteral("有未应用的修改"));
        refreshFlowOverview();
    });
}
void AlgorithmParameterPanel::addField(const QString& key, const QString& group, const QString& label,
    double minimum, double maximum, double step, bool integer, const QString& unit,
    std::function<double(const AlgorithmSettings&)> get, std::function<void(AlgorithmSettings&, double)> set,
    const QString& switchKey)
{
    auto* form = groupForm(group);
    auto* editor = new QDoubleSpinBox(this);
    editor->setObjectName(key);
    editor->setDecimals(integer ? 0 : 3);
    editor->setRange(minimum, maximum); editor->setSingleStep(step);
    editor->setKeyboardTracking(false);
    if (!unit.isEmpty()) editor->setSuffix(" " + unit);
    const double defaultValue = get(AlgorithmSettings{});
    editor->setToolTip(QStringLiteral("%1\n默认值：%2 %3\n修改后点击“应用参数”生效。").arg(label).arg(defaultValue).arg(unit));
    form->addRow(label, editor);
    for (const auto& b : switches_) {
        if (b.key != switchKey) continue;
        editor->setEnabled(b.editor->isChecked());
        connect(b.editor, &QCheckBox::toggled, editor, &QWidget::setEnabled);
        break;
    }
    bindings_.push_back({key, editor, std::move(get), std::move(set)});
    connect(editor, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this] { if (state_) state_->setText(QStringLiteral("有未应用的修改")); });
}
void AlgorithmParameterPanel::display(const AlgorithmSettings& settings)
{
    for (const auto& b : bindings_) b.editor->setValue(b.get(settings));
    for (const auto& b : switches_) b.editor->setChecked(b.get(settings));
}
void AlgorithmParameterPanel::showRoiStagesOnly()
{
    roiStagesOnly_ = true;
    // Retain bindings for complete shared snapshots; hide stages unused by ROI discovery.
    for (int i = stages_->count() - 1; i >= 0; --i) {
        if (stages_->itemText(i) == QStringLiteral("模板定位") || stages_->itemText(i) == QStringLiteral("时间匹配")) {
            auto* page = groups_->widget(i);
            groups_->removeWidget(page);
            page->hide();
            stages_->removeItem(i);
        }
    }
    stages_->setCurrentIndex(0);
    groups_->setCurrentIndex(0);
    buildFlowOverview();
}
void AlgorithmParameterPanel::synchronizeSettings(const AlgorithmSettings& settings)
{
    if (encode(active_) == encode(settings)) return;
    QString error;
    if (!validate(settings, &error)) return;
    active_ = settings;
    display(active_);
    state_->setText(QStringLiteral("已同步应用的参数"));
    emit settingsApplied();
}
QJsonObject AlgorithmParameterPanel::encode(const AlgorithmSettings& settings) const
{
    QJsonObject object{{"schemaVersion", 2}};
    for (const auto& b : bindings_) object.insert(b.key, b.get(settings));
    for (const auto& b : switches_) object.insert(b.key, b.get(settings));
    return object;
}
bool AlgorithmParameterPanel::decode(const QJsonObject& object, AlgorithmSettings* settings, QString* error) const
{
    const double version = object.value("schemaVersion").toDouble(-1);
    if (version != 1 && version != 2) { *error = QStringLiteral("不支持的参数文件版本"); return false; }
    AlgorithmSettings candidate;
    for (const auto& b : bindings_) {
        const auto value = object.value(b.key);
        if (value.isUndefined() && b.key == QStringLiteral("spatial.maxEpipolarErrorPixels")) continue;
        // Preserve old schema-1 values; default controls introduced later.
        if (version == 1 && value.isUndefined() &&
            (b.key == QStringLiteral("detection.minTurnConsistency") ||
             b.key == QStringLiteral("detection.maxEllipseRefitIterations"))) continue;
        const double v = value.toDouble();
        if (!value.isDouble() || !std::isfinite(v) || v < b.editor->minimum() || v > b.editor->maximum()
            || (b.editor->decimals() == 0 && std::floor(v) != v)) {
            *error = QStringLiteral("参数缺失或超出范围：%1").arg(b.key); return false;
        }
        b.set(candidate, v);
    }
    for (const auto& b : switches_) {
        const auto value = object.value(b.key);
        // Schema 1 predates switches; preserve its previous enabled behavior.
        if (version == 1 && value.isUndefined()) continue;
        if (!value.isBool()) {
            *error = QStringLiteral("开关缺失或类型无效：%1").arg(b.key); return false;
        }
        b.set(candidate, value.toBool());
    }
    if (!validate(candidate, error)) return false;
    *settings = candidate; return true;
}
bool AlgorithmParameterPanel::validate(const AlgorithmSettings& settings, QString* error) const
{
    std::string message;
    if (!validateFindCircleParameters(settings.detection, &message)) { *error = QString::fromStdString(message); return false; }
    if (!validateMarkerMatchParameters(settings.spatial, &message) || !validateMarkerMatchParameters(settings.temporal, &message)) { *error = QString::fromStdString(message); return false; }
    if (!validateTemplateMatchParameters(settings.templateMatching)) { *error = QStringLiteral("模板定位参数无效"); return false; }
    return true;
}
