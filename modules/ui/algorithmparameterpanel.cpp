#include "algorithmparameterpanel.h"
#include <QDoubleSpinBox>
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
#include <QVBoxLayout>
#include <cmath>
#include <type_traits>

AlgorithmParameterPanel::AlgorithmParameterPanel(QWidget* parent) : QWidget(parent)
{
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(8, 8, 8, 8);
    auto* title = new QLabel(QStringLiteral("算法参数"), this);
    title->setObjectName("sectionTitle");
    layout->addWidget(title);
    stages_ = new QComboBox(this);
    stages_->setObjectName("algorithmStageSelector");
    stages_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    stages_->setMinimumContentsLength(12);
    layout->addWidget(stages_);
    groups_ = new QStackedWidget(this);
    connect(stages_, QOverload<int>::of(&QComboBox::currentIndexChanged), groups_, &QStackedWidget::setCurrentIndex);
    groups_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Ignored);
    layout->addWidget(groups_, 1);
    addField("template.minimumScore", QStringLiteral("模板定位"), QStringLiteral("最低相关得分"), 0, 1, .01, false, {},
        [](const AlgorithmSettings& s) { return s.templateMatching.minimumScore; },
        [](AlgorithmSettings& s, double v) { s.templateMatching.minimumScore = v; });
    addField("template.minimumPeakGap", QStringLiteral("模板定位"), QStringLiteral("主次峰最小差值"), 0, 2, .01, false, {},
        [](const AlgorithmSettings& s) { return s.templateMatching.minimumPeakGap; },
        [](AlgorithmSettings& s, double v) { s.templateMatching.minimumPeakGap = v; });
#define FC_PARAMETER(type, name, initial, minimum, maximum, step, group, label, unit) \
    addField(QStringLiteral("detection." #name), QString::fromUtf8(group), QString::fromUtf8(label), \
             minimum, maximum, step, std::is_integral<type>::value, QString::fromUtf8(unit), \
             [](const AlgorithmSettings& s) { return double(s.detection.name); }, \
             [](AlgorithmSettings& s, double v) { s.detection.name = static_cast<type>(v); });
#include "findcircleparameters.inc"
#undef FC_PARAMETER
    for (bool temporal : {false, true}) {
        const QString group = temporal ? QStringLiteral("时间匹配") : QStringLiteral("空间匹配");
        const QString prefix = temporal ? QStringLiteral("temporal.") : QStringLiteral("spatial.");
        auto member = [temporal](AlgorithmSettings& s) -> MarkerMatchParameters& { return temporal ? s.temporal : s.spatial; };
        auto constant = [temporal](const AlgorithmSettings& s) -> const MarkerMatchParameters& { return temporal ? s.temporal : s.spatial; };
#define MATCH_FIELD(name, label, min, max, step, integer, unit) \
        addField(prefix + QStringLiteral(#name), group, QStringLiteral(label), min, max, step, integer, QStringLiteral(unit), \
                 [constant](const AlgorithmSettings& s) { return double(constant(s).name); }, \
                 [member](AlgorithmSettings& s, double v) { member(s).name = static_cast<decltype(member(s).name)>(v); });
        MATCH_FIELD(neighborCount, "最近邻数量", 1, 1000, 1, true, "")
        MATCH_FIELD(normalizedDistanceWeight, "邻距代价权重", 0, 1000, .05, false, "")
        MATCH_FIELD(neighborhoodAngleWeight, "角度代价权重", 0, 1000, .05, false, "")
        MATCH_FIELD(missingNeighborPenalty, "缺失邻居惩罚", 0, 1000, .05, false, "")
        MATCH_FIELD(sourceUnmatchedCost, "源点未匹配代价", 0, 1000, .05, false, "")
        MATCH_FIELD(targetUnmatchedCost, "目标点未匹配代价", 0, 1000, .05, false, "")
        MATCH_FIELD(typeCosts.clockwiseToClockwise, "顺时针 → 顺时针", 0, 1000, .05, false, "")
        MATCH_FIELD(typeCosts.counterClockwiseToCounterClockwise, "逆时针 → 逆时针", 0, 1000, .05, false, "")
        MATCH_FIELD(typeCosts.concentricToConcentric, "同心 → 同心", 0, 1000, .05, false, "")
        MATCH_FIELD(typeCosts.clockwiseToCounterClockwise, "顺时针 ↔ 逆时针", 0, 1000, .05, false, "")
        MATCH_FIELD(typeCosts.clockwiseToConcentric, "顺时针 ↔ 同心", 0, 1000, .05, false, "")
        MATCH_FIELD(typeCosts.counterClockwiseToConcentric, "逆时针 ↔ 同心", 0, 1000, .05, false, "")
        if (!temporal) {
            MATCH_FIELD(reprojectionWeight, "重投影代价权重", 0, 1000, .05, false, "")
            MATCH_FIELD(reprojectionScalePixels, "重投影归一化尺度", .001, 1000, .1, false, "px")
        }
#undef MATCH_FIELD
    }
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

void AlgorithmParameterPanel::addField(const QString& key, const QString& group, const QString& label,
    double minimum, double maximum, double step, bool integer, const QString& unit,
    std::function<double(const AlgorithmSettings&)> get, std::function<void(AlgorithmSettings&, double)> set)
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
    auto* editor = new QDoubleSpinBox(this);
    editor->setObjectName(key);
    editor->setDecimals(integer ? 0 : 3);
    editor->setRange(minimum, maximum); editor->setSingleStep(step);
    editor->setKeyboardTracking(false);
    if (!unit.isEmpty()) editor->setSuffix(" " + unit);
    const double defaultValue = get(AlgorithmSettings{});
    editor->setToolTip(QStringLiteral("%1\n默认值：%2 %3\n修改后点击“应用参数”生效。").arg(label).arg(defaultValue).arg(unit));
    form->addRow(label, editor);
    bindings_.push_back({key, editor, std::move(get), std::move(set)});
    connect(editor, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this] { if (state_) state_->setText(QStringLiteral("有未应用的修改")); });
}
void AlgorithmParameterPanel::display(const AlgorithmSettings& settings)
{
    for (const auto& b : bindings_) b.editor->setValue(b.get(settings));
}
void AlgorithmParameterPanel::showRoiStagesOnly()
{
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
    QJsonObject object{{"schemaVersion", 1}};
    for (const auto& b : bindings_) object.insert(b.key, b.get(settings));
    return object;
}
bool AlgorithmParameterPanel::decode(const QJsonObject& object, AlgorithmSettings* settings, QString* error) const
{
    if (object.value("schemaVersion").toDouble(-1) != 1) { *error = QStringLiteral("不支持的参数文件版本"); return false; }
    AlgorithmSettings candidate;
    for (const auto& b : bindings_) {
        const auto value = object.value(b.key);
        const double v = value.toDouble();
        if (!value.isDouble() || !std::isfinite(v) || v < b.editor->minimum() || v > b.editor->maximum()
            || (b.editor->decimals() == 0 && std::floor(v) != v)) {
            *error = QStringLiteral("参数缺失或超出范围：%1").arg(b.key); return false;
        }
        b.set(candidate, v);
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
