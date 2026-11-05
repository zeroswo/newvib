#ifndef ALGORITHMPARAMETERPANEL_H
#define ALGORITHMPARAMETERPANEL_H
#include "algorithmsettings.h"
#include <QJsonObject>
#include <QWidget>
#include <functional>
#include <vector>
class QDoubleSpinBox;
class QLabel;
class QComboBox;
class QCheckBox;
class QFormLayout;
class QStackedWidget;
class QTabWidget;
class QScrollArea;
class AlgorithmParameterPanel : public QWidget
{
    Q_OBJECT
public:
    explicit AlgorithmParameterPanel(QWidget* parent = nullptr);
    const AlgorithmSettings& settings() const { return active_; }
    void synchronizeSettings(const AlgorithmSettings& settings);
    void showRoiStagesOnly();
signals:
    void settingsApplied();
private:
    struct Binding {
        QString key;
        QDoubleSpinBox* editor;
        std::function<double(const AlgorithmSettings&)> get;
        std::function<void(AlgorithmSettings&, double)> set;
    };
    struct SwitchBinding {
        QString key;
        QString group;
        QCheckBox* editor;
        std::function<bool(const AlgorithmSettings&)> get;
        std::function<void(AlgorithmSettings&, bool)> set;
    };
    struct FlowStage {
        QString group;
        QString description;
        QLabel* status;
    };
    void buildFlowOverview();
    void refreshFlowOverview();
    QFormLayout* groupForm(const QString& group);
    void addSwitch(const QString& key, const QString& group, const QString& label,
                   std::function<bool(const AlgorithmSettings&)> get,
                   std::function<void(AlgorithmSettings&, bool)> set);
    void addField(const QString& key, const QString& group, const QString& label,
                  double minimum, double maximum, double step, bool integer,
                  const QString& unit, std::function<double(const AlgorithmSettings&)> get,
                  std::function<void(AlgorithmSettings&, double)> set,
                  const QString& switchKey = {});
    void display(const AlgorithmSettings& settings);
    bool decode(const QJsonObject& object, AlgorithmSettings* settings, QString* error) const;
    bool validate(const AlgorithmSettings& settings, QString* error) const;
    QJsonObject encode(const AlgorithmSettings& settings) const;
    AlgorithmSettings active_;
    std::vector<Binding> bindings_;
    std::vector<SwitchBinding> switches_;
    std::vector<FlowStage> flow_;
    QTabWidget* tabs_ = nullptr;
    QScrollArea* flowScroll_ = nullptr;
    QLabel* stageDescription_ = nullptr;
    bool roiStagesOnly_ = false;
    QComboBox* stages_ = nullptr;
    QStackedWidget* groups_ = nullptr;
    QLabel* state_ = nullptr;
};
#endif
