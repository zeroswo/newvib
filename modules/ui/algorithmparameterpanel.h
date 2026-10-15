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
class QStackedWidget;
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
    void addField(const QString& key, const QString& group, const QString& label,
                  double minimum, double maximum, double step, bool integer,
                  const QString& unit, std::function<double(const AlgorithmSettings&)> get,
                  std::function<void(AlgorithmSettings&, double)> set);
    void display(const AlgorithmSettings& settings);
    bool decode(const QJsonObject& object, AlgorithmSettings* settings, QString* error) const;
    bool validate(const AlgorithmSettings& settings, QString* error) const;
    QJsonObject encode(const AlgorithmSettings& settings) const;
    AlgorithmSettings active_;
    std::vector<Binding> bindings_;
    QComboBox* stages_ = nullptr;
    QStackedWidget* groups_ = nullptr;
    QLabel* state_ = nullptr;
};
#endif
