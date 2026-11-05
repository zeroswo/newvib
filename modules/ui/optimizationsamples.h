#ifndef OPTIMIZATIONSAMPLES_H
#define OPTIMIZATIONSAMPLES_H

#include <QJsonObject>
#include <QSaveFile>
#include <QStringList>
#include <QVector>

namespace optimizationlog {

inline QStringList columns()
{
    return {"run_id", "run_status", "run_elapsed_ms", "sample_index", "timestamp_utc",
            "af_method", "phase", "purpose", "sample_status", "error", "score_domain",
            "af_index", "ae_index", "camera_count", "fresh_frames", "elapsed_ms",
            "sample_ms", "motion_ms", "frame_wait_ms", "score_ms", "roi_check_ms",
            "joint_score", "left_camera_serial", "right_camera_serial",
            "left_zoom_command", "left_focus_command", "left_iris_command", "left_exposure_us_command",
            "right_zoom_command", "right_focus_command", "right_iris_command", "right_exposure_us_command",
            "left_score", "right_score", "left_mean", "right_mean",
            "left_saturated_fraction", "right_saturated_fraction",
            "left_roi_x", "left_roi_y", "left_roi_width", "left_roi_height",
            "right_roi_x", "right_roi_y", "right_roi_width", "right_roi_height",
            "metric"};
}

inline QByteArray csvField(const QJsonValue &value)
{
    QString text;
    if (value.isDouble())
        text = QString::number(value.toDouble(), 'g', 17);
    else if (value.isBool())
        text = value.toBool() ? QStringLiteral("1") : QStringLiteral("0");
    else if (value.isString())
        text = value.toString();
    text.replace(QLatin1Char('"'), QStringLiteral("\"\""));
    return '"' + text.toUtf8() + '"';
}

// Atomic UTF-8 export; BOM permits Chinese text to open correctly in Excel.
inline bool writeCsv(const QString &path, const QVector<QJsonObject> &samples, QString *error)
{
    QSaveFile file(path);
    auto failed = [&] {
        if (error)
            *error = file.errorString();
        return false;
    };
    if (!file.open(QIODevice::WriteOnly))
        return failed();
    const auto keys = columns();
    QByteArray header("\xEF\xBB\xBF");
    for (int i = 0; i < keys.size(); ++i) {
        if (i)
            header += ',';
        header += csvField(keys[i]);
    }
    header += "\r\n";
    if (file.write(header) != header.size())
        return failed();
    for (const auto &sample : samples) {
        QByteArray line;
        for (int i = 0; i < keys.size(); ++i) {
            if (i)
                line += ',';
            line += csvField(sample.value(keys[i]));
        }
        line += "\r\n";
        if (file.write(line) != line.size())
            return failed();
    }
    if (!file.commit())
        return failed();
    return true;
}

} // namespace optimizationlog
#endif
