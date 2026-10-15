#define main workstationApplicationMain
#include "../../app/main.cpp"
#undef main
#include "algorithmparameterpanel.h"
#include "imagingoptimizationpage.h"
#include "imagingoptimizationwidget.h"
#include "offlinepage.h"
#include "onlinepage.h"
#include "developerpage.h"
#include "autoimaging.h"
#include "adaptiveroi.h"
#include <QComboBox>
#include <QCheckBox>
#include <QJsonArray>
#include <map>
#include "offlineworkflow.h"
#include <QDir>
#include <QDoubleSpinBox>
#include <QFontDatabase>
#include <QFile>
#include <QJsonDocument>
#include <QLabel>
#include <QPushButton>
#include <QScrollArea>
#include <QScrollBar>
#include <QSettings>
#include <QStackedWidget>
#include <QTabWidget>
#include <QTimer>
#include <QToolBox>
#include <QTemporaryDir>
#include <QTextStream>
#include <opencv2/core/cuda.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <limits>
#include <stdexcept>
#include <cstdio>

namespace {
void require(bool condition, const char* message) { if (!condition) throw std::runtime_error(message); }
QPushButton* button(QWidget* widget, const QString& text)
{
    for (auto* b : widget->findChildren<QPushButton*>()) if (b->text() == text) return b;
    throw std::runtime_error(("Missing button: " + text).toStdString());
}
void checkAdaptiveRoi()
{
    using namespace autoimaging;
    require(!shouldCheckRoi(RoiCheckPhase::CoarseAe, 0) && !shouldCheckRoi(RoiCheckPhase::CoarseAe, 2)
        && shouldCheckRoi(RoiCheckPhase::CoarseAe, 3) && shouldCheckRoi(RoiCheckPhase::CoarseAe, 6)
        && shouldCheckRoi(RoiCheckPhase::Autofocus, 1) && shouldCheckRoi(RoiCheckPhase::Autofocus, 2), "ROI cadence mismatch");
    OptimizationParameters p; p.shortAnchor = 2; p.teleAnchor = 10;
    require(usesShortAnchor(6, p) && !usesShortAnchor(7, p), "Nearest-anchor selection or tie rule wrong");
    for (bool fibonacci : {false, true}) {
        int calls = 0, restarts = 0; bool roi = false;
        std::map<int, int> visits;
        const auto result = searchWithRoiRestart(fibonacci, 0, 12, [&](int index) {
            ++visits[index];
            if (++calls == 3) { roi = true; throw ScoreDomainChanged(); }
            return -double((index - (roi ? 11 : 1)) * (index - (roi ? 11 : 1)));
        }, [&] { ++restarts; });
        bool revisited = false; for (const auto& v : visits) revisited |= v.second > 1;
        require(restarts == 1 && result.bestPosition == 11 && revisited, "ROI switch retained stale scores or discarded intervals");
    }
    QTemporaryDir dir(QDir::currentPath() + "/roi-fixture-XXXXXX"); require(dir.isValid(), "Cannot create ROI fixture directory"); QString error;
    const auto path = dir.path() + "/af.json";
    if (!saveAfCalibrationExample(path, p.af, &error)) throw std::runtime_error(error.toStdString());
    QFile file(path); require(file.open(QIODevice::ReadOnly), "Cannot open calibration example");
    auto manifest = QJsonDocument::fromJson(file.readAll()).object(); file.close();
    auto entries = manifest.value("afModels").toArray();
    for (int i = 0; i < 13; ++i) {
        const double focal = 800. + i * (800. / 12.);
        const cv::Mat k = (cv::Mat_<double>(3, 3) << focal, 0, 500, 0, focal, 400, 0, 0, 1);
        const cv::Mat d = cv::Mat::zeros(1, 5, CV_64F), r = cv::Mat::eye(3, 3, CV_64F);
        const cv::Mat t = (cv::Mat_<double>(3, 1) << -100, 0, 0);
        auto row = entries[i].toObject(); row.insert("imageWidth", 1000); row.insert("imageHeight", 800); entries[i] = row;
        cv::FileStorage fs((dir.path() + "/" + row.value("calibrationFile").toString()).toStdString(), cv::FileStorage::WRITE);
        fs << "K1" << k << "K2" << k << "D1" << d << "D2" << d << "R" << r << "T" << t;
    }
    auto write = [&] { require(file.open(QIODevice::WriteOnly | QIODevice::Truncate), "Cannot write manifest"); file.write(QJsonDocument(manifest).toJson()); file.close(); };
    manifest.insert("afModels", entries); write();
    AfCalibrations models;
    require(loadAfCalibrations(path, p.af, &models, &error), "Complete calibration rejected");
    auto mismatch = p.af; ++mismatch[3].focus;
    require(!loadAfCalibrations(path, mismatch, &models, &error), "Mismatched calibration addresses accepted");
    auto missing = entries; missing.removeLast(); manifest.insert("afModels", missing); write();
    require(!loadAfCalibrations(path, p.af, &models, &error), "Missing calibration accepted");
    auto duplicate = entries; duplicate[12] = duplicate[0]; manifest.insert("afModels", duplicate); write();
    require(!loadAfCalibrations(path, p.af, &models, &error), "Duplicate AF index accepted");
    manifest.insert("afModels", entries); write();
    require(loadAfCalibrations(path, p.af, &models, &error), "Calibration reload failed");
    AdaptiveStereoRoi tracker(models, 20, 0);
    std::array<std::vector<MarkerMatchPoint>, 2> points{{{{480, 360}, {520, 400}}, {{470, 350}, {510, 390}}}};
    MarkerMatchResult matches; matches.ok = true;
    require(!tracker.acceptMatches(points, matches, 0, {cv::Size(1000, 800), cv::Size(1000, 800)}), "Empty matches enabled ROI");
    MarkerMatchPair a; a.sourceIndex = a.targetIndex = 0; a.hasReconstruction = true;
    MarkerMatchPair b = a; b.sourceIndex = b.targetIndex = 1;
    matches.pairs = {a, a};
    require(!tracker.acceptMatches(points, matches, 0, {cv::Size(1000, 800), cv::Size(1000, 800)}), "Duplicate matches enabled ROI");
    matches.pairs = {a, b};
    require(tracker.acceptMatches(points, matches, 0, {cv::Size(1000, 800), cv::Size(1000, 800)}), "Complete one-to-one matches failed to enable ROI");
    const auto base = tracker.regions(0, {cv::Size(1000, 800), cv::Size(1000, 800)});
    const auto tele = tracker.regions(12, {cv::Size(1000, 800), cv::Size(1000, 800)});
    require(base[0] == cv::Rect(460, 340, 80, 80) && tele[0] == cv::Rect(420, 280, 160, 160)
        && tele[1] == cv::Rect(400, 260, 160, 160), "Calibrated per-side ROI propagation wrong");
    require(!tracker.acceptMatches(points, matches, 12, {cv::Size(1000, 800), cv::Size(1000, 800)})
        && tracker.regions(0, {cv::Size(1000, 800), cv::Size(1000, 800)}) == base, "Sticky ROI moved its reference or accumulated drift");
    bool rejected = false; try { tracker.regions(12, {cv::Size(800, 600), cv::Size(1000, 800)}); } catch (const std::exception&) { rejected = true; }
    require(rejected, "Resolution mismatch accepted");
    qInfo("PASS: ROI cadence, both search restarts, calibration validation, sticky one-to-one gate and calibrated propagation.");
}
void checkAlgorithms()
{
    FindCircleParameters detection;
    require(validateFindCircleParameters(detection), "Default detection parameters rejected");
    detection.lowThreshold = 100;
    require(!validateFindCircleParameters(detection), "Reversed thresholds accepted");
    detection = {}; detection.sigma = std::numeric_limits<double>::quiet_NaN();
    require(!validateFindCircleParameters(detection), "NaN accepted");
    autoimaging::OptimizationParameters optimization;
    require(autoimaging::validateOptimizationParameters(optimization), "Default imaging parameters rejected");
    optimization.shortAnchor = 12;
    require(!autoimaging::validateOptimizationParameters(optimization), "Invalid AF anchor accepted");
    optimization = {}; optimization.af[0].zoom = 7236;
    require(!autoimaging::validateOptimizationParameters(optimization), "Out-of-range zoom address accepted");
    optimization = {}; optimization.ae.irisClosed = 657;
    require(!autoimaging::validateOptimizationParameters(optimization), "Out-of-range iris address accepted");
    optimization = {}; optimization.ae.gamma = 0;
    require(!autoimaging::validateOptimizationParameters(optimization), "Zero gamma accepted");
    const std::vector<MarkerMatchPoint> points{{10, 20, EllipseMarkerType::ClockwiseSingleEllipse}};
    auto result = matchMarkerPoints(points, points, MarkerMatchMode::Temporal);
    require(result.ok && result.pairs.size() == 1, "Default matching failed");
    MarkerMatchParameters strict; strict.typeCosts.clockwiseToClockwise = 3;
    result = matchMarkerPoints(points, points, MarkerMatchMode::Temporal, strict);
    require(result.ok && result.pairs.empty(), "Runtime matching costs ignored");
    if (cv::cuda::getCudaEnabledDeviceCount() > 0) {
        const auto image = cv::imread(std::string(WORKSTATION_ROOT) + "/pictest/test1.bmp", cv::IMREAD_GRAYSCALE);
        if (!image.empty()) {
            std::vector<Point2D> legacy, configured, filtered;
            findcircle(image, 1, 15, 10, legacy); findcircle(image, FindCircleParameters{}, configured);
            require(legacy.size() == configured.size(), "Default detection behavior changed");
            for (size_t i = 0; i < legacy.size(); ++i) require(cv::norm(cv::Point2d(legacy[i].x, legacy[i].y) - cv::Point2d(configured[i].x, configured[i].y)) < 1e-8 && legacy[i].type == configured[i].type, "Default marker coordinates changed");
            FindCircleParameters strictDetection; strictDetection.minPoints = 100000;
            findcircle(image, strictDetection, filtered);
            require(filtered.empty(), "Runtime ellipse point threshold ignored");
            cv::Mat repeated = cv::Mat::zeros(100, 220, CV_8UC1);
            cv::Mat pattern(24, 24, CV_8UC1); cv::RNG random(42); random.fill(pattern, cv::RNG::UNIFORM, 0, 255);
            pattern.copyTo(repeated(cv::Rect(10, 10, 24, 24))); pattern.copyTo(repeated(cv::Rect(140, 10, 24, 24)));
            require(!matchTemplateCUDA(repeated, pattern).empty(), "Default template matching changed");
            TemplateMatchParameters unambiguous; unambiguous.minimumPeakGap = .05;
            require(matchTemplateCUDA(repeated, pattern, nullptr, nullptr, unambiguous).empty(), "Template peak-gap parameter ignored");
            QTemporaryDir input(QDir::currentPath() + "/marker-fixture-XXXXXX");
            const std::string dir = input.path().toStdString();
            cv::Mat right;
            const cv::Mat shift = (cv::Mat_<double>(2, 3) << 1, 0, -8, 0, 1, 0);
            cv::warpAffine(image, right, shift, image.size());
            cv::imwrite(dir + "/left.bmp", image); cv::imwrite(dir + "/right.bmp", right);
            const cv::Mat k = (cv::Mat_<double>(3, 3) << 800, 0, image.cols / 2., 0, 800, image.rows / 2., 0, 0, 1);
            const cv::Mat distortion = cv::Mat::zeros(1, 5, CV_64F);
            const cv::Mat rotation = cv::Mat::eye(3, 3, CV_64F);
            const cv::Mat translation = (cv::Mat_<double>(3, 1) << -100, 0, 0);
            cv::FileStorage calibration(dir + "/calibration.xml", cv::FileStorage::WRITE);
            calibration << "K1" << k << "K2" << k << "D1" << distortion << "D2" << distortion << "R" << rotation << "T" << translation;
            calibration.release();
            autoimaging::AfCalibrations roiModels;
            for (auto& model : roiModels) {
                require(load_camerapara(dir + "/calibration.xml", model.stereo.projectionLeft.data(), model.stereo.projectionRight.data(), &model.stereo.cameraParameters), "ROI fixture calibration failed");
                model.imageSize = image.size();
            }
            autoimaging::AdaptiveStereoRoi liveTracker(roiModels);
            require(liveTracker.discover({image, right}, 3, {}, {}) && liveTracker.valid(), "Real CUDA detection and spatial matching failed to enable ROI");
            require(!liveTracker.discover({image, right}, 9, {}, {}), "ROI discovery ran after activation");
            OfflineWorkflow workflow;
            const OfflineImagePair pair{input.path() + "/left.bmp", input.path() + "/right.bmp"};
            workflow.setImagePairs({pair, pair});
            workflow.setLeftRoi(QRect(0, 0, image.cols, image.rows)); workflow.setRightRoi(QRect(0, 0, image.cols, image.rows));
            require(workflow.setCalibrationFile(input.path() + "/calibration.xml").ok, "Fixture calibration rejected");
            auto detected = workflow.detectAllPairs();
            require(detected.ok && workflow.hasDetections(), "Stereo detection fixture failed");
            require(workflow.reconstructDisplacement().ok && workflow.hasDisplacementResults(), "Reconstruction fixture failed");
            require(workflow.calculatePcaAmplitude().ok && workflow.hasPcaAmplitudeResult(), "PCA fixture failed");
            AlgorithmSettings changed; changed.detection.minPoints = 100000;
            require(workflow.setAlgorithmSettings(changed).ok, "Workflow parameter apply failed");
            require(!workflow.hasDetections() && !workflow.hasDisplacementResults() && !workflow.hasPcaAmplitudeResult(), "Old results survived parameter apply");
            require(!workflow.detectCurrentPair().ok && !workflow.hasDetections(), "Workflow ignored updated detection parameters");
            qInfo("GPU default-equivalence and parameter-routing checks passed (%d markers).", int(legacy.size()));
        }
    } else qInfo("GPU checks skipped: CUDA device unavailable.");
}
void runChecks()
{
    try {
        MainWindow* window = nullptr;
        for (auto* top : QApplication::topLevelWidgets()) if (auto* candidate = qobject_cast<MainWindow*>(top)) window = candidate;
        require(window, "Main window missing");
        auto* stack = window->findChild<QStackedWidget*>();
        require(stack && stack->count() == 4, "Expected four modules");
        require(window->findChildren<ImagingOptimizationPage*>().size() == 1, "Missing independent imaging page");
        require(!window->findChild<DeveloperPage*>()->findChild<ImagingOptimizationWidget*>(), "Optimizer still belongs to developer page");
        require(!window->findChild<OnlinePage*>()->findChild<ImagingOptimizationWidget*>(), "Optimizer embedded in online page");
        const QStringList labels{QStringLiteral("在线测量"), QStringLiteral("成像优化模块"), QStringLiteral("离线测量"), QStringLiteral("开发者测试")};
        const int indices[]{1, 2, 0, 3};
        const QString screenshots = qEnvironmentVariableIsSet("QT_SCALE_FACTOR") ? "screenshots-scale-" + qEnvironmentVariable("QT_SCALE_FACTOR") : "screenshots";
        QDir().mkpath(screenshots);
        for (const auto size : {QSize(1600, 940), QSize(1180, 720)}) {
            window->resize(size);
            require(window->size() == size, "Workspace minimum size exceeds the target window");
            for (int i = 0; i < labels.size(); ++i) {
                button(window, labels[i])->click(); QApplication::processEvents();
                require(stack->currentIndex() == indices[i], "Navigation mismatch");
                const auto path = screenshots + QString("/%1-%2x%3.png").arg(i).arg(size.width()).arg(size.height());
                require(window->grab().save(path), "Screenshot failed");
                if (auto* offlinePage = qobject_cast<OfflinePage*>(stack->currentWidget())) require(offlinePage->findChild<QScrollArea*>()->horizontalScrollBar()->maximum() == 0, "Offline workspace requires horizontal scrolling");
                if (auto* online = qobject_cast<OnlinePage*>(stack->currentWidget())) require(online->width() <= window->width(), "Online workspace overflow");
            }
        }
        auto* offline = window->findChild<OfflinePage*>();
        auto* panel = offline->findChild<AlgorithmParameterPanel*>();
        require(panel, "Missing algorithm editor");
        require(window->findChildren<QToolBox*>().isEmpty(), "Crowded toolbox headers remain");
        auto* optimizerPage = window->findChild<ImagingOptimizationPage*>();
        require(optimizerPage->findChild<QCheckBox*>("autoRoiEnabled")->isChecked(), "Automatic ROI is not enabled by default");
        auto* optimizerStages = optimizerPage->findChild<QComboBox*>("optimizationStageSelector");
        require(optimizerStages && optimizerStages->count() == 7, "Missing flow stages");
        button(window, QStringLiteral("成像优化模块"))->click();
        for (int i = 0; i < optimizerStages->count(); ++i) {
            optimizerStages->setCurrentIndex(i); QApplication::processEvents();
            require(window->size() == QSize(1180, 720), "Optimization stage forced window expansion");
            require(window->grab().save(screenshots + QString("/optimization-stage-%1.png").arg(i)), "Stage screenshot failed");
        }
        optimizerStages->setCurrentIndex(0);
        auto* sigma = panel->findChild<QDoubleSpinBox*>("detection.sigma");
        require(sigma, "Missing sigma control");
        const double initial = panel->settings().detection.sigma;
        sigma->setValue(initial + .1);
        require(panel->settings().detection.sigma == initial, "Unapplied parameter leaked into active snapshot");
        int appliedCount = 0;
        QObject::connect(panel, &AlgorithmParameterPanel::settingsApplied, [ &appliedCount ] { ++appliedCount; });
        button(panel, QStringLiteral("应用参数"))->click();
        require(appliedCount == 1 && std::abs(panel->settings().detection.sigma - initial - .1) < 1e-6, "Parameter apply failed");
        const auto* developerParameters = window->findChild<DeveloperPage*>()->findChild<AlgorithmParameterPanel*>();
        require(developerParameters->settings().detection.sigma == panel->settings().detection.sigma, "Applied parameters not synchronized across pages");
        require(optimizerPage->findChild<AlgorithmParameterPanel*>()->settings().detection.sigma == panel->settings().detection.sigma, "ROI detection parameters not synchronized");
        bool invalidated = false;
        for (auto* label : offline->findChildren<QLabel*>()) invalidated |= label->text().contains(QStringLiteral("旧检测、位移和 PCA 结果已清空"));
        require(invalidated, "Offline results were not invalidated");
        const auto stored = QJsonDocument::fromJson(QSettings().value("algorithm/profile").toByteArray()).object();
        require(stored.value("detection.sigma").toDouble() == panel->settings().detection.sigma, "Profile persistence mismatch");
        AlgorithmParameterPanel reloaded;
        require(reloaded.settings().detection.sigma == panel->settings().detection.sigma, "Stored profile not restored");
        auto corrupt = stored;
        corrupt.insert("spatial.neighborCount", 2.5);
        QSettings().setValue("algorithm/profile", QJsonDocument(corrupt).toJson());
        AlgorithmParameterPanel rejected;
        require(rejected.settings().spatial.neighborCount == 6, "Fractional integer profile accepted");
        const auto gamma = autoimaging::generateAeTable({656, 0, 20, 5000, .75});
        require(gamma.front().exposureTimeUs == 20 && gamma.back().exposureTimeUs == 5000, "AE range endpoints changed");
        checkAdaptiveRoi();
        checkAlgorithms();
        qInfo("PASS: four-module navigation, parameter snapshots, persistence, invalidation and layout renders.");
        QApplication::exit(0);
    } catch (const std::exception& error) { qCritical("FAIL: %s", error.what()); QApplication::exit(1); }
}
void scheduleChecks()
{
    QFontDatabase::addApplicationFont("C:/Windows/Fonts/msyh.ttc");
    QFontDatabase::addApplicationFont("C:/Windows/Fonts/segoeui.ttf");
    QTimer::singleShot(0, runChecks);
}
Q_COREAPP_STARTUP_FUNCTION(scheduleChecks)
}
int main(int argc, char** argv)
{
    qInstallMessageHandler([](QtMsgType, const QMessageLogContext&, const QString& message) { fprintf(stderr, "%s\n", message.toUtf8().constData()); });
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, QDir::currentPath() + "/isolated-settings");
    QSettings isolated(QSettings::IniFormat, QSettings::UserScope, "VisualInspection", "VibrationWorkstation");
    isolated.clear(); isolated.sync();
    return workstationApplicationMain(argc, argv);
}
