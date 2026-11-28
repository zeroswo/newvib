#include <QtWidgets>
#include <QWaitCondition>
#include <atomic>
#include <thread>
#include <chrono>
#include <stdexcept>
#include <iostream>
#include "algorithmsettings.h"
#include "adaptiveroi.h"
#include "cameracontroller.h"
#include "optimizationsamples.h"
#include "imagingoptimizationwidget.h"
#include "imagingoptimizationworker.h"

void require(bool condition, const char *message)
{
    if (!condition) throw std::runtime_error(message);
}

void testEpipolarGate()
{
    StereoMatchContext stereo;
    stereo.cameraParameters.K1 = stereo.cameraParameters.K2 =
        cv::Mat(cv::Matx33d(100, 0, 0, 0, 100, 0, 0, 0, 1));
    stereo.cameraParameters.D1 = stereo.cameraParameters.D2 = cv::Mat::zeros(1, 5, CV_64F);
    // The world origin is offset from both cameras. Their relative baseline is diagonal.
    stereo.projectionLeft = {100, 0, 0, 40, 0, 100, 0, 500, 0, 0, 1, 0.4};
    stereo.projectionRight = {100, 0, 0, -60, 0, 100, 0, 460, 0, 0, 1, 0.4};
    const std::vector<MarkerMatchPoint> left{{100, 100}};
    const std::vector<MarkerMatchPoint> onEpipolarLine{{80, 92}};
    const std::vector<MarkerMatchPoint> offEpipolarLine{{80, 112}};
    MarkerMatchParameters parameters;
    const auto spatial = [&](const std::vector<MarkerMatchPoint>& right) {
        return matchMarkerPoints(left, right, MarkerMatchMode::SpatialStereo, parameters, &stereo);
    };
    const auto valid = spatial(onEpipolarLine);
    require(valid.ok && valid.pairs.size() == 1 && valid.pairs.front().hasReconstruction,
            "Epipolar gate rejected a valid stereo pair");
    const auto rejected = spatial(offEpipolarLine);
    require(rejected.ok && rejected.pairs.empty(), "Epipolar gate accepted an off-line pair");
    parameters.maxEpipolarErrorPixels = 0.0;
    require(spatial(offEpipolarLine).pairs.size() == 1, "Zero threshold did not disable the epipolar gate");
}

void testAssignmentCosts()
{
    const std::vector<MarkerMatchPoint> source{{12, 18, EllipseMarkerType::ClockwiseSingleEllipse}};
    const std::vector<MarkerMatchPoint> target{{13, 19, EllipseMarkerType::ConcentricEllipse}};
    MarkerMatchParameters p;
    p.forbiddenCost = 2.0;
    // Pair = 1.2, leaving both unmatched = 1.5. Both are below the sentinel.
    const auto matched = matchMarkerPoints(source, target, MarkerMatchMode::Temporal, p);
    require(matched.ok && matched.pairs.size() == 1 &&
            matched.unmatchedSourceIndices.empty() && matched.unmatchedTargetIndices.empty(),
            "Assignment dropped a valid match above half the forbidden cost");
    p.typeCosts.clockwiseToConcentric = 1.6;
    const auto missing = matchMarkerPoints(source, target, MarkerMatchMode::Temporal, p);
    require(missing.ok && missing.pairs.empty() && missing.unmatchedSourceIndices.size() == 1 &&
            missing.unmatchedTargetIndices.size() == 1, "Assignment forced an expensive match");
}

void testCyclicAngleMatching()
{
    // Each gap is expressed in 1/32 turns. The unique center type pins its
    // match, so the public result exposes the center's angular edit cost.
    const auto layout = [](std::initializer_list<int> gaps) {
        std::vector<MarkerMatchPoint> points{{0, 0, EllipseMarkerType::ConcentricEllipse}};
        int start = 0;
        for (int gap : gaps) {
            const double angle = start * (2 * std::acos(-1.0) / 32);
            points.push_back({20 * std::cos(angle), 20 * std::sin(angle)});
            start += gap;
        }
        return points;
    };
    const auto source = layout({2, 5, 9, 16});
    const auto check = [&](std::initializer_list<int> gaps, double penalty, double expected) {
        MarkerMatchParameters p;
        p.typeCosts.clockwiseToConcentric = 3.0;
        p.missingNeighborPenalty = penalty;
        const auto match = matchMarkerPoints(source, layout(gaps), MarkerMatchMode::Temporal, p);
        require(match.ok && !match.pairs.empty() && match.pairs[0].sourceIndex == 0 &&
                match.pairs[0].targetIndex == 0 &&
                std::abs(match.pairs[0].cost.neighborhoodAngle - expected) < 1e-12,
                "Unexpected cyclic angle cost");
    };
    check({5, 2, 16, 9}, 0.75, 0.0);       // Rotation plus reversal.
    check({3, 5, 10, 14}, 0.75, 0.25);    // Direct substitutions win.
    check({3, 5, 10, 14}, 0.125, 0.1875); // Deletion and insertion win.
    check({3, 5, 8, 6, 10}, 0.125, 0.175); // Different neighbor counts.
}

void testSearch()
{
    using namespace autoimaging;
    for (int peak = 0; peak < 13; ++peak) {
        auto evaluate = [=](int i) { return -double((i - peak) * (i - peak)); };
        const auto all = fullScanSearchMax(0, 12, evaluate);
        require(all.bestPosition == peak && all.samples.size() == 13, "full scan missed peak");
        for (int i = 0; i < 13; ++i)
            require(all.samples[i].position == 12 - i, "scan order is not descending");
        const auto fib = searchAfWithRoiRestart(AfSearchMethod::Fibonacci, 0, 12, evaluate, [] {});
        require(fib.bestPosition == peak, "Fibonacci regression");
    }
    const auto multimodal = fullScanSearchMax(12, 0, [](int i) { return i == 1 ? 100. : i == 10 ? 90. : 0.; });
    require(multimodal.bestPosition == 1, "full scan missed global maximum");
    require(fullScanSearchMax(0, 12, [](int) { return 7.; }).bestPosition == 0, "tie policy changed");
    require(fullScanSearchMax(4, 4, [](int) { return 2.; }).samples.size() == 1, "singleton scan failed");
    for (const auto method : {AfSearchMethod::Fibonacci, AfSearchMethod::FullScan}) {
        bool roi = false; int restarts = 0;
        const auto result = searchAfWithRoiRestart(method, 0, 12, [&](int i) {
            if (!roi) { roi = true; throw ScoreDomainChanged(); }
            return -double((i - 7) * (i - 7));
        }, [&] { ++restarts; });
        require(restarts == 1 && result.bestPosition == 7, "ROI restart did not discard previous domain");
        bool rejected = false;
        try {
            searchAfWithRoiRestart(method, 0, 12, [](int) -> double { throw ScoreDomainChanged(); }, [] {});
        } catch (const std::runtime_error &) { rejected = true; }
        require(rejected, "repeated ROI restart was not rejected");
    }
    OptimizationParameters invalid; invalid.afSearchMethod = static_cast<AfSearchMethod>(99);
    require(!validateOptimizationParameters(invalid), "invalid method accepted");
}

void testCsv(const QString &output)
{
    const QString escaped = QStringLiteral("中文,\"引号\"\r\n第二行");
    require(optimizationlog::csvField(escaped) == QStringLiteral("\"中文,\"\"引号\"\"\r\n第二行\"").toUtf8(), "CSV escape failed");
    require(optimizationlog::csvField(QJsonValue()) == "\"\"", "missing data must stay empty");
    const double score = 0.12345678901234566;
    const QJsonObject sample{{"run_id", "test-run"}, {"error", escaped}, {"joint_score", score}, {"sample_index", 1}};
    QString error;
    const QString path = output + "/sample-regression.csv";
    require(optimizationlog::writeCsv(path, {sample, sample}, &error), "CSV export failed");
    QFile file(path); require(file.open(QIODevice::ReadOnly), "cannot read exported CSV");
    const auto bytes = file.readAll();
    require(bytes.startsWith("\xEF\xBB\xBF"), "CSV lacks UTF-8 BOM");
    require(bytes.count("test-run") == 2 && bytes.contains(optimizationlog::csvField(escaped)), "CSV lost rows or Unicode text");
    require(bytes.contains(QString::number(score, 'g', 17).toUtf8()), "CSV lost floating-point precision");
    require(!optimizationlog::writeCsv(output + "/missing-parent/a.csv", {sample}, &error) && !error.isEmpty(), "CSV write error was hidden");
}

struct ImagingOptimizationTestAccess {
static void testUiAndSampling(QApplication &app, const QString &output)
{
    ImagingOptimizationWidget widget(nullptr, nullptr);
    widget.resize(900, 1000);
    require(widget.afSearchMethod_->count() == 2, "AF selector missing");
    widget.afSearchMethod_->setCurrentIndex(1);
    const auto profile = widget.profileObject();
    require(profile.value("schemaVersion").toInt() == 3 && profile.value("afSearchMethod").toString() == "full_scan", "profile did not save method");
    QString error;
    widget.afSearchMethod_->setCurrentIndex(0);
    require(widget.applyProfile(profile, &error) && widget.afSearchMethod_->currentIndex() == 1, "method round-trip failed");
    auto invalid = profile; invalid.insert("afSearchMethod", "unknown");
    require(!widget.applyProfile(invalid, &error) && widget.afSearchMethod_->currentIndex() == 1, "invalid profile was applied");
    for (int version : {1, 2}) {
        auto legacy = profile; legacy.insert("schemaVersion", version); legacy.remove("afSearchMethod");
        require(widget.applyProfile(legacy, &error) && widget.afSearchMethod_->currentIndex() == 0, "legacy profile did not default to Fibonacci");
    }
    widget.applyProfile(profile, &error);
    widget.stageSelector_->setCurrentIndex(3); widget.show(); app.processEvents();
    require(widget.grab().save(output + "/af-selector.png"), "cannot save UI preview");

    CameraController camera;
    autoimaging::OptimizationParameters p; p.autoRoi = false; p.freshFrames = 1; p.frameTimeoutMs = 1000;
    p.afSearchMethod = autoimaging::AfSearchMethod::FullScan;
    auto buffer = std::make_shared<OptimizationFrameBuffer>();
    ImagingOptimizationWorker worker({{&camera, nullptr}}, 1, {}, {}, p, {}, {}, buffer);
    worker.runId_ = "queued-sampling-test"; worker.runTimer_.start(); worker.currentAf_ = 4;
    QObject::connect(&worker, &ImagingOptimizationWorker::sampleReady, &widget,
                     &ImagingOptimizationWidget::appendSample, Qt::QueuedConnection);
    std::atomic_bool stop{false};
    std::thread producer([&] {
        QImage image(32, 32, QImage::Format_Grayscale8); image.fill(128);
        while (!stop.load()) { buffer->submitFrame(0, image); std::this_thread::sleep_for(std::chrono::milliseconds(5)); }
    });
    try {
        const auto prepare = [&] { worker.zoom_[0] = p.af[4].zoom; worker.focus_[0] = p.af[4].focus; worker.iris_[0] = 42; worker.exposure_[0] = 1234.; };
        const auto value = worker.evaluateSample("af", "test_metric", 4, 12, prepare, [](const cv::Mat &) { return 1.25; });
        require(value == 1.25, "sampling returned wrong score");
        bool failed = false;
        try { worker.evaluateSample("fine_ae", "test_metric", 4, 13, [] { throw std::runtime_error("simulated write failure"); }, [](const cv::Mat &) { return 0.; }); }
        catch (const std::runtime_error &) { failed = true; }
        require(failed, "sampling swallowed write failure");
        buffer->requestCancel();
        try { worker.evaluateSample("af", "test_metric", 4, 12, [] {}, [](const cv::Mat &) { return 0.; }); }
        catch (const std::exception &) {}
    } catch (...) { stop.store(true); producer.join(); throw; }
    stop.store(true); producer.join(); app.processEvents();
    require(widget.samples_.size() == 3, "queued samples were lost");
    require(widget.samples_[0].value("left_mean").toDouble() == 128. && widget.samples_[0].value("left_score").toDouble() == 1.25, "per-camera statistics missing");
    require(!widget.samples_[0].contains("right_score"), "inactive camera has a fabricated score");
    require(widget.samples_[1].value("sample_status").toString() == "failed" && !widget.samples_[1].contains("joint_score"), "failed sample must not have a score");
    require(widget.samples_[2].value("sample_status").toString() == "cancelled", "cancelled sample was not recorded");
    widget.finishSampling(worker.runId_, "failed", 456);
    require(widget.samples_[0].value("run_elapsed_ms").toInt() == 456 && widget.samples_[2].value("run_status").toString() == "failed", "run summary not applied");
    auto secondRun = widget.samples_[0]; secondRun.insert("run_id", "another-run"); secondRun.insert("af_method", "fibonacci");
    widget.appendSample(secondRun); widget.finishSampling("another-run", "succeeded", 100);
    require(widget.samples_.size() == 4 && widget.samples_[0].value("run_status").toString() == "failed", "new run overwrote old samples");
    widget.running_ = true; widget.updateUiState();
    require(!widget.stages_->widget(3)->isEnabled() && !widget.exportSamplesButton_->isEnabled(), "run-time editing was not disabled");
    widget.running_ = false; widget.updateUiState();
    require(widget.exportSamplesButton_->isEnabled(), "completed records cannot be exported");
    require(optimizationlog::writeCsv(output + "/queued-samples.csv", widget.samples_, &error), "cannot export recorded samples");
    widget.stageSelector_->setCurrentIndex(6); app.processEvents();
    require(widget.grab().save(output + "/sampling-records.png"), "cannot save records preview");
}
};

int main(int argc, char **argv)
{
    QApplication app(argc, argv);
    QApplication::setStyle("Fusion");
    const int fontId = QFontDatabase::addApplicationFont("C:/Windows/Fonts/msyh.ttc");
    if (fontId >= 0)
        QApplication::setFont(QFont(QFontDatabase::applicationFontFamilies(fontId).value(0), 9));
    const QString output = argc > 1 ? QString::fromLocal8Bit(argv[1]) : QDir::currentPath();
    QCoreApplication::setOrganizationName("ImagingRegression");
    QCoreApplication::setApplicationName("ImagingRegression");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, output);
    try {
        testEpipolarGate();
        testAssignmentCosts();
        testCyclicAngleMatching();
        testSearch(); testCsv(output); ImagingOptimizationTestAccess::testUiAndSampling(app, output);
        std::cout << "PASS: epipolar gate, full scan, Fibonacci, ROI restart, CSV, profile migration, queued sampling, failure/cancel and UI state\n";
    } catch (const std::exception &e) { std::cerr << "FAIL: " << e.what() << '\n'; return 1; }
    return 0;
}
