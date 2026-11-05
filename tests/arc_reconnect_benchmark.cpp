#include "findcircle_internal.h"
#include "offlineworkflow.h"

#include <QCoreApplication>
#include <QDir>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>

// Link this driver against each version's marker/workflow libraries. All inputs,
// parameters and output precision stay identical; compare snapshots separately
// from timings. Arguments: output directory, pictest directory, repetitions.
namespace {
using namespace findcircle_internal;
using Clock = std::chrono::steady_clock;

double elapsed(Clock::time_point start)
{
    return elapsedMilliseconds(start, Clock::now());
}

struct Curve {
    std::vector<cv::Point2d> points;
    bool closed = false;
};

Curve arc(double x, double y, double radius, double start, double sweep,
          bool closed = false)
{
    Curve result;
    result.closed = closed;
    const int samples = std::max(12, static_cast<int>(std::ceil(std::abs(sweep) * radius)));
    for (int i = 0; i <= samples; ++i) {
        const double angle = start + sweep * i / samples;
        result.points.emplace_back(x + radius * std::cos(angle), y + radius * std::sin(angle));
    }
    return result;
}

void synthetic(const char* name, const std::vector<Curve>& curves,
               const FindCircleParameters& parameters, std::ostream& snapshot)
{
    std::vector<double> x, y;
    std::vector<int> limits{0};
    auto closed = std::make_unique<bool[]>(curves.size() + 1);
    for (std::size_t i = 0; i < curves.size(); ++i) {
        closed[i] = curves[i].closed;
        for (const auto& p : curves[i].points) { x.push_back(p.x); y.push_back(p.y); }
        limits.push_back(static_cast<int>(x.size()));
    }
    int points = static_cast<int>(x.size()), count = static_cast<int>(curves.size());
    FindCircleRunOptions options{false, false, "REGRESSION", parameters};
    std::vector<ArcDirection> directions;
    const auto start = Clock::now();
    processArcContours(x.data(), y.data(), limits.data(), closed.get(), points, count,
                       4096, 4096, directions, options);
    std::cout << "SYNTHETIC name=" << name << " input=" << curves.size()
              << " output=" << count << " totalMs=" << elapsed(start) << '\n';
    snapshot << "case " << name << ' ' << count << ' ' << points << '\n';
    for (int i = 0; i < count; ++i) {
        snapshot << "curve " << i << ' ' << static_cast<int>(directions[i]) << ' '
                 << closed[i] << ' ' << limits[i + 1] - limits[i] << '\n';
        for (int j = limits[i]; j < limits[i + 1]; ++j)
            snapshot << "point " << x[j] << ' ' << y[j] << '\n';
    }
}

void fixtures(std::ostream& snapshot)
{
    const double pi = std::acos(-1.0);
    FindCircleParameters p;
    p.maxSemiAxis = 30.0;
    std::vector<Curve> sparse;
    // Input ordering interleaves distant circles; merges must preserve the
    // original first-passing order, independent of hash bucket iteration.
    for (int part = 0; part < 4; ++part)
        for (int circle = 0; circle < 16; ++circle)
            sparse.push_back(arc(120.0 * (circle % 4) - 10.0,
                                 120.0 * (circle / 4) - 10.0, 20.0,
                                 part * pi / 2.0, pi / 3.0));
    synthetic("sparse_grid_negative_coordinates", sparse, p, snapshot);
    auto dense = sparse;
    for (auto& curve : dense)
        for (auto& point : curve.points) { point.x *= 0.3; point.y *= 0.3; }
    p.minSemiAxis = 2.0;
    synthetic("dense_ambiguous_order", dense, p, snapshot);

    p = FindCircleParameters{};
    p.maxSemiAxis = 30.0;
    std::vector<Curve> mixed{
        arc(60, 60, 20, 0, pi / 2), arc(60, 60, 20, pi, pi / 2),
        arc(60, 60, 20, pi / 2, -pi / 2), arc(180, 60, 20, 0, 2 * pi, true),
        arc(240, 60, 20, 0, pi / 2), arc(240, 60, 20, pi, pi / 2)};
    synthetic("directions_closed_and_cell_boundaries", mixed, p, snapshot);
    p.enableMaxSemiAxis = false;
    synthetic("radius_limit_disabled", sparse, p, snapshot);
    p.enableArcReconnect = false;
    synthetic("reconnect_disabled", mixed, p, snapshot);
    synthetic("empty", {}, p, snapshot);
    p.enableArcReconnect = true;
    synthetic("single", {arc(0, 0, 20, 0, pi / 2)}, p, snapshot);

    // Very large cell coverage must use the conservative linear fallback.
    p.enableMaxSemiAxis = true;
    p.maxSemiAxis = 1.0;
    p.minSemiAxis = 0.1;
    synthetic("oversized_bounds_fallback", {
        arc(10000, 10000, 3000, 0, pi / 2),
        arc(10000, 10000, 3000, pi, pi / 2)}, p, snapshot);
}

void measurement(const QString& input, int repetitions, std::ostream& snapshot)
{
    QVector<OfflineImagePair> pairs;
    for (int frame = 1; frame <= 18; ++frame) {
        const QString name = QString::number(frame).rightJustified(3, '0') + ".bmp";
        pairs.append({input + "/L/" + name, input + "/R/" + name});
    }
    for (int run = 0; run < repetitions; ++run) {
        OfflineWorkflow workflow;
        workflow.setImagePairs(pairs);
        if (!workflow.setCalibrationFile(input + "/cal.xml").ok)
            throw std::runtime_error("Missing calibration fixture");
        workflow.setLeftRoi(QRect(1960, 1470, 260, 200));
        workflow.setRightRoi(QRect(1665, 1510, 260, 200));
        const auto start = Clock::now();
        const auto detected = workflow.detectAllPairs();
        const double detectMs = elapsed(start);
        if (!detected.ok || !workflow.reconstructDisplacement().ok
            || !workflow.calculatePcaAmplitude().ok)
            throw std::runtime_error("Measurement fixture failed");
        const auto left = workflow.leftPoints(), right = workflow.rightPoints();
        if (left.size() != 90 || right.size() != 90)
            throw std::runtime_error("Expected 18 frames and 90 stereo pairs");
        std::cout << "MEASUREMENT run=" << run << " detectMs=" << detectMs
                  << " observations=" << left.size() << '\n';
        snapshot << "run " << run << '\n';
        for (int i = 0; i < left.size(); ++i) {
            for (const auto& point : {left[i], right[i]})
                snapshot << "marker " << point.frameIndex << ' ' << point.id << ' '
                         << static_cast<int>(point.type) << ' ' << point.x << ' ' << point.y
                         << ' ' << point.contourClosure.single << ' '
                         << point.contourClosure.inner << ' ' << point.contourClosure.outer << '\n';
        }
        for (const auto& point : workflow.displacementResults())
            snapshot << "displacement " << point.frameIndex << ' ' << point.id << ' '
                     << point.x << ' ' << point.y << ' ' << point.z << ' ' << point.magnitude << '\n';
        const auto pca = workflow.pcaAmplitudeResult();
        snapshot << "pca " << pca.rmsAmplitude << ' ' << pca.directionX << ' '
                 << pca.directionY << ' ' << pca.directionZ << ' '
                 << pca.explainedVarianceRatio << '\n';
    }
}
} // namespace

int main(int argc, char** argv)
{
    QCoreApplication app(argc, argv);
    try {
        if (argc != 4) throw std::runtime_error("usage: benchmark OUTPUT_DIR PICTEST_DIR REPETITIONS");
        const QString output = QString::fromLocal8Bit(argv[1]);
        if (!QDir().mkpath(output)) throw std::runtime_error("Cannot create output directory");
        std::ofstream syntheticSnapshot((output + "/synthetic.txt").toLocal8Bit().constData());
        std::ofstream measuredSnapshot((output + "/measurement.txt").toLocal8Bit().constData());
        if (!syntheticSnapshot || !measuredSnapshot) throw std::runtime_error("Cannot open snapshots");
        syntheticSnapshot << std::setprecision(17);
        measuredSnapshot << std::setprecision(17);
        std::cout << std::setprecision(9);
        // Run the real workflow first, to keep its cold-start comparison separate
        // from synthetic warm-up; repeats 1..N are the warm steady-state samples.
        measurement(QString::fromLocal8Bit(argv[2]), std::stoi(argv[3]), measuredSnapshot);
        fixtures(syntheticSnapshot);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
