#include "findcircle_internal.h"
#include "offlineworkflow.h"

#include <QCoreApplication>
#include <QDir>
#include <opencv2/imgproc.hpp>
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

// Exercise the production ellipse stage with known geometry, independent of
// rasterization and the edge detector. Image y grows downward.
void checkRing(double innerX, double innerY, double innerOffset, bool expectRing)
{
    std::vector<double> x, y;
    int limits[] = {0, 96, 192};
    const ArcDirection directions[] = {ArcDirection::Clockwise, ArcDirection::CounterClockwise};
    const bool closed[] = {true, true};
    for (int ring = 0; ring < 2; ++ring) {
        for (int i = 0; i < 96; ++i) {
            const double angle = (ring == 0 ? 1 : -1) * 2 * std::acos(-1.0) * i / 96;
            x.push_back(64 + (ring == 0 ? innerOffset : 0) +
                        (ring == 0 ? innerX : 24) * std::cos(angle));
            y.push_back(64 + (ring == 0 ? innerY : 20) * std::sin(angle));
        }
    }
    std::vector<Point2D> markers;
    fitellipseImpl(x.data(), y.data(), limits, directions, closed, markers,
                   2, 0, 0, {false, false, "RING_TEST", {}});
    const bool correct = expectRing
        ? markers.size() == 1 && markers[0].type == EllipseMarkerType::ConcentricEllipse
        : markers.size() == 2 && markers[0].type == EllipseMarkerType::ClockwiseSingleEllipse &&
          markers[1].type == EllipseMarkerType::CounterClockwiseSingleEllipse;
    if (!correct) throw std::runtime_error("Wrong classification for inner semiaxes " +
        std::to_string(innerX) + ", " + std::to_string(innerY) +
        " and offset " + std::to_string(innerOffset));
}

void checkRenderedRing(double angle, int contrast)
{
    // Supersample then area-average. Low-resolution pixel (x,y) corresponds
    // to the center of its 4x4 block, offset (1.5,1.5) in the drawing.
    cv::Mat drawing(512, 512, CV_8UC1, cv::Scalar(128 + contrast));
    const cv::Point center(253, 259);
    cv::ellipse(drawing, center, {108, 84}, angle, 0, 360, 128 - contrast, -1);
    cv::ellipse(drawing, center, {68, 52}, angle, 0, 360, 128 + contrast, -1);
    cv::Mat image;
    cv::resize(drawing, image, {128, 128}, 0, 0, cv::INTER_AREA);
    std::vector<Point2D> markers;
    findcircle(image, FindCircleParameters{}, markers);
    if (markers.size() != 1 || markers[0].type != EllipseMarkerType::ConcentricEllipse)
        throw std::runtime_error("Expected one ring in rendered image");
    const double error = std::hypot(markers[0].x - (center.x - 1.5) / 4,
                                    markers[0].y - (center.y - 1.5) / 4);
    std::cout << "RENDERED angle=" << angle << " contrast=" << contrast
              << " centerErrorPx=" << error << '\n';
    if (!(error < 0.5)) throw std::runtime_error("Rendered center error exceeded 0.5 px");
}

void checkOptionalDirectionFilter()
{
    // A known clockwise ellipse with a deliberately inconsistent upstream
    // label distinguishes trusting classification from rechecking winding.
    auto curve = arc(64, 64, 20, 0, 2 * std::acos(-1.0), true);
    std::vector<double> x, y;
    for (const auto& p : curve.points) { x.push_back(p.x); y.push_back(p.y); }
    int limits[] = {0, static_cast<int>(x.size())};
    const ArcDirection supplied[] = {ArcDirection::CounterClockwise};
    const bool closed[] = {true};
    FindCircleParameters parameters;
    for (int trial = 0; trial < 2; ++trial) {
        if (trial == 1) parameters.enablePolarDirectionFilter = true;
        std::vector<Point2D> markers;
        fitellipseImpl(x.data(), y.data(), limits, supplied, closed, markers, 1, 0, 0,
                       {false, false, "WINDING_TEST", parameters});
        if (trial == 0 && (markers.size() != 1 ||
            markers.front().type != EllipseMarkerType::CounterClockwiseSingleEllipse))
            throw std::runtime_error("Default fit did not use the supplied contour direction");
        if (trial == 1 && !markers.empty())
            throw std::runtime_error("Explicit winding check accepted an inconsistent contour");
    }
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
        checkRing(21, 18, 1.5, true);
        checkRing(18, 22, 0, false);  // Rotated long axis crosses outer minor axis.
        checkRing(23, 18, 1.5, false);  // Widths fit, but the centers are offset.
        checkRenderedRing(0, 80);
        checkRenderedRing(37, 40);
        checkRenderedRing(75, 25);
        checkOptionalDirectionFilter();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
