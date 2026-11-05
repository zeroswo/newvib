#ifndef AUTOIMAGING_H
#define AUTOIMAGING_H

#include <array>
#include <functional>
#include <exception>
#include <utility>
#include <vector>

#include <opencv2/core/mat.hpp>

namespace autoimaging {

struct AeEntry
{
    int iris = 656;
    double exposureTimeUs = 20.0;
};

struct AeTableParameters
{
    int irisClosed = 656;
    int irisOpen = 0;
    double exposureMinUs = 20.0;
    double exposureMaxUs = 5000.0;
    double gamma = 0.75;
};

struct AfEntry
{
    int zoom = 0;
    int focus = 0;
};

struct SearchSample
{
    int position = 0;
    double score = 0.0;
};

struct IntegerSearchResult
{
    int bestPosition = 0;
    double bestScore = 0.0;
    std::vector<SearchSample> samples;
};

using IntegerEvaluator = std::function<double(int)>;

// Raised only when a sticky ROI changes the score domain for the first time.
struct ScoreDomainChanged final : std::exception {};
IntegerSearchResult searchWithRoiRestart(bool fibonacci, int left, int right,
    const IntegerEvaluator& evaluator, const std::function<void()>& restarted);

std::vector<AeEntry> generateAeTable(
    const AeTableParameters &parameters = AeTableParameters());

const std::array<AfEntry, 13> &defaultAfTable();

enum class AfSearchMethod { Fibonacci, FullScan };

// One immutable snapshot is passed to an optimization worker.
struct OptimizationParameters {
    AeTableParameters ae;
    std::array<AfEntry, 13> af = defaultAfTable();
    AfSearchMethod afSearchMethod = AfSearchMethod::Fibonacci;
    int shortAnchor = 3;
    int teleAnchor = 9;
    bool autoRoi = true;
    int roiPaddingPixels = 64;
    double roiPaddingRatio = .15;
    int fineWindow = 328;
    int freshFrames = 2;
    int frameTimeoutMs = 8000;
};
bool validateOptimizationParameters(const OptimizationParameters& parameters);

// width 表示端点之间的整数跨度。例如 width=328 对应中心两侧各 164。
std::pair<int, int> centeredIntegerWindow(
    int center,
    int minimum,
    int maximum,
    int width);

// 8-bit 灰度理论最大熵为 8，因此返回值为 H/8。
double normalizedEntropy(const cv::Mat &image);

// AF 指标：纵向间隔 2 像素的 Brenner 均值，再除以整图平均灰度平方。
double lightNormalizedBrenner(
    const cv::Mat &image,
    double epsilon = 1.0e-12);

// 细 AE 指标：横、纵两个方向间隔 2 像素的 Brenner 均值再取平均。
double bidirectionalBrenner(const cv::Mat &image);

IntegerSearchResult goldenSectionSearchMax(
    int left,
    int right,
    const IntegerEvaluator &evaluator);

IntegerSearchResult fibonacciSearchMax(
    int left,
    int right,
    const IntegerEvaluator &evaluator);

// Descending scan starts near the tele AE anchor. Ties select the lower index.
IntegerSearchResult fullScanSearchMax(int left, int right,
    const IntegerEvaluator &evaluator);
IntegerSearchResult searchAfWithRoiRestart(AfSearchMethod method, int left, int right,
    const IntegerEvaluator &evaluator, const std::function<void()> &restarted);

} // namespace autoimaging

#endif // AUTOIMAGING_H
