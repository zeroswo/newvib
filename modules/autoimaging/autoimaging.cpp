#include "autoimaging.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>

namespace autoimaging {
namespace {

cv::Mat toGray8(const cv::Mat &image)
{
    if (image.empty()) {
        throw std::invalid_argument("autoimaging metric received an empty image");
    }

    cv::Mat gray;
    if (image.channels() == 1) {
        gray = image;
    } else if (image.channels() == 3) {
        cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
    } else if (image.channels() == 4) {
        cv::cvtColor(image, gray, cv::COLOR_BGRA2GRAY);
    } else {
        throw std::invalid_argument("autoimaging metric supports 1, 3, or 4 channels");
    }

    if (gray.depth() == CV_8U) {
        return gray;
    }

    cv::Mat gray8;
    gray.convertTo(gray8, CV_8U);
    return gray8;
}

class CachedEvaluator
{
public:
    explicit CachedEvaluator(const IntegerEvaluator &evaluator)
        : evaluator_(evaluator)
    {
        if (!evaluator_) {
            throw std::invalid_argument("integer search requires an evaluator");
        }
    }

    double evaluate(int position)
    {
        const auto cached = cache_.find(position);
        if (cached != cache_.end()) {
            return cached->second;
        }

        const double score = evaluator_(position);
        if (std::isnan(score)) {
            throw std::runtime_error("integer search evaluator returned NaN");
        }

        cache_.emplace(position, score);
        samples_.push_back({position, score});
        if (!hasBest_
            || score > bestScore_
            || (score == bestScore_ && position < bestPosition_)) {
            hasBest_ = true;
            bestPosition_ = position;
            bestScore_ = score;
        }
        return score;
    }

    IntegerSearchResult result() const
    {
        IntegerSearchResult value;
        value.bestPosition = bestPosition_;
        value.bestScore = bestScore_;
        value.samples = samples_;
        return value;
    }

private:
    IntegerEvaluator evaluator_;
    std::map<int, double> cache_;
    std::vector<SearchSample> samples_;
    bool hasBest_ = false;
    int bestPosition_ = 0;
    double bestScore_ = -std::numeric_limits<double>::infinity();
};

std::pair<int, int> normalizeBounds(int left, int right)
{
    return left <= right
        ? std::make_pair(left, right)
        : std::make_pair(right, left);
}

} // namespace

bool validateOptimizationParameters(const OptimizationParameters& parameters)
{
    if (parameters.afSearchMethod != AfSearchMethod::Fibonacci
        && parameters.afSearchMethod != AfSearchMethod::FullScan) {
        return false;
    }
    // 先检查控制表，再检查搜索和取帧参数；这里不访问设备。
    const auto& ae = parameters.ae;
    if (!std::isfinite(ae.exposureMinUs) || !std::isfinite(ae.exposureMaxUs)
        || !std::isfinite(ae.gamma) || ae.exposureMinUs <= 0
        || ae.exposureMaxUs < ae.exposureMinUs || ae.gamma <= 0
        || ae.irisOpen < 0 || ae.irisClosed > 656 || ae.irisClosed < ae.irisOpen) {
        return false;
    }
    if (parameters.shortAnchor < 0 || parameters.shortAnchor >= parameters.teleAnchor
        || parameters.teleAnchor < 0 || parameters.teleAnchor >= 13) {
        return false;
    }
    if (parameters.roiPaddingPixels < 0 || parameters.roiPaddingPixels > 10000
        || !std::isfinite(parameters.roiPaddingRatio)
        || parameters.roiPaddingRatio < 0 || parameters.roiPaddingRatio > 5
        || parameters.fineWindow < 1 || parameters.freshFrames < 1
        || parameters.frameTimeoutMs < 100) {
        return false;
    }
    for (const auto& entry : parameters.af) {
        if (entry.zoom < 3835 || entry.zoom > 7235
            || entry.focus < 3007 || entry.focus > 9207) {
            return false;
        }
    }
    return true;
}

IntegerSearchResult searchWithRoiRestart(bool fibonacci, int left, int right,
    const IntegerEvaluator& evaluator, const std::function<void()>& restarted)
{
    bool didRestart = false;
    for (;;) {
        try {
            return fibonacci ? fibonacciSearchMax(left, right, evaluator)
                             : goldenSectionSearchMax(left, right, evaluator);
        } catch (const ScoreDomainChanged&) {
            if (didRestart) {
                throw std::runtime_error("ROI score domain changed more than once");
            }
            // 新搜索实例同时丢弃评分缓存和已经淘汰的区间。
            // 全图分数与 ROI 分数不能放进同一次区间比较。
            didRestart = true;
            restarted();
        }
    }
}

std::vector<AeEntry> generateAeTable(const AeTableParameters &parameters)
{
    if (parameters.irisClosed < parameters.irisOpen) {
        throw std::invalid_argument("irisClosed must be greater than or equal to irisOpen");
    }
    if (!(parameters.exposureMinUs > 0.0)
        || parameters.exposureMaxUs < parameters.exposureMinUs
        || !(parameters.gamma > 0.0)) {
        throw std::invalid_argument("invalid AE table parameters");
    }

    const int irisSpan = parameters.irisClosed - parameters.irisOpen;
    std::vector<AeEntry> table;
    table.reserve(static_cast<std::size_t>(irisSpan + 1));

    if (irisSpan == 0) {
        table.push_back({parameters.irisClosed, parameters.exposureMinUs});
        return table;
    }

    for (int iris = parameters.irisClosed; iris >= parameters.irisOpen; --iris) {
        const double openness = static_cast<double>(parameters.irisClosed - iris)
            / static_cast<double>(irisSpan);
        const double exposure = parameters.exposureMinUs
            + (parameters.exposureMaxUs - parameters.exposureMinUs)
                * std::pow(openness, parameters.gamma);
        table.push_back({iris, exposure});
    }
    return table;
}

const std::array<AfEntry, 13> &defaultAfTable()
{
    static const std::array<AfEntry, 13> table = {{
        {3835, 8997},
        {4047, 8044},
        {4291, 7173},
        {4534, 6405},
        {4778, 5738},
        {5016, 5185},
        {5260, 4722},
        {5504, 4361},
        {5747, 4102},
        {5986, 3948},
        {6230, 3893},
        {6473, 3939},
        {6600, 4004}
    }};
    return table;
}

std::pair<int, int> centeredIntegerWindow(
    int center,
    int minimum,
    int maximum,
    int width)
{
    if (minimum > maximum || width < 0) {
        throw std::invalid_argument("invalid centered integer window bounds");
    }

    center = std::max(minimum, std::min(maximum, center));
    const int availableWidth = maximum - minimum;
    if (width >= availableWidth) {
        return {minimum, maximum};
    }

    int left = center - width / 2;
    int right = left + width;
    if (left < minimum) {
        right += minimum - left;
        left = minimum;
    }
    if (right > maximum) {
        left -= right - maximum;
        right = maximum;
    }
    return {left, right};
}

double normalizedEntropy(const cv::Mat &image)
{
    const cv::Mat gray = toGray8(image);
    std::array<double, 256> histogram = {};
    const double pixelCount = static_cast<double>(gray.total());

    for (int row = 0; row < gray.rows; ++row) {
        const unsigned char *pixels = gray.ptr<unsigned char>(row);
        for (int column = 0; column < gray.cols; ++column) {
            histogram[pixels[column]] += 1.0;
        }
    }

    double entropy = 0.0;
    for (const double count : histogram) {
        if (count <= 0.0) {
            continue;
        }
        const double probability = count / pixelCount;
        entropy -= probability * std::log2(probability);
    }
    return entropy / 8.0;
}

double lightNormalizedBrenner(const cv::Mat &image, double epsilon)
{
    if (epsilon < 0.0) {
        throw std::invalid_argument("Brenner epsilon must not be negative");
    }

    const cv::Mat gray = toGray8(image);
    if (gray.rows < 3) {
        throw std::invalid_argument("vertical Brenner requires at least 3 image rows");
    }

    double sum = 0.0;
    std::size_t count = 0;
    for (int row = 0; row < gray.rows - 2; ++row) {
        const unsigned char *first = gray.ptr<unsigned char>(row);
        const unsigned char *third = gray.ptr<unsigned char>(row + 2);
        for (int column = 0; column < gray.cols; ++column) {
            const double difference = static_cast<double>(third[column]) - first[column];
            sum += difference * difference;
            ++count;
        }
    }

    const double rawMean = sum / static_cast<double>(count);
    const double grayMean = cv::mean(gray)[0];
    return rawMean / (grayMean * grayMean + epsilon);
}

double bidirectionalBrenner(const cv::Mat &image)
{
    const cv::Mat gray = toGray8(image);
    if (gray.rows < 3 || gray.cols < 3) {
        throw std::invalid_argument("bidirectional Brenner requires at least a 3 x 3 image");
    }

    double horizontalSum = 0.0;
    std::size_t horizontalCount = 0;
    for (int row = 0; row < gray.rows; ++row) {
        const unsigned char *pixels = gray.ptr<unsigned char>(row);
        for (int column = 0; column < gray.cols - 2; ++column) {
            const double difference = static_cast<double>(pixels[column + 2]) - pixels[column];
            horizontalSum += difference * difference;
            ++horizontalCount;
        }
    }

    double verticalSum = 0.0;
    std::size_t verticalCount = 0;
    for (int row = 0; row < gray.rows - 2; ++row) {
        const unsigned char *first = gray.ptr<unsigned char>(row);
        const unsigned char *third = gray.ptr<unsigned char>(row + 2);
        for (int column = 0; column < gray.cols; ++column) {
            const double difference = static_cast<double>(third[column]) - first[column];
            verticalSum += difference * difference;
            ++verticalCount;
        }
    }

    const double horizontalMean = horizontalSum / static_cast<double>(horizontalCount);
    const double verticalMean = verticalSum / static_cast<double>(verticalCount);
    return 0.5 * (horizontalMean + verticalMean);
}

IntegerSearchResult goldenSectionSearchMax(
    int left,
    int right,
    const IntegerEvaluator &evaluator)
{
    const auto bounds = normalizeBounds(left, right);
    left = bounds.first;
    right = bounds.second;
    CachedEvaluator cached(evaluator);

    constexpr int exactSweepWidth = 8;
    constexpr double inversePhi = 0.6180339887498948482;
    while (right - left > exactSweepWidth) {
        const int span = right - left;
        int first = left + static_cast<int>(
            std::floor(static_cast<double>(span) * (1.0 - inversePhi)));
        int second = left + static_cast<int>(
            std::ceil(static_cast<double>(span) * inversePhi));
        first = std::max(left + 1, std::min(right - 1, first));
        second = std::max(left + 1, std::min(right - 1, second));
        if (first >= second) {
            break;
        }

        if (cached.evaluate(first) >= cached.evaluate(second)) {
            right = second;
        } else {
            left = first;
        }
    }

    for (int position = left; position <= right; ++position) {
        cached.evaluate(position);
    }
    return cached.result();
}

IntegerSearchResult fibonacciSearchMax(
    int left,
    int right,
    const IntegerEvaluator &evaluator)
{
    const auto bounds = normalizeBounds(left, right);
    left = bounds.first;
    right = bounds.second;
    CachedEvaluator cached(evaluator);

    constexpr int exactSweepWidth = 4;
    while (right - left > exactSweepWidth) {
        const int span = right - left;
        std::vector<int> fibonacci = {0, 1};
        while (fibonacci.back() < span) {
            const long long next = static_cast<long long>(fibonacci[fibonacci.size() - 1])
                + fibonacci[fibonacci.size() - 2];
            if (next > std::numeric_limits<int>::max()) {
                throw std::overflow_error("integer search range is too large");
            }
            fibonacci.push_back(static_cast<int>(next));
        }

        const std::size_t n = fibonacci.size() - 1;
        if (n < 3) {
            break;
        }
        int first = left + fibonacci[n - 2];
        int second = left + fibonacci[n - 1];
        first = std::max(left + 1, std::min(right - 1, first));
        second = std::max(left + 1, std::min(right - 1, second));
        if (first >= second) {
            break;
        }

        if (cached.evaluate(first) >= cached.evaluate(second)) {
            right = second;
        } else {
            left = first;
        }
    }

    for (int position = left; position <= right; ++position) {
        cached.evaluate(position);
    }
    return cached.result();
}

IntegerSearchResult fullScanSearchMax(int left, int right, const IntegerEvaluator &evaluator)
{
    const auto bounds = normalizeBounds(left, right);
    CachedEvaluator cached(evaluator);
    for (int position = bounds.second;; --position) {
        cached.evaluate(position);
        if (position == bounds.first)
            break;
    }
    return cached.result();
}

IntegerSearchResult searchAfWithRoiRestart(AfSearchMethod method, int left, int right,
    const IntegerEvaluator &evaluator, const std::function<void()> &restarted)
{
    if (method == AfSearchMethod::Fibonacci)
        return searchWithRoiRestart(true, left, right, evaluator, restarted);
    if (method != AfSearchMethod::FullScan)
        throw std::invalid_argument("invalid AF search method");
    bool didRestart = false;
    for (;;) {
        try {
            return fullScanSearchMax(left, right, evaluator);
        } catch (const ScoreDomainChanged &) {
            if (didRestart)
                throw std::runtime_error("ROI score domain changed more than once");
            didRestart = true;
            restarted();
        }
    }
}

} // namespace autoimaging
