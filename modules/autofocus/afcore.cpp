#include "afcore.h"
#include <iostream>
#include <cmath>
#include <functional>
#include <climits>
#include <vector>
#include <cstdint>
#include <algorithm>
#include <limits>
#include <unordered_map>

void computeSMLSharpness(const cv::Mat& image, double& sharpness)
{
    cv::Mat I;
    if (image.channels() == 3) {
        cv::cvtColor(image, I, cv::COLOR_BGR2GRAY);
    }
    else {
        I = image;
    }

    // ★★★ 关键：把 8bit 灰度图 转成 float 型
    I.convertTo(I, CV_32F);

    int rows = I.rows;
    int cols = I.cols;

    if (rows < 3 || cols < 3)
    {
        sharpness = 0.0;
        return;
    }

    double sml = 0.0;

    for (int y = 1; y < rows - 1; ++y)
    {
        const float* prev = I.ptr<float>(y - 1);
        const float* curr = I.ptr<float>(y);
        const float* next = I.ptr<float>(y + 1);

        for (int x = 1; x < cols - 1; ++x)
        {
            float c = curr[x];

            float ml_x = 2.0f * c - prev[x] - next[x];         // 垂直方向
            float ml_y = 2.0f * c - curr[x - 1] - curr[x + 1]; // 水平方向

            sml += std::fabs(ml_x) + std::fabs(ml_y);
        }
    }

    double numPixels = static_cast<double>((rows - 2) * (cols - 2));
    sharpness = sml / numPixels;
}
void computeLaplacianVarianceSharpness(const cv::Mat& image, double& sharpness)
{
    cv::Mat I;
    if (image.channels() == 3) {
        cv::cvtColor(image, I, cv::COLOR_BGR2GRAY);
    }
    else {
        I = image;
    }
    if (I.empty() || I.rows < 3 || I.cols < 3)
    {
        sharpness = 0.0;
        return;
    }
    // ★★★ 关键：把 8bit 灰度图 转成 float 型
    I.convertTo(I, CV_32F);
    cv::Mat lap;
    cv::Laplacian(I, lap, CV_32F, 3);

    cv::Scalar mean, stddev;
    cv::meanStdDev(lap, mean, stddev);

    sharpness = stddev[0] * stddev[0];  // 方差 = std²
}
void computeLaplacianEnergySharpness(const cv::Mat& image, double& sharpness)
{
    cv::Mat I;
    if (image.channels() == 3) {
        cv::cvtColor(image, I, cv::COLOR_BGR2GRAY);
    }
    else {
        I = image.clone();
    }

    I.convertTo(I, CV_32F);

    cv::Mat lap;
    cv::Laplacian(I, lap, CV_32F, 3);

    cv::Mat lap2 = lap.mul(lap);

    cv::Scalar meanVal = cv::mean(lap2);
    sharpness = meanVal[0];
}
void computeGradientMean(const cv::Mat& image, double& gradientMean) {
    // 转换为灰度图像（如果是彩色图像）
    cv::Mat grayImg;
    if (image.channels() == 3) {
        cv::cvtColor(image, grayImg, cv::COLOR_BGR2GRAY);
    }
    else {
        grayImg = image;
    }

    // ★★★ 关键：把 8bit 灰度图 转成 float 型
    grayImg.convertTo(grayImg, CV_32F);

    // 计算图像的Sobel梯度（水平和垂直方向）
    cv::Mat gradX, gradY;
    cv::Sobel(grayImg, gradX, CV_32F, 1, 0, 3);  // X方向梯度
    cv::Sobel(grayImg, gradY, CV_32F, 0, 1, 3);  // Y方向梯度

    // 计算梯度幅值
    cv::Mat gradMag;
    cv::magnitude(gradX, gradY, gradMag);

    // 计算梯度的均值
    gradientMean = cv::mean(gradMag)[0];
}
void computeGradientVariance(const cv::Mat& image, double& gradientVariance) {
    // 转换为灰度图像（如果是彩色图像）
    cv::Mat grayImg;
    if (image.channels() == 3) {
        cv::cvtColor(image, grayImg, cv::COLOR_BGR2GRAY);
    }
    else {
        grayImg = image;
    }

    // ★★★ 关键：把 8bit 灰度图 转成 float 型
    grayImg.convertTo(grayImg, CV_32F);

    // 计算图像的Sobel梯度（水平和垂直方向）
    cv::Mat gradX, gradY;
    cv::Sobel(grayImg, gradX, CV_32F, 1, 0, 3);  // X方向梯度
    cv::Sobel(grayImg, gradY, CV_32F, 0, 1, 3);  // Y方向梯度

    // 计算梯度幅值
    cv::Mat gradMag;
    cv::magnitude(gradX, gradY, gradMag);

    // 计算梯度幅值的方差
    cv::Scalar mean, stddev;
    cv::meanStdDev(gradMag, mean, stddev);

    // 方差 = 标准差的平方
    gradientVariance = stddev[0] * stddev[0];
}
void computeTenenbaumSharpness(const cv::Mat& image, double& sharpness)
{
    cv::Mat I;
    if (image.channels() == 3) {
        cv::cvtColor(image, I, cv::COLOR_BGR2GRAY);
    }
    else {
        I = image.clone();
    }

    I.convertTo(I, CV_32F);

    cv::Mat gradX, gradY;
    cv::Sobel(I, gradX, CV_32F, 1, 0, 3);
    cv::Sobel(I, gradY, CV_32F, 0, 1, 3);

    cv::Mat absX = cv::abs(gradX);
    cv::Mat absY = cv::abs(gradY);

    cv::Mat energy = absX + absY;

    cv::Scalar meanVal = cv::mean(energy);
    sharpness = meanVal[0];
}
void computeTenengradSharpness(const cv::Mat& image, double& sharpness)
{
    cv::Mat I;
    if (image.channels() == 3) {
        cv::cvtColor(image, I, cv::COLOR_BGR2GRAY);
    }
    else {
        I = image.clone();
    }
    I.convertTo(I, CV_32F);

    cv::Mat gradX, gradY;
    cv::Sobel(I, gradX, CV_32F, 1, 0, 3);
    cv::Sobel(I, gradY, CV_32F, 0, 1, 3);

    // 梯度幅值平方
    cv::Mat gradMag2 = gradX.mul(gradX) + gradY.mul(gradY);

    // 统计均值作为清晰度评价值
    cv::Scalar meanVal = cv::mean(gradMag2);
    sharpness = meanVal[0];
}
void computeBrennerSharpness(const cv::Mat& image, double& sharpness)
{
    cv::Mat I;
    if (image.channels() == 3) {
        cv::cvtColor(image, I, cv::COLOR_BGR2GRAY);
    }
    else {
        I = image.clone();
    }

    I.convertTo(I, CV_32F);

    double sum = 0.0;
    int count = 0;

    const int rows = I.rows;
    const int cols = I.cols;

    for (int y = 0; y < rows - 2; ++y)
    {
        const float* row0 = I.ptr<float>(y);
        const float* row2 = I.ptr<float>(y + 2);

        for (int x = 0; x < cols; ++x)
        {
            float diff = row2[x] - row0[x];
            sum += diff * diff;
            ++count;
        }
    }

    sharpness = (count > 0) ? (sum / count) : 0.0;
}
void computeGrayVarianceSharpness(const cv::Mat& image, double& sharpness)
{
    cv::Mat I;
    if (image.channels() == 3) {
        cv::cvtColor(image, I, cv::COLOR_BGR2GRAY);
    }
    else {
        I = image.clone();
    }

    I.convertTo(I, CV_32F);

    // 计算均值
    cv::Scalar meanVal = cv::mean(I);
    float mean = static_cast<float>(meanVal[0]);

    double var = 0.0;
    int count = I.rows * I.cols;

    for (int y = 0; y < I.rows; ++y)
    {
        const float* row = I.ptr<float>(y);
        for (int x = 0; x < I.cols; ++x)
        {
            float diff = row[x] - mean;
            var += diff * diff;
        }
    }

    sharpness = (count > 0) ? (var / count) : 0.0;
}
void computeFFTHighFreqEnergySharpness(const cv::Mat& image, double& sharpness)
{
    cv::Mat I;
    if (image.channels() == 3) {
        cv::cvtColor(image, I, cv::COLOR_BGR2GRAY);
    }
    else {
        I = image.clone();
    }

    I.convertTo(I, CV_32F);

    // ---------- 1. 扩展到最优 FFT 尺寸 ----------
    int optimalRows = cv::getOptimalDFTSize(I.rows);
    int optimalCols = cv::getOptimalDFTSize(I.cols);

    cv::Mat padded;
    cv::copyMakeBorder(
        I,
        padded,
        0, optimalRows - I.rows,
        0, optimalCols - I.cols,
        cv::BORDER_CONSTANT,
        cv::Scalar::all(0)
        );

    // ---------- 2. 进行 DFT ----------
    cv::Mat planes[] = {
        padded,
        cv::Mat::zeros(padded.size(), CV_32F)
    };
    cv::Mat complexI;
    cv::merge(planes, 2, complexI);

    cv::dft(complexI, complexI);

    // ---------- 3. 计算幅值平方 ----------
    cv::split(complexI, planes);
    cv::Mat mag2 = planes[0].mul(planes[0]) + planes[1].mul(planes[1]);

    // ---------- 4. 频谱中心化 ----------
    mag2 = mag2(cv::Rect(0, 0, mag2.cols & -2, mag2.rows & -2));

    int cx = mag2.cols / 2;
    int cy = mag2.rows / 2;

    cv::Mat q0(mag2, cv::Rect(0, 0, cx, cy));
    cv::Mat q1(mag2, cv::Rect(cx, 0, cx, cy));
    cv::Mat q2(mag2, cv::Rect(0, cy, cx, cy));
    cv::Mat q3(mag2, cv::Rect(cx, cy, cx, cy));

    cv::Mat tmp;
    q0.copyTo(tmp);  q3.copyTo(q0);  tmp.copyTo(q3);
    q1.copyTo(tmp);  q2.copyTo(q1);  tmp.copyTo(q2);

    // ---------- 5. 构造高频 mask（去掉中心低频） ----------
    cv::Mat mask = cv::Mat::ones(mag2.size(), CV_32F);

    float radius = 0.1f * std::min(cx, cy);  // 低频半径（可调）
    cv::circle(mask, cv::Point(cx, cy), static_cast<int>(radius), 0, -1);

    cv::Mat highFreq = mag2.mul(mask);

    // ---------- 6. 统计高频能量 ----------
    cv::Scalar meanVal = cv::mean(highFreq);
    sharpness = meanVal[0];
}
void computeEntropyScore(const cv::Mat& image, double& score)
{
    cv::Mat I;
    if (image.channels() == 3) {
        cv::cvtColor(image, I, cv::COLOR_BGR2GRAY);
    } else {
        I = image;
    }

    if (I.empty()) {
        score = 0.0;
        return;
    }

    // 统一到 8bit 灰度（0~255）
    if (I.type() != CV_8U) {
        cv::Mat tmp;
        I.convertTo(tmp, CV_8U);
        I = tmp;
    }

    const int rows = I.rows;
    const int cols = I.cols;
    const int numPixels = rows * cols;
    if (numPixels <= 0) {
        score = 0.0;
        return;
    }

    // 统计直方图
    double hist[256] = {0.0};
    for (int y = 0; y < rows; ++y) {
        const uchar* ptr = I.ptr<uchar>(y);
        for (int x = 0; x < cols; ++x) {
            hist[ptr[x]] += 1.0;
        }
    }

    // 归一化并计算熵
    const double invN = 1.0 / static_cast<double>(numPixels);
    double H = 0.0;

    for (int i = 0; i < 256; ++i) {
        double p = hist[i] * invN;
        if (p > 0.0) {
            H += -p * (std::log(p) / std::log(2.0)); // log2(p)
        }
    }
    score = H;
}
void computeWeightedHistScore(const cv::Mat& image, double& score)
{
    const double mu = 128.0;
    const double sigma = 60.0;

    cv::Mat I;
    if (image.channels() == 3) {
        cv::cvtColor(image, I, cv::COLOR_BGR2GRAY);
    } else {
        I = image;
    }

    if (I.empty()) {
        score = 0.0;
        return;
    }

    // 统一到 8bit 灰度（0~255）
    if (I.type() != CV_8U) {
        cv::Mat tmp;
        I.convertTo(tmp, CV_8U);
        I = tmp;
    }

    const int rows = I.rows;
    const int cols = I.cols;
    const long long numPixels = static_cast<long long>(rows) * cols;
    if (numPixels <= 0) {
        score = 0.0;
        return;
    }

    // 统计直方图
    double hist[256] = {0.0};
    for (int y = 0; y < rows; ++y) {
        const uchar* ptr = I.ptr<uchar>(y);
        for (int x = 0; x < cols; ++x) {
            hist[ptr[x]] += 1.0;
        }
    }

    // 预计算常量
    const double invN = 1.0 / static_cast<double>(numPixels);
    const double twoSigma2 = 2.0 * sigma * sigma;

    // 归一化 + 高斯加权求分数
    // score = sum p(i) * exp(-(i-mu)^2 / (2*sigma^2))
    double s = 0.0;
    for (int i = 0; i < 256; ++i) {
        if (hist[i] > 0) {
            double p = hist[i] * invN;  // 像素出现的概率
            double d = static_cast<double>(i) - mu;
            double g = std::exp(-(d * d) / twoSigma2);
            s += p * g;
        }
    }
    score = s;
}
int golden_section_integer(
    const std::function<double(uint16_t)>& f,
    uint16_t L, uint16_t R,
    uint16_t acc)
{
    // std::function 为空时直接返回规范化后的左端点，避免抛出 bad_function_call。
    // 正常自动对焦流程一定会传入评价函数；这个分支只是公共函数的防御性保护。
    const uint32_t initialLeft = std::min<uint32_t>(L, R);
    const uint32_t initialRight = std::max<uint32_t>(L, R);
    if (!f) {
        return static_cast<int>(initialLeft);
    }

    // 计算过程中使用 32 位整数，避免 uint16_t 在 L > R 或边界运算时下溢。
    uint32_t left = initialLeft;
    uint32_t right = initialRight;
    const uint32_t tolerance = std::max<uint32_t>(1, acc);
    const double phi = (std::sqrt(5.0) - 1.0) / 2.0;

    // 镜头移动和拍照都很耗时，同一个地址绝不能重复评价。
    // 缓存还让下面每轮可以重新按当前整数区间计算候选点，而不必冒险复用
    // 已被取整破坏几何关系的旧 x1/x2。
    std::unordered_map<uint16_t, double> scoreCache;
    bool hasBest = false;
    uint16_t bestPosition = static_cast<uint16_t>(left);
    double bestScore = -std::numeric_limits<double>::infinity();

    auto evaluate = [&](uint32_t position) -> double {
        const uint16_t address = static_cast<uint16_t>(position);
        const auto cached = scoreCache.find(address);
        if (cached != scoreCache.end()) {
            return cached->second;
        }

        double score = f(address);
        // NaN 无法参与大小比较，把它视为本次评价失败；正负无穷仍按正常分数比较。
        if (std::isnan(score)) {
            score = -std::numeric_limits<double>::infinity();
        }
        scoreCache.emplace(address, score);

        // 分数相同时选择较小地址，使平台峰值上的结果稳定且可重复。
        if (!hasBest || score > bestScore
            || (score == bestScore && address < bestPosition)) {
            hasBest = true;
            bestScore = score;
            bestPosition = address;
        }
        return score;
    };

    // acc=1 的最后几步最容易因为整数取整出现 x1 >= x2。
    // 先把区间缩到最多 8 个地址跨度，再完整逐地址评价，既保证 1 地址粒度，
    // 又不会在很大的初始范围上做线性扫描。
    constexpr uint32_t exactSweepSpan = 8;
    const uint32_t stopSpan = tolerance == 1
        ? exactSweepSpan
        : tolerance;

    while (right - left > stopSpan) {
        const uint32_t span = right - left;

        uint32_t x1 = left + static_cast<uint32_t>(
            std::floor(static_cast<double>(span) * (1.0 - phi)));
        uint32_t x2 = left + static_cast<uint32_t>(
            std::ceil(static_cast<double>(span) * phi));

        // 候选点必须严格落在区间内部且 x1 < x2。
        // 旧实现直接截断并复用候选点，小区间中会出现 x1 跑到 x2 右边，
        // 随后把真正峰值所在区间错误丢掉。
        x1 = std::max(left + 1, std::min(right - 1, x1));
        x2 = std::max(left + 1, std::min(right - 1, x2));
        if (x1 >= x2) {
            break;
        }

        const double score1 = evaluate(x1);
        const double score2 = evaluate(x2);
        if (score1 >= score2) {
            right = x2;
        } else {
            left = x1;
        }
    }

    if (tolerance == 1) {
        // 逐地址覆盖最后的小区间，返回其中真实计算过且分数最高的地址。
        // right 最大为 65535，而循环变量是 uint32_t，因此末尾自增也不会回绕。
        for (uint32_t position = left; position <= right; ++position) {
            evaluate(position);
        }
    } else {
        // 粗搜索无需逐地址扫描，但端点和中点也必须真正评价。
        // 最终统一返回所有已评价地址中的最高分，而不是像旧实现那样无视 f(mid)。
        evaluate(left);
        evaluate(left + (right - left) / 2);
        evaluate(right);
    }

    return static_cast<int>(hasBest ? bestPosition : static_cast<uint16_t>(left));
}
int fibonacci_search_integer(
    const std::function<double(uint16_t)>& f,
    uint16_t L, uint16_t R,
    double acc)
{
    uint16_t range_length = R - L;
    std::vector<uint16_t> F = {0, 1};
    while (F.back() < (range_length / acc)) {
        F.push_back(F.back() + F[F.size() - 2]);
    }

    uint16_t left = L, right = R;
    int n = static_cast<int>(F.size()) - 1;

    uint16_t x1 = left + static_cast<uint16_t>(std::round(F[n - 2] * acc));
    uint16_t x2 = left + static_cast<uint16_t>(std::round(F[n - 1] * acc));

    // 越界保护
    if (x1 > right) x1 = right;
    if (x2 > right) x2 = right;

    double f1 = f(x1);
    double f2 = f(x2);

    while (n > 2) {
        if (f1 > f2) {
            // 最大值在左区间 [left, x2]
            right = x2;

            // [改进2精髓] 核心优化：复用 x1 的函数值给新的 x2，避免重复计算 f
            x2 = x1;
            f2 = f1;

            n--;
            x1 = left + static_cast<uint16_t>(std::round(F[n - 2] * acc));
            // 只需计算一次新的 f1
            f1 = f(x1);
        } else {
            // 最大值在右区间 [x1, right]
            left = x1;

            // 核心优化：复用 x2 的函数值给新的 x1
            x1 = x2;
            f1 = f2;

            n--;
            x2 = left + static_cast<uint16_t>(std::round(F[n - 1] * acc));
            if (x2 > right) x2 = right; // 防止浮点乘法计算导致越界
            // 只需计算一次新的 f2
            f2 = f(x2);
        }

        // [改进3] 整数收敛保护：如果区间已不再缩小，或者 x1 挤到了 x2，提前退出
        if (left >= right || x1 == x2) {
            break;
        }
    }

    // ★★★ 终止：不遍历，直接取中点 ★★★
    uint16_t mid = static_cast<uint16_t>((left + right) / 2);
    f(mid);
    return mid;
}
void caluFocusRange(double zoom, double& focusMin, double& focusMax)
{
    // ===================== 你提供的原始拟合方程 =====================
    // 下限公式
    double y_min = 45720245.6018 / (zoom + -995.5679) + -11458.8393 + 1.0024 * zoom;

    // 上限公式
    double y_max = 53145544.1085 / (zoom + -771.4964) + -12675.8711 + 1.1168 * zoom;


    // ===================== 加入 10% 安全余量 =====================
    // 下限：向下扩大 10%（更安全）
    focusMin = y_min - (y_max-y_min) * 0.10;

    // 上限：向上扩大 10%（更安全）
    focusMax = y_max + (y_max-y_min)* 0.10;

}
