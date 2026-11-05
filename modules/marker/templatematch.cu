#include "templatematch.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <iomanip>
#include <limits>

#include <opencv2/cudaimgproc.hpp>
#include <opencv2/cudaarithm.hpp>
#include <opencv2/imgproc.hpp>

cv::Rect matchTemplateCUDA(const cv::Mat& img_ori,
                           const cv::Mat& img_temp,
                           double* bestScore,
                           double* secondBestScore,
                           const TemplateMatchParameters& parameters)
{
    if (bestScore != nullptr) {
        *bestScore = std::numeric_limits<double>::quiet_NaN();
    }
    if (secondBestScore != nullptr) {
        *secondBestScore = std::numeric_limits<double>::quiet_NaN();
    }
    if (!validateTemplateMatchParameters(parameters)) return {};

    // 输入有效性检查
    if (img_ori.empty() || img_temp.empty()) {
        std::cerr << "[matchTemplateCUDA] Empty image(s)" << std::endl;
        return cv::Rect();
    }
    if (img_ori.type() != CV_8UC1 || img_temp.type() != CV_8UC1) {
        std::cerr << "[matchTemplateCUDA] Only CV_8UC1 grayscale images are supported" << std::endl;
        return cv::Rect();
    }
    if (img_temp.rows > img_ori.rows || img_temp.cols > img_ori.cols) {
        std::cerr << "[matchTemplateCUDA] Template is larger than original image" << std::endl;
        return cv::Rect();
    }

    // 常量模板会使 TM_CCOEFF_NORMED 失去判别力，部分 OpenCV 版本甚至会
    // 对整幅结果返回 1。这里在上传 GPU 前明确拒绝这种假成功输入。
    cv::Scalar templateMean;
    cv::Scalar templateStdDev;
    cv::meanStdDev(img_temp, templateMean, templateStdDev);
    if (templateStdDev[0] <= std::numeric_limits<double>::epsilon()) {
        std::cerr << "[matchTemplateCUDA] Constant template has no matching information" << std::endl;
        return cv::Rect();
    }

    // 计时开始（使用 OpenCV 计数，避免 std::chrono 与 nvcc 的兼容问题）
    int64 start = cv::getTickCount();

    // 上传图像到 GPU
    cv::cuda::GpuMat d_ori, d_temp, d_result;
    d_ori.upload(cv::InputArray(img_ori));   // 显式 InputArray 解决 const cv::Mat 转换问题
    d_temp.upload(cv::InputArray(img_temp));

    // 创建模板匹配器（使用归一化互相关）
    auto matcher = cv::cuda::createTemplateMatching(d_ori.type(), cv::TM_CCOEFF_NORMED);
    matcher->match(d_ori, d_temp, d_result);

    // 下载结果回 CPU
    cv::Mat result;
    d_result.download(cv::OutputArray(result));   // 显式 OutputArray 避免转换错误

    // 计算耗时
    double elapsed_ms = (cv::getTickCount() - start) / cv::getTickFrequency() * 1000.0;
    std::cout << "OpenCV CUDA template matching time: " << std::fixed << std::setprecision(3) << elapsed_ms << " ms" << std::endl;

    // 寻找最佳匹配位置（直接传递 Mat，不需要显式 InputArray）
    double minVal, maxVal;
    cv::Point minLoc, maxLoc;
    cv::minMaxLoc(result, &minVal, &maxVal, &minLoc, &maxLoc);

    if (bestScore != nullptr) {
        *bestScore = maxVal;
    }

    // 屏蔽主峰周围的重叠响应，再取一个空间上独立的次峰。调用方可以用
    // 峰值差识别重复纹理或歧义匹配；结果图太小时次峰保持 NaN。
    double secondPeak = std::numeric_limits<double>::quiet_NaN();
    if ((secondBestScore != nullptr || (parameters.enableMinimumPeakGap && parameters.minimumPeakGap > 0)) && result.total() > 1) {
        cv::Mat suppressed = result.clone();
        // top-left 仍相差不足一个模板尺寸的候选和主匹配区域重叠，属于同一
        // 响应峰的裙边；全部屏蔽后，剩下的次峰才代表空间独立候选。
        const int halfWidth = std::max(1, img_temp.cols - 1);
        const int halfHeight = std::max(1, img_temp.rows - 1);
        const cv::Rect suppression(
            std::max(0, maxLoc.x - halfWidth),
            std::max(0, maxLoc.y - halfHeight),
            std::min(result.cols, maxLoc.x + halfWidth + 1)
                - std::max(0, maxLoc.x - halfWidth),
            std::min(result.rows, maxLoc.y + halfHeight + 1)
                - std::max(0, maxLoc.y - halfHeight));
        suppressed(suppression).setTo(-std::numeric_limits<float>::infinity());

        double secondMinVal = 0.0;
        double secondMaxVal = -std::numeric_limits<double>::infinity();
        cv::Point secondMinLoc;
        cv::Point secondMaxLoc;
        cv::minMaxLoc(suppressed,
                      &secondMinVal,
                      &secondMaxVal,
                      &secondMinLoc,
                      &secondMaxLoc);
        if (std::isfinite(secondMaxVal)) {
            secondPeak = secondMaxVal;
            if (secondBestScore) *secondBestScore = secondMaxVal;
        }
    }

    std::cout << "Best match score: " << maxVal << std::endl;
    std::cout << "Best match location: (" << maxLoc.x << ", " << maxLoc.y << ")" << std::endl;

    if (!std::isfinite(maxVal) || maxVal <= 0
        || (parameters.enableMinimumScore && maxVal < parameters.minimumScore)
        || (parameters.enableMinimumPeakGap && std::isfinite(secondPeak) && maxVal - secondPeak < parameters.minimumPeakGap)) {
        std::cerr << "[matchTemplateCUDA] Low match score, template matching may have failed" << std::endl;
        return cv::Rect();
    }

    return cv::Rect(maxLoc, cv::Size(img_temp.cols, img_temp.rows));
}
