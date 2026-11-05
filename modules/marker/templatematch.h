#ifndef TEMPLATEMATCH_H
#define TEMPLATEMATCH_H
#include <opencv2/opencv.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <cmath>
struct TemplateMatchParameters {
    double minimumScore = 0.0;
    double minimumPeakGap = 0.0;
    bool enableMinimumScore = true;
    bool enableMinimumPeakGap = true;
};
inline bool validateTemplateMatchParameters(const TemplateMatchParameters& p)
{
    return std::isfinite(p.minimumScore) && p.minimumScore >= 0 && p.minimumScore <= 1
        && std::isfinite(p.minimumPeakGap) && p.minimumPeakGap >= 0 && p.minimumPeakGap <= 2;
}
// bestScore 返回归一化相关峰值；secondBestScore 返回屏蔽主峰邻域后的次峰。
// 两个输出参数均可为空，保留原有调用方式。
cv::Rect matchTemplateCUDA(const cv::Mat& img_ori,
                           const cv::Mat& img_temp,
                           double* bestScore = nullptr,
                           double* secondBestScore = nullptr,
                           const TemplateMatchParameters& parameters = TemplateMatchParameters());
#endif // TEMPLATEMATCH_H
