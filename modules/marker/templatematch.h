#ifndef TEMPLATEMATCH_H
#define TEMPLATEMATCH_H
#include <opencv2/opencv.hpp>
#include <opencv2/imgproc/imgproc.hpp>
// bestScore 返回归一化相关峰值；secondBestScore 返回屏蔽主峰邻域后的次峰。
// 两个输出参数均可为空，保留原有调用方式。
cv::Rect matchTemplateCUDA(const cv::Mat& img_ori,
                           const cv::Mat& img_temp,
                           double* bestScore = nullptr,
                           double* secondBestScore = nullptr);
#endif // TEMPLATEMATCH_H
