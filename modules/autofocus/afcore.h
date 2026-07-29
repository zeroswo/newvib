#ifndef AFCORE_H
#define AFCORE_H
#include <cstdint>
#include <functional>

#include <opencv2/opencv.hpp>
void computeSMLSharpness(const cv::Mat& image, double& sharpness);
void computeLaplacianVarianceSharpness(const cv::Mat& image, double& sharpness);
void computeLaplacianEnergySharpness(const cv::Mat& image, double& sharpness);
void computeGradientMean(const cv::Mat& image, double& gradientMean);
void computeGradientVariance(const cv::Mat& image, double& gradientVariance);
void computeTenenbaumSharpness(const cv::Mat& image, double& sharpness);
void computeTenengradSharpness(const cv::Mat& image, double& sharpness);
void computeBrennerSharpness(const cv::Mat& image, double& sharpness);
void computeGrayVarianceSharpness(const cv::Mat& image, double& sharpness);
void computeFFTHighFreqEnergySharpness(const cv::Mat& image, double& sharpness);
void computeEntropyScore(const cv::Mat& image, double& score);
void computeWeightedHistScore(const cv::Mat& image, double& score);
int golden_section_integer(
    const std::function<double(uint16_t)>& f,
    uint16_t L, uint16_t R,
    uint16_t acc);
int fibonacci_search_integer(
    const std::function<double(uint16_t)>& f,
    uint16_t L, uint16_t R,
    double acc);
void caluFocusRange(double zoom, double& focusMin, double& focusMax);
#endif
