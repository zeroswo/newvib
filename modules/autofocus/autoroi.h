#ifndef AUTOROI_H
#define AUTOROI_H

#include <string>
#include <opencv2/opencv.hpp>

// 圆候选结构体
struct CircleCandidate {
    cv::Point2f center;
    float radius;
};

// 圆形检测 + ROI提取 主函数
void findcircleROI(const std::string& inputImagePath, cv::Rect& roiRect);
void dynamicfixROI(cv::Rect& srcRoi,double focalCurrent,double focalTarget);
void clippingROI(const std::string& inputImagePath, const cv::Rect& roiRect, const std::string& outputROIPath);

#endif // FINDCIRCLEROI_H
