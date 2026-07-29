#include "autoroi.h"
#include <iostream>
#include <algorithm>
#include <climits>
#include <cmath>

//ROI检测
void findcircleROI(const std::string& inputImagePath, cv::Rect& roiRect)
{
    cv::Mat src = cv::imread(inputImagePath, cv::IMREAD_GRAYSCALE);
    if (src.empty()) {
        std::cerr << "piccannotread" << std::endl;
        roiRect = cv::Rect(); // 返回空矩形
        return;
    }

    /* ------------------ 1. 预处理 ------------------ */
    cv::Mat blur, grad;
    cv::GaussianBlur(src, blur, cv::Size(5, 5), 0);
    cv::Laplacian(blur, grad, CV_16S, 3);
    cv::convertScaleAbs(grad, grad);

    /* ------------------ 2. 自适应阈值 ------------------ */
    cv::Mat bin;
    cv::adaptiveThreshold(
        grad, bin, 255,
        cv::ADAPTIVE_THRESH_MEAN_C,
        cv::THRESH_BINARY,
        31, -5
        );

    cv::morphologyEx(bin, bin, cv::MORPH_CLOSE,
                     cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5)));

    /* ------------------ 3. 找轮廓 ------------------ */
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(bin, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    std::vector<CircleCandidate> circles;

    /* ------------------ 4. 圆候选筛选 ------------------ */
    for (const auto& c : contours)
    {
        //面积筛选
        double area = cv::contourArea(c);
        if (area < 50 || area > 50000) continue;

        double perimeter = cv::arcLength(c, true);
        float circ = 0.0f;
        if (perimeter >= 1e-3) {
            circ = static_cast<float>(4.0 * CV_PI * area / (perimeter * perimeter));
        }
        if (circ < 0.7f) continue;

        cv::Point2f center;
        float radius;
        cv::minEnclosingCircle(c, center, radius);

        if (radius < 5 || radius > 100) continue;

        circles.push_back({ center, radius });
    }

    if (circles.empty())
    {
        std::cout << "No circles detected!" << std::endl;
        roiRect = cv::Rect();
        return;
    }

    /* ------------------ 计算包含所有圆的原始 ROI ------------------ */
    int minX = INT_MAX;
    int minY = INT_MAX;
    int maxX = 0;
    int maxY = 0;

    for (const auto& c : circles)
    {
        int x1 = static_cast<int>(std::floor(c.center.x - c.radius));
        int y1 = static_cast<int>(std::floor(c.center.y - c.radius));
        int x2 = static_cast<int>(std::ceil(c.center.x + c.radius));
        int y2 = static_cast<int>(std::ceil(c.center.y + c.radius));

        minX = std::min(minX, x1);
        minY = std::min(minY, y1);
        maxX = std::max(maxX, x2);
        maxY = std::max(maxY, y2);
    }

    // 向外扩展 20% 边距
    int width = maxX - minX;
    int height = maxY - minY;
    int paddingX = cvRound(width * 0.20);
    int paddingY = cvRound(height * 0.20);

    minX -= paddingX;
    minY -= paddingY;
    maxX += paddingX;
    maxY += paddingY;

    // 限制在图像范围内，防止越界
    roiRect = cv::Rect(minX, minY, maxX - minX, maxY - minY);
    roiRect &= cv::Rect(0, 0, src.cols, src.rows);

    if (roiRect.width <= 0 || roiRect.height <= 0)
    {
        std::cerr << "Invalid ROI!" << std::endl;
        return;
    }
}
//动态roi
void dynamicfixROI(
    cv::Rect& srcRoi,
    double focalCurrent,
    double focalTarget
    ) {
    // 固定图像尺寸
    const int IMG_W = 4024;
    const int IMG_H = 3036;

    // 防除零
    if (focalCurrent <= 0) return;

    // 缩放倍率
    double scale = focalTarget / focalCurrent;

    // 图像中心点
    double cx = IMG_W / 2.0;
    double cy = IMG_H / 2.0;

    // 取出原ROI的左上角、右下角
    cv::Point2d tl(srcRoi.x, srcRoi.y);
    cv::Point2d br(srcRoi.x + srcRoi.width, srcRoi.y + srcRoi.height);

    // 相对于图像中心缩放
    tl.x = cx + (tl.x - cx) * scale;
    tl.y = cy + (tl.y - cy) * scale;
    br.x = cx + (br.x - cx) * scale;
    br.y = cy + (br.y - cy) * scale;

    // 计算新ROI并直接覆盖 srcRoi
    int x = cvRound(tl.x);
    int y = cvRound(tl.y);
    int w = cvRound(br.x - tl.x);
    int h = cvRound(br.y - tl.y);

    w = std::max(w, 1);
    h = std::max(h, 1);

    // 直接修改原ROI！
    srcRoi = cv::Rect(x, y, w, h);
}
//ROI裁剪
void clippingROI(const std::string& inputImagePath, const cv::Rect& roiRect, const std::string& outputROIPath)
{
    // 读取原图
    cv::Mat src = cv::imread(inputImagePath, cv::IMREAD_GRAYSCALE);
    if (src.empty()) {
        std::cerr << "piccannotread" << std::endl;
        return;
    }

    // 检查ROI是否有效
    if (roiRect.width <= 0 || roiRect.height <= 0)
    {
        std::cerr << "Invalid ROI for clipping!" << std::endl;
        return;
    }

    // 确保ROI在图像范围内
    cv::Rect safeRoi = roiRect & cv::Rect(0, 0, src.cols, src.rows);
    if (safeRoi.width <= 0 || safeRoi.height <= 0)
    {
        std::cerr << "ROI out of image bounds!" << std::endl;
        return;
    }

    // 裁剪并保存
    cv::Mat roiImg = src(safeRoi).clone();
    cv::imwrite(outputROIPath, roiImg);
    std::cout << "ROI saved to: " << outputROIPath << std::endl;
}
